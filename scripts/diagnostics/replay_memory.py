"""从空记忆库回放实机、住宅仿真与带真值的深度序列，输出分场景指标。"""

import argparse
from collections import Counter, defaultdict
from contextlib import ExitStack
from datetime import datetime, timezone
import gzip
from itertools import combinations, permutations
import json
import os
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
from time import perf_counter
from types import SimpleNamespace
from zipfile import ZipFile

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from contracts.artifacts import ArtifactRetentionPolicy
from contracts.geometry import FrameTree, Pose, Transform
from contracts.image import CameraInfo, ImageFrame
from contracts.naming import build_observation_id
from contracts.perception import Detection2D, Detection3D, Observation
from contracts.runtime_views import PerceptionContext, SceneSummary
from contracts.spatial_memory import SemanticInstance
from core.config import ConfigStore
from core.state_store import StateStore
from gateways.capabilities.memory_queries import get_memory_item, search_memory
from services.artifact_service import ArtifactService
from services.artifact_store import LocalArtifactStore
from services.localization.frame_tree_ops import resolve_frame_transform
from services.memory.service import MemoryService
from services.perception.detectors import DetectorPipeline, MetadataDrivenDetectorBackend
from services.perception.observation_geometry import ObservationGeometry
from services.perception.runtime_sample import PerceptionSample
from services.perception.service import PerceptionService
from services.perception.video_runtime import PerceptionVideoRuntime

DATA = Path(__file__).with_name("memory_replay_data")


class RecordedCloud:
    """按生产几何客户端约定，从本帧归档的深度点读取指定范围。"""

    def get_dense_cloud_region(self, lower, upper):
        keep = np.all((self.points >= lower) & (self.points <= upper), axis=1)
        return self.points[keep], 1, 0


def make_sample(frame, data, photos, depths, cloud):
    inputs, tree, info = None, None, None
    index = frame["index"]
    if "boxes" in frame:
        info = CameraInfo(camera_id="front", frame_id="camera_optical", **data["camera"])
        stamp = 1_790_000_000_000_000_000 + index * 2_000_000_000
        pose = Pose(
            frame_id="map",
            position=dict(zip("xyz", frame["position"])),
            orientation=dict(zip("xyzw", frame["rotation"])),
            session_id=1,
            source_timestamp_ns=stamp,
            timestamp=datetime.fromtimestamp(stamp / 1e9, timezone.utc),
        )
        tree = FrameTree(
            root_frame_id="map",
            transforms=[
                Transform(
                    parent_frame_id="map",
                    child_frame_id="base_link",
                    translation=pose.position,
                    rotation=pose.orientation,
                ),
                Transform(parent_frame_id="base_link", child_frame_id=info.frame_id, authority="calibration_static"),
            ],
        )
        matrix = resolve_frame_transform(tree, source_frame_id=info.frame_id, target_frame_id="map").matrix
        depth = depths["frame%d" % index].astype(np.float64)
        v, u = np.nonzero(depth)
        rays = np.column_stack(((2 * u - info.cx) / info.fx, (2 * v - info.cy) / info.fy, np.ones(len(u))))
        cloud.points = (rays * depth[v, u, None]) @ matrix[:3, :3].T + matrix[:3, 3]
        image_bytes = depths["image%d" % index].tobytes()
        image = ImageFrame(
            camera_id="front",
            frame_id=info.frame_id,
            width_px=info.width_px,
            height_px=info.height_px,
            encoding="jpeg",
            data=image_bytes,
            timestamp=pose.timestamp,
        )
        inputs = image, info, ObservationGeometry(pose, tree, reason="")
        detected = [
            Detection3D(
                label=k,
                score=1.0,
                pose=Pose(frame_id="map", position=dict(zip("xyz", center))),
                size_x_m=size[0],
                size_y_m=size[1],
                size_z_m=size[2],
            )
            for k, (center, size) in frame["boxes"].items()
        ]
        observation = Observation(
            observation_id=build_observation_id("replay", timestamp=pose.timestamp),
            frame_id=info.frame_id,
            detections_3d=detected,
        )
        metadata = {
            "stage_status": {"detector": "completed"},
            "detection_metadata": {"open_vocabulary_classes": frame["vocabulary"]},
        }
    else:
        pose = Pose.model_validate(frame["pose"]) if frame["pose"] else None
        image_bytes = photos.read(frame["photo"] + ".jpg")
        observation = Observation(
            observation_id=frame["id"],
            frame_id="camera_optical",
            detections_2d=[Detection2D(**item) for item in frame["detections"]],
            artifact_ids=[frame["photo"]],
        )
        metadata = {}
    context = PerceptionContext(
        camera_id="front",
        pipeline_name="replay",
        detector_backend="recorded",
        tracker_backend="recorded",
        observation=observation,
        scene_summary=SceneSummary(headline="回放关键帧"),
        camera_info=info,
        metadata={
            **metadata,
            "frame_timestamp": frame.get("timestamp") if pose is None else pose.timestamp.isoformat(),
            **({"source_timestamp_ns": pose.source_timestamp_ns} if pose is not None else {}),
        },
    )
    return PerceptionSample(context, "default", pose, tree, image_bytes, inputs, complete=inputs is None)


def score_checkpoint(platform, truth, source_ids, removed, controlled):
    memory = platform.memory
    snap = memory.snapshot()
    # 用入库源帧和原框对应照片标注的物品身份。持久化与重复独立于是否挤入查询前 20。
    records = snap.model_map("instance")
    votes = defaultdict(Counter)
    for event in snap.model_map("observation").values():
        key = (event.source_observation_id, event.visual_labels[0], (event.metadata.get("bbox") or {}).get("x_px"))
        identity = source_ids.get(key)
        if identity is None:
            continue
        for iid in event.linked_instance_ids or [event.metadata.get("short_term_instance_id")]:
            votes[iid][identity] += 1
    owned = defaultdict(list)
    for iid, record in records.items():
        if iid in (snap.transient or {}):
            continue
        counts = votes[iid].copy()
        for old in record.merged_instance_ids:
            counts.update(votes[old])
        if counts:
            identity = counts.most_common(1)[0][0]
            owned[identity].append(record)

    counts = Counter()
    errors, predictions, ids_by_truth = [], {}, {}
    for key, label in truth["objects"].items():
        candidates = [r for r in owned[key] if r.label == label]
        counts["duplicate"] += max(0, len(candidates) - 1)
        counts["assigned"] += len(candidates)
        query = search_memory(platform, {"query": label, "kind": "object", "limit": 20})
        hits = {r["id"]: r for r in query["items"]}
        ids_by_truth[key] = {r.instance_id for r in candidates}
        found, still_there = False, False
        for record in candidates:
            detail = get_memory_item(platform, {"id": record.instance_id})
            status = detail.get("presence", {}).get("status", "observed")
            found |= record.instance_id in hits and status != "possibly_moved"
            still_there |= status != "possibly_moved"
            if record.instance_id in hits:
                item = hits[record.instance_id]
                if item.get("presence") != detail.get("presence") or item.get("relations") != detail.get("relations"):
                    raise ValueError("检索与详情对同一物品给出不同证据")
            predictions[record.instance_id] = detail.get("relations", [])
        if key in removed:
            counts["stale"] += still_there
            counts["removed"] += 1
        else:
            counts["recalled"] += found
            counts["present"] += 1
            counts["false_moved"] += bool(candidates) and not still_there
            if found and controlled:
                # 同标签重复实例只选查询顺序第一的命中。
                record = next(records[i] for i in hits if i in ids_by_truth[key])
                errors.append(
                    float(
                        np.linalg.norm(
                            np.array([getattr(record.pose.position, k) for k in "xyz"]) - truth["positions"][key]
                        )
                    )
                )
    for identity, label in truth.get("forbidden", {}).items():
        counts["wrong_long_term"] += any(r.label == label for r in owned[identity])
        counts["forbidden"] += 1
    relations = {}
    for kind in ("on_top_of", "nearby"):
        cm = Counter()
        items = list(truth["objects"])
        pairs = permutations(items, 2) if kind == "on_top_of" else combinations(items, 2)
        known = {tuple(pair) for pair in truth["relations"][kind]}
        for left, right in pairs:
            if not controlled and "assessed_pairs" in truth and [left, right] not in truth["assessed_pairs"][kind]:
                continue
            expected = (left, right) in known or kind == "nearby" and (right, left) in known
            expected = expected and left not in removed and right not in removed
            predicted = any(
                edge["kind"] == kind and edge["target_id"] in ids_by_truth[right]
                for iid in ids_by_truth[left]
                for edge in predictions[iid]
            )
            cm[("tp" if expected else "fp") if predicted else ("fn" if expected else "tn")] += 1
        relations[kind] = dict(cm)
    return dict(counts=counts, position_errors_m=errors, relations=relations)


def replay(name, root, annotations):
    controlled = name not in annotations
    times, checked, source_ids, trace = [], [], {}, []
    with ExitStack() as stack:
        if controlled:
            data = json.loads((DATA / (name + ".json")).read_text())
            depths = stack.enter_context(np.load(DATA / (name + "_depth.npz")))
            photos = None
            scene = data["truth"]
            truth = dict(
                objects={k: k for k in scene["objects"]},
                positions={k: v["position"] for k, v in scene["objects"].items()},
                relations=dict(on_top_of=scene["support"], nearby=scene["nearby"]),
            )
            checkpoints = scene["measured_at"]
        else:
            with gzip.open(DATA / (name + ".json.gz"), "rt", encoding="utf-8") as f:
                data = json.load(f)
            photos = stack.enter_context(ZipFile(DATA / (name + "_photos.zip")))
            depths = None
            truth = annotations[name]
            checkpoints = [data["frames"][-1]["index"]]
        cloud = RecordedCloud()
        state = StateStore()
        store = LocalArtifactStore(str(root / "artifacts"), "")
        artifacts = ArtifactService(store, retention_policy=ArtifactRetentionPolicy())
        stack.callback(artifacts.close)
        perception = PerceptionService(
            provider_owner=None,
            artifact_service=artifacts,
            state_store=state,
            detector_pipeline=DetectorPipeline((MetadataDrivenDetectorBackend(),)),
            geometry_client=cloud,
        )
        stack.callback(perception.close)
        memory = MemoryService(
            geometry_state=None,
            maps_root=root / "maps",
            default_root=root / "default",
            observation_service=None,
            perception_service=perception,
            state_store=state,
            artifact_store=store,
            embedding_model="disabled",
            image_embedding_model="disabled",
        )
        stack.callback(memory.close)
        runtime = PerceptionVideoRuntime(
            perception_service=perception,
            state_store=state,
            geometry_state=None,
            memory_service=memory,
            camera_id="front",
            detector_backend_name="recorded",
            interval_sec=0.5,
        )
        stack.callback(runtime.close)
        platform = SimpleNamespace(
            memory=memory, geometry_state=SimpleNamespace(latest_map=lambda: None, snapshot=lambda: None)
        )
        for frame in data["frames"]:
            index = frame["index"]
            sample = make_sample(frame, data, photos, depths, cloud)
            oid = sample.context.observation.observation_id
            if controlled:
                for label in frame["boxes"]:
                    source_ids[oid, label, None] = label
            else:
                for det, key in zip(frame["detections"], truth["assignments"].get(str(index), [])):
                    source_ids[oid, det["label"], det["bbox"]["x_px"]] = key
            start = perf_counter()
            memory.write(lambda store: runtime._remember_keyframe(sample, "replay"))
            times.append((perf_counter() - start) * 1000)
            if controlled:
                target = next(
                    (r for r in memory.snapshot().model_map("instance").values() if r.label == scene["moved"]), None
                )
                if target is not None:
                    result = get_memory_item(platform, {"id": target.instance_id})
                    trace.append(dict(index=index, event=frame["event"], presence=result.get("presence")))
            if index in checkpoints:
                removed = {scene["moved"]} if controlled and index in scene["removed_at"] else set()
                checked.append(score_checkpoint(platform, truth, source_ids, removed, controlled))
    return dict(name=name, source=data["source"], frames=len(times), checkpoints=checked, trace=trace, write_ms=times)


def summarize(scenes):
    counts = Counter()
    errors = []
    relations = defaultdict(Counter)
    for scene in scenes:
        for check in scene["checkpoints"]:
            counts.update(check["counts"])
            errors.extend(check["position_errors_m"])
            for kind, cm in check["relations"].items():
                relations[kind].update(cm)

    def ratio(n, d):
        return {"numerator": n, "denominator": d, "rate": round(n / d, 6) if d else None}

    metrics = {
        key: ratio(counts[a], counts[b])
        for key, a, b in [
            ("recall", "recalled", "present"),
            ("duplicate_rate", "duplicate", "assigned"),
            ("wrong_long_term", "wrong_long_term", "forbidden"),
            ("stale_residue", "stale", "removed"),
            ("false_moved", "false_moved", "present"),
        ]
    }
    metrics["position_error_m"] = {"count": len(errors), "mean": float(np.mean(errors)) if errors else None}
    for kind, cm in relations.items():
        metrics[kind] = dict(
            confusion=dict(cm),
            accuracy=ratio(cm["tp"] + cm["tn"], sum(cm.values())),
            precision=ratio(cm["tp"], cm["tp"] + cm["fp"]),
            recall=ratio(cm["tp"], cm["tp"] + cm["fn"]),
        )
    times = [v for s in scenes for v in s["write_ms"]]
    metrics["write_ms"] = {"count": len(times), "p50": float(np.median(times)), "p95": float(np.percentile(times, 95))}
    return metrics


def reopen_archive(name, directory):
    """异于从空库关联，这里直接打开已经保存的实机或住宅物品，核对边表与查询。"""
    with gzip.open(DATA / (name + "_instances.json.gz"), "rt", encoding="utf-8") as source:
        records = [SemanticInstance.model_validate(entry) for entry in json.load(source)]

    def open_memory():
        return MemoryService(
            geometry_state=None,
            maps_root=directory / "maps",
            default_root=directory / "library",
            observation_service=None,
            perception_service=None,
            state_store=StateStore(),
            embedding_model="disabled",
            image_embedding_model="disabled",
        )

    memory = open_memory()
    try:

        def seed(store):
            for record in records:
                store.put("instance", record.model_copy(update={"map_name": store.name}))

        memory.write(seed)
    finally:
        memory.close()
    memory = open_memory()
    try:
        platform = SimpleNamespace(
            memory=memory, geometry_state=SimpleNamespace(latest_map=lambda: None, snapshot=lambda: None)
        )
        items = {}
        for label in sorted({r.label for r in records}):
            result = search_memory(platform, {"query": label, "kind": "object", "limit": 20})
            items.update((item["id"], item) for item in result["items"])
        for iid, item in items.items():
            detail = get_memory_item(platform, {"id": iid})
            if item.get("relations") != detail.get("relations"):
                raise ValueError("已有实例在两个查询入口的关系不一致")
        edges = Counter(e.relation_kind.value for e in memory.records("relation"))
        labels = json.loads((DATA / "存量物品关系标注.json").read_text())[name]
        score = {}
        for kind, pairs in labels.items():
            cm = Counter()
            for pair in pairs:
                predicted = any(
                    edge["kind"] == kind and edge["target_id"] == pair["target"]
                    for edge in items.get(pair["source"], {}).get("relations", [])
                )
                cm[("tp" if pair["expected"] else "fp") if predicted else ("fn" if pair["expected"] else "tn")] += 1
            score[kind] = cm
        return {
            "source_map": records[0].map_name,
            "instances": len(records),
            "retrieved": len(items),
            "edges": edges,
            "assessed_relations": score,
        }
    finally:
        memory.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scene", action="append", help="只回放指定场景，可重复")
    parser.add_argument("--output", type=Path, help="保存每个检查点、反证序列和逐帧耗时")
    args = parser.parse_args()
    annotations = json.loads((DATA / "照片标注.json").read_text())
    with TemporaryDirectory(prefix="neh-memory-replay-") as temp:
        os.environ["NUWAX_INSTALL_HOME"] = temp
        config = ConfigStore(temp)
        config.create("回放")
        config.activate("回放")
        scenes = [
            replay(name, Path(temp) / name, annotations)
            for name in (args.scene or [*annotations, "contact_calibration", "shelf_revisit"])
        ]
        restored = {
            name: reopen_archive(name, Path(temp) / ("saved-" + name))
            for name in ("go2_office", "g1_living_room")
            if not args.scene or name in args.scene
        }
    summary = summarize(scenes)
    peak = next(line for line in Path("/proc/self/status").read_text().splitlines() if line.startswith("VmHWM:"))
    summary["peak_rss_mib"] = int(peak.split()[1]) / 1024
    summary["reopened"] = restored
    print(json.dumps(summary, ensure_ascii=False, indent=2))
    if args.output:
        args.output.write_text(json.dumps(dict(summary=summary, scenes=scenes), ensure_ascii=False, indent=2) + "\n")


if __name__ == "__main__":
    main()
