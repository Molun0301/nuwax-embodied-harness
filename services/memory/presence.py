"""把独立关键帧中可证实的漏检与最后一次正观察分别记账。"""

from collections import defaultdict
from itertools import product

import numpy as np

from contracts.geometry import Quaternion
from contracts.spatial_memory import InstanceConfirmationState, InstanceLifecycleState
from services.localization.frame_tree_ops import _pose_rotation_matrix, resolve_frame_transform
from services.memory.object_extent import resolve_object_extent
from services.perception.geometry import DetectionGeometryAugmentor, VisibilityProbe
from services.perception.observation_geometry import ACCUMULATED_CLOUD_MAX_DEPTH_M

# 归档住宅的同一只可见杯子连续漏检三帧后再次检出。
MOVED_AFTER_MISSES = 4
_SIGNS = np.array(list(product((-0.5, 0.5), repeat=3)))


def expected_views(snapshot, context, inputs, map_name):
    """用拍摄时刻的标定投影实例外廓。先排除已检测和画面外的物品，再取遮挡证据。"""
    image, camera, reference = inputs
    pose = reference.pose
    if (
        snapshot.name != map_name
        or pose is None
        or pose.mixed_correction
        or camera is None
        or reference.frame_tree is None
        or image.metadata.get("frame_timestamp_unknown")
    ):
        return ()
    detector = context.metadata["detection_metadata"]
    searched = set(detector["open_vocabulary_classes"])
    if detector.get("requested_class_filter_applied"):
        searched.intersection_update(detector["requested_classes"])
    transform = resolve_frame_transform(
        reference.frame_tree, source_frame_id=pose.frame_id, target_frame_id=camera.frame_id
    )
    if transform is None or DetectionGeometryAugmentor._camera_geometry_error(image, camera):
        return ()
    matrix = transform.matrix
    detections = [d.bbox for d in context.observation.detections_2d if d.camera_id in (None, camera.camera_id)]
    located = defaultdict(list)
    for detection in context.observation.detections_3d:
        if detection.pose.frame_id == pose.frame_id:
            located[detection.label].append(np.array([getattr(detection.pose.position, k) for k in "xyz"]))
    probes = []
    for record in snapshot.model_map("instance").values():
        if (
            record.label not in searched
            or record.map_name != map_name
            or record.pose.frame_id != pose.frame_id
            or record.confirmation_state == InstanceConfirmationState.TENTATIVE
            or record.lifecycle_state == InstanceLifecycleState.REMOVED
            or record.metadata.get("visible_miss", {}).get("count", 0) >= MOVED_AFTER_MISSES
            or (record.pose.session_id == pose.session_id and record.pose.correction_seq != pose.correction_seq)
        ):
            continue
        extent = resolve_object_extent(record)
        if extent is None:
            continue
        center = np.array([getattr(record.pose.position, k) + extent["center_offset_m"][k] for k in "xyz"])
        size = np.array([extent["size_m"][k] for k in "xyz"])
        rotation = _pose_rotation_matrix(Quaternion(**extent["orientation"]))
        if any(np.all(np.abs((point - center) @ rotation) <= size / 2) for point in located[record.label]):
            continue
        corners = (_SIGNS * size) @ rotation.T + center
        camera_points = corners @ matrix[:3, :3].T + matrix[:3, 3]
        depths = camera_points[:, 2]
        if depths.min() <= 0 or depths.max() > ACCUMULATED_CLOUD_MAX_DEPTH_M:
            continue
        pixels = DetectionGeometryAugmentor._project_camera_points(camera_points, camera)
        left, top = pixels.min(axis=0)
        right, bottom = pixels.max(axis=0)
        if left < 0 or top < 0 or right >= image.width_px or bottom >= image.height_px:
            continue
        # 校准照片中最窄的在场正例占画面宽度约 2.3%，更小的影像缺少可识别依据。
        if min((right - left) / image.width_px, (bottom - top) / image.height_px) < 0.022:
            continue
        u, v = (left + right) / 2, (top + bottom) / 2
        # 同处一个检测框时，可能是漏定位、错类或前景遮挡，本帧均不足以反证。
        if any(
            box.x_px <= u <= box.x_px + box.width_px and box.y_px <= v <= box.y_px + box.height_px for box in detections
        ):
            continue
        axes = matrix[:3, :3] @ rotation
        center_camera = matrix[:3, :3] @ center + matrix[:3, 3]
        probes.append(VisibilityProbe(record.instance_id, record.last_observation_event_id,
                                      (left, top, right, bottom), axes, -center_camera @ axes, size / 2))
    return tuple(probes)


def item_presence(record):
    evidence = record.metadata.get("visible_miss", {})
    misses = evidence.get("count", 0)
    state = record.lifecycle_state
    if state == InstanceLifecycleState.REMOVED:
        status = "removed"
    elif misses >= MOVED_AFTER_MISSES:
        status = "possibly_moved"
    elif misses:
        status = "not_seen"
    else:
        status = "last_seen" if state == InstanceLifecycleState.ACTIVE else state.value
    confidence = record.confidence
    if misses:
        confidence *= record.observation_count / (record.observation_count + misses)
    return {"status": status, "confidence": confidence, "visible_misses": misses}


def record_visible_misses(context, observed, changes, instances):
    """可见性来自同帧几何结果。只更新原先检查的实例版本，正观察优先。"""
    proof = context.metadata.get("visible_memory_instances")
    if not proof:
        return
    session = proof["session_id"]
    stamp = proof["source_timestamp_ns"]
    for iid, last_event in proof["instances"]:
        record = instances.get(iid)
        if (
            record is None
            or iid in observed
            or record.lifecycle_state == InstanceLifecycleState.REMOVED
            or record.last_observation_event_id != last_event
            or (record.pose.session_id == session and record.pose.correction_seq != proof["correction_seq"])
        ):
            continue
        previous = record.metadata.get("visible_miss", {})
        # 重放同一来源、延迟到达的旧帧，都不应增加落空次数。
        if (previous.get("session_id") == session and stamp <= previous["source_timestamp_ns"]) or (
            record.pose.session_id == session and stamp <= (record.pose.source_timestamp_ns or 0)
        ):
            continue
        miss = {"count": previous.get("count", 0) + 1, "session_id": session, "source_timestamp_ns": stamp}
        updated = {"metadata": {**record.metadata, "visible_miss": miss}}
        if miss["count"] >= MOVED_AFTER_MISSES and record.lifecycle_state == InstanceLifecycleState.ACTIVE:
            updated["lifecycle_state"] = InstanceLifecycleState.UNCERTAIN
        changes[iid] = record.model_copy(update=updated)
