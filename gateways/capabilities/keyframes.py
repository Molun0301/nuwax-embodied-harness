"""回查当前记忆库中的关键帧，并返回历史观察。"""
from heapq import nlargest

from contracts.geometry import Pose
from core.capability import Capability
from core.errors import GatewayError
from gateways.capabilities.common import schema
from gateways.capabilities.memory_queries import KEYFRAME_RECALL_GUIDANCE, first_photo, waypoint
from services.memory.semantic_map.scene_graph_geometry import target_in_scene_spaces


def recall_keyframes(platform, ctx, args):
    query = args["query"].strip().casefold()
    memory = platform.memory
    snapshot = memory.snapshot()
    state = platform.geometry_state.snapshot()
    if state is None or not state.map_name or state.map_name != snapshot.name:
        raise GatewayError("回查需要当前地图及其记忆库。", error_code="scene_map_library_mismatch", http_status=409)
    rooms = platform.scene_mapping.graph.resolve_regions(args["room"]) if args.get("room") else ()
    seen = set()
    frames = []
    for entry in snapshot.model_map("memory").values():
        if (entry.map_name != snapshot.name or not entry.artifact_ids
                or entry.metadata.get("source") != "perception_video_runtime"
                or (rooms and not target_in_scene_spaces(entry.pose, rooms))):
            continue
        identity = entry.observation_id or entry.artifact_ids[0]
        if identity not in seen:
            frames.append(entry)
            seen.add(identity)
    selected = nlargest(args.get("max_frames", 24), frames, key=lambda entry: entry.timestamp)
    results = []
    for number, entry in enumerate(selected, 1):
        ctx.check()
        ctx.progress((number - 1) / len(selected), "recalling_keyframes", f"正在回查第 {number}/{len(selected)} 张照片。")
        photo_id = entry.artifact_ids[0]
        image = memory.read_photo(photo_id, library_name=snapshot.name)
        detected = platform.perception.detect_keyframe(image, entry, query,
            detector_backend_name=platform.config.perception.yolo_world.backend_name)
        ctx.check()
        if detected is not None:
            results.extend(memory.record_keyframe_recall(entry, detected, query=query, state=state,
                                                         cancel_check=ctx.check))
    current = platform.geometry_state.snapshot()
    if current is None or (current.map_name, current.session_id) != (state.map_name, state.session_id):
        raise GatewayError("回查期间地图已切换。", error_code="scene_map_changed", http_status=409)
    # 写入可能与回环交错，返回最后一份记忆快照中的校正位置。
    snapshot_after = memory.snapshot()
    if snapshot_after.name != snapshot.name:
        raise GatewayError("回查期间记忆库已切换。", error_code="memory_library_changed", http_status=409)
    matches = []
    for fetched in sorted(results, key=lambda event: -event.metadata["confidence"])[:5]:
        event = snapshot_after.get("observation", fetched.event_id)
        if event is None:
            continue
        observer = event.metadata.get("observer_body_pose")
        approach = Pose.model_validate(observer) if observer else None
        matches.append({"id": event.event_id, "name": query, "last_seen": event.timestamp,
                        "position": None if event.metadata["observation_only"] else {
                            **event.pose.position.model_dump(), "frame_id": event.pose.frame_id},
                        "approach_pose": waypoint(approach) if (approach and current.can_navigate
                            and approach.frame_id == current.info.map_frame_id) else None,
                        "photo_id": event.artifact_ids[0], "score": event.metadata["confidence"]})
    photo = first_photo(memory, snapshot.name, (match["photo_id"] for match in matches))
    return {"query": query, "map_name": snapshot.name, "frames_checked": len(selected), "frames_available": len(frames),
            "matches": matches, "match_count": len(results), "images": photo}


KEYFRAME_RECALL = Capability("recall_keyframes",
    KEYFRAME_RECALL_GUIDANCE + "提交后用 wait_task 等结果。命中时可用 approach_pose 回访拍摄地点。"
    "position 有值时表示历史图像与地图点云得到的物品坐标。零命中只覆盖本次检查的照片。",
    schema({"query": {"type": "string", "pattern": r"\S", "description": "英文物品类别，例如 refrigerator。"},
            "room": {"type": "string", "description": "只看该区域内拍摄的照片，可填名称、编号或标识。"},
            "max_frames": {"type": "integer", "minimum": 1, "maximum": 100,
                           "description": "按拍摄时间从近到远最多检查几张，默认 24 张。"},
            "timeout_sec": {"type": "number", "exclusiveMinimum": 0, "description": "任务期限，单位秒，默认 120 秒。"}},
           ("query",)), "task", recall_keyframes, timeout_sec=120)
