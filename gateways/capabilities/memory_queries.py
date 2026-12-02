"""面向智能体的地图概览、统一检索与记录详情。"""
import math

from contracts.geometry import Pose
from contracts.memory import MemoryPayloadFilter, MemoryRecordKind
from contracts.spatial_memory import InstanceConfirmationState
from core.capability import Capability
from core.errors import GatewayError
from gateways.capabilities.common import schema
from services.memory.semantic_map.scene_graph_geometry import target_in_scene_spaces
from services.memory.presence import item_presence
from services.memory.object_relations import attach_item_relations


KEYFRAME_RECALL_GUIDANCE = (
    "如果物品以前可能出现在当前地图保存的照片里，可显式调用 recall_keyframes。"
    "默认逐张检查最多 24 帧，任务限时 120 秒。每帧运行一次机器人端开放词汇检测，"
    "耗时随设备和帧数变化。可用 room 或 max_frames 缩小范围。"
)


KINDS = {
    "object": (MemoryRecordKind.OBJECT_INSTANCE, MemoryRecordKind.OBSERVATION_EVENT),
    "place": (MemoryRecordKind.TAGGED_LOCATION,),
    "scene": (MemoryRecordKind.SCENE, MemoryRecordKind.NOTE),
    "room": (MemoryRecordKind.SCENE_SPACE,),
}
RECORD_TYPES = {"loc": "location", "mem": "memory", "ins": "instance", "oev": "observation", "ssp": "scene_space"}


def waypoint(pose):
    if pose is None:
        return None
    rotation = pose.orientation
    yaw = math.atan2(2 * (rotation.w * rotation.z + rotation.x * rotation.y),
                     1 - 2 * (rotation.y ** 2 + rotation.z ** 2))
    return {**pose.position.model_dump(), "frame_id": pose.frame_id, "yaw_rad": yaw}


def object_evidence(snapshot, record, kind):
    if kind == "instance":
        instance = record
    elif kind == "observation":
        iid = next(iter(record.linked_instance_ids), record.metadata.get("short_term_instance_id"))
        instance = snapshot.model_map("instance").get(iid)
        if instance is None or instance.confirmation_state == InstanceConfirmationState.TENTATIVE:
            return {"presence": {"status": "historical_observation"}}
    else:
        return {}
    return {"instance_id": instance.instance_id, "presence": item_presence(instance)}


def present_match(memory, match, rooms, navigation_frame, snapshot):
    kind = match.record_kind
    if match.semantic_instance is not None:
        record = match.semantic_instance
        row = memory.instance_rows([record], library_name=record.map_name)[0]
        name, seen = row["display_name"], record.last_seen_ts
        pose = None if row["is_fallback"] else record.pose
        approach = row["approach_pose"] if pose is not None else None
        position_kind = "object"
    elif match.observation_event is not None:
        record = match.observation_event
        name = next(iter(record.visual_labels), record.title)
        seen = record.timestamp
        observer = record.metadata.get("observer_body_pose")
        pose = record.pose
        position_kind = ("observer" if record.metadata.get("observation_only")
                         or record.metadata.get("projection_method") == "current_pose_fallback" else "object")
        approach = waypoint(Pose.model_validate(observer)) if observer else None
    elif match.scene_space is not None:
        record = match.scene_space
        name = record.primary_label or record.scene_space_id
        seen = record.semantic_updated_at or record.timestamp
        pose = record.boundary.centroid if record.boundary else None
        approach = waypoint(next(iter(record.inspection_poses or record.entry_poses), None))
        position_kind = "room"
    else:
        record = match.tagged_location or match.semantic_memory
        name = record.name if match.tagged_location else record.title
        seen = record.timestamp
        pose = record.pose
        approach = waypoint(pose)
        position_kind = "place" if match.tagged_location else "observer"
    if approach is not None and approach["frame_id"] != navigation_frame:
        approach = None
    room = next((r for r in rooms if r.scene_space_id == match.record_id
                 or target_in_scene_spaces(pose, [r])), None)
    images = (match.metadata.get("linked_photo") or {}).get("artifact_ids") or record.metadata.get("artifact_ids", [])
    if match.scene_space:
        images = [identity for sample in record.observation_samples for identity in sample.artifact_ids]
    elif hasattr(record, "artifact_ids"):
        images = record.artifact_ids
    return {"id": match.record_id, "kind": next(k for k, values in KINDS.items() if kind in values),
            "name": name, "room": (room.primary_label or room.scene_space_id) if room else None,
            "position_kind": position_kind, "position": {**pose.position.model_dump(), "frame_id": pose.frame_id} if pose else None,
            "last_seen": seen.isoformat(), "can_navigate": approach is not None, "approach_pose": approach,
            "score": match.score, "photo_id": next(iter(images), None),
            **object_evidence(snapshot, record, RECORD_TYPES.get(match.record_id.split("_", 1)[0]))}


def first_photo(memory, library, photo_ids):
    for identity in dict.fromkeys(photo_ids):
        try:
            return [memory.photo_ref(identity, library_name=library)]
        except FileNotFoundError:
            # 历史记录可保留已清理的制品引用。
            continue
    return []


def search_memory(platform, args):
    memory = platform.memory
    snapshot = memory.snapshot()
    library = snapshot.name
    rooms = ()
    if args.get("room"):
        rooms = platform.scene_mapping.graph.resolve_regions(args["room"])
    elif platform.geometry_state.latest_map() is not None:
        rooms = platform.scene_mapping.capture_partition()["spaces"]
    near = args.get("near")
    state = platform.geometry_state.snapshot()
    frame = state.info.map_frame_id if state else "map"

    def contains(kind, identity, pose):
        if near and (pose is None or pose.frame_id != frame or math.hypot(
                pose.position.x - near["x"], pose.position.y - near["y"]) > near["radius_m"]):
            return False
        if not args.get("room"):
            return True
        if kind == "scene_space":
            return any(room.scene_space_id == identity for room in rooms)
        return target_in_scene_spaces(pose, rooms)

    kinds = KINDS[args["kind"]] if "kind" in args else tuple(kind for group in KINDS.values() for kind in group)
    result = memory.search_records(args["query"].strip(), kinds=kinds, limit=args.get("limit", 5),
        payload_filter=MemoryPayloadFilter(map_name=library), position_filter=contains if near or args.get("room") else None,
        snapshot=snapshot)
    navigation_frame = frame if state and state.map_name == library and state.can_navigate else None
    items = [present_match(memory, match, rooms, navigation_frame, snapshot) for match in result.matches]
    attach_item_relations(snapshot, items)
    images = first_photo(memory, library, (item["photo_id"] for item in items if item["photo_id"]))
    response = {"map_name": library, "items": items, "images": images}
    if not items:
        response["message"] = "当前记忆查询没有命中。"
        if args.get("kind") in (None, "object"):
            response["message"] += KEYFRAME_RECALL_GUIDANCE
    return response


def get_memory_item(platform, args):
    identity = args["id"].strip()
    kind = RECORD_TYPES.get(identity.split("_", 1)[0])
    snapshot = platform.memory.snapshot()
    record = snapshot.get(kind, identity) if kind else None
    if record is None:
        raise GatewayError("当前记忆库没有该记录。", error_code="memory_item_not_found", http_status=404)
    if kind == "scene_space":
        photos = [identity for sample in record.observation_samples for identity in sample.artifact_ids]
    elif kind == "location" and record.memory_id:
        source = snapshot.get("memory", record.memory_id)
        photos = source.artifact_ids if source else []
    else:
        photos = getattr(record, "artifact_ids", record.metadata.get("artifact_ids", []))
    evidence = object_evidence(snapshot, record, kind)
    attach_item_relations(snapshot, [evidence])
    return {"map_name": snapshot.name, "id": identity, "record": record, **evidence,
            "images": first_photo(platform.memory, snapshot.name, photos)}


NEAR = schema({key: {"type": "number", "description": title} for key, title in
               (("x", "当前地图 X 坐标，米。"), ("y", "当前地图 Y 坐标，米。"),
                ("radius_m", "与中心的最大平面距离，米。"))}, ("x", "y", "radius_m"))
NEAR["properties"]["radius_m"]["minimum"] = 0
QUERY_TOOLS = [
    Capability("get_map_overview", "概括当前地图、机器人所在区域和主要物品，列出全局规划确认的连接、路长或不可达原因。",
        schema({"include_image": {"type": "boolean", "description": "是否附同编号地图图片。默认只返回短文本和区域表。"}}),
        "query", lambda p, a: p.scene_mapping.graph.overview(**a)),
    Capability("search_memory", "在当前地图按名称、别名或描述查物品、地点、场景和区域。物品给出存在状态、支撑和邻近关系。"
        "可用 approach_pose 前往检查。物品未命中时返回何时值得显式回查及其开销。",
        schema({"query": {"type": "string", "pattern": r"\S", "description": "要找的名称或描述。"},
                "kind": {"type": "string", "enum": list(KINDS), "description": "object 物品及观察、place 命名地点、scene 场景、room 区域；省略时混合检索。"},
                "room": {"type": "string", "description": "限于该区域的名称、编号或标识。省略时不限区域。"},
                "near": {**NEAR, "description": "在当前地图平面上限定中心和半径，省略时不限距离。"},
                "limit": {"type": "integer", "minimum": 1, "maximum": 20, "description": "最多返回几条候选，默认 5 条。"}}, ("query",)),
        "query", search_memory),
    Capability("get_memory_item", "读取搜索或地图概览中指定记录的完整字段、诊断及一张证据图。",
        schema({"id": {"type": "string", "description": "当前地图的记录标识，使用 items 或 rooms 返回的 id。"}}, ("id",)),
        "query", get_memory_item),
]
