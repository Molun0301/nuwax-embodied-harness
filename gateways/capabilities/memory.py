"""记忆与语义地图能力；所有入口共享同一能力表。"""
from __future__ import annotations

from gateways.capabilities.keyframes import KEYFRAME_RECALL
from gateways.capabilities.memory_queries import QUERY_TOOLS
from core.capability import Capability


SCHEMAS = {'list_memory_libraries': {'type': 'object', 'properties': {}, 'required': [], 'additionalProperties': False},
 'delete_memory_library': {'type': 'object',
                           'properties': {'library_name': {'type': 'string', 'minLength': 1, 'pattern': r'\S',
                                                           'description': '要删除的记忆库名称。'}},
                           'required': ['library_name'], 'additionalProperties': False},
 'tag_location': {'type': 'object',
                  'properties': {'name': {'type': 'string',
                                          'description': '为当前位置标记的地点名称。'},
                                 'aliases': {'type': 'array',
                                             'description': '地点的其他叫法。留空时不添加别名。'},
                                 'description': {'type': 'string',
                                                 'description': '地点的文字描述。留空时不填写自定义描述。'},
                                 'camera_id': {'type': 'string',
                                               'description': '记录地点时使用的相机标识。留空时使用默认相机。'},
                                 'auto_create_memory': {'type': 'boolean', 'default': True,
                                                        'description': '是否同时生成场景记忆。留空时生成。'}},
                  'required': ['name'],
                  'additionalProperties': False},
 'review_scene_space': {'type': 'object',
                        'properties': {'scene_space_id': {'type': 'string',
                                                          'description': '待审核的场景空间标识。'},
                                       'primary_label': {'type': 'string',
                                                         'description': '人工确认的主名称。留空时保留原名称。'},
                                       'human_aliases': {'type': 'array', 'items': {'type': 'string'},
                                                         'description': '审核后的人类别名列表。留空时保留原列表，传空列表可清除别名。'},
                                       'review_status': {'type': 'string',
                                                         'description': '更新后的审核状态。留空时保留原状态。'},
                                       'attributes': {'type': 'object',
                                                      'description': '需要合并到场景空间的属性。留空时保留原属性。'},
                                       'metadata': {'type': 'object',
                                                    'description': '需要合并到场景空间的附加信息。留空时不提供自定义信息。'}},
                        'required': ['scene_space_id'],
                        'additionalProperties': False},
 'remember_current_scene': {'type': 'object',
                            'properties': {'title': {'type': 'string',
                                                     'description': '记忆条目的标题。留空时根据采集的观察自动命名。'},
                                           'camera_id': {'type': 'string',
                                                         'description': '采集场景时使用的相机标识。留空时使用默认相机。'},
                                           'summary': {'type': 'string',
                                                       'description': '自定义场景摘要。留空时使用观察摘要。'}},
                            'required': [],
                            'additionalProperties': False},
 'list_semantic_instances': {'type': 'object',
                             'properties': {'library_name': {'type': 'string',
                                                             'description': '要读取的记忆库名称。留空时使用当前库。'}, 'label': {'type': 'string',
                                                                                          'description': '用于筛选实例的物品标签。留空时不限标签。'}},
                             'required': [],
                             'additionalProperties': False},
 'get_scene_mapping_status': {'type': 'object',
                              'properties': {},
                              'required': [],
                              'additionalProperties': False},
 'start_scene_mapping': {'type': 'object', 'properties': {}, 'required': [], 'additionalProperties': False},
 'stop_scene_mapping': {'type': 'object', 'properties': {}, 'required': [], 'additionalProperties': False},
 'refresh_semantic_map': {'type': 'object',
                          'properties': {'apply_labels': {'type': 'boolean',
                                                          'description': '是否自动写入达到门槛的候选名称。留空时沿用语义地图自动写入设置。'},
                                         'timeout_sec': {'type': 'number', 'minimum': 1, 'maximum': 1800,
                                                         'description': '刷新任务的总时限（秒）。留空时为 300 秒。'}},
                          'required': [],
                          'additionalProperties': False},
 'plan_scene_graph_route': {'type': 'object',
                            'properties': {'from_node_id': {'type': 'string',
                                                            'description': '路线起点的节点标识。'},
                                           'to_node_id': {'type': 'string',
                                                          'description': '路线终点的节点标识。'},
                                           'expected_graph_revision': {'type': 'string', 'minLength': 1,
                                                                       'description': '规划所依据的关系图版本，应使用查询返回的版本。'}},
                            'required': ['from_node_id', 'to_node_id', 'expected_graph_revision'],
                            'additionalProperties': False},
 'render_scene_graph_image': {'type': 'object',
                              'properties': {'node_id': {'type': 'string',
                                                         'description': '局部图的中心节点标识。留空时渲染全图。'},
                                             'expected_graph_revision': {'type': 'string',
                                                                         'description': '预期的关系图版本。留空时直接使用当前版本。'},
                                             'width': {'type': 'integer', 'minimum': 512, 'maximum': 2048,
                                                       'description': '输出图片的宽度（像素）。留空时为 1280 像素。'}},
                              'required': [],
                              'additionalProperties': False},
 'update_scene_space_label': {'type': 'object',
                              'properties': {'scene_space_id': {'type': 'string',
                                                                'description': '待改名的场景空间标识。'},
                                             'map_name': {'type': 'string',
                                                          'description': '该场景空间所属地图的名称。'},
                                             'expected_revision': {'type': 'integer', 'minimum': 1,
                                                                   'description': '当前场景空间的修订号，应使用读取空间时返回的值。'},
                                             'label': {'type': 'string', 'minLength': 1, 'maxLength': 120,
                                                       'description': '要写入的新名称。'}},
                              'required': ['scene_space_id', 'map_name', 'expected_revision', 'label'],
                              'additionalProperties': False}}

DESCRIPTIONS = {'list_memory_libraries': '列出当前可用的命名记忆库及其摘要，供上层选择正确记忆。',
 'tag_location': '把当前位姿与最新观察信息写入命名地点记忆，可供后续命名导航复用。',
 'review_scene_space': '人工审核或纠偏场景空间标签、别名、状态和属性，不创建导航决策。',
 'remember_current_scene': '把当前观察或感知结果写入语义记忆。',
 'list_semantic_instances': '返回记忆库中已持久化的语义实例列表（含 pose/frame_id/confidence/is_fallback）。',
 'get_scene_mapping_status': '读取语义后台及最近处理结果，查询不触发模型加载。',
 'start_scene_mapping': '启动受管后台，基于当前地图和已记录观察自动产生区域与标签候选。',
 'stop_scene_mapping': '请求后台停止，迟到结果拒收；stop_pending表示仍在等待在途调用退出。',
 'refresh_semantic_map': '异步提取几何区域并用配置模型评估；不会启动机器人运动。',
 'plan_scene_graph_route': '按最少连接口数量查询区域链及出入口位置；基于二维几何连接，实际机器人通行未检查，不执行运动。',
 'render_scene_graph_image': '将同一图版本渲染为带区域编号和关系的地图图片，返回制品和编号对照；可指定节点取得局部图。',
 'update_scene_space_label': '按预期修订设置区域名称并保护该显式修改，不伪造人工审核或导航就绪。'}


def _text(args, key):
    value = args.get(key)
    return value.strip() or None if value is not None else None


def list_memory_libraries(platform, args):
    return {"libraries": platform.memory.list_memory_libraries(), "memory_summary": platform.memory.get_summary()}


def delete_memory_library(platform, args):
    result = platform.memory.delete_library(args["library_name"])
    return {"delete_result": result, "libraries": platform.memory.list_memory_libraries(),
            "memory_summary": platform.memory.get_summary()}


def _current_observation_inputs(platform, *, camera_id):
    observation = platform.observation.capture_observation(
        camera_id=camera_id, requested_by="memory_command")
    image = observation.image_artifact
    return {"map_name": observation.metadata["map_name"], "observation_pose": platform.geometry_state.pose(),
            "observation_context": observation,
            "image_bytes": platform.artifacts.read_bytes(image.artifact_id) if image is not None else None}


def remember_sample(platform, sample, *, title=None, summary=None, tags=None, metadata=None):
    """显式传递观察时的地图、位姿、坐标树和图片，不重新采集。"""
    sample = platform.perception.video_runtime.complete_sample(sample)
    return platform.memory.remember_current_scene(map_name=sample.map_name,
        title=title, camera_id=sample.context.camera_id, summary_override=summary,
        tags=tags, metadata=metadata, perception_context=sample.context,
        observation_pose=sample.pose, frame_tree=sample.frame_tree, image_bytes=sample.image_bytes)


def save_sample_photo(platform, sample):
    """复核可读取这一帧图片；业务观察在复核后写入。"""
    artifact = sample.context.image_artifact
    if artifact is not None and sample.image_bytes is not None:
        return platform.memory.save_photo(artifact.artifact_id, sample.image_bytes,
                                         map_name=sample.map_name, mime_type=artifact.mime_type)
    return None


def tag_location(platform, args):
    inputs = _current_observation_inputs(platform, camera_id=_text(args, "camera_id"))
    values = platform.memory.tag_location(args["name"].strip(), **inputs, aliases=args.get("aliases"),
        description=_text(args, "description"), camera_id=inputs["observation_context"].camera_id,
        auto_create_memory=args.get("auto_create_memory", True), attach_latest_perception=False,
        attach_latest_observation=False, metadata={"source": "tag_location"})
    return {"tagged_location": values[0], "semantic_memory": values[1]}


def remember_current_scene(platform, args):
    inputs = _current_observation_inputs(platform, camera_id=_text(args, "camera_id"))
    return {"semantic_memory": platform.memory.remember_current_scene(
        **inputs, title=_text(args, "title"), camera_id=inputs["observation_context"].camera_id,
        summary_override=_text(args, "summary"), metadata={"source": "remember_current_scene"})}


def review_scene_space(platform, args):
    return {"scene_space": platform.memory.review_scene_space(args["scene_space_id"].strip(),
        map_name=platform.memory.current_library,
        primary_label=_text(args, "primary_label") if "primary_label" in args else None,
        human_aliases=args.get("human_aliases"), review_status=_text(args, "review_status"),
        attributes=args.get("attributes"), metadata={**args.get("metadata", {}), "requested_by": "unknown"})}


def list_semantic_instances(platform, args):
    return {"instances": platform.memory.list_semantic_instances(
        library_name=args["library_name"].strip() if "library_name" in args else None,
        label=_text(args, "label"))}


def get_scene_mapping_status(platform, args):
    return platform.scene_mapping.status()


def start_scene_mapping(platform, args):
    return platform.scene_mapping.start()


def stop_scene_mapping(platform, args):
    return platform.scene_mapping.stop()


def refresh_semantic_map(platform, ctx, args):
    ctx.check()
    ctx.progress(0, "semantic_mapping", "正在提取区域及核对观察证据。")
    result = platform.scene_mapping.run_once(apply_labels=args.get("apply_labels"), cancel_check=ctx.check,
                                            expected_capture=args["_scene_mapping_capture"])
    ctx.check()
    return result


def prepare_semantic_map(platform, args):
    if not platform.scene_mapping.config.enabled:
        from core.errors import GatewayError
        raise GatewayError("请先在设置中启用语义建图。", error_code="scene_mapping_disabled", http_status=409)
    args["_scene_mapping_capture"] = platform.scene_mapping.capture()


def plan_scene_graph_route(platform, args):
    return platform.scene_mapping.graph.route(**args)


def render_scene_graph_image(platform, args):
    return platform.scene_mapping.graph.image(**args)


def update_scene_space_label(platform, args):
    return {"scene_space": platform.scene_mapping.update_label(**args, requested_by="unknown")}


# 参数合法性由 invoke 按这份能力表统一检查。
from contracts.spatial_memory import SceneSpaceReviewStatus

for name in ("tag_location", "review_scene_space"):
    for field in SCHEMAS[name]["required"]:
        if SCHEMAS[name]["properties"][field].get("type") == "string":
            SCHEMAS[name]["properties"][field].update(minLength=1, pattern=r"\S")
for value in SCHEMAS.values():
    for name in ("review_status", "review_statuses"):
        if name in value["properties"]:
            target = value["properties"][name]
            if name == "review_statuses":
                target = target["items"]
            target["enum"] = [status.value for status in SceneSpaceReviewStatus]

SCHEMAS["refresh_semantic_map"]["properties"]["timeout_sec"]["default"] = 300
DESCRIPTIONS["delete_memory_library"] = "删除记忆库；当前库立即重建为空库并继续记录。"

CAPABILITIES = [
    Capability(name, DESCRIPTIONS[name], input_schema, "task" if name == "refresh_semantic_map" else
        "action" if name in {"tag_location", "remember_current_scene", "review_scene_space", "delete_memory_library",
                            "start_scene_mapping", "stop_scene_mapping", "render_scene_graph_image",
                            "update_scene_space_label"} else "query",
        globals()[name], agent_tool=name not in {"review_scene_space", "list_semantic_instances", "plan_scene_graph_route",
                                             "render_scene_graph_image"},
        timeout_sec=300 if name == "refresh_semantic_map" else None,
        normalize_names=tuple(key for key in ("map_name", "library_name") if key in input_schema["properties"]),
        before_submit=prepare_semantic_map if name == "refresh_semantic_map" else None)
    for name, input_schema in SCHEMAS.items()
] + QUERY_TOOLS + [KEYFRAME_RECALL]
