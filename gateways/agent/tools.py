"""智能体的固定核心目录与按领域展开的能力。"""
from collections import Counter

from jsonschema import Draft202012Validator
from jsonschema.exceptions import ValidationError

from core.errors import GatewayError
from gateways.capabilities.common import schema


CORE_TOOLS = {
    "get_robot_status", "get_map_overview", "search_memory", "get_memory_item",
    "recall_keyframes", "navigate_to_pose", "find_target", "explore_area_v2",
    "capture_image", "remember_current_scene", "wait_task", "cancel_task",
    "stop_all_motion", "execute_manipulation_task", "discover_tools",
}

EXTENDED_CALL = {
    "name": "call_extended_tool",
    "description": "执行 discover_tools 返回的扩展工具；先查看该工具的参数、用途与运动属性。",
    "inputSchema": schema({
        "name": {"type": "string", "description": "分组目录中要调用的工具原名。"},
        "arguments": {"type": "object", "description": "按所选工具的 inputSchema 填写参数，无参数时可省略。"},
    }, ("name",)),
    "kind": "action",
}


def _definition(cap):
    return {"name": cap.name, "description": cap.description, "inputSchema": cap.input_schema, "kind": cap.kind}


def tool_catalog(platform):
    tools = platform.capabilities.agent_tools(platform.robot.manifest.robot_name)
    catalog = [_definition(cap) for cap in tools if cap.core_tool]
    if any(not cap.core_tool for cap in tools):
        catalog.append(EXTENDED_CALL)
    return catalog


def discover_tools(platform, args):
    tools = [cap for cap in platform.capabilities.agent_tools(platform.robot.manifest.robot_name)
             if not cap.core_tool]
    if "domain" not in args:
        return {"domains": dict(Counter(cap.group for cap in tools))}
    return {"tools": [{**_definition(cap), "motion": cap.motion} for cap in tools if cap.group == args["domain"]]}


def resolve_agent_call(platform, name, args):
    """固定目录的客户端通过包装入口调用，实际工具仍由 invoke 校验并执行。"""
    tools = platform.capabilities.agent_tools(platform.robot.manifest.robot_name)
    if name == EXTENDED_CALL["name"]:
        try:
            Draft202012Validator(EXTENDED_CALL["inputSchema"]).validate(args)
        except ValidationError as error:
            raise GatewayError(error.message, error_code="invalid_params", http_status=400) from error
        if not any(cap.name == args["name"] and not cap.core_tool for cap in tools):
            raise GatewayError("请使用分组目录中的扩展工具名称。", error_code="invalid_params", http_status=400)
        return args["name"], args.get("arguments", {})
    if not any(cap.name == name for cap in tools):
        raise GatewayError("未知智能体工具。", error_code="unknown_capability", http_status=404)
    return name, args
