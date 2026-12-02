"""MCP、HTTP 与控制台共用的唯一调用分发。"""
import asyncio
from dataclasses import asdict, replace
from inspect import iscoroutinefunction
from typing import Any, Mapping

from anyio import CapacityLimiter, to_thread
from jsonschema import Draft202012Validator
from jsonschema.exceptions import ValidationError

from core import components
from core.errors import GatewayError
from services.geometry.maps import MapNameError, validate_map_name
from services.navigation.motion_client import MotionError


def motion_error(error: MotionError) -> GatewayError:
    return GatewayError(error.message, error_code="motion_" + error.code.value,
                        http_status=503 if error.code.value in {"unavailable", "not_ready"} else 409)


_STOP_LIMITER = CapacityLimiter(1)


def _prepare(platform, name: str, args: Mapping[str, Any]):
    cap = platform.capabilities.get(name)
    if cap is None:
        raise GatewayError(f"未知能力：{name}", error_code="unknown_capability", http_status=404)
    if cap.robots is not None and platform.robot.manifest.robot_name not in cap.robots:
        raise GatewayError("当前机器人不支持该能力。", error_code="unsupported", http_status=409)
    try:
        Draft202012Validator(cap.input_schema).validate(args)
        arguments = dict(args)
        properties = cap.input_schema.get("properties", {})
        if "timeout_sec" not in arguments and "timeout_sec" in properties and cap.timeout_sec is not None:
            arguments["timeout_sec"] = cap.timeout_sec
        for key in cap.normalize_names:
            if key in arguments and arguments[key] != "":
                arguments[key] = validate_map_name(arguments[key])
    except (ValidationError, MapNameError) as error:
        raise GatewayError(str(error), error_code="invalid_params", http_status=400) from error
    if cap.before_submit is not None:
        options = cap.before_submit(platform, arguments)
        if options is not None:
            cap = replace(cap, **options)
    return cap, arguments


async def invoke_async(platform, name: str, args: Mapping[str, Any], caller: str) -> dict:
    cap = platform.capabilities.get(name)
    if cap is not None and iscoroutinefunction(cap.handler):
        cap, arguments = _prepare(platform, name, args)
        return await cap.handler(platform, arguments)
    limiter = _STOP_LIMITER if name == "stop_all_motion" else None
    return await to_thread.run_sync(invoke, platform, name, args, caller, limiter=limiter)


def invoke(platform, name: str, args: Mapping[str, Any], caller: str) -> dict:
    cap, arguments = _prepare(platform, name, args)
    if cap.kind == "task":
        return {"task": asdict(platform.tasks.submit(cap, arguments, caller))}
    action = platform.tasks.admit_motion_action() if cap.motion else None
    platform.ensure(cap.needs, arguments.get("timeout_sec", cap.timeout_sec))
    if action is not None:
        arguments["motion_generation"] = platform.tasks.begin_motion_action(action)
    if iscoroutinefunction(cap.handler):
        return asyncio.run(cap.handler(platform, arguments))
    return cap.handler(platform, arguments)


def stop_all_motion(platform, reason: str) -> dict:
    result = {}
    publish_cancel = None
    try:
        publish_cancel = platform.tasks.prepare_motion_stop(reason)
        result["task"] = "ok"
    except Exception as error:
        result["task"] = str(error)
    try:
        platform.motion.stop(reason)
        result["guard"] = "ok"
    except MotionError as error:
        result["guard"] = "守卫未运行" if error.code.value == "unavailable" else error.message
    except Exception as error:
        result["guard"] = str(error)
    if publish_cancel is not None:
        try:
            publish_cancel()
        except Exception as error:
            result["task"] = str(error)
    failures = []
    try:
        if components.status().get("geometry", {}).get("state") == "running":
            for operation in (platform.geometry.cancel_goal, platform.geometry.stop_exploration):
                try:
                    operation()
                except Exception as error:
                    failures.append(str(error))
    except Exception as error:
        failures.append(str(error))
    result["geometry"] = "；".join(failures) if failures else "ok"
    return result
