"""用本次导航地图和区域目标生成有方向的路线；分区仅解释实际折线。"""
import math

from core import clock
from core.errors import GatewayError
from services.geometry.client import GeometryError
from services.memory.semantic_map.room_segmentation import _local
from services.navigation.memory_targets import (
    REGION_POSITION_TOLERANCE_M, REGION_YAW_TOLERANCE_RAD, region_navigation_pose,
)


def region_chain(geometry, path):
    """按路线穿越栅格边界的顺序取区，长线段中宽度仅一格的区域也会被记录。"""
    chain = []

    def visit(point):
        region = geometry.region_at(dict(zip("xyz", point)))
        if region and (not chain or chain[-1] != region):
            chain.append(region)

    visit(path[0])
    for a, b in zip(path, path[1:]):
        start = _local(*a[:2], geometry.origin, geometry.resolution)
        end = _local(*b[:2], geometry.origin, geometry.resolution)
        cuts = {0.0, 1.0}
        for left, right in zip(start, end):
            low, high = sorted((left, right))
            cuts.update((edge - left) / (right - left) for edge in range(math.floor(low) + 1, math.ceil(high)))
        times = sorted(cuts)
        for left, right in zip(times, times[1:]):
            t = (left + right) / 2
            visit(tuple(x + (y - x) * t for x, y in zip(a, b)))
    visit(path[-1])
    return chain


def plan_region_routes(memory, capture, index, pair=None):
    state = memory.geometry.snapshot()
    if state is None or state.map_name != capture["library_name"]:
        raise GatewayError("规划期间地图已退出或切换。", error_code="scene_map_changed", http_status=409)
    live = memory.geometry.pose()
    current = None
    if (live and state.can_navigate and live.frame_id == capture["binding"]["frame_id"]
            and -1 <= (clock.source_now_ns() - live.timestamp_ns) / 1e9 <= 2):
        current = index.geometry.region_at({"x": live.x, "y": live.y, "z": live.z})
    goals = {space.scene_space_id: region_navigation_pose(memory.core, space)
             for space in capture["spaces"] if space.scene_space_id in index.nodes}
    origin = current or next(iter(sorted(goals)), None)
    if pair is None:
        pairs = {(origin, other) for other in goals if other != origin}
        for passage in index.geometry.passages:
            if passage["geometry_status"] != "single_cell_contact":
                a, b = passage["region_ids"]
                pairs.update(((a, b), (b, a)))
    else:
        pairs = {pair}
    results, endpoints = {}, {}
    for a, b in sorted(pairs):
        start = live if a == current else goals[a]
        goal = goals[b]
        result = {"from_region_id": a, "to_region_id": b,
                  "start_kind": "robot_pose" if a == current else "region_pose",
                  "reachable": None, "navigation_checked": False, "path": [], "region_ids": [],
                  "path_length_m": None, "reason": ""}
        results[a, b] = result
        if start is None or goal is None:
            result["reason"] = "起点区域缺少导航位姿" if start is None else "终点区域缺少导航位姿"
        else:
            endpoints[a, b] = (start, goal)
    source = None
    if endpoints:
        try:
            reply = memory.geometry.plan_routes(capture["library_name"], state.session_id, endpoints.values(),
                position_tolerance_m=REGION_POSITION_TOLERANCE_M, yaw_tolerance_rad=REGION_YAW_TOLERANCE_RAD)
        except GeometryError as error:
            for key in endpoints:
                results[key]["reason"] = error.message
        else:
            source = {"planner": reply["planner"], "map_revision": reply["map_revision"], "session_id": state.session_id}
            for key, route in zip(endpoints, reply["routes"]):
                result = results[key]
                path, reason = route["path"], route["reason"]
                start = endpoints[key][0]
                result["navigation_checked"] = True
                if path and index.geometry.region_at(dict(zip("xyz", path[-1]))) == key[1]:
                    result.update(reachable=True, path=path, region_ids=region_chain(index.geometry, path),
                                  arrival="navigation_pose" if route["goal_position_reached"] else "region",
                                  planner_note=reason, path_length_m=sum(math.dist(a, b) for a, b in zip(path, path[1:])))
                elif key[0] == key[1] and index.geometry.region_at(
                        {"x": start.x, "y": start.y, "z": start.z}) == key[1]:
                    result.update(reachable=True, arrival="already_inside", region_ids=[key[1]], path_length_m=0.0,
                                  path=[(start.x, start.y, start.z)], planner_note=reason)
                else:
                    result.update(reachable=False, reason=("全局路线末端没有进入目标区域" + (f"：{reason}" if reason else ""))
                                  if path else reason)
    return results, source, origin, current
