"""按当前地图的真实记忆记录解析命名目标与区域。"""
from __future__ import annotations

import math
import re
from dataclasses import dataclass, replace
from datetime import datetime, timezone
from typing import Optional, Union

import numpy as np

from contracts.geometry import Pose as MemoryPose, Quaternion, Vector3
from contracts.memory import SemanticMemoryEntry, TaggedLocation
from contracts.spatial_memory import NavigationCandidate, SceneSpace, SceneSpaceReviewStatus
from core.errors import GatewayError
from services.geometry.state import Pose
from services.memory.semantic_map.room_passages import clearance
from services.memory.semantic_map.room_segmentation import _local, _world, pose_in_scene_space


REGION_POSITION_TOLERANCE_M = 0.35
REGION_YAW_TOLERANCE_RAD = 0.3


@dataclass(frozen=True)
class MemoryTarget:
    pose: Pose
    target_name: str
    region: Optional[SceneSpace] = None
    candidate: Optional[Union[NavigationCandidate, SemanticMemoryEntry, TaggedLocation, SceneSpace]] = None
    position_tolerance_m: float = REGION_POSITION_TOLERANCE_M


def _new_pose(pose: MemoryPose) -> Pose:
    return Pose(pose.position.x, pose.position.y, pose.position.z,
                pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w,
                pose.frame_id, round(pose.timestamp.timestamp() * 1e9))


def region_navigation_pose(memory, space):
    """查询与按名导航共用区内目标和位置容差，以原巡检或入口位姿为参考。"""
    target = memory._scene_space_navigation_pose(space)
    if target is None:
        return None
    pose = _new_pose(target)
    pose = replace(pose, qx=0.0, qy=0.0, qz=math.sin(pose.yaw / 2), qw=math.cos(pose.yaw / 2))
    tolerance = REGION_POSITION_TOLERANCE_M
    geometry = space.boundary.metadata.get("room_geometry") if space.boundary else None
    if not geometry:
        return pose, tolerance
    resolution, origin = geometry["resolution_m"], geometry["origin"]
    runs = geometry["row_runs"]
    bottom, top = runs[0][0], runs[-1][0] + 1
    left = min(begin for _, begin, _ in runs)
    right = max(end for _, _, end in runs)
    region = np.zeros((top - bottom, right - left), dtype=np.uint8)
    for row, begin, end in runs:
        region[row - bottom, begin - left:end - left] = 1
    free = clearance(region)
    x, y = _local(pose.x, pose.y, origin, resolution)
    col, row = math.floor(x) - left, math.floor(y) - bottom
    # 从格中心距扣掉格的外接半径。该余量覆盖相邻非区域格的所有点。
    cell_radius = math.sqrt(0.5)
    if 0 <= col < region.shape[1] and 0 <= row < region.shape[0]:
        offset = math.hypot(x - math.floor(x) - .5, y - math.floor(y) - .5)
        if (free[row, col] - cell_radius - offset) * resolution >= tolerance:
            return pose, tolerance
    # 尽量保留原位置容差。在能容纳它的位置中，优先选离原巡检点最近的格。
    best_clearance = min(float(free.max()), tolerance / resolution + cell_radius)
    rows, cols = np.where(free >= best_clearance)
    best = np.argmin((cols + left + .5 - x) ** 2 + (rows + bottom + .5 - y) ** 2)
    goal_x, goal_y = _world(cols[best] + left + .5, rows[best] + bottom + .5, origin, resolution)
    tolerance = min(tolerance, (float(free[rows[best], cols[best]]) - cell_radius) * resolution)
    return replace(pose, x=goal_x, y=goal_y), tolerance


def _memory_pose(pose: Pose) -> MemoryPose:
    return MemoryPose(frame_id=pose.frame_id,
        position=Vector3(x=pose.x, y=pose.y, z=pose.z),
        orientation=Quaternion(x=pose.qx, y=pose.qy, z=pose.qz, w=pose.qw),
        timestamp=datetime.fromtimestamp(pose.timestamp_ns / 1e9, timezone.utc))


class NavigationMemory:
    def __init__(self, memory, state, *, navigation_regions=None):
        self._memory = memory
        self._state = state
        self._navigation_regions = navigation_regions

    def resolve(self, target_name, *, camera_id=None) -> MemoryTarget:
        snapshot = self._state.snapshot()
        if snapshot is None:
            raise GatewayError("Geometry 尚无地图状态", error_code="geometry_unavailable", http_status=503)
        map_name = snapshot.map_name
        normalized = self._memory._normalize_text(target_name)
        spaces = self._memory.list_scene_spaces(map_name=map_name, library_name=map_name)
        locations = self._memory.list_tagged_locations(library_name=map_name)
        memories = self._memory.list_semantic_memories(library_name=map_name)
        for location in reversed(locations):
            if location.map_name != map_name:
                continue
            names = [location.name, *location.aliases]
            if normalized not in {self._memory._normalize_text(name) for name in names}:
                continue
            region = next((space for space in spaces if space.scene_space_id == location.scene_space_id), None)
            record = next((memory for memory in memories if memory.memory_id == location.memory_id), location)
            return MemoryTarget(_new_pose(location.pose), location.name, region, record)
        active_spaces = [s for s in spaces if s.review_status not in (SceneSpaceReviewStatus.STALE, SceneSpaceReviewStatus.REJECTED)]
        code = re.fullmatch(r"(?:r|区域\s*)([1-9]\d*)", normalized)
        numbered = None
        if self._navigation_regions is not None and self._state.latest_map() is not None and (
                code or any(s.metadata.get("scene_mapping_managed") for s in active_spaces)):
            regions = self._navigation_regions()
            active_spaces = [s for s in active_spaces if not s.metadata.get("scene_mapping_managed")] + regions
            if code:
                number = int(code[1])
                numbered = regions[number - 1] if number <= len(regions) else None
        # 正式名称、编号与人工别名优先于其它区域尚未采用的标签。
        normalize = self._memory._normalize_text
        explicit = next((s for s in active_spaces if normalized in {
            normalize(v) for v in (s.scene_space_id, s.primary_label, *s.human_aliases)}), None)
        space = explicit or numbered or next((s for s in active_spaces if normalized in {
            normalize(v) for v in self._memory._scene_space_label_texts(s)}), None)
        if space is not None:
            destination = region_navigation_pose(self._memory, space)
            if destination is None:
                raise GatewayError(f"场景空间 {target_name} 没有可导航位姿",
                                   error_code="memory_target_pose_missing", http_status=409)
            pose, tolerance = destination
            return MemoryTarget(pose, space.primary_label or target_name, space, space, tolerance)
        for memory in reversed(memories):
            if memory.map_name != map_name:
                continue
            names = [memory.title, *memory.tags, *memory.semantic_labels]
            if normalized not in {self._memory._normalize_text(name) for name in names}:
                continue
            if memory.pose is None:
                raise GatewayError(f"目标记忆 {target_name} 没有可导航位姿",
                                   error_code="memory_target_pose_missing", http_status=409)
            region = next((space for space in spaces if space.scene_space_id == memory.scene_space_id), None)
            return MemoryTarget(_new_pose(memory.pose), memory.title, region, memory)
        raise GatewayError(f"当前地图没有命名目标：{target_name}",
                           error_code="memory_target_not_found", http_status=404)

    def contains(self, region: SceneSpace, pose: Optional[Pose]) -> bool:
        if pose is None:
            return False
        return pose_in_scene_space(_memory_pose(pose), region)
