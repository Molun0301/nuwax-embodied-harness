"""位姿导航、命名地点与找物任务共用导航执行入口。"""
from __future__ import annotations

from contextlib import contextmanager
from dataclasses import asdict
import logging
import math
import time
from itertools import chain
from typing import Any, Dict, List, Optional, Tuple
from uuid import uuid4

from contracts.spatial_memory import NavigationCandidate, SceneSpace
from core import clock, components
from core.capability import Capability
from core.errors import GatewayError
from core.target_query import coerce_optional_str_list, normalize_query, target_label_matches_query
from core.tasks import Cancelled
from gateways.capabilities.common import rpc_errors, schema
from gateways.capabilities.exploration import explore_area
from gateways.capabilities.maps import load_map, save_map, start_mapping
from gateways.capabilities.memory import remember_sample, save_sample_photo
from services.geometry.client import GeometryError, NavigationGoal
from services.geometry.state import GoalStatus, Pose
from services.navigation.memory_targets import REGION_YAW_TOLERANCE_RAD
from services.navigation.motion_client import MotionError, MotionErrorCode
from services.navigation.places import map_coordinates

LOGGER = logging.getLogger(__name__)


@rpc_errors
def navigate_to_pose(platform, ctx, args, *, region=None):
    ctx.check()
    snapshot = platform.geometry_state.snapshot()
    if "z" in args:
        z = args["z"]
    elif snapshot.info.pipeline == "slam_2d":
        z = 0.0
    else:
        z = platform.geometry_state.wait_for_pose(ctx).z
    yaw = args.get("yaw_rad", 0.0)
    pose = Pose(args["x"], args["y"], z, 0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2),
                args.get("frame_id", snapshot.info.map_frame_id), time.time_ns())
    requested_id = uuid4().hex
    generation = args["motion_generation"]
    try:
        goal_id = platform.geometry.set_goal(NavigationGoal(pose, generation, goal_id=requested_id,
            allow_reverse=args.get("allow_reverse"), position_tolerance_m=args.get("tolerance_position_m", 0.15),
            yaw_tolerance_rad=args.get("tolerance_yaw_rad", 0.3) if "yaw_rad" in args else math.pi),
            timeout_sec=ctx.remaining())
    except GeometryError as error:
        if error.code in {"DEADLINE_EXCEEDED", "CANCELLED", "UNAVAILABLE"}:
            try:
                platform.motion.stop("导航目标未收到应答", generation=generation)
            except MotionError as stop_error:
                if stop_error.code != MotionErrorCode.STALE_GENERATION:
                    LOGGER.exception("结束未应答目标的运动代次失败：%s", requested_id)
            finally:
                platform.geometry.cancel_unacknowledged_goal(requested_id)
        if error.code == "FAILED_PRECONDITION":
            raise GatewayError(error.message, error_code="not_localized", http_status=409) from error
        raise
    finished = False
    try:
        # 控制应答可先于订阅到达；先接到自己的目标，避免消费尚在途的加载/定位状态。
        first = platform.geometry_state.wait_for(lambda state: (
            state.navigation is not None and state.navigation.goal_id == goal_id
            or state.previous_navigation is not None and state.previous_navigation.goal_id == goal_id), ctx)
        initial = first.navigation if first.navigation is not None and first.navigation.goal_id == goal_id else first.previous_navigation
        last = None
        for navigation in chain((initial,), platform.geometry_state.follow_goal(goal_id, ctx)):
            if navigation is last:
                continue
            last = navigation
            ctx.progress(0.0, navigation.status.value, navigation.message,
                         goal_id=goal_id, remaining_distance_m=navigation.remaining_distance_m)
            if navigation.status == GoalStatus.SUCCEEDED:
                finished = True
                return {"goal_id": goal_id, "arrival": "target"}
            if navigation.status in {GoalStatus.CANCELLED, GoalStatus.REPLACED, GoalStatus.STOPPED}:
                finished = True
                raise Cancelled(navigation.message or "导航已被取消或更新的命令停止")
            if (region is not None and (navigation.status == GoalStatus.FAILED or navigation.no_feasible_path)
                    and platform.navigation_memory.contains(region, platform.geometry_state.pose())):
                finished = True
                if not navigation.status.terminal:
                    platform.geometry.cancel_goal(goal_id, timeout_sec=ctx.remaining())
                return {"goal_id": goal_id, "arrival": "region"}
            if navigation.status == GoalStatus.FAILED:
                finished = True
                raise GatewayError(navigation.message, error_code="navigation_failed", http_status=409)
    finally:
        if not finished:
            try:
                platform.geometry.cancel_goal(goal_id)
            except GeometryError:
                LOGGER.exception("取消导航目标失败：%s", goal_id)


def _navigate_to_pose_task(platform, ctx, args):
    ctx.progress(0.0, "running", "任务正在执行。",
                 target_label=f"坐标 ({args['x']:.1f}, {args['y']:.1f})")
    return navigate_to_pose(platform, ctx, args)


@rpc_errors
def navigate_to_place(platform, ctx, args):
    ctx.progress(0.0, "running", "任务正在执行。", target_label=args["query_text"])
    state = platform.geometry_state.snapshot()
    reference = platform.maps.read_meta(state.map_name).get("georeference")
    if reference is None:
        raise GatewayError("当前地图没有地理参考。", error_code="map_georeference_missing", http_status=409)
    place = platform.places.search(args["query_text"], timeout_sec=ctx.remaining())
    ctx.check()
    x, y, z = map_coordinates(place["lat"], place["lon"], reference)
    result = navigate_to_pose(platform, ctx, {"x": x, "y": y, "z": z,
        "tolerance_position_m": 0.35,
        "frame_id": reference["map_frame_id"], "motion_generation": args["motion_generation"]})
    return {**result, "place": place}


@rpc_errors
def cancel_navigation(platform, args):
    if components.status().get("geometry", {}).get("state") != "running":
        return {"running": False, "navigation": None, "message": "没有活动目标"}
    platform.geometry.cancel_goal(args.get("goal_id", ""))
    return navigation_state(platform, {})


def navigation_state(platform, args):
    state = platform.geometry_state.snapshot()
    navigation = None
    if state is not None and state.navigation is not None:
        navigation = asdict(state.navigation)
        del navigation["planned_path"], navigation["local_path"]
    return {"running": platform.geometry_state.connected,
        "navigation": navigation,
        "exploration": None if state is None or state.exploration is None else asdict(state.exploration)}


class _SearchHit(Exception):
    """只退出当前探索步骤，保留父任务继续核对目标。"""


class _TargetSearch:
    def __init__(self, platform, ctx, args, capability):
        self.platform, self.ctx, self.args = platform, ctx, args
        self.runtime = platform.perception.video_runtime
        self.query = args["query"]
        self.appearance_description = args.get("appearance_description")
        self.camera_id = args.get("camera_id")
        self.backend = args.get("detector_backend")
        self.reason = f"{capability}:{ctx.task_id}"
        self.map_name = args.get("map_name") or platform.geometry_state.snapshot().map_name
        self.regions = ()
        self.threshold = args.get("verify_similarity_threshold", .55)
        self.rejected = set()
        self.capability = capability
        self.attempted = []
        self.candidate_diagnostics = {}

    @contextmanager
    def acquired(self):
        prompt = self.appearance_description or self.query
        self.runtime.acquire(self.reason, interval_sec=self.args.get("search_refresh_interval_sec", .8),
            camera_id=self.camera_id, detector_backend_name=self.backend, open_vocabulary_classes=(prompt,),
            prompt_categories={prompt: self.query} if self.appearance_description else None)
        try:
            yield
        except GatewayError as error:
            if self.capability in {"find_target", "explore_and_find_target"}:
                error.details.update(map_name=self.map_name, query=self.query,
                    attempted_candidate_ids=list(self.attempted),
                    candidate_diagnostics=list(self.candidate_diagnostics.values()),
                    rejected_candidate_ids=sorted(self.rejected))
            raise
        finally:
            self.runtime.release(self.reason)

    def prepare_map(self, *, create_if_missing=False):
        state = self.platform.geometry_state.snapshot()
        if state.map_name == self.map_name and (not create_if_missing or state.can_navigate):
            return
        saved = self.platform.maps.get(self.map_name) if create_if_missing else None
        self.ctx.check()
        if create_if_missing and not (saved is not None and saved.saved):
            start_mapping(self.platform, {"map_name": self.map_name})
        else:
            load_map(self.platform, self.ctx, {"map_name": self.map_name})
        self.ctx.check()
        self.platform.geometry_state.wait_for(
            lambda state: state.map_name == self.map_name and state.can_navigate, self.ctx)
        self.platform.memory.wait_for_library(self.map_name, self.ctx)

    def refresh(self, *, frame_count=1, interval_sec=.05, remember=True, source="target_search", source_after_ns=None):
        samples = self.runtime.run_burst(self.ctx, reason=self.reason, frame_count=frame_count,
                                         interval_sec=interval_sec, source_after_ns=source_after_ns)
        sample = samples[-1]
        return sample, self.observe_sample(sample, frame_count=len(samples), remember=remember, source=source)

    def observe_sample(self, sample, *, frame_count=1, remember=True, source="target_search"):
        evidence = self._build_target_detection_evidence(self.query, sample)
        written = None
        if remember and evidence["has_detection_evidence"]:
            try:
                written = remember_sample(self.platform, sample, title="目标识别：" + self.query[:48],
                    summary=sample.context.scene_summary.headline, tags=[self.query, *evidence["matched_labels"]],
                    metadata={"source": source, "capture_mode": "target_search_burst",
                        "projection_method": evidence["projection_method"],
                        "geometry_projection_method": evidence["geometry_projection_method"],
                        "projection_confidence": evidence["projection_confidence"],
                        "support_point_count": evidence["support_point_count"],
                        "projection_degradation_reason": evidence["projection_degradation_reason"]})
            except Exception:
                LOGGER.exception("目标检测观察写入失败 query=%s", self.query)
        return {"frame_count": frame_count, "scene_headline": sample.context.scene_summary.headline,
            "camera_id": sample.context.camera_id, "detection_evidence": evidence, "memory_written": written is not None}

    def verify(self, sample, *, candidate=None, goal_id=None):
        save_sample_photo(self.platform, sample)
        result = self.platform.memory.verify_arrival_observation(self.query, perception_context=sample.context,
            current_pose=sample.pose, navigation_candidate=candidate, similarity_threshold=self.threshold,
            expected_map_name=self.map_name, goal_id=goal_id)
        evidence = self._build_target_detection_evidence(self.query, sample)
        if result.verified and not evidence["has_detection_evidence"]:
            result = result.model_copy(update={"verified": False,
                "reason": "当前场景缺少目标检测证据，已拒绝开放词汇找物命中。",
                "metadata": {**result.metadata, "target_detection_required": True, "target_detection_evidence": evidence}})
        if goal_id is not None:
            result = self.platform.memory.record_arrival_verification(result, map_name=self.map_name)
        return result

    def search_state(self, sample):
        verification = self.verify(sample)
        candidates = tuple(candidate for candidate in self.platform.memory.resolve_navigation_candidates(
            self.query, camera_id=self.camera_id, map_name=self.map_name, limit=5, object_target=True,
            regions=self.regions)
            if candidate.record_id not in self.rejected)
        diagnostics = [self._build_target_candidate_diagnostic(candidate) for candidate in candidates]
        self.candidate_diagnostics.update((item["record_id"], item) for item in diagnostics)
        allowed = [candidate for candidate, diagnostic in zip(candidates, diagnostics) if diagnostic["allowed_for_navigation"]]
        selected, clarification = self._select_low_ambiguity_target_candidates(
            query=self.query, candidates=allowed, candidate_diagnostics=diagnostics)
        return {"verification": verification, "candidates": selected, "candidate_diagnostics": diagnostics, "sample": sample,
                "clarification": clarification}

    def writeback(self, sample, verification, candidate, goal_id):
        candidate_id = candidate.candidate_id if candidate is not None else verification.candidate_id or ""
        record_id = candidate.record_id if candidate is not None else verification.metadata.get("record_id", "")
        record_kind = candidate.metadata["record_kind"] if candidate is not None else verification.metadata.get("record_kind", "")
        target_name = candidate.target_name if candidate is not None else self.query
        outcome = {"memory_written": False, "skipped_reason": "", "candidate_confidence_decay": 0.0}
        try:
            entry = remember_sample(self.platform, sample,
                title=("到点观察：" if verification.verified else "到点反证：") + self.query[:48],
                tags=list(dict.fromkeys([self.query, target_name, *verification.matched_labels])),
                metadata={"source": "target_arrival_verify", "capture_mode": "arrival_writeback",
                    "arrival_writeback": True, "arrival_verified": verification.verified,
                    "verification_score": round(verification.score, 6), "verification_reason": verification.reason,
                    "verification_reason_code": verification.metadata.get("arrival_reason_code", ""),
                    "candidate_id": candidate_id, "goal_id": goal_id, "record_id": record_id,
                    "record_kind": record_kind, "target_name": target_name,
                    "map_name": sample.map_name, "matched_memory_id": verification.matched_memory_id or "",
                    "verification_query": verification.metadata.get("verification_query", self.query),
                    "evidence_kind": "success_evidence" if verification.verified else "failure_counter_evidence"})
        except Exception:
            LOGGER.exception("到点观察写回失败 query=%s candidate_id=%s", self.query, candidate_id)
            outcome["skipped_reason"] = "ingest_exception"
            return outcome
        outcome.update(memory_written=entry is not None, memory_id=entry.memory_id if entry is not None else None)
        if not verification.verified and (record_id or candidate_id):
            amount = max(.05, min(.25, .1 + max(0.0, .55 - verification.score)))
            try:
                applied = self.platform.memory.apply_candidate_confidence_decay(map_name=sample.map_name,
                    record_id=record_id, candidate_id=candidate_id, record_kind=record_kind,
                    decay_amount=amount, reason_code=verification.metadata.get("arrival_reason_code", "insufficient_evidence"))
                outcome["candidate_confidence_decay"] = float(applied or 0.0)
            except Exception:
                LOGGER.exception("到点反证衰减失败 record_id=%s", record_id)
        return outcome

    def current_result(self, state, refresh):
        return {"query": self.query, "found_mode": "current_scene", "perception_refresh": refresh,
            "arrival_verification": state["verification"], "navigation_candidate": None,
            "navigation_context": None, "attempted_candidate_ids": [],
            "candidate_diagnostics": state["candidate_diagnostics"], "rejected_candidate_ids": sorted(self.rejected)}

    def navigate_candidates(self, state, *, allow_not_found):
        diagnostics = state["candidate_diagnostics"]
        if state["clarification"] is not None and not allow_not_found:
            self.ctx.progress(1.0, "clarification_required", "找到多个可能目标，需要澄清后再导航。")
            return {"query": self.query, "found_mode": "clarification_required", "action": "clarify",
                "clarification": state["clarification"], "navigation_candidate": None, "navigation_context": None,
                "attempted_candidate_ids": [], "candidate_diagnostics": diagnostics,
                "rejected_candidate_ids": sorted(self.rejected)}
        self.rejected.update(item["record_id"] for item in diagnostics if not item["allowed_for_navigation"] and item["record_id"])
        attempted, last_error, last_verification = [], None, None
        for candidate in state["candidates"]:
            attempted.append(candidate.record_id)
            self.attempted.append(candidate.record_id)
            diagnostic = next(item for item in diagnostics if item["record_id"] == candidate.record_id)
            diagnostic["navigation_attempted"] = True
            sample = state["sample"]
            pose = self.platform.memory.select_target_verification_pose(candidate, sample.context.camera_info, sample.frame_tree)
            candidate = candidate.model_copy(update={"inspection_pose": pose})
            orientation = pose.orientation
            yaw = math.atan2(2 * (orientation.w * orientation.z + orientation.x * orientation.y),
                             1 - 2 * (orientation.y * orientation.y + orientation.z * orientation.z))
            self.ctx.progress(.55, "target_candidate_navigation", "正在前往记忆候选目标。", candidate_record_id=candidate.record_id)
            try:
                navigation = navigate_to_pose(self.platform, self.ctx, {"x": pose.position.x, "y": pose.position.y,
                    "z": pose.position.z, "yaw_rad": yaw, "frame_id": pose.frame_id,
                    "tolerance_position_m": 0.10,
                    "motion_generation": self.args["motion_generation"]})
            except GatewayError as error:
                self.ctx.check()
                self.rejected.add(candidate.record_id)
                diagnostic.update(allowed_for_navigation=False, rejection_reason=error.error_code)
                last_error = error
                continue
            stopped_at = _wait_for_stationary_observation(self.platform, self.ctx)
            sample, refresh = self.refresh(frame_count=3, remember=False, source="target_arrival_verify",
                                           source_after_ns=stopped_at)
            verification = self.verify(sample, candidate=candidate, goal_id=navigation["goal_id"])
            writeback = self.writeback(sample, verification, candidate, navigation["goal_id"])
            if verification.verified:
                return {"query": self.query, "found_mode": "memory_candidate_navigation",
                    "navigation_candidate": candidate, "navigation_context": navigation,
                    "arrival_verification": verification, "observation_writeback": writeback,
                    "perception_refresh": refresh, "attempted_candidate_ids": attempted,
                    "candidate_diagnostics": diagnostics, "rejected_candidate_ids": sorted(self.rejected)}
            self.rejected.add(candidate.record_id)
            diagnostic.update(allowed_for_navigation=False, rejection_reason=verification.reason or "arrival_verification_failed")
            last_verification = verification
        if allow_not_found:
            return None
        details = {"map_name": self.map_name, "query": self.query, "attempted_candidate_ids": attempted,
                   "candidate_diagnostics": diagnostics, "rejected_candidate_ids": sorted(self.rejected)}
        if last_verification is not None:
            raise GatewayError("已到达候选位置，但目标复核未通过：" + last_verification.reason,
                error_code="arrival_verification_failed", http_status=409,
                details={**details, "arrival_verification": last_verification.model_dump(mode="json")})
        if last_error is not None:
            raise GatewayError("查找目标时导航候选全部失败：" + last_error.message,
                error_code=last_error.error_code, http_status=last_error.http_status, details=details)
        raise GatewayError("未找到具备目标检测和地图投影证据的目标：" + self.query,
            error_code="target_not_found_with_evidence", http_status=404, details=details)

    def _build_target_detection_evidence(self, query: str, sample) -> Dict[str, Any]:
        perception_context = sample.context
        evidence: Dict[str, Any] = {
            "has_detection_evidence": False,
            "matched_labels": [],
            "matched_detection_count": 0,
            "best_detection_score": None,
            "best_detection_label": "",
            "projection_method": "",
            "geometry_projection_method": "",
            "projection_confidence": None,
            "support_point_count": None,
            "projection_degradation_reason": "",
        }
        if perception_context is None:
            return evidence
        matched_detections = []
        for detection in perception_context.observation.detections_2d:
            labels = [detection.label]
            attributes = dict(detection.attributes or {})
            labels.extend(coerce_optional_str_list(attributes.get("aliases")))
            if any(target_label_matches_query(query, label) for label in labels):
                matched_detections.append(detection)
        if self.regions and matched_detections:
            matched_detections = list(self.platform.memory.detections_in_regions(matched_detections,
                context=perception_context, pose=sample.pose, frame_tree=sample.frame_tree, regions=self.regions))
        if not matched_detections:
            return evidence
        matched_detections.sort(key=lambda item: item.score, reverse=True)
        best_detection = matched_detections[0]
        attributes = dict(best_detection.attributes or {})
        evidence.update(
            {
                "has_detection_evidence": True,
                "matched_labels": sorted(
                    {
                        str(detection.label).strip()
                        for detection in matched_detections
                        if str(detection.label or "").strip()
                    }
                ),
                "matched_detection_count": len(matched_detections),
                "best_detection_score": float(best_detection.score),
                "best_detection_label": str(best_detection.label),
                "projection_method": str(attributes.get("projection_method") or ""),
                "geometry_projection_method": str(attributes.get("geometry_projection_method") or ""),
                "projection_confidence": self._coerce_optional_float(attributes.get("projection_confidence")),
                "support_point_count": self._coerce_optional_int(attributes.get("support_point_count")),
                "projection_degradation_reason": str(attributes.get("projection_degradation_reason") or ""),
            }
        )
        return evidence

    def _coerce_optional_float(self, value: Any) -> Optional[float]:
        if value is None or value == "" or isinstance(value, bool):
            return None
        try:
            return float(value)
        except (TypeError, ValueError):
            return None

    def _coerce_optional_int(self, value: Any) -> Optional[int]:
        if value is None or value == "" or isinstance(value, bool):
            return None
        try:
            return int(value)
        except (TypeError, ValueError):
            return None

    @staticmethod
    def _build_target_candidate_diagnostic(candidate: NavigationCandidate) -> Dict[str, Any]:
        metadata = candidate.metadata
        allowed = metadata["allowed_for_navigation"] is True and metadata["resolution_decision"] == "navigate"
        return {
            "record_id": candidate.record_id,
            "record_kind": metadata["record_kind"],
            **metadata["target_navigation_evidence"],
            "projection_method": metadata["projection_method"],
            "projection_confidence": metadata["projection_confidence"],
            "support_point_count": metadata["support_point_count"],
            "navigation_quality": metadata["navigation_quality"],
            "candidate_score": metadata["candidate_score"],
            "resolution_decision": metadata["resolution_decision"],
            "allowed_for_navigation": allowed,
            "rejection_reason": None if allowed else metadata["excluded_reason"] or metadata["resolution_decision"],
            "navigation_attempted": False,
        }

    def _build_target_clarification(
        self,
        *,
        query: str,
        reason: str,
        candidate_diagnostics: List[Dict[str, Any]],
    ) -> Dict[str, Any]:
        candidates = [
            dict(item)
            for item in candidate_diagnostics
            if item.get("allowed_for_navigation") is True
        ]
        return {
            "action": "clarify",
            "reason": reason,
            "query": query,
            "message": "找到多个可导航候选，请补充更明确的目标描述或选择候选 record_id。",
            "candidates": candidates[:5],
        }

    def _select_low_ambiguity_target_candidates(
        self,
        *,
        query: str,
        candidates: List[NavigationCandidate],
        candidate_diagnostics: List[Dict[str, Any]],
    ) -> Tuple[List[NavigationCandidate], Optional[Dict[str, Any]]]:
        # 先保留汇总多次观测的实例，再合并本次查询中指向同一物体的记录。
        merged = []
        for candidate in sorted(candidates, key=lambda item: (
            item.metadata["record_kind"] != "object_instance", -item.metadata["candidate_score"],
        )):
            instance_ids = set(candidate.metadata["linked_object_instance_ids"])
            if candidate.metadata["record_kind"] == "object_instance":
                instance_ids.add(candidate.record_id)
            labels = {normalize_query(label) for label in candidate.metadata["visual_labels"]}
            position = (candidate.anchor_pose or candidate.inspection_pose).position
            for retained in merged:
                retained_ids = set(retained.metadata["linked_object_instance_ids"])
                if retained.metadata["record_kind"] == "object_instance":
                    retained_ids.add(retained.record_id)
                if instance_ids.intersection(retained_ids):
                    break
                retained_labels = {normalize_query(label) for label in retained.metadata["visual_labels"]}
                retained_position = (retained.anchor_pose or retained.inspection_pose).position
                if labels.intersection(retained_labels) and math.sqrt(
                    (position.x - retained_position.x) ** 2
                    + (position.y - retained_position.y) ** 2
                    + (position.z - retained_position.z) ** 2
                ) <= 0.5:
                    break
            else:
                merged.append(candidate)
        candidates = sorted(merged, key=lambda item: item.metadata["candidate_score"], reverse=True)
        if len(candidates) <= 1:
            return candidates, None
        top_candidate, second_candidate = candidates[:2]
        top_score = top_candidate.metadata["candidate_score"]
        second_score = second_candidate.metadata["candidate_score"]
        if (top_score - second_score) < 0.08:
            clarification = self._build_target_clarification(
                query=query,
                reason="ambiguous_navigation_candidates",
                candidate_diagnostics=[item for item in candidate_diagnostics
                    if item["record_id"] in {candidate.record_id for candidate in candidates}],
            )
            return [], clarification
        return [top_candidate], None

    def _find_scene_object(self, query: str, perception_context):
        normalized_query = normalize_query(query)
        for item in perception_context.scene_summary.objects:
            if normalized_query == normalize_query(item.label):
                return item
        for item in perception_context.scene_summary.objects:
            candidates = {normalize_query(item.label)}
            candidates.update(normalize_query(camera_id) for camera_id in item.camera_ids)
            if normalized_query in candidates:
                return item
        if normalized_query and normalized_query in normalize_query(perception_context.scene_summary.headline):
            return perception_context.scene_summary.objects[0] if perception_context.scene_summary.objects else None
        return None


class _ExplorationSearchContext:
    """状态等待内只看新识别快照，正式记忆查询在退出探索后进行。"""

    def __init__(self, search, previous):
        self.search = search
        self.previous = previous
        self.sample = None

    def __getattr__(self, name):
        return getattr(self.search.ctx, name)

    def check(self):
        self.search.ctx.check()
        sample = self.search.runtime.latest(camera_id=self.search.camera_id,
                                            detector_backend_name=self.search.backend)
        if sample is not None and sample is not self.previous:
            self.previous = sample
            if self.search._build_target_detection_evidence(self.search.query, sample)["has_detection_evidence"]:
                self.sample = sample
                raise _SearchHit()


def find_target(platform, ctx, args):
    search = _TargetSearch(platform, ctx, args, "find_target")
    search.prepare_map()
    if "region" in args:
        search.regions = platform.scene_mapping.graph.resolve_regions(args["region"])
    with search.acquired():
        ctx.progress(.05, "search_prepare", "准备查找目标。")
        sample, refresh = search.refresh(source="find_target_precheck")
        state = search.search_state(sample)
        if state["verification"].verified:
            ctx.progress(1.0, "completed", "目标已在当前场景中找到。")
            return search.current_result(state, refresh)
        result = search.navigate_candidates(state, allow_not_found=False)
        if result.get("action") != "clarify":
            ctx.progress(1.0, "completed", "已找到并复核目标。")
        result.setdefault("perception_refresh", refresh)
        return result


def _wait_for_stationary_observation(platform, ctx):
    # 导航到达和归零回执不等于实测停稳。只接收停稳确认后的原始图像。
    started = clock.source_now_ns()
    while True:
        ctx.check()
        motion = platform.motion.measured_motion()
        if (motion is not None and motion.source_timestamp_ns >= started
                and math.hypot(*motion.linear_xyz[:2]) < .02 and abs(motion.angular_xyz[2]) < .02):
            return motion.source_timestamp_ns
        ctx.wait(.05)


def _inspection_samples(search):
    stopped_at = _wait_for_stationary_observation(search.platform, search.ctx)
    count = search.platform.config.perception.instance_association.confirmation_min_observations
    samples = search.runtime.run_burst(search.ctx, reason=search.reason, frame_count=count, interval_sec=.12,
                                       source_after_ns=stopped_at)
    return [(sample, search._find_scene_object(search.query, sample.context)) for sample in samples]


@rpc_errors
def inspect_target(platform, ctx, args):
    search = _TargetSearch(platform, ctx, args, "inspect_target")
    with search.acquired():
        ctx.progress(.05, "inspect_observe", "等待停稳后连拍检查目标。")
        samples = _inspection_samples(search)
        if not any(matched is not None for _, matched in samples) and args.get("auto_navigate", False):
            ctx.progress(.3, "inspect_navigate", "当前画面未找到目标，尝试导航到命名位置。")
            target = platform.navigation_memory.resolve(search.query, camera_id=search.camera_id)
            pose = target.pose
            navigate_to_pose(platform, ctx, {"x": pose.x, "y": pose.y, "z": pose.z,
                "tolerance_position_m": 0.35,
                "yaw_rad": pose.yaw, "frame_id": pose.frame_id, "motion_generation": args["motion_generation"]},
                region=target.region)
            ctx.progress(.4, "inspect_observe", "已到达检查位置，等待停稳后连拍。")
            samples = _inspection_samples(search)
        last_match = next((pos for pos in reversed(range(len(samples))) if samples[pos][1] is not None), None)
        if last_match is None:
            raise GatewayError("未在当前场景中找到目标：" + search.query,
                               error_code="target_not_found", http_status=404)
        match_sample, matched = samples[last_match]
        entries = []
        for sample, match in samples:
            ctx.check()
            entries.append(remember_sample(platform, sample, title="检查结果：" + search.query,
                summary=sample.context.scene_summary.headline, tags=[search.query, match.label] if match else None,
                metadata={"source": "inspect_target"}))
        ctx.progress(1.0, "completed", "目标检查完成。")
        return {"query": search.query, "matched_object": matched, "perception_context": match_sample.context,
                "semantic_memory": entries[last_match], "frame_count": len(samples)}


def explore_and_find_target(platform, ctx, args):
    search = _TargetSearch(platform, ctx, args, "explore_and_find_target")
    search.prepare_map(create_if_missing=True)
    with search.acquired():
        ctx.progress(.03, "search_prepare", "准备探索并查找目标。")
        sample, refresh = search.refresh(source="explore_find_precheck")
        state = search.search_state(sample)
        if state["verification"].verified:
            ctx.progress(1.0, "completed", "目标已在当前场景中找到。")
            return search.current_result(state, refresh)
        result = search.navigate_candidates(state, allow_not_found=True)
        if result is not None:
            ctx.progress(1.0, "completed", "已根据记忆候选找到目标。")
            return result
        while True:
            proxy = _ExplorationSearchContext(search, sample)
            exploration = None
            hit = False
            try:
                exploration = explore_area(platform, proxy, {key: value for key, value in args.items()
                    if key in {"map_name", "boundary_line_segments", "stop_conditions", "return_policy",
                        "max_navigation_retries", "blacklist_radius_m", "max_duration_sec", "save_map", "motion_generation"}})
            except _SearchHit:
                hit = True
                sample = search.runtime.complete_sample(proxy.sample)
                refresh = search.observe_sample(sample, source="explore_find_cycle")
            if not hit:
                sample, refresh = search.refresh(source="explore_find_final")
            state = search.search_state(sample)
            result = (search.current_result(state, refresh) if state["verification"].verified
                      else search.navigate_candidates(state, allow_not_found=True))
            if result is not None:
                if hit and args.get("save_map", True):
                    result["saved_map"] = save_map(platform, ctx, {"map_name": search.map_name})
                result["exploration_context"] = exploration
                ctx.progress(1.0, "completed", "探索中已找到并复核目标。")
                return result
            if not hit:
                raise GatewayError("探索已完成，但仍未找到目标：" + search.query,
                    error_code="target_not_found_after_exploration", http_status=404,
                    details={"map_name": search.map_name, "query": search.query,
                        "candidate_diagnostics": state["candidate_diagnostics"],
                        "rejected_candidate_ids": sorted(search.rejected)})


@rpc_errors
def navigate_to_named_location(platform, ctx, args):
    """按名导航，场景空间按位姿核对，其他目标按画面核对。"""
    ctx.progress(0.0, "running", "任务正在执行。", target_label=args["target_name"])
    target = platform.navigation_memory.resolve(args["target_name"], camera_id=args.get("camera_id"))
    pose = target.pose
    navigation = navigate_to_pose(platform, ctx, {"x": pose.x, "y": pose.y, "z": pose.z,
        "tolerance_position_m": target.position_tolerance_m, "tolerance_yaw_rad": REGION_YAW_TOLERANCE_RAD,
        "yaw_rad": pose.yaw, "frame_id": pose.frame_id, "motion_generation": args["motion_generation"]},
        region=target.region)
    if not args.get("verify_on_arrival", True):
        return {**navigation, "target_name": target.target_name}
    if isinstance(target.candidate, SceneSpace):
        verified = platform.navigation_memory.contains(target.candidate, platform.geometry_state.pose())
        verification = {"verified": verified, "method": "inside_region"}
        if not verified:
            raise GatewayError("当前位置不在目标区域内", error_code="arrival_verification_failed",
                http_status=409, details=verification)
        return {**navigation, "target_name": target.target_name, "verification": verification}
    search = _TargetSearch(platform, ctx, {**args, "query": target.target_name}, "navigate_to_named_location")
    with search.acquired():
        try:
            sample, refresh = search.refresh(frame_count=3, remember=False, source="named_arrival_verify")
            save_sample_photo(platform, sample)
            candidate = target.candidate if isinstance(target.candidate, NavigationCandidate) else None
            verification = platform.memory.verify_arrival_observation(target.target_name,
                perception_context=sample.context, current_pose=sample.pose,
                target_record=target.candidate, navigation_candidate=candidate,
                similarity_threshold=args.get("verify_similarity_threshold", .55),
                expected_map_name=search.map_name, goal_id=navigation["goal_id"])
            verification = platform.memory.record_arrival_verification(verification, map_name=search.map_name)
            writeback = search.writeback(sample, verification, candidate, navigation["goal_id"])
        except GatewayError as error:
            raise GatewayError(error.message, error_code="arrival_verification_failed", http_status=409,
                               details={"cause": error.to_payload()}) from error
        if not verification.verified:
            raise GatewayError(verification.reason or "到达核对失败", error_code="arrival_verification_failed",
                http_status=409, details=verification.model_dump(mode="json"))
        return {**navigation, "target_name": target.target_name,
                "verification": verification.model_dump(mode="json"),
                "observation_writeback": writeback, "perception_refresh": refresh}


TIMEOUT = {"type": "number", "exclusiveMinimum": 0,
           "description": "任务总时限（秒）。留空时不设任务总时限。"}
CAPABILITIES = [
    Capability("navigate_to_pose", "导航到当前地图坐标中的位姿。",
        schema({"x": {"type": "number", "description": "目标在指定坐标系中的 X 坐标（米）。"},
                "y": {"type": "number", "description": "目标在指定坐标系中的 Y 坐标（米）。"},
                "z": {"type": "number", "description": "目标高度（米）。留空时三维导航取当前位姿高度，二维导航取 0。"},
                "yaw_rad": {"type": "number", "description": "目标偏航角（弧度）。留空时到达无需对准朝向。"},
                "frame_id": {"type": "string", "description": "目标位姿的坐标系标识。留空时使用当前地图坐标系。"},
                "tolerance_position_m": {"type": "number", "exclusiveMinimum": 0, "default": 0.15,
                                         "description": "到达允许的位置误差（米）。留空时为 0.15 米。"},
                "tolerance_yaw_rad": {"type": "number", "exclusiveMinimum": 0, "default": 0.3,
                                      "description": "指定朝向时允许的偏航误差（弧度）。留空时为 0.3 弧度。"},
                "allow_reverse": {"type": "boolean", "description": "是否允许倒车。留空时沿用导航配置。"},
                "timeout_sec": TIMEOUT}, ("x", "y")),
        "task", _navigate_to_pose_task, needs=("nav_stack", "geometry"), motion=True),
    Capability("navigate_to_place", "通过开放街道地图地名查找并导航。",
        schema({"query_text": {"type": "string", "minLength": 1, "description": "要检索的地名或地址。"},
                "timeout_sec": TIMEOUT}, ("query_text",)),
        "task", navigate_to_place, needs=("nav_stack", "geometry"), motion=True),
    Capability("navigate_to_named_location", "导航到记忆中的命名地点或区域，可在到达后核对。",
        schema({"target_name": {"type": "string", "description": "要前往的记忆地点或语义区域名称。"},
                "camera_id": {"type": "string", "description": "到达复核使用的相机标识。留空时由感知服务选择相机。"},
                "verify_on_arrival": {"type": "boolean", "description": "到达后是否核对：语义区域按机器人是否在区域内核对，其它目标拍照核对。留空时进行核对。"},
                "verify_similarity_threshold": {"type": "number", "minimum": 0, "maximum": 1,
                                                "description": "拍照核对通过所需的最低相似度（0～1），语义区域目标不用。留空时为 0.55。"},
                "timeout_sec": {**TIMEOUT, "description": "任务总时限（秒）。留空时为 900 秒。"}}, ("target_name",)),
        "task", navigate_to_named_location, needs=("nav_stack", "geometry"), motion=True, timeout_sec=900),
    Capability("cancel_navigation", "取消指定目标或当前目标，不等待停稳。",
        schema({"goal_id": {"type": "string", "description": "要取消的导航目标标识。留空时取消当前目标。"}}),
        "action", cancel_navigation),
    Capability("get_navigation_state", "读取 Geometry 导航与探索状态。", schema(), "query", navigation_state),
]
