from __future__ import annotations
from dataclasses import dataclass, replace
from datetime import datetime
from collections import OrderedDict
import copy
import inspect
import math
import re
import numpy as np
from typing import Callable, Dict, Iterable, List, Optional, Tuple
from contracts.base import utc_now
from contracts.frame_semantics import frame_ids_semantically_equal
from contracts.geometry import Pose
from contracts.naming import build_anchor_id, build_instance_id
from contracts.spatial_memory import InstanceConfirmationState, InstanceSupportEvidence, InstanceDynamicState, InstanceLifecycleState, InstanceMovability, InstanceObservationWindowSample, SemanticInstance
from services.memory.inspection_pose_planner import InspectionPosePlanner
from services.memory.instance_consolidation import InstanceConsolidator, InstanceMerge
from services.memory.instance_evidence import ADMISSION_AUTOMATIC, ADMISSION_EXPLICIT, measurement_sigma_m, observation_support_points, accumulate_support_voxels, support_extent, fuse_position, update_label_votes, primary_label, cross_label_geometry_compatible, record_support_evidence, cooccurrence_evidence, cooccurrence_sources, observation_source_key, observation_window_sources, remember_coobserved_instances, instance_identity_ids, observation_source_index, historical_coobserved_ids, geometry_overlap_diagnostics, measurement_geometry_fit
from services.memory.object_extent import merge_object_extent, resolve_object_extent
from services.memory.presence import MOVED_AFTER_MISSES
from services.memory.correction_buckets import add_observation
from services.memory.map_correction import SAMPLE_SOURCE, SESSION_KEY
from services.memory.spatial_candidate_index import SpatialCandidateIndex, overlaps
from services.memory.vectorizer import TextEmbedder
from services.memory.instance_classification import classify_instance_category
from services.memory.vision_to_map_projection_service import ProjectedObservation
_UNRESOLVED_GEOMETRY = object()

@dataclass(frozen=True)
class AssociationOutcome:
    """一次实例关联输出。"""
    instance: Optional[SemanticInstance]
    created: bool
    matched_score: float

class InstanceAssociationService:
    """按空间、属性、时间连续性合并语义实例。"""
    _TRANSIENT_REIDENTIFICATION_SEC = 10 * 60.0
    _ATTRIBUTE_SIMILARITY_GATE = {InstanceMovability.STATIC: 0.18, InstanceMovability.MOVABLE: 0.22, InstanceMovability.TRANSIENT: 0.1}
    _SEGMENTATION_LOW_SIGNAL_THRESHOLD = 0.25
    _SEGMENTATION_REPROJECTION_ERROR_GATE = 2.0
    _UNCERTAIN_AFTER_SEC = {InstanceMovability.STATIC: 3 * 24 * 3600.0, InstanceMovability.MOVABLE: 2 * 3600.0, InstanceMovability.TRANSIENT: 2 * 60.0}
    _STALE_AFTER_SEC = {InstanceMovability.STATIC: 7 * 24 * 3600.0, InstanceMovability.MOVABLE: 24 * 3600.0, InstanceMovability.TRANSIENT: 15 * 60.0}
    _REMOVED_AFTER_SEC = {InstanceMovability.STATIC: 30 * 24 * 3600.0, InstanceMovability.MOVABLE: 7 * 24 * 3600.0, InstanceMovability.TRANSIENT: 24 * 3600.0}
    _OBSERVATION_WINDOW_LIMIT = 8
    _DYNAMIC_DISPLACEMENT_M = 0.8
    _DYNAMIC_SPEED_MPS = 0.2
    _QUASI_STATIC_DISPLACEMENT_M = 0.25
    _QUASI_STATIC_SPEED_MPS = 0.05
    _STATIC_CONSISTENCY_M = 0.18
    _ID_KIND_MAX_LENGTH = 24
    _TRACK_CONTINUITY_SEC = 30.0
    _SIMILARITY_CACHE_LIMIT = 512
    _EMBEDDER_CACHE_IDENTITY_FIELDS = ('model_name', 'dimension', 'model_revision', 'revision', 'version', 'cache_revision')
    _SEMANTIC_ATTRIBUTE_KEYS = ('color', 'colour', 'material', 'shape', 'category', 'object_type', 'brand', 'model', 'pattern', 'text', 'ocr_text', 'description', 'appearance_description', 'display_name_zh')

    def __init__(self, *, text_embedder: Optional[TextEmbedder], inspection_pose_planner: Optional[InspectionPosePlanner]=None, association_config=None,
                 load_text_embedder: Optional[Callable[[], Optional[TextEmbedder]]] = None) -> None:
        if association_config is None:
            from core.settings import MemoryInstanceAssociationConfig
            association_config = MemoryInstanceAssociationConfig()
        self._association_config = association_config
        self._consolidator = InstanceConsolidator(config=association_config)
        self._text_embedder = text_embedder
        self._load_text_embedder = load_text_embedder
        self._text_embedder_cache_identity = self._embedder_cache_identity(text_embedder)
        self._inspection_pose_planner = inspection_pose_planner or InspectionPosePlanner()
        self._label_similarity_cache: OrderedDict[frozenset[str], float] = OrderedDict()
        self._embedding_cache: OrderedDict[str, object] = OrderedDict()

    @property
    def association_min_support_points(self):
        return self._association_config.min_support_points

    @classmethod
    def _embedder_cache_identity(cls, text_embedder: Optional[TextEmbedder]) -> Optional[tuple]:
        """Snapshot bounded scalar declarations; unknown mutable metadata is uncacheable."""
        identity = tuple((getattr(text_embedder, field, None) if field in ('model_name', 'dimension') else inspect.getattr_static(text_embedder, field, None) for field in cls._EMBEDDER_CACHE_IDENTITY_FIELDS))
        if not all((value is None or type(value) in (str, bytes, int, float, bool) for value in identity)):
            return None
        return identity

    def set_text_embedder(self, text_embedder: Optional[TextEmbedder], *, force_refresh: bool=True) -> None:
        """Bind under the caller's association lock; explicit calls still refresh.

        Readiness checks may pass force_refresh=False to preserve unchanged caches.
        Replacement providers always invalidate, even with identical declarations.
        In-place configuration/normalization/weight changes must update the scalar
        cache_revision token or call this method with its default explicit refresh.
        Optional revision/version tokens must be stored scalar attributes; dynamic
        descriptors are unsupported and conservatively force refresh on binding.
        No inference, model I/O or arbitrary provider-state traversal happens here.
        """
        identity = self._embedder_cache_identity(text_embedder)
        if not force_refresh and self._text_embedder is text_embedder and (identity is not None) and (identity == self._text_embedder_cache_identity):
            return
        self._text_embedder = text_embedder
        self._text_embedder_cache_identity = identity
        self._label_similarity_cache.clear()
        self._embedding_cache.clear()

    def _text_embedder_for_similarity(self) -> Optional[TextEmbedder]:
        if self._text_embedder is None and self._load_text_embedder is not None:
            embedder = self._load_text_embedder()
            if embedder is not None:
                self.set_text_embedder(embedder)
        return self._text_embedder

    def _label_similarity(self, label_a: str, label_b: str) -> float:
        """计算两个标签的语义相似度，返回 [0.0, 1.0]。

        若 text_embedder 可用则用余弦相似度；否则用精确匹配 + 包含关系 fallback。
        结果缓存在实例字典中（顺序无关 key），避免重复推理。
        """
        a = label_a.strip().lower()
        b = label_b.strip().lower()
        if not a or not b:
            return 0.0
        if a == b:
            return 1.0
        cache_key: frozenset = frozenset({a, b})
        if cache_key in self._label_similarity_cache:
            self._label_similarity_cache.move_to_end(cache_key)
            return self._label_similarity_cache[cache_key]
        embedder = self._text_embedder_for_similarity()
        if embedder is not None:
            try:
                similarity = embedder.cosine_similarity(self._embed_text_cached(a), self._embed_text_cached(b))
                result = min(1.0, similarity) if math.isfinite(similarity) and similarity >= 0.75 else 0.0
            except Exception:
                return 0.0
        elif set(a.split()).issubset(b.split()) or set(b.split()).issubset(a.split()):
            result = 1.0
        else:
            result = 0.0
        self._label_similarity_cache[cache_key] = result
        if len(self._label_similarity_cache) > self._SIMILARITY_CACHE_LIMIT:
            self._label_similarity_cache.popitem(last=False)
        return result

    def _embed_text_cached(self, text: str):
        """仅缓存当前模型的有限语义文本，避免每个候选重复推理。"""
        if text in self._embedding_cache:
            self._embedding_cache.move_to_end(text)
            return self._embedding_cache[text]
        vector = self._text_embedder.embed_text(text)
        self._embedding_cache[text] = vector
        if len(self._embedding_cache) > self._SIMILARITY_CACHE_LIMIT:
            self._embedding_cache.popitem(last=False)
        return vector

    @staticmethod
    def _record_sigma(record):
        evidence = getattr(record, 'support_evidence', None)
        if evidence is not None and evidence.position_sigma_m is not None and (evidence.position_sigma_m > 0):
            return evidence.position_sigma_m
        attrs = {**record.attributes, **(getattr(record, 'metadata', None) or {})}
        return measurement_sigma_m(attrs) or 0.005

    def _accumulate_evidence(self, evidence, observation):
        points = observation_support_points(observation.attributes, frame_id=observation.pose.frame_id)
        return accumulate_support_voxels(evidence, np.empty((0, 3)) if points is None else points, frame_id=observation.pose.frame_id, voxel_size_m=self._association_config.support_voxel_size_m, max_voxels=self._association_config.support_max_voxels)

    @staticmethod
    def _label_display(current, observation, label):
        names = dict(current.metadata.get('label_display_names') or {})
        names.setdefault(current.label, current.display_name)
        names[observation.label.strip().lower()] = str(observation.attributes.get('display_name_zh') or observation.label)
        return names.get(label, label)

    def tentative_expired(self, instance, now):
        return instance.confirmation_state == InstanceConfirmationState.TENTATIVE and (now - instance.first_seen_ts).total_seconds() > self._association_config.confirmation_window_sec

    def _confirm_instance(self, instance, observation, *, admission):
        if self._is_fallback_observation(observation):
            return instance
        evidence = instance.support_evidence
        ids = list(evidence.confirmation_observation_ids)
        if instance.confirmation_state == InstanceConfirmationState.TENTATIVE and observation.source_observation_id not in ids:
            ids.append(observation.source_observation_id)
        state = instance.confirmation_state
        if admission == ADMISSION_EXPLICIT or len(ids) >= self._association_config.confirmation_min_observations:
            state = InstanceConfirmationState.CONFIRMED
        metadata = dict(instance.metadata)
        names = dict(metadata.get('label_display_names') or {})
        names[observation.label.strip().lower()] = str(observation.attributes.get('display_name_zh') or observation.label)
        metadata['label_display_names'] = names
        return instance.model_copy(update={'confirmation_state': state, 'metadata': metadata, 'support_evidence': evidence.model_copy(update={'confirmation_observation_ids': ids})})

    def _identity_anchors(self, observation, candidates, now, geometry):
        tracked = tuple((candidate for candidate in candidates if self._same_track(observation, candidate, now)))
        if tracked:
            return tracked
        label = observation.label.strip().lower()
        same_label = tuple((candidate for candidate in candidates if candidate.label.strip().lower() == label and (not self._conflicting_appearance(observation, candidate)) and (self._geometry_fit(observation, candidate, left=geometry(observation), right=geometry(candidate)) is not None)))
        source = observation_source_key(observation)
        replay = tuple((candidate for candidate in same_label if source in observation_window_sources(candidate)))
        return replay or same_label

    def _same_frame_duplicate(self, left, right):
        if not frame_ids_semantically_equal(left.pose.frame_id, right.pose.frame_id) or self._conflicting_appearance(left, right):
            return False
        if self._spatial_geometry(left) is not None and self._spatial_geometry(right) is not None:
            details = geometry_overlap_diagnostics(left, right, self._association_config)
            if details['reason'] in ('compatible', 'cross_label_size_ratio', 'cross_label_containment'):
                return details['compatible']
        return bool(left.camera_id and left.track_id and (left.track_id == right.track_id) and (left.label.strip().lower() == right.label.strip().lower()) and self._geometry_fit(left, right) is not None)

    @staticmethod
    def _observation_label_votes(observation):
        return dict(observation.attributes.get('frame_label_votes') or update_label_votes(None, observation.label, observation.score))

    def _frame_geometry(self, observation):
        extent = resolve_object_extent(observation)
        if extent is None or self._spatial_geometry(observation) is None:
            return None
        attributes = {'object_extent': extent, 'projection_method': observation.attributes.get('projection_method'), 'measurement_sigma_m': self._record_sigma(observation)}
        support = record_support_evidence(observation, self._association_config)
        if support is not None and support.voxel_keys:
            attributes['support_voxels_map'] = support.model_dump(mode='json')
        return {'pose': observation.pose.model_dump(mode='json'), 'attributes': attributes}

    def associate(self, projected_observations: Iterable[ProjectedObservation], *, existing_instances: Dict[str, SemanticInstance], map_name: Optional[str], map_asset_id: Optional[str]=None, occupancy_grid=None, cost_map=None, now: Optional[datetime]=None, admission: str=ADMISSION_AUTOMATIC) -> Tuple[Dict[str, SemanticInstance], Tuple[AssociationOutcome, ...]]:
        """admission 决定本批新建实例的准入：自动感知先待确认，显式记忆直接确认。"""
        resolved_now = now or utc_now()
        instances = {key: value for key, value in existing_instances.items() if not self.tentative_expired(value, resolved_now)}
        observations = list(projected_observations)
        outcomes = [AssociationOutcome(None, False, 0.0)] * len(observations)
        groups = {}
        for index, item in enumerate(observations):
            if (self._is_fallback_observation(item)
                    or classify_instance_category(item.label, item.attributes.get('category')) == InstanceDynamicState.DYNAMIC):
                continue
            groups.setdefault((item.source_observation_id, item.camera_id), []).append(index)

        def eligible(candidate):
            if map_name and candidate.map_name and (candidate.map_name != map_name):
                return False
            prior_asset = candidate.metadata.get('map_asset_id')
            if map_asset_id and prior_asset and (prior_asset != map_asset_id):
                return False
            return candidate.lifecycle_state != InstanceLifecycleState.REMOVED or candidate.metadata.get('lifecycle_aged') is True
        bounds_by_id = {}
        track_ids = {}
        geometry_cache = {}

        def geometry(record):
            key = id(record)
            if key not in geometry_cache:
                geometry_cache[key] = self._spatial_geometry(record)
            return geometry_cache[key]
        for instance_id, candidate in instances.items() if groups else ():
            if not eligible(candidate):
                continue
            bounds = self._spatial_bounds(candidate)
            if bounds is not None:
                bounds_by_id[instance_id] = bounds
            track = (candidate.metadata.get('last_camera_id'), candidate.metadata.get('last_track_id'))
            if all(track):
                track_ids.setdefault(track, set()).add(instance_id)
        spatial_index = SpatialCandidateIndex(bounds_by_id.items())
        changed_ids = set()
        source_instance_ids = observation_source_index(instances.values())
        for indices in groups.values():
            edges = []
            representatives = []
            duplicate_of = {}
            duplicate_groups = {}
            ordered = sorted(indices, key=lambda index: (-observations[index].score, self._observation_order(observations[index])))
            for index in ordered:
                item = observations[index]
                duplicate = next((prior for prior in representatives if all((self._same_frame_duplicate(item, observations[member]) for member in duplicate_groups[prior]))), None)
                if duplicate is None:
                    representatives.append(index)
                    duplicate_groups[index] = [index]
                else:
                    duplicate_of[index] = duplicate
                    duplicate_groups[duplicate].append(index)
            for members in duplicate_groups.values():
                votes = {}
                frame_geometries = [self._frame_geometry(observations[index]) for index in members]
                for index in members:
                    item = observations[index]
                    label = item.label.strip().lower()
                    votes[label] = max(votes.get(label, 0.0), item.score)
                for index in members:
                    item = observations[index]
                    observations[index] = replace(item, attributes={**item.attributes, 'frame_label_votes': votes, 'frame_geometries': frame_geometries})
            for index in representatives:
                item = observations[index]
                bounds = self._spatial_bounds(item)
                candidates = set(track_ids.get((item.camera_id, item.track_id), ()))
                if bounds is not None:
                    candidates.update((value for value in spatial_index.query(bounds) if value not in changed_ids))
                    candidates.update((value for value in changed_ids if value in bounds_by_id and overlaps(bounds, bounds_by_id[value])))
                eligible_candidates = tuple((instances[key] for key in candidates if eligible(instances[key]) and frame_ids_semantically_equal(item.pose.frame_id, instances[key].pose.frame_id)))
                anchors = self._identity_anchors(item, eligible_candidates, resolved_now, geometry)
                for candidate in eligible_candidates:
                    instance_id = candidate.instance_id
                    score = self._association_score(item, candidate, resolved_now, identity_anchors=anchors, observation_geometry=geometry(item), candidate_geometry=geometry(candidate))
                    if score >= 0.6:
                        edges.append((-score, candidate.first_seen_ts, instance_id, self._observation_order(item), index))
            assignments = {}
            reserved = set()
            for negative_score, _seen, instance_id, _order, index in sorted(edges):
                if index not in assignments and instance_id not in reserved:
                    assignments[index] = (instance_id, -negative_score)
                    reserved.add(instance_id)
            for index in (member for prior in representatives for member in duplicate_groups[prior]):
                item = observations[index]
                selected = assignments.get(index)
                if index in duplicate_of:
                    prior_outcome = outcomes[duplicate_of[index]]
                    selected = (prior_outcome.instance.instance_id, prior_outcome.matched_score) if prior_outcome.instance is not None else None
                if selected is not None:
                    current = instances[selected[0]]
                    peer_ids = historical_coobserved_ids(current, source_instance_ids, self._association_config)
                    if peer_ids:
                        current = remember_coobserved_instances(current, peer_ids)
                    instance = self._merge_instance(current, item, map_name=map_name, occupancy_grid=occupancy_grid, cost_map=cost_map, now=resolved_now)
                    old_track = (current.metadata.get('last_camera_id'), current.metadata.get('last_track_id'))
                    track_ids.get(old_track, set()).discard(current.instance_id)
                else:
                    instance = self._create_instance(item, map_name=map_name, occupancy_grid=occupancy_grid, cost_map=cost_map, now=resolved_now)
                instance = self._confirm_instance(instance, item, admission=admission)
                source = observation_source_key(item)
                if source is not None:
                    peer_ids = historical_coobserved_ids(instance, source_instance_ids, self._association_config)
                    if peer_ids:
                        instance = remember_coobserved_instances(instance, peer_ids)
                    source_instance_ids.setdefault(source, {})[instance.instance_id] = instance
                if map_asset_id:
                    instance.metadata['map_asset_id'] = map_asset_id
                instances[instance.instance_id] = instance
                changed_ids.add(instance.instance_id)
                bounds = self._spatial_bounds(instance)
                if bounds is not None:
                    bounds_by_id[instance.instance_id] = bounds
                else:
                    bounds_by_id.pop(instance.instance_id, None)
                track = (instance.metadata.get('last_camera_id'), instance.metadata.get('last_track_id'))
                if all(track):
                    track_ids.setdefault(track, set()).add(instance.instance_id)
                outcomes[index] = AssociationOutcome(instance=instance, created=selected is None, matched_score=selected[1] if selected is not None else 1.0)
            observed_ids = {outcomes[index].instance.instance_id for index in indices if outcomes[index].instance is not None}
            for instance_id in observed_ids:
                peers = {}
                for other in observed_ids - {instance_id}:
                    proof = cooccurrence_sources(instances[instance_id], instances[other], self._association_config)
                    if proof['sources'] or proof['known']:
                        peers[other] = proof['sources']
                if peers:
                    instances[instance_id] = remember_coobserved_instances(instances[instance_id], peers)
            for index in indices:
                outcome = outcomes[index]
                if outcome.instance is not None:
                    outcomes[index] = AssociationOutcome(instances[outcome.instance.instance_id], outcome.created, outcome.matched_score)
        for key, value in instances.items():
            if value.lifecycle_state == InstanceLifecycleState.REMOVED and value.metadata.get('lifecycle_aged') is not True:
                continue
            aged = self._mark_stale(value, now=resolved_now)
            if aged is not value and aged.lifecycle_state == InstanceLifecycleState.REMOVED:
                aged.metadata['lifecycle_aged'] = True
            instances[key] = aged
        return (instances, tuple(outcomes))

    def consolidate(self, instances: Dict[str, SemanticInstance], *, candidate_ids: Optional[Iterable[str]]=None) -> Tuple[Dict[str, SemanticInstance], Tuple[InstanceMerge, ...]]:
        """合并指向同一物体的实例；调用方须持有关联计算锁，结果由 MemoryService 持久化。"""
        merges = self._consolidator.find_merges(instances, candidate_ids=candidate_ids)
        if not merges:
            return (instances, ())
        return (self._consolidator.apply(instances, merges), merges)

    @staticmethod
    def _observation_order(item):
        return (float(item.pose.position.x), float(item.pose.position.y), float(item.pose.position.z), item.label, item.track_id or '')

    def _same_track(self, observation, candidate, now):
        age_sec = max(0.0, (now - candidate.last_seen_ts).total_seconds())
        return bool(observation.track_id and observation.track_id == candidate.metadata.get('last_track_id') and observation.camera_id and (observation.camera_id == candidate.metadata.get('last_camera_id')) and (age_sec <= self._TRACK_CONTINUITY_SEC))

    @staticmethod
    def _spatial_geometry(record):
        """地图坐标、尺寸范围与位置一倍标准差；不再以尺寸比例冒充误差。"""
        pose = record.pose
        metadata = record.attributes if isinstance(record, ProjectedObservation) else record.metadata
        if metadata.get('pending_localization') or metadata.get('observation_only') or metadata.get('projection_method') in (None, '', 'current_pose_fallback'):
            return None
        center = tuple((float(getattr(pose.position, axis)) for axis in 'xyz'))
        if not all((math.isfinite(value) for value in center)):
            return None
        extent = resolve_object_extent(record)
        if extent is None:
            return (center, (0.0, 0.0, 0.0), InstanceAssociationService._record_sigma(record))
        if not frame_ids_semantically_equal(extent['frame_id'], pose.frame_id):
            return None
        center = tuple((center[index] + extent['center_offset_m'][axis] for index, axis in enumerate('xyz')))
        q = extent['orientation']
        x, y, z, w = (q[axis] for axis in 'xyzw')
        rotation = ((1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)), (2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)), (2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)))
        sizes = tuple((extent['size_m'][axis] for axis in 'xyz'))
        world_sizes = tuple((sum((abs(rotation[row][col]) * sizes[col] for col in range(3))) for row in range(3)))
        return (center, world_sizes, InstanceAssociationService._record_sigma(record))

    def _spatial_bounds(self, record):
        metadata = record.attributes if isinstance(record, ProjectedObservation) else record.metadata
        if metadata.get('pending_localization') or metadata.get('observation_only') or metadata.get('projection_method') in (None, '', 'current_pose_fallback'):
            return None
        extent = metadata.get('object_extent')
        pose = record.pose
        if isinstance(extent, dict) and extent.get('frame_id') == pose.frame_id:
            try:
                size, offset, q = (extent['size_m'], extent['center_offset_m'], extent['orientation'])
                sx, sy, sz = (size['x'], size['y'], size['z'])
                ox, oy, oz = (offset['x'], offset['y'], offset['z'])
                qx, qy, qz, qw = (q['x'], q['y'], q['z'], q['w'])
                values = (sx, sy, sz, ox, oy, oz, qx, qy, qz, qw)
                source = extent.get('source')
                if all((type(v) in (float, int) and math.isfinite(v) for v in values)) and max(sx, sy, sz) > 0 and (min(sx, sy, sz) >= 0) and (source == 'observed_points' or (source == 'detection3d' and min(sx, sy, sz) > 0)) and math.isfinite(qx * qx + qy * qy + qz * qz + qw * qw) and (qx * qx + qy * qy + qz * qz + qw * qw >= 1e-24):
                    center = (pose.position.x + ox, pose.position.y + oy, pose.position.z + oz)
                    radius = 0.5 * math.sqrt(sx * sx + sy * sy + sz * sz) + self._association_config.uncertainty_gate_sigma * self._record_sigma(record)
                    if all((math.isfinite(v) for v in center)) and math.isfinite(radius):
                        return (tuple((v - radius for v in center)), tuple((v + radius for v in center)))
            except (KeyError, TypeError):
                pass
        geometry = self._spatial_geometry(record)
        if geometry is None:
            return None
        center, sizes, tolerance = geometry
        return (tuple((center[i] - sizes[i] * 0.5 - self._association_config.uncertainty_gate_sigma * tolerance for i in range(3))), tuple((center[i] + sizes[i] * 0.5 + self._association_config.uncertainty_gate_sigma * tolerance for i in range(3))))

    def _geometry_fit(self, observation, candidate, *, left=_UNRESOLVED_GEOMETRY, right=_UNRESOLVED_GEOMETRY):
        if left is _UNRESOLVED_GEOMETRY:
            left = self._spatial_geometry(observation)
        if right is _UNRESOLVED_GEOMETRY:
            right = self._spatial_geometry(candidate)
        return measurement_geometry_fit(left, right, self._association_config.uncertainty_gate_sigma)

    @staticmethod
    def _conflicting_appearance(observation, candidate):
        for keys in (('color', 'colour'), ('brand',), ('model',), ('text', 'ocr_text')):
            left = next((str(observation.attributes[key]).strip().lower() for key in keys if observation.attributes.get(key)), '')
            right = next((str(candidate.attributes[key]).strip().lower() for key in keys if candidate.attributes.get(key)), '')
            if left and right and (left != right):
                return True
        return False

    def _association_score(self, observation, candidate, now, *, observation_geometry=_UNRESOLVED_GEOMETRY, candidate_geometry=_UNRESOLVED_GEOMETRY, identity_anchors=()) -> float:
        if not frame_ids_semantically_equal(observation.pose.frame_id, candidate.pose.frame_id):
            return 0.0
        if not math.isfinite(self._distance(observation.pose, candidate.pose)):
            return 0.0
        candidate_ids = instance_identity_ids(candidate)
        if not any((candidate_ids & instance_identity_ids(anchor) for anchor in identity_anchors)):
            if any((cooccurrence_evidence(anchor, candidate, self._association_config) is not None for anchor in identity_anchors)):
                return 0.0
        same_track = self._same_track(observation, candidate, now)
        geometry_fit = self._geometry_fit(observation, candidate, left=observation_geometry, right=candidate_geometry)
        if not same_track and geometry_fit is None:
            return 0.0
        age_sec = max(0.0, (now - candidate.last_seen_ts).total_seconds())
        max_time_gap_sec = self._TRANSIENT_REIDENTIFICATION_SEC
        if candidate.movability == InstanceMovability.TRANSIENT and age_sec > max_time_gap_sec:
            return 0.0
        label_score = self._label_similarity(observation.label, candidate.label)
        if self._conflicting_appearance(observation, candidate):
            return 0.0
        if observation.label.strip().lower() != candidate.label.strip().lower():
            return 0.8 + 0.2 * (geometry_fit or 0.0) if cross_label_geometry_compatible(observation, candidate, self._association_config) else 0.0
        attribute_score = self._attribute_similarity(observation, candidate)
        if attribute_score < self._ATTRIBUTE_SIMILARITY_GATE[candidate.movability]:
            return 0.0
        spatial_score = geometry_fit if geometry_fit is not None else 0.0
        return min(1.0, 0.42 * label_score + 0.3 * spatial_score + 0.18 * attribute_score + 0.1 + (0.15 if same_track else 0.0))

    def _summarize_segmentation_metadata(self, metadata: Dict[str, object]) -> Dict[str, object]:
        segmentation_score = self._coerce_optional_float(metadata.get('segmentation_score'))
        predicted_iou = self._coerce_optional_float(metadata.get('predicted_iou'))
        segmentation_quality_score = self._coerce_optional_float(metadata.get('segmentation_quality_score'), predicted_iou)
        stability_score = self._coerce_optional_float(metadata.get('stability_score'))
        depth_coverage = self._coerce_optional_float(metadata.get('depth_coverage'))
        map_projection_coverage = self._coerce_optional_float(metadata.get('map_projection_coverage'))
        reprojection_error = self._coerce_optional_float(metadata.get('reprojection_error'))
        segmentation_support_point_count = self._parse_support_point_count(metadata.get('segmentation_support_point_count'))
        occlusion_flags = self._coerce_flags(metadata.get('segmentation_occlusion_flags') if metadata.get('segmentation_occlusion_flags') is not None else metadata.get('occlusion_flags'))
        truncation_flags = self._coerce_flags(metadata.get('segmentation_truncation_flags') if metadata.get('segmentation_truncation_flags') is not None else metadata.get('truncation_flags'))
        projection_degradation_reason = str(metadata.get('projection_degradation_reason') or '').strip()
        geometry_projection_status = str(metadata.get('geometry_projection_status') or '').strip()
        segmentation_projection_status = str(metadata.get('segmentation_projection_status') or '').strip()
        has_structured_segmentation = self._coerce_bool(metadata.get('has_structured_segmentation')) or any((value is not None for value in (segmentation_score, segmentation_quality_score, stability_score))) or bool(occlusion_flags or truncation_flags or metadata.get('segmentation_bbox_xyxy') or metadata.get('mask_polygon_px') or metadata.get('segmentation_polygon_px') or metadata.get('mask_center_px') or metadata.get('segmentation_source') or (segmentation_support_point_count is not None and segmentation_support_point_count > 0))
        risk_factors: List[str] = []
        if segmentation_support_point_count is not None and segmentation_support_point_count <= 0:
            risk_factors.append('segmentation_support_points_missing')
        for key, value in (('segmentation_score_below_threshold', segmentation_score), ('predicted_iou_below_threshold', segmentation_quality_score), ('stability_score_below_threshold', stability_score), ('coverage_below_threshold', self._coerce_optional_float(metadata.get('coverage'))), ('depth_coverage_below_threshold', depth_coverage), ('map_projection_coverage_below_threshold', map_projection_coverage)):
            if value is not None and value < self._SEGMENTATION_LOW_SIGNAL_THRESHOLD:
                risk_factors.append(key)
        if reprojection_error is not None and reprojection_error > self._SEGMENTATION_REPROJECTION_ERROR_GATE:
            risk_factors.append('reprojection_error_above_threshold')
        if occlusion_flags:
            risk_factors.append('segmentation_occluded')
        if truncation_flags:
            risk_factors.append('segmentation_truncated')
        degraded_text = ' '.join([projection_degradation_reason, geometry_projection_status, segmentation_projection_status]).lower()
        if any((token in degraded_text for token in ('fallback', 'failed', 'no_depth', 'degraded'))):
            risk_factors.append('segmentation_projection_degraded')
        unique_risks: List[str] = []
        for item in risk_factors:
            if item not in unique_risks:
                unique_risks.append(item)
        if not has_structured_segmentation:
            unique_risks = []
        quality_values = [value for value in (segmentation_score, segmentation_quality_score, stability_score, depth_coverage, map_projection_coverage) if value is not None]
        if not has_structured_segmentation:
            segmentation_quality = 'unknown'
        elif unique_risks:
            segmentation_quality = 'low'
        elif quality_values and min(quality_values) >= 0.65:
            segmentation_quality = 'high'
        elif has_structured_segmentation:
            segmentation_quality = 'medium'
        else:
            segmentation_quality = 'unknown'
        return {'has_structured_segmentation': has_structured_segmentation, 'segmentation_score': segmentation_score, 'predicted_iou': predicted_iou, 'segmentation_quality_score': segmentation_quality_score, 'stability_score': stability_score, 'depth_coverage': depth_coverage, 'map_projection_coverage': map_projection_coverage, 'reprojection_error': reprojection_error, 'segmentation_support_point_count': int(segmentation_support_point_count or 0), 'segmentation_occlusion_flags': occlusion_flags, 'segmentation_truncation_flags': truncation_flags, 'segmentation_risk_factors': unique_risks, 'segmentation_quality_reason': unique_risks[0] if unique_risks else '', 'segmentation_quality': segmentation_quality, 'segmentation_review_required': segmentation_quality == 'low'}

    def _coerce_flags(self, value: object) -> List[str]:
        if value is None or isinstance(value, bool):
            return []
        if isinstance(value, (list, tuple, set)):
            return [str(item).strip() for item in value if str(item or '').strip()]
        normalized = str(value).strip()
        if not normalized:
            return []
        return [item.strip() for item in normalized.split(',') if item.strip()]

    def _coerce_bool(self, value: object) -> bool:
        if isinstance(value, bool):
            return value
        normalized = str(value or '').strip().lower()
        if normalized == 'true':
            return True
        if normalized == 'false':
            return False
        return False

    def _merge_instance(self, current: SemanticInstance, observation: ProjectedObservation, *, map_name: Optional[str], occupancy_grid, cost_map, now: datetime) -> SemanticInstance:
        repeated = self._observation_already_seen(current, observation)
        prior_sample = next((sample for sample in current.observation_window if sample.metadata.get('source_observation_id') == observation.source_observation_id and sample.metadata.get('camera_id', '') == (observation.camera_id or '')), None)
        replaces_reliable = prior_sample is not None and self._sample_projection_reliable(prior_sample)
        updated_count = current.observation_count + (0 if repeated else 1)
        reliable_pose_count = int(current.metadata.get('position_observation_count') or current.observation_count)
        sigma = self._record_sigma(observation)
        prior_geometry = record_support_evidence(current, self._association_config)
        evidence = current.support_evidence or InstanceSupportEvidence(frame_id=current.pose.frame_id, voxel_keys=prior_geometry.voxel_keys if prior_geometry is not None else [], voxel_size_m=self._association_config.support_voxel_size_m, position_weight=reliable_pose_count / self._record_sigma(current) ** 2, position_sigma_m=self._record_sigma(current), label_votes={current.label: current.confidence * current.observation_count})
        if not self._instance_pose_is_reliable(current):
            reliable_pose_count = 0
            evidence = evidence.model_copy(update={'position_weight': 0.0, 'position_sigma_m': None, 'voxel_keys': []})
        weight = evidence.position_weight
        original_pose = current.pose
        if replaces_reliable:
            prior_sigma = prior_sample.metadata.get('measurement_sigma_m') or self._record_sigma(current)
            prior_weight = 1 / max(1e-12, float(prior_sigma) ** 2)
            remaining = max(0.0, weight - prior_weight)
            if remaining > 1e-09:
                original_pose = current.pose.model_copy(update={'position': current.pose.position.model_copy(update={axis: (getattr(current.pose.position, axis) * weight - getattr(prior_sample.pose.position, axis) * prior_weight) / remaining for axis in 'xyz'})})
            weight = remaining
        if repeated and (not replaces_reliable):
            blended_pose, position_weight, position_sigma = (current.pose, evidence.position_weight, evidence.position_sigma_m)
        else:
            blended_pose, position_weight, position_sigma = fuse_position(original_pose, weight, observation.pose, sigma)
        votes = dict(evidence.label_votes)
        if replaces_reliable:
            old_votes = prior_sample.metadata.get('frame_label_votes') or {prior_sample.metadata.get('label', current.label): prior_sample.confidence}
            for old_label, score in old_votes.items():
                votes[old_label] = max(0.0, votes.get(old_label, 0.0) - score)
        if not repeated or replaces_reliable:
            for voted_label, score in self._observation_label_votes(observation).items():
                votes = update_label_votes(votes, voted_label, score)
        evidence = self._accumulate_evidence(evidence, observation)
        evidence = evidence.model_copy(update={'position_weight': position_weight, 'position_sigma_m': position_sigma, 'label_votes': votes})
        label = primary_label(votes, current.label)
        visual_labels = self._merge_strings(current.visual_labels, observation.visual_labels)
        semantic_labels = self._merge_strings(current.semantic_labels, [*observation.semantic_labels, current.label, observation.label])
        artifact_ids = self._merge_strings(current.artifact_ids, observation.source_artifact_ids)
        supporting_event_ids = self._merge_strings(current.supporting_observation_event_ids, ())
        observation_window = self._build_observation_window(current.observation_window, observation, now=now, map_name=map_name or current.map_name, deduplicate_source=repeated)
        movability = self._infer_movability(label, observation.attributes)
        dynamic_state, dynamic_metadata = self._classify_dynamic_state(
            label=label, observation_window=observation_window, attributes=observation.attributes)
        if dynamic_state == InstanceDynamicState.UNKNOWN and current.dynamic_state == InstanceDynamicState.STATIC and (self._geometry_fit(observation, current) is not None):
            dynamic_state = current.dynamic_state
            dynamic_metadata.update(dynamic_state=dynamic_state.value, dynamic_state_reason='retained_static_evidence')
        if dynamic_state in {InstanceDynamicState.DYNAMIC, InstanceDynamicState.QUASI_STATIC}:
            blended_pose = observation.pose
            evidence = self._accumulate_evidence(evidence if repeated else evidence.model_copy(update={'voxel_keys': []}), observation)
            evidence = evidence.model_copy(update={'position_weight': 1 / sigma ** 2, 'position_sigma_m': sigma})
        metadata = self._build_instance_metadata(
            observation, movability=movability, current_metadata=current.metadata,
            previous_attributes=current.attributes)
        metadata['position_observation_count'] = reliable_pose_count + (0 if replaces_reliable else 1)
        extent = merge_object_extent(current, observation, pose=blended_pose, support_evidence=evidence)
        if extent is not None:
            metadata['object_extent'] = extent
        metadata.pop('lifecycle_aged', None)
        metadata.pop('pending_localization', None)
        miss = metadata.get('visible_miss')
        if miss and not repeated and (observation.pose.session_id != miss['session_id']
                or (observation.pose.source_timestamp_ns or 0) > miss['source_timestamp_ns']):
            metadata.pop('visible_miss')
        metadata.update(dynamic_metadata)
        updates = {'label': label, 'display_name': self._label_display(current, observation, label), 'support_evidence': evidence, 'pose': blended_pose, 'map_name': map_name or current.map_name, 'topo_node_id': observation.topo_node_id or current.topo_node_id, 'semantic_region_id': observation.semantic_region_id or current.semantic_region_id, 'confidence': max(float(current.confidence), float(observation.score)), 'observation_count': updated_count, 'last_seen_ts': current.last_seen_ts if repeated else now, 'artifact_ids': artifact_ids, 'semantic_labels': semantic_labels, 'visual_labels': visual_labels, 'vision_tags': self._merge_strings(current.vision_tags, observation.semantic_labels), 'movability': movability, 'dynamic_state': dynamic_state, 'observation_window': observation_window, 'lifecycle_state': InstanceLifecycleState.ACTIVE, 'metadata': metadata, 'attributes': self._observer_attributes(observation, previous=current.attributes), 'supporting_observation_event_ids': supporting_event_ids}
        isolated_updates = {key: copy.deepcopy(value) for key, value in updates.items()}
        merged = current.model_copy(update=isolated_updates)
        if observation.pose.session_id:
            dynamic = dynamic_state in {InstanceDynamicState.DYNAMIC, InstanceDynamicState.QUASI_STATIC}
            merged.correction_buckets = add_observation(current, observation, sigma, self._association_config,
                position=dynamic or not repeated or replaces_reliable,
                removed=(prior_sample.pose, prior_weight) if replaces_reliable else None,
                reset_position=dynamic or not self._instance_pose_is_reliable(current),
                reset_voxels=(dynamic and not repeated) or not self._instance_pose_is_reliable(current))
            merged.metadata[SESSION_KEY] = max(current.metadata.get(SESSION_KEY, 0), observation.pose.session_id)
        merged.inspection_poses = copy.deepcopy(self._inspection_pose_planner.plan_for_target(
            target_pose=merged.pose, observer_body_pose=self._positive_observer_pose(observation),
            occupancy_grid=occupancy_grid, cost_map=cost_map, existing_poses=current.inspection_poses,
            target_clearance=self._inspection_pose_planner.object_clearance(merged)))
        return merged

    def _create_instance(self, observation: ProjectedObservation, *, map_name: Optional[str], occupancy_grid, cost_map, now: datetime) -> SemanticInstance:
        id_kind = self._id_kind_from_label(observation.label)
        anchor_id = build_anchor_id(id_kind, timestamp=now)
        instance_id = build_instance_id(id_kind, timestamp=now)
        movability = self._infer_movability(observation.label, observation.attributes)
        observation_window = self._build_observation_window((), observation, now=now, map_name=map_name)
        dynamic_state, dynamic_metadata = self._classify_dynamic_state(label=observation.label, observation_window=observation_window, attributes=observation.attributes)
        metadata = self._build_instance_metadata(observation, movability=movability)
        extent = merge_object_extent(None, observation)
        if extent is not None:
            metadata['object_extent'] = extent
        metadata['position_observation_count'] = 1
        metadata.update(dynamic_metadata)
        evidence = self._accumulate_evidence(None, observation)
        sigma = self._record_sigma(observation)
        evidence = evidence.model_copy(update={'position_weight': 1 / sigma ** 2, 'position_sigma_m': sigma, 'label_votes': self._observation_label_votes(observation)})
        if extent is None or extent['source'] != 'detection3d':
            extent = support_extent(evidence, pose=observation.pose) or extent
            if extent is not None:
                metadata['object_extent'] = extent
        instance = SemanticInstance(support_evidence=evidence, confirmation_state=InstanceConfirmationState.TENTATIVE, instance_id=instance_id, anchor_id=anchor_id, label=observation.label.strip().lower(), display_name=str(observation.attributes.get('display_name_zh') or observation.label), pose=observation.pose, map_name=map_name, topo_node_id=observation.topo_node_id, semantic_region_id=observation.semantic_region_id, instance_type=observation.instance_type, movability=movability, dynamic_state=dynamic_state, observation_window=observation_window, confidence=float(observation.score), observation_count=1, first_seen_ts=now, last_seen_ts=now, artifact_ids=list(observation.source_artifact_ids), semantic_labels=list(observation.semantic_labels), visual_labels=list(observation.visual_labels), vision_tags=list(observation.semantic_labels), inspection_poses=[], attributes=self._observer_attributes(observation), metadata=metadata)
        instance.inspection_poses = copy.deepcopy(self._inspection_pose_planner.plan_for_target(
            target_pose=instance.pose, observer_body_pose=self._positive_observer_pose(observation),
            occupancy_grid=occupancy_grid, cost_map=cost_map,
            target_clearance=self._inspection_pose_planner.object_clearance(instance)))
        if observation.pose.session_id:
            instance.correction_buckets = add_observation(None, observation, sigma, self._association_config)
            instance.metadata[SESSION_KEY] = observation.pose.session_id
        return instance

    @classmethod
    def _positive_observer_pose(cls, observation):
        if cls._is_fallback_observation(observation) or not observation.attributes.get('support_point_count'):
            return None
        return observation.observer_body_pose

    @classmethod
    def _observer_attributes(cls, observation, *, previous=None):
        attributes = {**(previous or {}), **{key: value for key, value in observation.attributes.items()
                                           if key != 'observer_body_pose'}}
        observer = cls._positive_observer_pose(observation)
        if observer is not None:
            attributes['observer_body_pose'] = observer.model_dump(mode='json')
        return attributes

    @classmethod
    def _id_kind_from_label(cls, label: str) -> str:
        """把外部视觉标签转换成内部 ID 可用的 kind 片段。"""
        normalized = re.sub('[^0-9a-z]+', '_', str(label or '').strip().lower())
        normalized = re.sub('_+', '_', normalized).strip('_')
        if not normalized:
            return 'object'
        if not normalized[0].isalpha():
            normalized = 'object_%s' % normalized
        normalized = normalized[:cls._ID_KIND_MAX_LENGTH].rstrip('_')
        return normalized or 'object'

    def _build_instance_metadata(self, observation: ProjectedObservation, *, movability: InstanceMovability, current_metadata: Optional[Dict[str, object]]=None, previous_attributes=None) -> Dict[str, object]:
        previous_metadata = current_metadata or {}
        backend = str(observation.attributes.get('backend') or observation.attributes.get('backend_type') or previous_metadata.get('backend') or previous_metadata.get('backend_type') or 'memory_service.semantic_instance')
        backend_type = str(observation.attributes.get('backend_type') or observation.attributes.get('backend') or previous_metadata.get('backend_type') or previous_metadata.get('backend') or 'memory_service.semantic_instance')
        projection_method = str(observation.attributes.get('projection_method') or previous_metadata.get('projection_method') or '')
        projection_confidence = observation.attributes.get('projection_confidence')
        if projection_confidence is None:
            projection_confidence = previous_metadata.get('projection_confidence')
        support_point_count = self._coerce_support_point_count(observation.attributes.get('support_point_count'), previous_metadata.get('support_point_count'))
        segmentation_score = self._coerce_optional_float(observation.attributes.get('segmentation_score'), previous_metadata.get('segmentation_score'))
        predicted_iou = self._coerce_optional_float(observation.attributes.get('predicted_iou'), previous_metadata.get('predicted_iou'))
        stability_score = self._coerce_optional_float(observation.attributes.get('stability_score'), previous_metadata.get('stability_score'))
        segmentation_quality_score = self._coerce_optional_float(observation.attributes.get('segmentation_quality_score'), previous_metadata.get('segmentation_quality_score'))
        if segmentation_quality_score is None:
            segmentation_quality_score = predicted_iou
        if segmentation_quality_score is None:
            segmentation_quality_score = stability_score
        segmentation_support_point_count = self._coerce_support_point_count(observation.attributes.get('segmentation_support_point_count'), previous_metadata.get('segmentation_support_point_count'))
        coverage = self._coerce_optional_float(observation.attributes.get('coverage'), previous_metadata.get('coverage'))
        depth_coverage = self._coerce_optional_float(observation.attributes.get('depth_coverage'), previous_metadata.get('depth_coverage'))
        map_projection_coverage = self._coerce_optional_float(observation.attributes.get('map_projection_coverage'), previous_metadata.get('map_projection_coverage'))
        reprojection_error = self._coerce_optional_float(observation.attributes.get('reprojection_error'), previous_metadata.get('reprojection_error'))

        def raw_metadata_value(key: str) -> object:
            value = observation.attributes.get(key)
            if value is not None:
                return value
            return previous_metadata.get(key)

        def string_metadata_value(key: str) -> str:
            value = observation.attributes.get(key)
            if value is None or str(value).strip() == '':
                value = previous_metadata.get(key)
            return str(value or '')
        projection_degradation_reason = str(observation.attributes.get('projection_degradation_reason') if 'projection_degradation_reason' in observation.attributes else previous_metadata.get('projection_degradation_reason') or '')
        geometry_projection_method = string_metadata_value('geometry_projection_method')
        geometry_projection_status = string_metadata_value('geometry_projection_status')
        segmentation_projection_status = string_metadata_value('segmentation_projection_status')
        support_points_2d = raw_metadata_value('support_points_2d')
        support_points_3d = raw_metadata_value('support_points_3d')
        support_points_map = raw_metadata_value('support_points_map')
        centroid_map = raw_metadata_value('centroid_map')
        bbox_3d_map = raw_metadata_value('bbox_3d_map')
        object_3d_bbox = raw_metadata_value('object_3d_bbox')
        segmentation_bbox_xyxy = raw_metadata_value('segmentation_bbox_xyxy')
        centroid_uv = raw_metadata_value('centroid_uv') or raw_metadata_value('mask_center_px')
        mask_center_px = raw_metadata_value('mask_center_px') or raw_metadata_value('centroid_uv')
        segmentation_area_ratio = self._coerce_optional_float(observation.attributes.get('segmentation_area_ratio'), observation.attributes.get('area_ratio'))
        if segmentation_area_ratio is None:
            segmentation_area_ratio = self._coerce_optional_float(previous_metadata.get('segmentation_area_ratio'), previous_metadata.get('area_ratio'))
        segmentation_occlusion_flags = raw_metadata_value('segmentation_occlusion_flags') or raw_metadata_value('occlusion_flags')
        segmentation_truncation_flags = raw_metadata_value('segmentation_truncation_flags') or raw_metadata_value('truncation_flags')
        has_structured_segmentation = bool(self._coerce_bool(observation.attributes.get('has_structured_segmentation')) or self._coerce_bool(previous_metadata.get('has_structured_segmentation')) or segmentation_bbox_xyxy or centroid_uv or segmentation_occlusion_flags or segmentation_truncation_flags)
        navigation_attributes = {**(previous_attributes or {}), **observation.attributes}
        navigable = navigation_attributes.get('navigable')
        non_navigable_reason = str(navigation_attributes.get('non_navigable_reason') or '')
        metadata = {**previous_metadata, 'last_track_id': observation.track_id or '', 'last_camera_id': observation.camera_id or '', 'last_source_observation_id': observation.source_observation_id, 'last_observation_label': observation.label.strip().lower(), 'last_observation_projection_method': str(observation.attributes.get('projection_method') or ''), 'last_observation_projection_confidence': observation.attributes.get('projection_confidence'), 'association_policy': movability.value, 'uncertain_after_sec': self._UNCERTAIN_AFTER_SEC[movability], 'stale_after_sec': self._STALE_AFTER_SEC[movability], 'removed_after_sec': self._REMOVED_AFTER_SEC[movability], 'projection_method': projection_method, 'projection_confidence': projection_confidence, 'pose_quality_level': observation.attributes.get('pose_quality_level', observation.pose_quality_level), 'observation_only': False, 'support_point_count': support_point_count, 'coverage': coverage, 'depth_coverage': depth_coverage, 'map_projection_coverage': map_projection_coverage, 'reprojection_error': reprojection_error, 'projection_degradation_reason': projection_degradation_reason, 'geometry_projection_method': geometry_projection_method, 'geometry_projection_status': geometry_projection_status, 'segmentation_projection_status': segmentation_projection_status, 'support_points_2d': support_points_2d, 'support_points_3d': support_points_3d, 'support_points_map': support_points_map, 'centroid_map': centroid_map, 'bbox_3d_map': bbox_3d_map, 'object_3d_bbox': object_3d_bbox, 'segmentation_bbox_xyxy': segmentation_bbox_xyxy, 'centroid_uv': centroid_uv, 'mask_center_px': mask_center_px, 'segmentation_area_ratio': segmentation_area_ratio, 'segmentation_occlusion_flags': self._coerce_flags(segmentation_occlusion_flags), 'segmentation_truncation_flags': self._coerce_flags(segmentation_truncation_flags), 'has_structured_segmentation': has_structured_segmentation, 'segmentation_score': segmentation_score, 'predicted_iou': predicted_iou, 'segmentation_quality_score': segmentation_quality_score, 'stability_score': stability_score, 'segmentation_support_point_count': segmentation_support_point_count, 'navigable': navigable, 'non_navigable_reason': non_navigable_reason, 'backend': backend, 'backend_type': backend_type}
        if SAMPLE_SOURCE in observation.attributes:
            metadata[SAMPLE_SOURCE] = observation.attributes[SAMPLE_SOURCE]
        metadata.update(self._summarize_segmentation_metadata(metadata))
        return metadata

    @staticmethod
    def _observation_already_seen(current, observation):
        return any((sample.metadata.get('source_observation_id') == observation.source_observation_id and sample.metadata.get('camera_id', '') == (observation.camera_id or '') for sample in current.observation_window)) or (current.metadata.get('last_source_observation_id') == observation.source_observation_id and current.metadata.get('last_camera_id', '') == (observation.camera_id or ''))

    def _build_observation_window(self, current_window: Iterable[InstanceObservationWindowSample], observation: ProjectedObservation, *, now: datetime, map_name: Optional[str]=None, deduplicate_source: bool=False) -> List[InstanceObservationWindowSample]:
        window = [item for item in current_window if isinstance(item, InstanceObservationWindowSample)]
        for prior in window if deduplicate_source else ():
            if prior.metadata.get('source_observation_id') == observation.source_observation_id and prior.metadata.get('camera_id', '') == (observation.camera_id or ''):
                now = prior.timestamp
        window = [item for item in window if not (deduplicate_source and item.metadata.get('source_observation_id') == observation.source_observation_id and (item.metadata.get('camera_id', '') == (observation.camera_id or '')))]
        projection_method = str(observation.attributes.get('projection_method') or '')
        frame_geometry = observation.attributes.get('frame_geometries', [self._frame_geometry(observation)])
        window.append(InstanceObservationWindowSample(timestamp=now, pose=observation.pose, bbox_xyxy=self._observation_bbox_xyxy(observation.attributes), confidence=float(observation.score), track_id=observation.track_id, metadata={'map_name': map_name, 'camera_id': observation.camera_id or '', 'source_observation_id': observation.source_observation_id, 'projection_method': projection_method, 'projection_reliable': True, 'measurement_sigma_m': measurement_sigma_m(observation.attributes), 'label': observation.label.strip().lower(), 'frame_label_votes': self._observation_label_votes(observation), 'frame_geometry': frame_geometry}))
        latest = window[-1]
        reliable = [item for item in window[:-1] if self._sample_projection_reliable(item)]
        selected = reliable[-(self._OBSERVATION_WINDOW_LIMIT - 1):] + [latest]
        selected_ids = {id(item) for item in selected}
        remaining = self._OBSERVATION_WINDOW_LIMIT - len(selected)
        if remaining:
            recent = [item for item in window[:-1] if id(item) not in selected_ids]
            selected.extend(recent[-remaining:])
        return sorted(selected, key=lambda item: item.timestamp)

    def _observation_bbox_xyxy(self, attributes: Dict[str, object]) -> List[float]:
        for key in ('bbox_xyxy', 'segmentation_bbox_xyxy', 'bbox', '2d_bbox'):
            value = attributes.get(key)
            if isinstance(value, (list, tuple)) and len(value) >= 4:
                try:
                    return [float(item) for item in value[:4]]
                except (TypeError, ValueError):
                    return []
            if isinstance(value, dict):
                keys = ('left', 'top', 'right', 'bottom')
                if all((item in value for item in keys)):
                    try:
                        return [float(value[item]) for item in keys]
                    except (TypeError, ValueError):
                        return []
        return []

    def _classify_dynamic_state(self, *, label: str, observation_window: List[InstanceObservationWindowSample], attributes: Dict[str, object]) -> Tuple[InstanceDynamicState, Dict[str, object]]:
        explicit_state = self._explicit_dynamic_state(attributes)
        metrics = self._dynamic_window_metrics(observation_window)
        class_prior = classify_instance_category(label, attributes.get('category'))
        if explicit_state is not None:
            state = explicit_state
            reason = 'explicit_dynamic_state'
        elif class_prior == InstanceDynamicState.DYNAMIC:
            state = InstanceDynamicState.DYNAMIC
            reason = 'dynamic_class_prior'
        elif metrics['observation_count'] >= 2 and (metrics['max_displacement_m'] >= self._DYNAMIC_DISPLACEMENT_M or metrics['estimated_speed_mps'] >= self._DYNAMIC_SPEED_MPS):
            state = InstanceDynamicState.DYNAMIC
            reason = 'short_window_motion'
        elif metrics['observation_count'] >= 2 and (metrics['max_displacement_m'] >= self._QUASI_STATIC_DISPLACEMENT_M or metrics['estimated_speed_mps'] >= self._QUASI_STATIC_SPEED_MPS):
            state = InstanceDynamicState.QUASI_STATIC
            reason = 'short_window_quasi_static_motion'
        elif class_prior == InstanceDynamicState.QUASI_STATIC:
            state = InstanceDynamicState.QUASI_STATIC
            reason = 'quasi_static_class_prior'
        elif class_prior == InstanceDynamicState.STATIC and metrics['max_displacement_m'] <= self._STATIC_CONSISTENCY_M:
            state = InstanceDynamicState.STATIC
            reason = 'static_class_prior'
        elif metrics['observation_count'] >= 3 and metrics['max_displacement_m'] <= self._STATIC_CONSISTENCY_M:
            state = InstanceDynamicState.STATIC
            reason = 'multi_observation_consistency'
        else:
            state = InstanceDynamicState.UNKNOWN
            reason = 'insufficient_motion_evidence'
        return (state, {'dynamic_state': state.value, 'dynamic_state_reason': reason, 'dynamic_observation_count': metrics['observation_count'], 'dynamic_window_duration_sec': metrics['duration_sec'], 'dynamic_window_displacement_m': metrics['max_displacement_m'], 'dynamic_window_speed_mps': metrics['estimated_speed_mps'], 'dynamic_track_ids': metrics['track_ids'], 'observation_window': [item.model_dump(mode='json') for item in observation_window]})

    def _explicit_dynamic_state(self, attributes: Dict[str, object]) -> Optional[InstanceDynamicState]:
        value = str(attributes.get('dynamic_state') or attributes.get('motion_state') or attributes.get('object_motion_state') or '').strip().lower()
        mapping = {'static': InstanceDynamicState.STATIC, 'dynamic': InstanceDynamicState.DYNAMIC, 'moving': InstanceDynamicState.DYNAMIC, 'quasi_static': InstanceDynamicState.QUASI_STATIC, 'quasi-static': InstanceDynamicState.QUASI_STATIC, 'unknown': InstanceDynamicState.UNKNOWN}
        return mapping.get(value)

    def _dynamic_window_metrics(self, observation_window: List[InstanceObservationWindowSample]) -> Dict[str, object]:
        reliable = [item for item in observation_window if self._sample_projection_reliable(item)]
        if reliable:
            reference = observation_window[-1]
            scope = {key: next((item.metadata[key] for item in reversed(observation_window) if item.metadata.get(key) is not None), None) for key in ('map_name',)}
            reliable = [item for item in reliable if frame_ids_semantically_equal(item.pose.frame_id, reference.pose.frame_id) and all((item.metadata[key] == scope[key] for key in ('map_name',)))]
        duration_sec = 0.0
        max_displacement = 0.0
        if len(reliable) >= 2:
            first, last = (reliable[0], reliable[-1])
            duration_sec = max(0.0, (last.timestamp - first.timestamp).total_seconds())
            for item in reliable:
                max_displacement = max(max_displacement, self._distance(first.pose, item.pose), self._distance(last.pose, item.pose))
        speed = max_displacement / duration_sec if duration_sec > 0.0 else 0.0
        track_ids: List[str] = []
        for item in observation_window:
            if item.track_id and item.track_id not in track_ids:
                track_ids.append(item.track_id)
        return {'observation_count': len(reliable), 'duration_sec': round(duration_sec, 6), 'max_displacement_m': round(float(max_displacement), 6), 'estimated_speed_mps': round(float(speed), 6), 'track_ids': track_ids}

    @staticmethod
    def _sample_projection_reliable(sample: InstanceObservationWindowSample) -> bool:
        """观测窗口样本坐标是否可信(非 current_pose_fallback)。"""
        metadata = sample.metadata or {}
        if metadata.get('projection_method') == 'current_pose_fallback':
            return False
        if not all((math.isfinite(v) for v in (sample.pose.position.x, sample.pose.position.y, sample.pose.position.z))):
            return False
        return bool(metadata['projection_reliable'])

    def _coerce_optional_float(self, raw_value: object, fallback_value: object=None) -> Optional[float]:
        for value in (raw_value, fallback_value):
            if value is None or isinstance(value, bool):
                continue
            try:
                return float(value)
            except (TypeError, ValueError):
                continue
        return None

    def _coerce_support_point_count(self, raw_value: object, fallback_value: object) -> int:
        parsed_raw = self._parse_support_point_count(raw_value)
        if parsed_raw is not None:
            return parsed_raw
        parsed_fallback = self._parse_support_point_count(fallback_value)
        if parsed_fallback is not None:
            return parsed_fallback
        return 0

    def _parse_support_point_count(self, value: object) -> Optional[int]:
        if value is None or isinstance(value, bool):
            return None
        if isinstance(value, int):
            return value if value >= 0 else None
        if isinstance(value, float):
            if value < 0 or not value.is_integer():
                return None
            return int(value)
        normalized = str(value).strip()
        if not normalized:
            return None
        try:
            parsed = float(normalized)
        except ValueError:
            return None
        if parsed < 0 or not parsed.is_integer():
            return None
        return int(parsed)

    def _lifecycle_values(self, instance: SemanticInstance, *, now: datetime) -> Tuple[InstanceLifecycleState, float, float, float]:
        """只计算老化状态与本次阈值；展示读取不必复制整个实例。"""
        age_sec = max(0.0, (now - instance.last_seen_ts).total_seconds())
        lifecycle_state = InstanceLifecycleState.ACTIVE
        removed_after_sec = self._REMOVED_AFTER_SEC.get(instance.movability, 7 * 24 * 3600.0)
        stale_after_sec = self._STALE_AFTER_SEC.get(instance.movability, 24 * 3600.0)
        uncertain_after_sec = self._UNCERTAIN_AFTER_SEC.get(instance.movability, 3600.0)
        if age_sec >= removed_after_sec:
            lifecycle_state = InstanceLifecycleState.REMOVED
        elif age_sec >= stale_after_sec:
            lifecycle_state = InstanceLifecycleState.STALE
        elif age_sec >= uncertain_after_sec:
            lifecycle_state = InstanceLifecycleState.UNCERTAIN
        if lifecycle_state == InstanceLifecycleState.ACTIVE and (
            instance.metadata.get('pending_localization') is True
            or instance.metadata.get('visible_miss', {}).get('count', 0) >= MOVED_AFTER_MISSES
            or (instance.confirmation_state == InstanceConfirmationState.CONFIRMED
                and instance.metadata.get('dynamic_window_displacement_m', 0.0) >= self._QUASI_STATIC_DISPLACEMENT_M)
        ):
            lifecycle_state = InstanceLifecycleState.UNCERTAIN
        return (lifecycle_state, uncertain_after_sec, stale_after_sec, removed_after_sec)

    def _mark_stale(self, instance: SemanticInstance, *, now: datetime) -> SemanticInstance:
        lifecycle_state, uncertain_after_sec, stale_after_sec, removed_after_sec = self._lifecycle_values(instance, now=now)
        if lifecycle_state == instance.lifecycle_state:
            return instance
        return instance.model_copy(update={'lifecycle_state': lifecycle_state, 'metadata': {**dict(instance.metadata), 'association_policy': instance.movability.value, 'uncertain_after_sec': uncertain_after_sec, 'stale_after_sec': stale_after_sec, 'removed_after_sec': removed_after_sec}}, deep=True)

    def _infer_movability(self, label: str, attributes: Dict[str, object]) -> InstanceMovability:
        class_prior = classify_instance_category(label, attributes.get('category'))
        if class_prior == InstanceDynamicState.STATIC:
            return InstanceMovability.STATIC
        if class_prior == InstanceDynamicState.DYNAMIC:
            return InstanceMovability.TRANSIENT
        return InstanceMovability.MOVABLE

    def _attribute_similarity(self, observation: ProjectedObservation, candidate: SemanticInstance) -> float:
        left_text = self._semantic_attribute_text(observation.label, observation.semantic_labels, observation.attributes)
        right_text = self._semantic_attribute_text(candidate.label, candidate.semantic_labels, candidate.attributes)
        if not left_text or not right_text:
            return 0.0
        if left_text == right_text:
            return 1.0
        embedder = self._text_embedder_for_similarity()
        if embedder is not None:
            try:
                similarity = embedder.cosine_similarity(self._embed_text_cached(left_text), self._embed_text_cached(right_text))
                return max(0.0, min(1.0, similarity)) if math.isfinite(similarity) else 0.0
            except Exception:
                pass
        left_tokens, right_tokens = (set(left_text.split()), set(right_text.split()))
        return len(left_tokens & right_tokens) / float(len(left_tokens | right_tokens))

    def _semantic_attribute_text(self, label: str, semantic_labels: Iterable[str], attributes: Dict[str, object]) -> str:
        """点云、坐标和处理状态不属于物体语义，避免数值噪声及大载荷进入向量推理。"""
        parts = [label.strip().lower(), *sorted({str(item).strip().lower() for item in semantic_labels})]
        for key in self._SEMANTIC_ATTRIBUTE_KEYS:
            value = attributes.get(key)
            if isinstance(value, (str, int, float)) and str(value).strip():
                parts.append(f'{key}:{str(value).strip().lower()[:160]}')
        return ' '.join(parts).strip()

    @staticmethod
    def _is_fallback_observation(observation: ProjectedObservation) -> bool:
        """该观测是否为 current_pose_fallback(坐标=机器人位姿，不可信)。"""
        method = str(observation.attributes.get('projection_method') or '')
        reason = str(observation.attributes.get('projection_degradation_reason') or '')
        return method == 'current_pose_fallback' or reason == 'current_pose_fallback_no_geometry'

    @staticmethod
    def _instance_pose_is_reliable(instance: SemanticInstance) -> bool:
        """既有实例坐标是否来自可信投影(非 fallback / 非待定位)。"""
        metadata = instance.metadata or {}
        if metadata.get('pending_localization') is True:
            return False
        method = str(metadata.get('projection_method') or '')
        return method != '' and method != 'current_pose_fallback'

    def _blend_pose(self, left: Pose, right: Pose, *, weight: float) -> Pose:
        clamped_weight = max(0.0, min(1.0, float(weight)))
        return Pose(frame_id=right.frame_id, position=left.position.model_copy(update={'x': clamped_weight * float(left.position.x) + (1.0 - clamped_weight) * float(right.position.x), 'y': clamped_weight * float(left.position.y) + (1.0 - clamped_weight) * float(right.position.y), 'z': clamped_weight * float(left.position.z) + (1.0 - clamped_weight) * float(right.position.z)}), orientation=right.orientation)

    def _distance(self, left: Pose, right: Pose) -> float:
        delta_x = float(left.position.x) - float(right.position.x)
        delta_y = float(left.position.y) - float(right.position.y)
        delta_z = float(left.position.z) - float(right.position.z)
        return float((delta_x * delta_x + delta_y * delta_y + delta_z * delta_z) ** 0.5)

    def _merge_strings(self, left: Iterable[str], right: Iterable[str]) -> List[str]:
        result: List[str] = []
        for item in list(left) + list(right):
            normalized = str(item or '').strip()
            if normalized and normalized not in result:
                result.append(normalized)
        return result
