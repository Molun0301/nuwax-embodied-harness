"""按实例的公制外廓增删物品间的支撑与邻近边。"""

from dataclasses import dataclass

import cv2
import numpy as np

from contracts.geometry import Quaternion
from contracts.spatial_memory import (
    InstanceConfirmationState,
    InstanceLifecycleState,
    SemanticGraphRelation,
    SemanticGraphRelationKind,
)
from services.localization.frame_tree_ops import _pose_rotation_matrix
from services.memory.object_extent import object_extent_payload, resolve_object_extent
from services.memory.presence import MOVED_AFTER_MISSES
from services.memory.spatial_candidate_index import SpatialCandidateIndex

# 校准布景重建外廓的两端高度误差、最近侧邻与最近非侧邻的距离中点。
CONTACT_M = 0.02
NEAR_M = 0.62
ON = SemanticGraphRelationKind.ON_TOP_OF
NEAR = SemanticGraphRelationKind.NEARBY


def geometry_key(record):
    """相同几何的重复正观察无需重写关系，来源帧号与关联计数不参与比较。"""
    if (
        record is None
        or record.confirmation_state == InstanceConfirmationState.TENTATIVE
        or record.lifecycle_state in (InstanceLifecycleState.STALE, InstanceLifecycleState.REMOVED)
        or record.metadata.get("visible_miss", {}).get("count", 0) >= MOVED_AFTER_MISSES
        or record.metadata.get("observation_only")
        or record.metadata.get("pending_localization")
    ):
        return None
    extent = resolve_object_extent(record)
    if extent is None:
        return None
    return (
        record.pose.frame_id,
        record.pose.position,
        extent["size_m"],
        extent["center_offset_m"],
        extent["orientation"],
    )


@dataclass
class Shape:
    frame: str
    center: tuple
    footprint: np.ndarray
    bounds: tuple
    half_size: np.ndarray
    rotation: np.ndarray

    def top_at(self, xy):
        """在上方物体正下方与有向盒求交，倾斜盒最高的角点可能在另一侧。"""
        dx, dy = xy[0] - self.center[0], xy[1] - self.center[1]
        local_offset = dx * self.rotation[0] + dy * self.rotation[1]
        vertical = self.rotation[2]
        slopes = vertical != 0
        upper = (np.copysign(self.half_size[slopes], vertical[slopes]) - local_offset[slopes]) / vertical[slopes]
        return self.center[2] + upper.min()


def shape(record):
    extent = object_extent_payload(record)
    if extent is None:
        return None
    center = tuple(extent["center"][k] for k in "xyz")
    polygon = np.array([(p["x"], p["y"]) for p in extent["footprint_xy"]], dtype=np.float32)
    if len(polygon) < 3:
        return None
    x0, y0 = polygon.min(axis=0)
    x1, y1 = polygon.max(axis=0)
    top = extent["top_z_m"]
    return Shape(
        extent["frame_id"],
        center,
        polygon,
        ((x0, y0, 2 * center[2] - top), (x1, y1, top)),
        np.array([extent["size_m"][axis] for axis in "xyz"]) / 2,
        _pose_rotation_matrix(Quaternion(**extent["orientation"])),
    )


def relation(left, right):
    if left.frame != right.frame:
        return None
    for upper, lower in ((left, right), (right, left)):
        if (
            upper.center[2] > lower.center[2]
            and upper.bounds[0][2] <= lower.bounds[1][2] + CONTACT_M
            and cv2.pointPolygonTest(lower.footprint, upper.center[:2], False) >= 0
            and abs(upper.bounds[0][2] - lower.top_at(upper.center[:2])) <= CONTACT_M
        ):
            return ON, upper is left
    if left.bounds[0][2] >= right.bounds[1][2] or right.bounds[0][2] >= left.bounds[1][2]:
        return None
    area, _ = cv2.intersectConvexConvex(left.footprint, right.footprint)
    if area > 0:
        # 点云外廓可能部分重叠。完全包住对方时无法从几何断言并排。
        contained = any(
            all(cv2.pointPolygonTest(b.footprint, (float(x), float(y)), False) >= 0 for x, y in a.footprint)
            for a, b in ((left, right), (right, left))
        )
        return None if contained else (NEAR, True)
    for a, b in ((left, right), (right, left)):
        for x, y in a.footprint:
            if cv2.pointPolygonTest(b.footprint, (float(x), float(y)), True) >= -NEAR_M:
                return NEAR, True
    return None


def sync_object_relations(store, instance_view, dirty, build_relation_id):
    """几何边以端点为准，每对邻近只保存一行；写边不必重写两件物品。"""
    if not dirty:
        return
    old = {
        (SemanticGraphRelationKind(kind), src, dst): rid
        for kind, src, dst, rid in store.connection.execute(
            "SELECT relation_kind,source_node_id,target_node_id,id FROM semantic_graph_relations "
            "WHERE relation_kind IN ('on_top_of','nearby') AND source_node_kind='object_instance' "
            "AND target_node_kind='object_instance'"
        )
        if src in dirty or dst in dirty
    }
    objects = {}
    for iid, record in instance_view.items():
        if record.map_name == store.name and geometry_key(record) is not None:
            value = shape(record)
            if value is not None:
                objects[iid] = value
    index = SpatialCandidateIndex((iid, value.bounds) for iid, value in objects.items())
    new = set()
    for iid in dirty.intersection(objects):
        first = objects[iid]
        lo, hi = first.bounds
        bounds = (
            (lo[0] - NEAR_M, lo[1] - NEAR_M, lo[2] - CONTACT_M),
            (hi[0] + NEAR_M, hi[1] + NEAR_M, hi[2] + CONTACT_M),
        )
        for peer in index.query(bounds):
            if iid == peer or (peer in dirty and peer < iid):
                continue
            result = relation(first, objects[peer])
            if result is None:
                continue
            kind, forward = result
            src, dst = (iid, peer) if forward else (peer, iid)
            if kind == NEAR:
                src, dst = sorted((iid, peer))
            new.add((kind, src, dst))

    for key in old.keys() - new:
        store.delete("relation", old[key])
    node_kind = "object_instance"
    for kind, src, dst in sorted(new - old.keys()):
        evidence = [instance_view[i].last_observation_event_id for i in (src, dst)]
        store.put(
            "relation",
            SemanticGraphRelation(
                relation_id=build_relation_id(kind, node_kind, src, node_kind, dst),
                relation_kind=kind,
                source_node_kind=node_kind,
                source_node_id=src,
                target_node_kind=node_kind,
                target_node_id=dst,
                map_name=store.name,
                evidence_observation_event_ids=[e for e in evidence if e],
                metadata={"source": "object_geometry"},
            ),
        )


def attach_item_relations(snapshot, items):
    """一批结果只遍历一次快照；双向展示复用同一条持久关系。"""
    related = {item["instance_id"]: [] for item in items if "instance_id" in item}
    if not related:
        return
    peers = snapshot.model_map("instance")
    for edge in snapshot.model_map("relation").values():
        if (
            edge.relation_kind not in (ON, NEAR)
            or edge.source_node_kind != "object_instance"
            or edge.target_node_kind != "object_instance"
        ):
            continue
        src, dst = edge.source_node_id, edge.target_node_id
        endpoints = (
            (src, dst, edge.relation_kind.value),
            (dst, src, "supports" if edge.relation_kind == ON else "nearby"),
        )
        for owner, other, kind in endpoints:
            if owner in related and other in peers:
                peer = peers[other]
                related[owner].append(
                    {"kind": kind, "target_id": other, "target_name": peer.display_name or peer.label}
                )
    for item in items:
        if "instance_id" in item:
            item["relations"] = sorted(related[item["instance_id"]], key=lambda e: (e["kind"], e["target_id"]))
