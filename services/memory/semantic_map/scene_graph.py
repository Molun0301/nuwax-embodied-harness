"""空间语义图与有界索引，复用原持久记录；不拥有运动执行。"""
from __future__ import annotations

import threading
import uuid
from collections import Counter, defaultdict
from dataclasses import dataclass, field, replace
from datetime import datetime
from typing import Any, Dict, List, Optional

from contracts.base import utc_now
from contracts.scene_graph import SceneGraphEdge, SceneGraphNode, SceneGraphSnapshot
from core.errors import GatewayError
from services.memory.semantic_map.scene_graph_geometry import build_scene_graph_geometry
from services.memory.semantic_map.scene_mapping_state import same_scope
from services.memory.semantic_map.scene_revisions import binding_value
from services.memory.semantic_map.scene_routes import plan_region_routes

_LIMITATIONS = ["规划路长来自查询时的导航地图。实际行进时会根据新障碍重新规划。",
                "连接口和单格接触记录分区边界，经过的区域沿全局规划折线读取。"]


@dataclass
class SceneGraphIndex:
    snapshot: SceneGraphSnapshot
    geometry: Any
    nodes: Dict[str, SceneGraphNode]
    adjacency: Dict[str, List[SceneGraphEdge]]
    search_text: Dict[str, str]
    valid_until: Optional[float] = None
    routes: Dict = field(default_factory=dict)
    planning_source: Optional[Dict] = None
    route_origin: Optional[str] = None
    current_region: Optional[str] = None


class SceneGraphService:
    """按需构建一个当前图；几何缓存与标签变化分离，不增加后台线程。"""

    def __init__(self, *, memory_service, max_cells, segmenter):
        self.memory = memory_service
        self._segmenter = segmenter
        self.max_cells = max_cells
        self._lock = threading.RLock()
        self._geometry_key = None
        self._geometry = None
        self._index_key = None
        self._index = None
        self._graph_epoch = uuid.uuid4().hex
        self._publication_sequence = 0
        self._library_name = None
        self._unsubscribe = self.memory.geometry.subscribe(self._geometry_changed)

    def _geometry_changed(self, state):
        with self._lock:
            self.memory.clear_scene_partition(state.map_name)
            if state.map_name != self._library_name:
                self._geometry = self._index = None
                self._geometry_key = self._index_key = None

    def close(self):
        if self._unsubscribe is not None:
            self._unsubscribe()
            self._unsubscribe = None
        with self._lock:
            self._geometry = self._index = None
            self._geometry_key = self._index_key = None

    def apply_segmentation(self, segmenter, max_cells):
        with self._lock:
            self._segmenter = segmenter
            self.max_cells = max_cells
            self._geometry = self._index = None
            self._geometry_key = self._index_key = None

    def _capture(self):
        with self._lock:
            if self._index is not None and self._within_deadline(self._index.valid_until):
                capture = self.memory.capture_scene_partition(segmenter=self._segmenter)
                if self._source_key(capture) == self._index_key:
                    capture["valid_until"] = self._index.valid_until
                    self._assert_capture(capture)
                    return capture, self._index

            # 未命中时用同一次完整捕获的记录和分区构图，查询期间仍检查分区和到期时刻。
            capture = self.memory.capture_scene_graph_state(segmenter=self._segmenter)
            binding = capture["binding"]
            self._library_name = capture["library_name"]
            spaces = self._regions(capture)
            from services.memory.semantic_map.scene_revisions import graph_geometry_value
            geometry_key = (binding_value(binding), tuple(graph_geometry_value(space) for space in spaces))
            geometry = self._geometry
            if geometry is None or geometry_key != self._geometry_key:
                geometry = build_scene_graph_geometry(capture["grid"], spaces, max_cells=self.max_cells)
            sequence = self._publication_sequence + 1
            revision = f"graph_v3_{self._graph_epoch}_{sequence}"
            index = self._build(capture, spaces, geometry, graph_revision=revision)
            self._assert_capture(capture)
            self._geometry, self._geometry_key = geometry, geometry_key
            self._index, self._index_key = index, self._source_key(capture)
            self._publication_sequence = sequence
            return capture, index

    @staticmethod
    def _source_key(capture):
        records = capture["memory_snapshot"].records
        return (binding_value(capture["binding"]), tuple(space.scene_space_id for space in capture["spaces"]),
                *(records[kind] for kind in ("scene_space", "memory", "instance")))

    @staticmethod
    def _regions(capture):
        active = (space for space in capture["spaces"]
                  if same_scope(space.metadata.get("map_binding", {}), capture["binding"])
                  and space.review_status.value not in ("stale", "rejected"))
        return sorted(active, key=lambda space: space.scene_space_id)

    def navigation_regions(self):
        """按图中编号提供当前分区，按名导航无需构建物品、连接口或查询路线。"""
        capture = self.memory.capture_scene_partition(segmenter=self._segmenter)
        return self._regions(capture)

    @staticmethod
    def _within_deadline(valid_until):
        return valid_until is None or utc_now().timestamp() < valid_until

    def _assert_capture(self, capture):
        self.memory.assert_scene_graph_capture(capture)
        if not self._within_deadline(capture.get("valid_until")):
            raise GatewayError("物品状态在图查询期间已过期，请重新读取。", error_code="scene_graph_changed", http_status=409)

    @staticmethod
    def _public_identity(index):
        snapshot = index.snapshot
        return {"schema_version": snapshot.schema_version,
                "graph_epoch": snapshot.graph_epoch,
                "map_binding": snapshot.map_binding, "graph_revision": snapshot.graph_revision}

    @staticmethod
    def _same_source(row, binding):
        return row.get("map_name") == binding["map_name"]

    def _build(self, capture, spaces, geometry, *, graph_revision):
        binding = capture["binding"]
        nodes, edges = {}, []

        def edge(kind, source, target, evidence, directed=False):
            edges.append(SceneGraphEdge(edge_id="edge_" + uuid.uuid4().hex,
                         kind=kind, source=source, target=target, directed=directed, evidence=evidence))

        for ordinal, space in enumerate(spaces, 1):
            boundary = space.boundary.model_dump(mode="json")
            boundary["metadata"].pop("room_geometry", None)
            nodes[space.scene_space_id] = SceneGraphNode(node_id=space.scene_space_id, kind="region",
                record_id=space.scene_space_id, name=space.primary_label or f"区域 {ordinal}",
                position=space.boundary.centroid.position, aliases=space.human_aliases,
                properties={"display_code": f"R{ordinal}", "boundary": boundary,
                            "review_status": space.review_status.value,
                            "scene_revision": space.metadata.get("scene_revision"),
                            "has_label": bool(space.primary_label),
                            "category": space.metadata.get("category"), "label_source": space.metadata.get("label_source"),
                            "candidate_labels": [candidate.model_dump(mode="json") for candidate in space.candidate_labels],
                            "geometry_source": "current_free_cell_region"})
        for ordinal, passage in enumerate(geometry.passages, 1):
            identifier = passage["node_id"]
            title = "单格接触" if passage["geometry_status"] == "single_cell_contact" else "连接口"
            nodes[identifier] = SceneGraphNode(node_id=identifier, kind="passage", name=f"{title} {ordinal}",
                                              position=passage["position"], properties={**passage, "display_code": f"P{ordinal}"})
            for region_id in passage["region_ids"]:
                edge("boundary_contact", region_id, identifier, {"source": "shared_free_cell_edges",
                     "geometry_status": passage["geometry_status"], "navigation_state": "unchecked"})

        evidence_counts = defaultdict(int)
        omitted_observations = 0
        for entry in capture["entries"]:
            row = {**entry.metadata, "map_name": entry.map_name}
            if not self._same_source(row, binding) or entry.pose is None or entry.pose.frame_id != binding["frame_id"]:
                continue
            try:
                observed_at = datetime.fromisoformat(str(entry.metadata.get("frame_timestamp", "")).replace("Z", "+00:00"))
                if observed_at.tzinfo is None or abs((entry.pose.timestamp - observed_at).total_seconds()) > 1:
                    continue
            except (TypeError, ValueError):
                continue
            region_id = geometry.region_at(entry.pose.position.model_dump())
            if region_id is None:
                continue
            if evidence_counts[region_id] >= 6:
                omitted_observations += 1
                continue
            evidence_counts[region_id] += 1
            identifier = "observation_" + entry.memory_id
            nodes[identifier] = SceneGraphNode(node_id=identifier, kind="observation", record_id=entry.memory_id,
                name=entry.title or "区域观察", position=entry.pose.position, artifact_ids=entry.artifact_ids,
                properties={"observer_pose": entry.pose.model_dump(mode="json"),
                            "observed_at": entry.metadata.get("frame_timestamp"), "camera_id": entry.metadata.get("camera_id"),
                            "summary": entry.perception_headline or entry.summary,
                            "source_observation_id": entry.observation_id, "region_id": region_id,
                            "position_kind": "observer_position"})
            nodes[region_id].artifact_ids = list(dict.fromkeys([*nodes[region_id].artifact_ids, *entry.artifact_ids]))
            edge("observed_from", identifier, region_id, {"source": "recorded_observer_pose", "memory_id": entry.memory_id}, True)

        omitted_objects, object_ordinal = 0, 0
        for row in capture["instances"]:
            if not self._same_source(row, binding):
                omitted_objects += 1
                continue
            position_valid = (not row["is_fallback"] and not row["observation_only"]
                              and row["frame_id"] == binding["frame_id"]
                              and row["lifecycle_state"] in ("active", "uncertain"))
            position = row["pose"] if position_valid else None
            region_id = geometry.region_at(position) if position else None
            identifier = row["instance_id"]
            object_ordinal += 1
            nodes[identifier] = SceneGraphNode(node_id=identifier, kind="object", record_id=identifier,
                name=row["display_name"], position=position, aliases=row["aliases"], artifact_ids=row["artifact_ids"],
                properties={"region_id": region_id, "display_code": f"O{object_ordinal}",
                            "label": row["label"], "lifecycle_state": row["lifecycle_state"],
                            "dynamic_state": row["dynamic_state"], "last_seen_ts": row["last_seen_ts"],
                            "projection_method": row["projection_method"], "observation_count": row["observation_count"],
                            "position_status": "map_object_position" if position_valid else "unverified_or_stale",
                            "approach_pose": row["approach_pose"], "attributes": row["attributes"]})
            if region_id:
                edge("contains", region_id, identifier, {"source": "object_position_in_region",
                     "projection_method": row["projection_method"], "last_seen_ts": row["last_seen_ts"]}, True)

        ordered_nodes = sorted(nodes.values(), key=lambda node: (node.kind, node.node_id))
        edges.sort(key=lambda item: item.edge_id)
        assigned_cells = int((geometry.labels != 0).sum())
        coverage = {"region_count": len(spaces),
                    "excluded_region_count": capture.get("space_total", len(capture["spaces"])) - len(spaces),
                    "passage_count": len(geometry.passages), "object_count": sum(node.kind == "object" for node in ordered_nodes),
                    "observation_count": sum(node.kind == "observation" for node in ordered_nodes),
                    "omitted_observation_count": omitted_observations,
                    "omitted_object_source_count": omitted_objects,
                    "object_records_total": capture["instance_total"], "object_records_truncated": capture["instance_truncated"],
                    "observation_records_limit": 2000, "observations_per_region_limit": 6,
                    "observation_records_total": capture["entry_total"],
                    "observation_records_truncated": capture["entry_total"] > len(capture["entries"]),
                    "known_free_cells": geometry.known_free_cells, "assigned_free_cells": assigned_cells,
                    "geometry_connectivity_complete": assigned_cells == geometry.known_free_cells}
        graph = SceneGraphSnapshot(schema_version=3, graph_epoch=self._graph_epoch,
                                   map_binding=binding, graph_revision=graph_revision, nodes=ordered_nodes,
                                   edges=edges, coverage=coverage, limitations=_LIMITATIONS)
        adjacency = defaultdict(list)
        for relation in edges:
            adjacency[relation.source].append(relation)
            adjacency[relation.target].append(relation)
        search = {node.node_id: " ".join([node.name, *node.aliases, str(node.properties.get("summary", "")),
                  str(node.properties.get("category", "")), str(node.properties.get("display_code", ""))]).casefold()
                  for node in ordered_nodes}
        # 区域检索同时索引已确认归属物品的名称，支持按设施寻找空间。
        for relation in edges:
            if relation.kind == "contains":
                search[relation.source] += " " + search[relation.target]
        return SceneGraphIndex(graph, geometry, nodes, adjacency, search, capture.get("valid_until"))

    def _with_routes(self, capture, index):
        routes, source, origin, current = plan_region_routes(self.memory, capture, index)
        edges = list(index.snapshot.edges)
        adjacency = defaultdict(list, {key: list(rows) for key, rows in index.adjacency.items()})
        for (a, b), route in routes.items():
            if route["reachable"]:
                edge = SceneGraphEdge(edge_id=f"route_{a}_{b}", kind="planned_route", source=a, target=b,
                    directed=True, evidence=route)
                edges.append(edge)
                adjacency[a].append(edge)
                adjacency[b].append(edge)
        checked = bool(routes) and all(route["navigation_checked"] for route in routes.values())
        snapshot = index.snapshot.model_copy(update={"edges": edges, "navigation_checked": checked})
        return replace(index, snapshot=snapshot, adjacency=adjacency, routes=routes, planning_source=source,
                       route_origin=origin, current_region=current)

    @staticmethod
    def _check_revision(index, expected):
        if expected and expected != index.snapshot.graph_revision:
            raise GatewayError("关系图已更新，请重新选择节点或路径。", error_code="scene_graph_revision_conflict", http_status=409)

    @staticmethod
    def _public_node(node, *, include_geometry=False):
        row = node.model_dump(mode="json")
        if not include_geometry and "boundary" in row["properties"]:
            boundary = row["properties"].pop("boundary")
            row["properties"]["bounds"] = {key: boundary.get(key) for key in ("min_corner", "max_corner", "area_m2")}
        return row

    def overview(self, *, include_image=False):
        """用关系图已有的分区编号与连接口生成简短的地图说明。"""
        state = self.memory.geometry.snapshot()
        if state is None or not state.map_name or self.memory.geometry.latest_map() is None:
            name = state.map_name if state else ""
            return {"map_name": name, "summary": f"{name or '当前'}暂无可读的占据地图。",
                    "rooms": [], "current_room": None, "room_count": 0, "truncated": False}
        capture, index = self._capture()
        index = self._with_routes(capture, index)
        nodes = index.nodes
        regions = [node for node in nodes.values() if node.kind == "region"]
        counts = defaultdict(Counter)
        for node in nodes.values():
            if node.kind == "object":
                counts[node.properties["region_id"]][node.properties["label"]] += 1
        current = index.current_region
        current_code = nodes[current].properties["display_code"] if current else None
        map_name = capture["library_name"]
        status = {"mapping": "建图中", "exploring": "探索中", "localized": "已定位",
                  "loaded": "已加载"}.get(state.phase.value, state.phase.value)
        lines = [f"地图 {map_name[:50]}（{status}），共 {len(regions)} 个区域、"
                 f"{index.snapshot.coverage['object_count']} 件物品。当前区域 {current_code or '未知'}。"]
        origin = index.route_origin
        if origin:
            lines.append(f"规划起点 {nodes[origin].properties['display_code']}（{'当前机位' if current else '区域导航点'}）。")
        rooms = []
        for node in sorted(regions, key=lambda n: n.node_id != current):
            code = node.properties["display_code"]
            route = index.routes.get((origin, node.node_id))
            connections = [{"to": nodes[edge.target].properties["display_code"],
                            "path_length_m": edge.evidence["path_length_m"]}
                           for edge in index.adjacency[node.node_id] if edge.kind == "planned_route"
                           and edge.source == node.node_id and edge.evidence["region_ids"] == [edge.source, edge.target]]
            exits = [row["to"] for row in connections]
            objects = counts[node.node_id].most_common(4)
            area = node.properties["boundary"]["area_m2"]
            label = node.name[:28]
            parts = [code, label]
            if area is not None:
                parts.append(f"约 {area:.0f} 平方米")
            if objects:
                parts.append("物品 " + "、".join(f"{key[:24]}×{n}" for key, n in objects))
            if route:
                if route["reachable"]:
                    via = "→".join(nodes[key].properties["display_code"] for key in route["region_ids"])
                    arrival = "（可到区内）" if route["arrival"] == "region" else ""
                    parts.append(f"{via} {route['path_length_m']:.2f} 米{arrival}")
                else:
                    parts.append(("不可达：" if route["navigation_checked"] else "未能规划：") + route["reason"][:70])
            if connections and node.node_id == origin:
                parts.append("通往 " + "、".join(f"{row['to']} {row['path_length_m']:.2f} 米" for row in connections[:8]))
            line = "　".join(parts)
            if sum(len(text) + 1 for text in lines) + len(line) > 675:
                break
            lines.append(line)
            rooms.append({"id": node.record_id, "code": code, "name": label, "area_m2": area,
                          "objects": dict(objects), "exits": exits[:8], "exit_count": len(exits),
                          "connections": connections[:8], "route": ({k: v for k, v in route.items() if k != "path"}
                                                                  if route else None)})
        if len(rooms) < len(regions):
            lines.append(f"另有 {len(regions) - len(rooms)} 个区域。")
        result = {"map_name": map_name, "summary": "\n".join(lines), "current_room": current_code,
                  "rooms": rooms, "room_count": len(regions), "truncated": len(rooms) < len(regions),
                  "graph_revision": index.snapshot.graph_revision, "navigation_checked": index.snapshot.navigation_checked,
                  "planning_source": index.planning_source, "route_origin_id": origin}
        if include_image:
            result["artifact"] = self._image(capture, index, node_id=None, width=1280)["artifact"]
        self._assert_capture(capture)
        return result

    def resolve_regions(self, selector):
        """采用场景图的当前名称、人工别名、区域标识和图上编号。"""
        capture, index = self._capture()
        name = str(selector).strip().casefold()
        code = f"r{name}" if name.isdecimal() else name
        selected = {node.record_id for node in index.nodes.values() if node.kind == "region"
            and (name in {value.casefold() for value in (node.node_id, node.name, *node.aliases)}
                 or code == node.properties["display_code"].casefold())}
        regions = tuple(space for space in capture["spaces"] if space.scene_space_id in selected)
        self._assert_capture(capture)
        if not regions:
            raise GatewayError(f"未找到场景空间：{selector}", error_code="scene_space_not_found", http_status=404)
        return regions

    def query(self, *, query: str = "", node_id: Optional[str] = None, hops: int = 1,
              kinds: Optional[List[str]] = None, limit: int = 100, expected_graph_revision: Optional[str] = None):
        if not isinstance(limit, int) or isinstance(limit, bool) or not 1 <= limit <= 500 or not 0 <= hops <= 4 or len(query) > 200:
            raise GatewayError("关系图查询范围无效。", error_code="invalid_params", http_status=422)
        if kinds and any(kind not in ("region", "passage", "object", "observation") for kind in kinds):
            raise GatewayError("未知节点类型。", error_code="invalid_params", http_status=422)
        capture, index = self._capture()
        self._check_revision(index, expected_graph_revision)
        index = self._with_routes(capture, index)
        matched = [identifier for identifier, value in index.search_text.items() if query.casefold().strip() in value]
        if node_id:
            if node_id not in index.nodes:
                raise GatewayError("当前关系图没有该节点。", error_code="scene_graph_node_not_found", http_status=404)
            selected, frontier = {node_id}, {node_id}
            for _ in range(hops):
                added = set()
                for identifier in frontier:
                    for edge in index.adjacency[identifier]:
                        added.update((edge.source, edge.target))
                frontier = added - selected
                selected.update(added)
            matched = [identifier for identifier in matched if identifier in selected]
        if kinds:
            matched = [identifier for identifier in matched if index.nodes[identifier].kind in kinds]
        priority = {"region": 0, "passage": 1, "object": 2, "observation": 3}
        matched.sort(key=lambda identifier: (identifier != node_id, priority[index.nodes[identifier].kind], identifier))
        chosen = set(matched[:limit])
        result = {**self._public_identity(index),
                  "nodes": [self._public_node(index.nodes[identifier]) for identifier in matched[:limit]],
                  "edges": [edge.model_dump(mode="json") for edge in index.snapshot.edges if edge.source in chosen and edge.target in chosen],
                  "total_matches": len(matched), "limit": limit, "truncated": len(matched) > limit,
                  "coverage": index.snapshot.coverage, "navigation_checked": index.snapshot.navigation_checked,
                  "planning_source": index.planning_source, "route_origin_id": index.route_origin,
                  "unavailable_routes": [row for (a, b), row in index.routes.items()
                                         if a in chosen and b in chosen and not row["reachable"]], "limitations": _LIMITATIONS}
        self._assert_capture(capture)
        return result

    def node(self, *, node_id: str, expected_graph_revision: Optional[str] = None):
        capture, index = self._capture()
        self._check_revision(index, expected_graph_revision)
        if node_id not in index.nodes:
            raise GatewayError("当前关系图没有该节点。", error_code="scene_graph_node_not_found", http_status=404)
        index = self._with_routes(capture, index)
        node = index.nodes[node_id]
        images = []
        for artifact_id in node.artifact_ids:
            try:
                ref = self.memory.core.photo_ref(artifact_id, library_name=capture["library_name"])
                if ref.mime_type.startswith("image/"):
                    images.append({"artifact_id": artifact_id, "available": True, "url": ref.uri,
                                   "mime_type": ref.mime_type, "metadata": ref.metadata})
            except (OSError, KeyError, GatewayError):
                images.append({"artifact_id": artifact_id, "available": False})
        self._assert_capture(capture)
        return {**self._public_identity(index),
                "node": self._public_node(node, include_geometry=True), "images": images,
                "edges": [edge.model_dump(mode="json") for edge in index.adjacency[node_id]],
                "neighbors": [self._public_node(index.nodes[identifier]) for identifier in sorted({
                    edge.target if edge.source == node_id else edge.source for edge in index.adjacency[node_id]})],
                "navigation_checked": index.snapshot.navigation_checked, "planning_source": index.planning_source,
                "unavailable_routes": [row for pair, row in index.routes.items() if node_id in pair and not row["reachable"]]}

    def route(self, *, from_node_id: str, to_node_id: str, expected_graph_revision: str):
        capture, index = self._capture()
        if not expected_graph_revision:
            raise GatewayError("路径查询需要所读关系图版本。", error_code="invalid_params", http_status=422)
        self._check_revision(index, expected_graph_revision)

        def region(identifier):
            node = index.nodes.get(identifier)
            if node is None:
                raise GatewayError("路径节点不在当前图中。", error_code="scene_graph_node_not_found", http_status=404)
            if node.kind == "region":
                return identifier
            if node.kind in ("object", "observation") and node.properties.get("region_id"):
                return node.properties["region_id"]
            raise GatewayError("节点没有唯一的区域归属，请选择区域节点。", error_code="scene_graph_region_unknown", http_status=409)

        start, goal = region(from_node_id), region(to_node_id)
        plans, source, _, _ = plan_region_routes(self.memory, capture, index, (start, goal))
        route = plans[start, goal]
        status = "reachable" if route["reachable"] else ("unreachable" if route["navigation_checked"] else "unavailable")
        result = {**self._public_identity(index), **route, "status": status, "planning_source": source,
                  "from_node_id": from_node_id, "to_node_id": to_node_id, "metric": "path_length_m",
                  "region_names": [index.nodes[identifier].name for identifier in route["region_ids"]]}
        self._assert_capture(capture)
        return result

    def image(self, *, node_id: Optional[str] = None, expected_graph_revision: Optional[str] = None, width: int = 1280):
        capture, index = self._capture()
        self._check_revision(index, expected_graph_revision)
        if node_id and node_id not in index.nodes:
            raise GatewayError("当前关系图没有该节点。", error_code="scene_graph_node_not_found", http_status=404)
        return self._image(capture, self._with_routes(capture, index), node_id=node_id, width=width)

    def _image(self, capture, index, *, node_id, width):
        from services.memory.semantic_map.scene_graph_image import render_scene_graph_image
        rendered = render_scene_graph_image(index, capture["grid"], node_id=node_id, width=width)
        self._assert_capture(capture)
        from contracts.naming import build_artifact_id
        artifact = self.memory.core.save_photo(build_artifact_id("scene_graph"), rendered.pop("png"),
            map_name=capture["library_name"], mime_type="image/png", replace_scene_graph=True)
        if artifact is None:
            raise GatewayError("记忆库已切换，关系图图片未保存。", error_code="memory_library_changed", http_status=409)
        artifact = artifact.model_copy(update={"metadata": {**artifact.metadata, "source": "semantic_scene_graph",
            **self._public_identity(index), "node_id": node_id, "planning_source": index.planning_source,
            "navigation_checked": index.snapshot.navigation_checked, **rendered}})
        return {**self._public_identity(index), "artifact": artifact.model_dump(mode="json"), **rendered,
                "planning_source": index.planning_source, "navigation_checked": index.snapshot.navigation_checked,
                "image_is_new_observation": False}
