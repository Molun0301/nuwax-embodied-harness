#!/usr/bin/env python3
"""通过公共网关验证空间关系图发现、查询、路径和图片，不发出机器人运动。"""
from __future__ import annotations

import argparse
import json
from pathlib import Path
import statistics
import time
from urllib.error import HTTPError
from urllib.request import Request, urlopen
from urllib.parse import quote


def run(base_url: str, output_dir: Path):
    output_dir.mkdir(parents=True, exist_ok=True)
    def request(path, data=None):
        raw = json.dumps(data).encode() if data is not None else None
        with urlopen(Request(base_url.rstrip('/') + path, data=raw, headers={'Content-Type': 'application/json'}), timeout=30) as response:
            return json.load(response)
    def capability(name, arguments):
        result = request('/api/capabilities/' + name + '/invoke', {'arguments': arguments})
        return result.get('result', result)
    names = ['get_map_overview', 'get_memory_item']
    tools = request('/api/agent/tools')['tools']
    assert set(names) <= {item['name'] for item in tools}
    mcp = request('/mcp', {'jsonrpc': '2.0', 'id': 1, 'method': 'tools/list', 'params': {}})
    assert set(names) <= {item['name'] for item in mcp['result']['tools']}
    graph = request('/api/memory/scene_graph?limit=500&kinds=region&kinds=passage&kinds=object')
    revision = graph['graph_revision']
    regions = [n for n in graph['nodes'] if n['kind'] == 'region']
    assert len(regions) >= 2
    detail = request('/api/memory/scene_graph/' + quote(regions[0]['node_id']) + '?expected_graph_revision=' + quote(revision))
    assert detail['node']['properties']['boundary']['polygon_points']
    route = capability('plan_scene_graph_route', {'from_node_id': regions[0]['node_id'], 'to_node_id': regions[-1]['node_id'], 'expected_graph_revision': revision})
    assert route['graph_revision'] == revision and route['navigation_checked']
    assert (route['reachable'] and route['path_length_m'] >= 0) or (route['reachable'] is False and route['reason'])
    invalid_status = None
    try:
        capability('plan_scene_graph_route', {'from_node_id': regions[0]['node_id'], 'to_node_id': regions[-1]['node_id'], 'expected_graph_revision': 'old'})
    except HTTPError as exc:
        invalid_status = exc.code
    assert invalid_status == 409
    receipt = request('/api/agent/invoke', {'tool_name': 'get_map_overview', 'arguments': {}})
    assert receipt['graph_revision'] == revision
    image = capability('render_scene_graph_image', {'expected_graph_revision': revision, 'width': 1280})
    assert image['graph_revision'] == revision and image['image_is_new_observation'] is False
    with urlopen(base_url.rstrip('/') + image['artifact']['uri'], timeout=30) as response:
        assert response.read(8) == b'\x89PNG\r\n\x1a\n'
    times = []
    for _ in range(5):
        start = time.perf_counter()
        current = request('/api/memory/scene_graph?limit=100')
        times.append(time.perf_counter() - start)
        assert current['graph_revision'] == revision
    report = {'base_url': base_url, 'tools_discovered': names, 'mcp_discovery': True, 'agent_actual_call': receipt,
              'graph_revision': revision, 'coverage': graph['coverage'], 'route': route,
              'stale_revision_status': invalid_status, 'image': image,
              'warm_query_median_ms': round(statistics.median(times) * 1000, 2),
              'query_samples_ms': [round(t * 1000, 2) for t in times], 'robot_motion_requested': False}
    (output_dir / '公共接口验证.json').write_text(json.dumps(report, ensure_ascii=False, indent=2) + '\n')
    (output_dir / '实录关系图.json').write_text(json.dumps(graph, ensure_ascii=False, indent=2) + '\n')
    return report


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--base-url', default='http://127.0.0.1:18792')
    parser.add_argument('--output-dir', type=Path, required=True)
    args = parser.parse_args()
    result = run(args.base_url, args.output_dir)
    print(json.dumps({key: result[key] for key in ('coverage', 'stale_revision_status', 'warm_query_median_ms', 'robot_motion_requested')}, ensure_ascii=False, indent=2))
