#!/usr/bin/env python3
"""用官方 MCP 客户端测量地图、记忆、关键帧回查和可选导航。"""
import argparse
import asyncio
import json
from pathlib import Path

import httpx
from mcp import ClientSession
from mcp.client.streamable_http import streamable_http_client


async def run(args):
    calls = []

    async def measure(response):
        request = response.request
        if request.method != "POST":
            return
        payload = json.loads(request.content)
        if "id" not in payload:
            return
        raw = await response.aread()
        result = json.loads(raw)
        blocks = result.get("result", {}).get("content", [])
        calls.append({"method": payload["method"], "tool": payload.get("params", {}).get("name"),
                      "bytes": len(raw), "text_bytes": sum(len(b["text"].encode()) for b in blocks if b["type"] == "text"),
                      "image_blocks": sum(b["type"] == "image" for b in blocks)})

    async with httpx.AsyncClient(timeout=130, trust_env=False, event_hooks={"response": [measure]}) as http:
        async with streamable_http_client(args.url, http_client=http, terminate_on_close=False) as transport:
            async with ClientSession(*transport[:2]) as client:
                await client.initialize()
                catalog = await client.list_tools()
                names = {tool.name for tool in catalog.tools}

                async def call(name, **kwargs):
                    reply = await client.call_tool(name, kwargs)
                    assert not reply.isError, (name, reply.structuredContent or reply.content)
                    return reply.structuredContent or json.loads(reply.content[0].text)

                async def task(name, **kwargs):
                    status = (await call(name, **kwargs))["task"]
                    while status["state"] in ("running", "cancelling"):
                        status = (await call("wait_task", task_id=status["task_id"], timeout_sec=30))["task"]
                    assert status["state"] == "succeeded", status
                    return status["result"]

                if args.baseline:
                    graph = await call("get_scene_graph", kinds=["region", "passage", "object"], limit=100)
                    await call("locate_current_scene_space")
                    known = await call("query_semantic_memory", query=args.known)
                    assert known["query_result"]["matches"], known
                    resolved = await call("resolve_navigation_candidates", query=args.known)
                    unknown = await call("query_semantic_memory", query=args.unknown)
                    result = {"map_name": graph["map_binding"]["map_name"],
                              "known_count": len(known["query_result"]["matches"]),
                              "known_navigation_count": len(resolved["navigation_candidates"]),
                              "unknown_count": len(unknown["query_result"]["matches"]),
                              "unknown_recall_available": False}
                else:
                    assert {"get_map_overview", "search_memory", "get_memory_item", "recall_keyframes"} <= names
                    assert "get_scene_graph" not in names and "list_maps" not in names
                    overview = await call("get_map_overview", include_image=args.image)
                    assert len(overview["summary"]) <= 700
                    known = await call("search_memory", query=args.known, kind="object")
                    assert known["items"], known
                    unknown = await call("search_memory", query=args.unknown, kind="object")
                    recall = await task("recall_keyframes", query=args.unknown, max_frames=args.max_frames)
                    assert recall["matches"], recall
                    result = {"map_name": overview["map_name"], "summary": overview["summary"],
                              "known_count": len(known["items"]), "unknown_count": len(unknown["items"]),
                              "unknown_recall_available": True, "recall": {k: v for k, v in recall.items() if k != "images"}}
                    if args.navigate:
                        approach = next((item["approach_pose"] for item in recall["matches"] if item["approach_pose"]), None)
                        assert approach is not None, recall
                        result["navigation"] = await task("navigate_to_pose", **approach, timeout_sec=30)
    return {"tools": sorted(names), "calls": calls, "result": result}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--url", required=True, help="网关 /mcp 地址")
    parser.add_argument("--known", required=True, help="已入库物品")
    parser.add_argument("--unknown", required=True, help="词表外英文物品名称")
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--max-frames", type=int, default=24)
    parser.add_argument("--baseline", action="store_true", help="运行旧工具对照")
    parser.add_argument("--image", action="store_true", help="新接口概览附图")
    parser.add_argument("--navigate", action="store_true", help="向指定网关发起实际导航请求")
    args = parser.parse_args()
    result = asyncio.run(run(args))
    args.output.write_text(json.dumps(result, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
