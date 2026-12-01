"""完整扫描点云资产的读取与校验；不执行空间抽样。"""
import json
import math
import struct
import threading

import numpy as np

from services.geometry.checkpoint_payload import FrozenPayload

MAX_DENSE_ARCHIVE_BYTES = 8 * 1024 * 1024 * 1024
DENSE_CHUNK_POINTS = 65_536


def read_dense_metadata(payload):
    if not isinstance(payload, (bytes, FrozenPayload)) or not 24 <= len(payload) <= MAX_DENSE_ARCHIVE_BYTES:
        raise ValueError("完整点云资产类型或大小非法")
    if payload[:8] != b"NUWAXDC1":
        raise ValueError("完整点云资产格式未知")
    length = struct.unpack("<I", payload[8:12])[0]
    if not 1 <= length <= 65_536 or length + 12 >= len(payload):
        raise ValueError("完整点云资产头长度非法")

    def unique(pairs):
        result = {}
        for key, value in pairs:
            if key in result:
                raise ValueError("完整点云资产头字段重复")
            result[key] = value
        return result

    metadata = json.loads(payload[12:12 + length], object_pairs_hook=unique)
    fields = {"version", "session_id", "session_generation", "cloud_revision", "source_timestamp_ns",
              "frame_id", "point_count", "bounds_min", "bounds_max"}
    if not isinstance(metadata, dict) or set(metadata) != fields:
        raise ValueError("完整点云资产头字段非法")
    for key in ("version", "session_generation", "cloud_revision", "source_timestamp_ns", "point_count"):
        if type(metadata[key]) is not int or not 1 <= metadata[key] < 2 ** 64:
            raise ValueError("完整点云资产整数非法")
    if metadata["version"] != 1 or len(payload) != 12 + length + metadata["point_count"] * 12:
        raise ValueError("完整点云资产版本或点数不符")
    for key in ("session_id", "frame_id"):
        if not isinstance(metadata[key], str) or not metadata[key].strip() or len(metadata[key].encode("utf-8")) > 1024:
            raise ValueError("完整点云资产身份非法")
    for key in ("bounds_min", "bounds_max"):
        bounds = metadata[key]
        if not isinstance(bounds, list) or len(bounds) != 3 or any(type(v) not in (int, float) or not math.isfinite(v) for v in bounds):
            raise ValueError("完整点云资产边界非法")
    if any(low > high for low, high in zip(metadata["bounds_min"], metadata["bounds_max"])):
        raise ValueError("完整点云资产边界顺序错误")
    return metadata, 12 + length


def validate_dense_archive(payload, *, session=None, generation=None, cloud_revision=None,
                           source_timestamp_ns=None, frame_id=None):
    metadata, offset = read_dense_metadata(payload)
    for key, expected in (("session_id", session), ("session_generation", generation),
                          ("cloud_revision", cloud_revision), ("source_timestamp_ns", source_timestamp_ns),
                          ("frame_id", frame_id)):
        if expected is not None and metadata[key] != expected:
            raise ValueError("完整点云资产与原地图提交不一致")
    lower, upper = np.full(3, np.inf), np.full(3, -np.inf)
    while offset < len(payload):
        data = payload[offset:offset + DENSE_CHUNK_POINTS * 12]
        points = np.frombuffer(data, dtype="<f4").reshape(-1, 3)
        if not np.isfinite(points).all():
            raise ValueError("完整点云资产包含无效坐标")
        # 每个轴使用同一 XYZ 缓冲区的步进视图，避免逐点执行三元素归约。
        lower = np.minimum(lower, [points[:, axis].min() for axis in range(3)])
        upper = np.maximum(upper, [points[:, axis].max() for axis in range(3)])
        offset += len(data)
    if not np.array_equal(lower, np.asarray(metadata["bounds_min"], dtype=np.float32)) or not np.array_equal(upper, np.asarray(metadata["bounds_max"], dtype=np.float32)):
        raise ValueError("完整点云资产边界与数据不符")
    return metadata
