"""直接编码 Go2 解码器的 8 位 4:2:0 图像平面。"""
import ctypes
from functools import lru_cache

import cv2
import numpy as np

# BT.601 电视范围转 JPEG 全范围，分量变换由 OpenCV 的饱和整数输出完成。
_LUMA_SCALE = 255 / 219
_CHROMA_SCALE = 255 / 224
_RANGE_TRANSFORMS = ((_LUMA_SCALE, -16 * _LUMA_SCALE),
                     (_CHROMA_SCALE, 128 * (1 - _CHROMA_SCALE)),
                     (_CHROMA_SCALE, 128 * (1 - _CHROMA_SCALE)))
_POINTER = ctypes.c_void_p
_INT = ctypes.c_int
_TJSAMP_420 = 2
_TJFLAG_FASTDCT = 2048


@lru_cache(maxsize=1)
def _library():
    lib = ctypes.CDLL("libturbojpeg.so.0")
    lib.tjInitCompress.restype = _POINTER
    lib.tjCompressFromYUVPlanes.argtypes = (
        _POINTER, ctypes.POINTER(_POINTER), _INT, ctypes.POINTER(_INT), _INT, _INT,
        ctypes.POINTER(_POINTER), ctypes.POINTER(ctypes.c_ulong), _INT, _INT,
    )
    lib.tjFree.argtypes = (_POINTER,)
    lib.tjFree.restype = None
    lib.tjDestroy.argtypes = (_POINTER,)
    lib.tjGetErrorStr2.argtypes = (_POINTER,)
    lib.tjGetErrorStr2.restype = ctypes.c_char_p
    return lib


def encode_yuv420(frame, qualities, max_bytes):
    planes = frame.planes
    strides = (_INT * 3)(*(plane.line_size for plane in planes))
    full_range = frame.color_range == 2 or (frame.color_range == 0 and frame.format.name == "yuvj420p")
    if full_range:
        addresses = (_POINTER * 3)(*(plane.buffer_ptr for plane in planes))
    else:
        # 保留解码器的行步长。三个缓冲的持有期覆盖本次全部质量档的编码。
        converted = []
        for plane, (scale, offset) in zip(planes, _RANGE_TRANSFORMS):
            source = np.frombuffer(plane, np.uint8, count=plane.height * plane.line_size)
            source = source.reshape(plane.height, plane.line_size)
            converted.append(cv2.addWeighted(source, scale, source, 0, offset))
        addresses = (_POINTER * 3)(*(array.ctypes.data for array in converted))

    lib = _library()
    handle = lib.tjInitCompress()
    if not handle:
        raise RuntimeError(lib.tjGetErrorStr2(None).decode())
    output = _POINTER()
    size = ctypes.c_ulong()
    try:
        smallest_size = None
        for quality in qualities:
            status = lib.tjCompressFromYUVPlanes(handle, addresses, frame.width, strides, frame.height,
                                                 _TJSAMP_420, ctypes.byref(output), ctypes.byref(size), quality, _TJFLAG_FASTDCT)
            if status:
                raise RuntimeError(lib.tjGetErrorStr2(handle).decode())
            if size.value <= max_bytes:
                return ctypes.string_at(output, size.value), size.value
            smallest_size = size.value if smallest_size is None else min(smallest_size, size.value)
        return None, smallest_size
    finally:
        lib.tjFree(output)
        lib.tjDestroy(handle)
