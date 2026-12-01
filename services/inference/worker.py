"""独立进程中的本地检测和向量模型。"""

import ctypes
from concurrent.futures import ThreadPoolExecutor
import json
import logging
import os
import socketserver

from core.config import install_home
from core.errors import GatewayError
from services.inference.client import SOCKET_NAME

LOGGER = logging.getLogger(__name__)
LIBC = ctypes.CDLL(None)


class Inference:
    def __init__(self):
        self._detector = None
        self._detector_config = None
        self._embedders = {}

    def detect(self, data, *, frame, model, class_names, thresholds):
        from contracts.image import ImageFrame
        from services.perception.detectors import YoloWorldDetectorBackend
        from services.perception.image_utils import decode_image_frame_to_bgr

        image = decode_image_frame_to_bgr(ImageFrame(**frame, data=data or None))
        if self._detector_config != model:
            self._unload_detection()
            self._detector = YoloWorldDetectorBackend(**model, use_worker_process=False)
            self._detector_config = model
        self._detector.update_thresholds(**thresholds)
        first_frame = self._detector._model is None
        results = self._detector._predict_with_classes(image, tuple(class_names), text_only=True)
        if first_frame:
            # 权重解包和融合产生的临时主机缓冲归还给系统。
            LIBC.malloc_trim(0)
        result = results[0] if results else None
        if result is None:
            return (None, None, None, None, None)
        boxes, masks = result.boxes, result.masks
        return (
            boxes.xyxy.tolist() if boxes is not None else None,
            boxes.conf.tolist() if boxes is not None else None,
            boxes.cls.tolist() if boxes is not None else None,
            result.names,
            [polygon.tolist() for polygon in masks.xy] if masks is not None else None,
        )

    def _unload_detection(self):
        if self._detector is not None:
            self._detector.unload()
            self._detector = self._detector_config = None
            LIBC.malloc_trim(0)

    def unload_detection(self, data):
        self._unload_detection()

    def embedding(self, data, *, modality, model, dimension, method, text=None):
        from services.memory.vectorizer import build_text_embedder, build_vision_language_embedder

        key = (model, dimension)
        cached = self._embedders.get(modality)
        if cached is None or cached[0] != key:
            factory = build_text_embedder if modality == "text" else build_vision_language_embedder
            embedder = factory(model, dimension)
            self._embedders[modality] = (key, embedder)
            LIBC.malloc_trim(0)
        else:
            embedder = cached[1]
        if method == "load":
            return None
        vector = embedder.embed_image_bytes(data) if method == "image" else embedder.embed_text(text)
        return vector.tolist()


class Handler(socketserver.StreamRequestHandler):
    def handle(self):
        header = self.rfile.readline()
        if not header:  # 监督者的就绪探测只连接套接字。
            return
        try:
            arguments = json.loads(header)
            operation = arguments.pop("operation")
            data = self.rfile.read(arguments.pop("size"))
            executor, method = self.server.operations[operation]
            reply = {"result": executor.submit(method, data, **arguments).result()}
        except GatewayError as error:
            reply = {"gateway_error": {"message": error.message, "error_code": error.error_code,
                                       "http_status": error.http_status, "details": error.details}}
        except Exception as error:
            LOGGER.exception("本地推理请求失败")
            reply = {"error": str(error)}
        try:
            self.wfile.write(json.dumps(reply).encode() + b"\n")
        except (BrokenPipeError, ConnectionResetError):
            # 调用方已离开，成败由调用方按自己的期限处理。
            pass


def main():
    path = install_home() / SOCKET_NAME
    path.unlink(missing_ok=True)
    os.umask(0o077)
    with socketserver.ThreadingUnixStreamServer(str(path), Handler) as server:
        server.daemon_threads = True
        inference = Inference()
        # 固定执行线程，复用 CUDA 线程缓存，换词和卸载排在同一检测队列。
        with ThreadPoolExecutor(1) as detector, ThreadPoolExecutor(1) as embeddings:
            server.operations = {
                "detect": (detector, inference.detect),
                "unload_detection": (detector, inference.unload_detection),
                "embedding": (embeddings, inference.embedding),
            }
            server.serve_forever()


if __name__ == "__main__":
    main()
