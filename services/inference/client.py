"""网关调用由业务监督者启动的本地模型进程。"""

import json
import socket

from core import components
from core.config import install_home
from core.errors import GatewayError

SOCKET_NAME = "run/inference.sock"
MODEL_TIMEOUT_SEC = 120


def call(operation, *, data=b"", start=True, timeout=MODEL_TIMEOUT_SEC, **arguments):
    path = str(install_home() / SOCKET_NAME)
    with socket.socket(socket.AF_UNIX) as connection:
        connection.settimeout(timeout)
        try:
            connection.connect(path)
        except (FileNotFoundError, ConnectionRefusedError):
            if not start:
                return None
            components.ensure(("inference",), timeout)
            connection.connect(path)
        header = json.dumps({"operation": operation, "size": len(data), **arguments}).encode()
        connection.sendall(header + b"\n")
        if data:
            connection.sendall(data)
        with connection.makefile("rb") as response:
            reply = json.loads(response.readline())
    if "gateway_error" in reply:
        raise GatewayError(**reply["gateway_error"])
    if "error" in reply:
        raise RuntimeError(reply["error"])
    return reply["result"]
