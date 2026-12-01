"""HTTP 网关导出。"""

__all__ = ["build_http_router", "build_console_router"]


def __getattr__(name):
    if name == "build_http_router":
        from gateways.http.api import build_http_router
        return build_http_router
    if name == "build_console_router":
        from gateways.http.console import build_console_router
        return build_console_router
    raise AttributeError(name)
