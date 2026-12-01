"""统一日志历史查询与导出。路由使用独立查询进程，按记录游标翻页。"""
from __future__ import annotations

from datetime import datetime, timedelta, timezone
from contextlib import asynccontextmanager
import multiprocessing
import base64
import heapq
import json
import os
from pathlib import Path
import re
import sys
import threading
from typing import Optional

from core.logging_utils import _redact_sensitive_text, _is_sensitive_key
from core.process_title import set_process_title

_TEXT_LINE = re.compile(r"^(?P<timestamp>\d{4}-\d\d-\d\d[ T]\d\d:\d\d:\d\d[,.]\d+)\s+\[(?P<level>\w+)\]\s+\[(?P<component>[^]]+)\]\s*(?P<message>.*)$")
_RUST_LINE = re.compile(r"^(?P<timestamp>\d{4}-\d\d-\d\dT\S+)\s+(?P<level>TRACE|DEBUG|INFO|WARN|ERROR)\s+(?P<message>.*)$")
_ANSI_ESCAPE = re.compile(r"\x1b\[[0-9;]*m")
_EXCEPTION_LINE = re.compile(r"^[\w.]+(?:Error|Exception|Interrupt|Exit|Warning):")
_LOG_WRITE_ORDER_TOLERANCE = timedelta(seconds=60)
_RECENT_FILE_BYTES = 256 * 1024
_LOG_SOURCES = frozenset({"python", "rust", "native"})
_COMPONENT_LOGS = ("motion_guard", "nav_stack", "geometry", "person_follow", "gateway", "video")


def _reverse_open_lines(handle, start: int, end: int):
    """仅逆序读取打开文件的固定字节范围，并保留物理行是否已有换行符。"""
    position = end
    pending = b""
    while position > start:
        size = min(position - start, 64 * 1024)
        position -= size
        handle.seek(position)
        block = handle.read(size) + pending
        parts = block.split(b"\n")
        pending = parts.pop(0)
        offset = position + len(block)
        for raw in reversed(parts):
            offset -= len(raw) + 1
            if raw.strip():
                yield offset + 1, raw.decode("utf-8", errors="replace"), offset + 1 + len(raw) < end
    if pending.strip():
        yield start, pending.decode("utf-8", errors="replace"), start + len(pending) < end


def _parse_entry(raw: str, *, identity: str, fallback_time: Optional[str]) -> Optional[dict]:
    text = (_ANSI_ESCAPE.sub("", raw) if "\x1b" in raw else raw).replace("\x00", "").strip()
    if not text:
        return None
    data = None
    if text.startswith("{"):
        try:
            data = json.loads(text)
        except ValueError:
            pass
    if isinstance(data, dict) and any(key in data for key in ("message", "fields")):
        fields = data.get("details") or data.get("fields") or {}
        fields = dict(fields) if isinstance(fields, dict) else {}
        rust = "fields" in data
        for span in [*(data.get("spans") or []), data.get("span") or {}]:
            if isinstance(span, dict):
                for key in ("request_id", "task_id", "capability_name"):
                    if span.get(key):
                        fields.setdefault(key, span[key])
        entry = {
            "id": data.get("id") or identity,
            "timestamp": data.get("timestamp") or fallback_time,
            "level": "warning" if str(data.get("level") or "").lower() == "warn" else str(data.get("level") or "info").lower(),
            "source": data.get("source") or ("rust" if rust else "python"),
            "component": data.get("component") or fields.get("component") or data.get("target") or "unknown",
            "event": data.get("event") or fields.get("event"),
            "message": data.get("message") or fields.pop("message", ""),
            "request_id": data.get("request_id") or fields.get("request_id"),
            "task_id": data.get("task_id") or fields.get("task_id"),
            "capability_name": data.get("capability_name") or fields.get("capability_name"),
            "exception": data.get("exception"),
            "details": fields,
        }
        return entry
    starts_with_date = text[0].isdecimal()
    match = _TEXT_LINE.match(text) if starts_with_date else None
    rust_match = _RUST_LINE.match(text) if starts_with_date and match is None else None
    if match:
        entry = match.groupdict()
        entry["timestamp"] = datetime.fromisoformat(entry["timestamp"].replace(",", ".")).astimezone(timezone.utc).isoformat()
        entry["level"] = entry["level"].lower()
        source = "python"
    elif rust_match:
        entry = rust_match.groupdict()
        entry["component"] = "rust"
        entry["level"] = "warning" if entry["level"] == "WARN" else entry["level"].lower()
        source = "rust"
    elif raw[:1].isspace() or text.startswith(("Traceback (", "During handling of", "The above exception")) or _EXCEPTION_LINE.match(text):
        return None
    else:
        entry = {"timestamp": fallback_time, "level": "info", "component": "process", "message": text}
        source = "native"
    entry.update(id=identity, source=source, event=None, request_id=None, task_id=None,
                 capability_name=None, exception=None, details={"legacy_format": True})
    return entry


def _redact_entry(value):
    if isinstance(value, dict):
        return {key: "********" if _is_sensitive_key(key) else _redact_entry(item) for key, item in value.items()}
    if isinstance(value, list):
        return [_redact_entry(item) for item in value]
    return _redact_sensitive_text(value) if isinstance(value, str) else value


def _log_paths(log_file: str, log_dir: str = "") -> list[list[Path]]:
    main = Path(log_file).expanduser()
    directory = Path(log_dir).expanduser() if log_dir else main.parent
    bases = {main, *directory.glob("nuwax-*.log"),
             *(directory / (name + ".log") for name in _COMPONENT_LOGS)}
    # 组件当前文件尚未重建时，也包含已有轮转文件。
    for candidate in directory.glob("nuwax-*.log.[0-9]*"):
        base, _, suffix = str(candidate).rpartition(".")
        if suffix.isdigit():
            bases.add(Path(base))
    families = []
    for base in sorted(bases):
        rotations = []
        for candidate in base.parent.glob(base.name + ".*"):
            suffix = candidate.name[len(base.name) + 1:]
            if suffix.isdigit():
                rotations.append((int(suffix), candidate))
        families.append([base, *(item[1] for item in sorted(rotations))])
    return families


def _time_key(value: str) -> str:
    value = str(value)
    if (len(value) == 32 and value[4] == "-" and value[5].isdecimal() and value[7] == "-"
            and value[10] == "T" and value[13] == ":" and value[16] == ":"
            and value[19] == "." and value.endswith("+00:00")):
        return value
    try:
        timestamp = datetime.fromisoformat(value.replace("Z", "+00:00"))
        return timestamp.astimezone(timezone.utc).isoformat(timespec="microseconds")
    except ValueError:
        return value


def _entry_key(entry: dict) -> tuple[str, str]:
    return _time_key(entry["timestamp"]), str(entry["id"])


def _file_entries(handle, stat, start):
    continuation = []
    identity_prefix = f"{stat.st_dev:020}:{stat.st_ino:020}:"
    starts_at_line = True
    if start:
        handle.seek(start - 1)
        starts_at_line = handle.read(1) == b"\n"
    for offset, raw, _complete in _reverse_open_lines(handle, start, stat.st_size):
        if offset == start and not starts_at_line:
            continue
        entry = _parse_entry(raw, identity=f"{identity_prefix}{offset:020}", fallback_time=None)
        if entry is None:
            continuation.append(raw)
            continue
        if continuation:
            entry["exception"] = "\n".join(reversed(continuation))
            continuation.clear()
        yield offset, entry


def _encode_cursor(entry: dict) -> str:
    value = json.dumps(_entry_key(entry), separators=(",", ":")).encode("utf-8")
    return "v1." + base64.urlsafe_b64encode(value).decode("ascii").rstrip("=")


def _decode_cursor(before: str):
    if not before.startswith("v1."):
        return None
    try:
        value = before[3:]
        timestamp, identity = json.loads(base64.urlsafe_b64decode(value + "=" * (-len(value) % 4)))
        return str(timestamp), str(identity)
    except (ValueError, TypeError):
        return None


class _LogFilter:
    def __init__(self, before, level, source, component, query, request_id, task_id):
        self.cursor = _decode_cursor(before)
        self.timestamp_before = _time_key(before) if before and re.match(r"^\d{4}-\d\d-\d\dT", before) else ""
        self.valid = not before or self.cursor is not None or bool(self.timestamp_before)
        self.levels = {"warning" if item.strip().lower() == "warn" else item.strip().lower() for item in level.split(",") if item.strip()}
        self.source, self.component, self.search = source, component.casefold(), query.casefold()
        self.request_id, self.task_id = request_id, task_id

    def before_key(self, key):
        return not ((self.cursor and key >= self.cursor) or (self.timestamp_before and key[0] >= self.timestamp_before))

    def matches(self, entry):
        return not (
            (self.levels and entry["level"] not in self.levels)
            or (self.source and entry["source"] != self.source)
            or (self.component and self.component not in str(entry["component"]).casefold())
            or (self.request_id and entry["request_id"] != self.request_id)
            or (self.task_id and entry["task_id"] != self.task_id)
            or (self.search and self.search not in json.dumps(
                _redact_entry(entry),
                ensure_ascii=False).casefold())
        )


def _page_result(entries, sources, limit, *, cursor_expired=False, already_redacted=False):
    has_more = len(entries) > limit
    entries = entries[:limit] if already_redacted else [_redact_entry(entry) for entry in entries[:limit]]
    return {"entries": entries, "next_before": _encode_cursor(entries[-1]) if entries else None,
            "has_more": has_more, "sources": sorted(sources), "cursor_expired": cursor_expired}


def _log_files(log_file, log_dir, recent):
    files = []
    for rank, path in enumerate(path for family in _log_paths(log_file, log_dir) for path in family):
        if not recent:
            files.append((rank, path, 0))
            continue
        try:
            mtime = path.stat().st_mtime_ns
        except FileNotFoundError:
            continue
        files.append((rank, path, mtime))
    if recent:
        files.sort(key=lambda item: -item[2])
    return files


def _scan_logs(log_file: str, *, log_dir: str = "", limit: int = 200, before: str = "", level: str = "", source: str = "",
               component: str = "", query: str = "", request_id: str = "", task_id: str = "",
               recent: bool = False, tail_only: bool = False) -> dict:
    """普通页按修改时间剪枝，历史查询可沿同一排序规则扫描全量。"""
    matcher = _LogFilter(before, level, source, component, query, request_id, task_id)
    if not matcher.valid:
        return _page_result([], set(), limit, cursor_expired=True)

    sources, seen_files = set(), set()
    selected = []
    omitted_prefix = False
    capacity = limit + 1
    cutoff_time, cutoff_with_tolerance = "", ""
    for rank, path, mtime in _log_files(log_file, log_dir, recent):
        below_page = False
        if recent and selected and len(selected) == capacity:
            # 归档复制可能只保留到整秒，向上取下一秒作为单调上界。
            upper = datetime.fromtimestamp(mtime // 1_000_000_000 + 1, timezone.utc).isoformat(timespec="microseconds")
            below_page = upper < selected[0][0][0]
            if below_page and _LOG_SOURCES <= sources:
                break
        try:
            handle = path.open("rb")
        except FileNotFoundError:
            # 轮转期间已从目录消失的文件在下一次查询重新发现。
            continue
        with handle:
            stat = os.fstat(handle.fileno())
            identity = (stat.st_dev, stat.st_ino)
            if identity in seen_files:
                continue
            seen_files.add(identity)
            fallback_time = datetime.fromtimestamp(stat.st_mtime, timezone.utc).isoformat()
            fallback_key = _time_key(fallback_time)
            fallback_before = matcher.before_key((fallback_key, ""))
            # 监督者的标准输出日志可以混合原始文本，结构化组件日志写入时带时间。
            has_untimed = path.name.partition(".log")[0] in _COMPONENT_LOGS
            start = max(0, stat.st_size - _RECENT_FILE_BYTES) if tail_only else 0
            omitted_prefix = omitted_prefix or bool(start)
            for offset, entry in _file_entries(handle, stat, start):
                stamp = entry["timestamp"]
                if stamp is None:
                    has_untimed = True
                    entry["timestamp"] = fallback_time
                    timestamp = fallback_key
                else:
                    timestamp = _time_key(stamp)
                key = (timestamp, str(entry["id"]))
                if matcher.before_key(key):
                    sources.add(str(entry["source"]))
                    if (not below_page and (len(selected) < capacity or (selected and key >= selected[0][0]))
                            and matcher.matches(entry)):
                        item = (key, -rank, offset, entry)
                        if len(selected) < capacity:
                            heapq.heappush(selected, item)
                        elif selected and item[:3] > selected[0][:3]:
                            heapq.heapreplace(selected, item)
                if recent and selected and len(selected) == capacity and _LOG_SOURCES <= sources:
                    if below_page:
                        break
                    boundary = selected[0][0][0]
                    # 未记时间的行使用文件时间，可能夹在更早的结构化记录中。
                    if timestamp < boundary and (not has_untimed or not fallback_before or fallback_key < boundary):
                        if cutoff_time != boundary:
                            cutoff_time = boundary
                            try:
                                cutoff_with_tolerance = (datetime.fromisoformat(boundary) - _LOG_WRITE_ORDER_TOLERANCE
                                                         ).isoformat(timespec="microseconds")
                            except ValueError:
                                cutoff_with_tolerance = ""
                        if timestamp < cutoff_with_tolerance:
                            break
    result = _page_result([entry for _, _, _, entry in sorted(selected, reverse=True)], sources, limit)
    if omitted_prefix and result["next_before"]:
        result["has_more"] = True
    return result


query_logs = _scan_logs


class _LogSnapshotChanged(Exception):
    """持久索引读取期间旧字节范围发生变化。"""


def _render_log_response(log_file, options, export_format, *, reader=None, recent_page=False):
    read = _scan_logs if reader is None else reader
    if recent_page and export_format is None:
        if not any(options.get(key) for key in ("source", "component", "query", "request_id", "task_id")):
            # 不带筛选的控制台概览仍只读取固定字节的最新尾段。
            tail_only = not options.get("before") and not options.get("level")
            result = _scan_logs(log_file, **options, recent=not tail_only, tail_only=tail_only)
        elif not options.get("before") and (options.get("level") or options.get("query")):
            result = _scan_logs(log_file, **options)
        else:
            result = read(log_file, **options)
    else:
        result = read(log_file, **options)
    if export_format is None:
        return json.dumps(result, ensure_ascii=False, separators=(",", ":")).encode("utf-8"), {}
    rows = reversed(result["entries"])
    if export_format == "jsonl":
        content = "".join(json.dumps(entry, ensure_ascii=False) + "\n" for entry in rows)
    else:
        content = "".join(f'{entry["timestamp"]} [{entry["level"]}] [{entry["component"]}] {entry["message"]}\n'
            + json.dumps({key: value for key, value in entry.items() if key not in
                {"timestamp", "level", "component", "message", "exception"}}, ensure_ascii=False)
            + "\n" + (entry.get("exception") or "") + "\n" for entry in rows)
    return content.encode("utf-8"), {"X-Logs-Has-More": str(result["has_more"]).lower(),
                                    "X-Logs-Next-Before": result["next_before"] or ""}


def _log_query_process(connection):
    """只读取日志并维护派生索引；不构造设备、网关运行时或业务服务。"""
    set_process_title("nuwax-log-query")
    if hasattr(os, "nice"):
        os.nice(10)  # 历史扫描让出调度优先级，给实时采集和交付保留余量。
    reader = None

    def read_history(log_file, **options):
        nonlocal reader
        if reader is None:
            from .log_index import LogHistoryReader
            reader = LogHistoryReader()
        return reader.query(log_file, **options)

    try:
        while True:
            request = connection.recv()
            if request is None:
                return
            try:
                connection.send((True, _render_log_response(*request, reader=read_history, recent_page=True)))
            except Exception as error:
                connection.send((False, f"{type(error).__name__}: {error}"))
    except (EOFError, BrokenPipeError):
        pass
    finally:
        if reader is not None:
            reader.close()
        connection.close()


class _LogQueryWorker:
    """路由拥有的单查询进程；取消不释放尚在处理的请求槽，关闭回收只读计算。"""

    def __init__(self):
        self._lock = threading.Lock()
        self._stopped = threading.Event()
        self._process = None
        self._connection = None
        self._slot = None

    def _execute(self, log_file, options, export_format):
        with self._lock:
            if self._stopped.is_set():
                raise RuntimeError("日志查询拥有方已关闭")
            if self._process is not None and not self._process.is_alive():
                self._process.join()
                self._connection.close()
                self._process = self._connection = None
            if self._process is None:
                context = multiprocessing.get_context("spawn")
                # 生产启动器使用 exec -a 命名，Python 3.8 的 sys.executable 可能为空。
                # 使用当前真实解释器，不能让子进程尝试执行显示名称或空路径。
                if not sys.executable and sys.platform.startswith("linux"):
                    context.set_executable(os.readlink("/proc/self/exe"))
                parent, child = context.Pipe()
                process = context.Process(target=_log_query_process, args=(child,), name="nuwax-log-query")
                try:
                    process.start()
                except BaseException:
                    parent.close()
                    child.close()
                    raise
                child.close()
                self._process, self._connection = process, parent
            process, connection = self._process, self._connection
        connection.send((log_file, options, export_format))
        while not self._stopped.is_set():
            if connection.poll(.1):
                ok, result = connection.recv()
                if not ok:
                    raise RuntimeError(result)
                return result
            if not process.is_alive():
                raise RuntimeError(f"日志查询进程已退出：{process.exitcode}")
        raise RuntimeError("日志查询已随网关关闭")

    async def query(self, log_file, options, export_format=None):
        import asyncio

        if self._slot is None:
            self._slot = asyncio.Semaphore(1)
        await self._slot.acquire()
        try:
            future = asyncio.get_running_loop().run_in_executor(None, self._execute,
                                                                log_file, options, export_format)
        except BaseException:
            self._slot.release()
            raise
        def completed(done):
            self._slot.release()
            # 调用者已经断开时也领取真实错误，不遗留未消费的任务异常。
            if not done.cancelled():
                done.exception()
        future.add_done_callback(completed)
        return await asyncio.shield(future)

    def close(self):
        with self._lock:
            self._stopped.set()
            process, connection = self._process, self._connection
        if process is None:
            return
        # 进程只做查询；服务关闭不等待任意大小历史扫描完成。
        if process.is_alive():
            process.terminate()
        process.join(2)
        if process.is_alive():
            process.kill()
            process.join(1)
        if process.is_alive():
            raise RuntimeError("日志查询进程尚未退出")
        connection.close()
        with self._lock:
            self._process = self._connection = None


def build_logs_router(runtime, access_manager=None):
    """沿用控制台访问边界，独立查询进程随路由生命周期关闭。"""
    from fastapi import APIRouter, Query
    from fastapi.concurrency import run_in_threadpool
    from fastapi.responses import Response

    worker = _LogQueryWorker()
    @asynccontextmanager
    async def lifespan(app):
        try:
            yield
        finally:
            await run_in_threadpool(worker.close)
    router = APIRouter(lifespan=lifespan)

    def options(limit, before, level, source, component, query, request_id, task_id):
        return dict(log_dir=runtime.config.logging.log_dir, limit=limit, before=before,
                    level=level, source=source, component=component, query=query,
                    request_id=request_id, task_id=task_id)

    @router.get("/api/logs")
    async def logs(limit: int = Query(200, ge=1, le=1000), before: str = "", level: str = "", source: str = "",
                   component: str = "", query: str = "", request_id: str = "", task_id: str = ""):
        content, _ = await worker.query(runtime.config.logging.log_file,
            options(limit, before, level, source, component, query, request_id, task_id))
        return Response(content, media_type="application/json")

    @router.get("/api/logs/export")
    async def export_logs(limit: int = Query(10000, ge=1, le=100000), before: str = "", level: str = "", source: str = "",
                          component: str = "", query: str = "", request_id: str = "", task_id: str = "",
                          format: str = Query("jsonl", pattern="^(jsonl|text)$")):
        content, headers = await worker.query(runtime.config.logging.log_file,
            options(limit, before, level, source, component, query, request_id, task_id), format)
        headers["Content-Disposition"] = f'attachment; filename="nuwax-logs.{"jsonl" if format == "jsonl" else "txt"}"'
        return Response(content, media_type="application/x-ndjson" if format == "jsonl" else "text/plain",
                        headers=headers)
    return router
