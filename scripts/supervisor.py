"""业务组件的唯一进程监督者：按需启动、状态查询和依序关闭。"""
import asyncio
from contextlib import suppress
import ctypes
from dataclasses import dataclass, field
import fcntl
import json
from logging.handlers import RotatingFileHandler
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import time


STOP_ORDER = ("gateway", "inference", "video", "person_follow", "geometry", "nav_stack", "motion_guard")
READY_TIMEOUT = 60
STOP_TIMEOUT = 15
RESTART_DELAY = 3
RESTART_MAX = 30
STABLE_SECONDS = 60
LIBC = ctypes.CDLL(None)


def parent_death_signal():
    LIBC.prctl(1, signal.SIGTERM)


def load_environment(root):
    """启动时合成完整配置，子进程仅继承系统和诊断环境。"""
    from core.clock import CLOCK_OFFSET_ENV
    from core.config import ConfigStore, install_home
    home = install_home()
    config = ConfigStore(home, root).compose()
    system_names = {"HOME", "USER", "LOGNAME", "SHELL", "PATH", "LANG", "TZ", "TMPDIR", "TMP", "TEMP",
                    "LD_LIBRARY_PATH", "PYTHONPATH", "PYTHONNOUSERSITE", "PYTHONDONTWRITEBYTECODE", "VIRTUAL_ENV",
                    "SSL_CERT_FILE", "SSL_CERT_DIR", "LOGS_DIRECTORY", "INVOCATION_ID", "JOURNAL_STREAM",
                    "RUST_LOG", "NUWAX_PGO_FULL_WINDOW_FILTER",
                    "NEH_PGO_PHASE_DIAGNOSTIC", "NEH_RAY_PHASE_DIAGNOSTIC", "NEH_SCAN_A_TRACE"}
    env = {key: value for key, value in os.environ.items()
           if key in system_names or key.startswith(("LC_", "CUDA_", "NVIDIA_", "OMP_", "OPENBLAS_", "MKL_",
                                                     "NUWAX_SURFACE_CAPTURE_", "NUWAX_PGO_WINDOW_", "NUWAX_TEST_"))}
    env["NUWAX_INSTALL_HOME"] = str(home)
    if config["robot"]["driver"] == "unitree_sim":
        env["NUWAX_DEVICE_CLOCK"] = str(home / "run/device_clock")
    elif config["robot"]["driver"] == "go2":
        env[CLOCK_OFFSET_ENV] = str(home / "run/device_clock_offset")
    env["PYTHONUNBUFFERED"] = "1"
    return env


def socket_ready(path):
    try:
        with socket.socket(socket.AF_UNIX) as connection:
            connection.settimeout(0.1)
            connection.connect(str(path))
        return True
    except OSError:
        return False


def gateway_ready(port):
    try:
        with socket.create_connection(("127.0.0.1", port), timeout=0.1):
            return True
    except OSError:
        return False


@dataclass
class Component:
    command: list
    environment: dict = field(default_factory=dict)
    dependencies: tuple = ()
    ready: object = None
    automatic: bool = False
    enabled: bool = True
    process: object = None
    task: object = None
    output_task: object = None
    lock: asyncio.Lock = field(default_factory=asyncio.Lock)
    state: str = "stopped"
    exit_code: object = None
    error: object = None
    started_at: float = 0
    log_file: object = None
    # 网页服务状态显示的中文名称。
    title: str = ""


class ComponentLog(RotatingFileHandler):
    """按容量轮转组件的原始输出，保留字节和换行。"""

    def __init__(self, path, max_bytes, backup_count):
        super().__init__(path, maxBytes=max_bytes, backupCount=backup_count)
        self.size = self.stream.tell()
        self.line_start = True

    def _open(self):
        return open(self.baseFilename, "ab")

    def append(self, chunk):
        parts = (chunk.splitlines(keepends=True)
                 if self.maxBytes and self.backupCount and self.size + len(chunk) > self.maxBytes
                 else (chunk,))
        for part in parts:
            if (self.line_start and self.maxBytes and self.backupCount and self.size
                    and self.size + len(part) > self.maxBytes):
                self.doRollover()
                self.size = 0
            self.stream.write(part)
            self.size += len(part)
            self.line_start = part.endswith(b"\n")
        self.stream.flush()


def component_table(root, config):
    from core.config import binary_path, install_home, motion_guard_socket
    from services.inference.client import SOCKET_NAME
    home = install_home()
    nav_ready = home / "runtime_data/navigation/nuwax_nav_stack.ready.runtime"
    geometry_ready = home / "runtime_data/geometry/nuwax_geometry_runtime.ready.runtime"
    follow_ready = home / "runtime_data/person-follow/nuwax_person_follow.ready.runtime"
    return {
        "inference": Component([sys.executable, "-m", "services.inference.worker"],
            ready=lambda: socket_ready(home / SOCKET_NAME), title="本地模型推理"),
        "motion_guard": Component([sys.executable, "-m", "services.navigation.motion_safety_guard"],
            ready=lambda: socket_ready(motion_guard_socket(home)), enabled=bool(config["motion_guard"]["backend"]),
            title="运动安全守卫"),
        "nav_stack": Component([binary_path("nuwax-nav-stack"), "--profile=" + config["derived"]["nav_profile"]],
            dependencies=("motion_guard",), ready=nav_ready, enabled=config["navigation"]["autostart"],
            title="路径规划与导航"),
        "geometry": Component([binary_path("nuwax-geometry-runtime")], ready=geometry_ready,
            enabled=config["geometry"]["external_enabled"], title="定位与建图"),
        "person_follow": Component([binary_path("nuwax-person-follow")], dependencies=("nav_stack", "geometry"),
            ready=follow_ready, enabled=config["person_follow"]["autostart"], title="人员跟随"),
        "gateway": Component([sys.executable, "-m", "uvicorn", "gateways.app:create_gateway_app_from_env", "--factory",
            "--host", config["gateway"]["host"], "--port", str(config["gateway"]["port"]),
            "--ws-per-message-deflate", "false", "--timeout-graceful-shutdown", "5"],
            ready=lambda: gateway_ready(config["gateway"]["port"]), automatic=True, title="网页与能力接口"),
        "video": Component([sys.executable, "-m", "drivers.go2.video_streamer"], automatic=True,
            enabled=config["robot"]["driver"] == "go2" and config["go2"]["video_stream_enabled"], title="摄像头视频"),
    }


def state_title(item):
    """组件状态的中文说明；按需启动的组件未使用时不算异常。"""
    if not item.enabled:
        return "未启用"
    if item.state == "stopped":
        return "未运行" if item.automatic else "未运行（按需启动）"
    return {"starting": "启动中", "running": "运行中", "exited": "已退出"}[item.state]


class Supervisor:
    def __init__(self, root, environment, components=None):
        self.root, self.environment = Path(root), environment
        self.home = Path(environment.get("NUWAX_INSTALL_HOME", root))
        self.socket_path = self.home / "run/supervisor.sock"
        from core.config import read_config
        self.components = component_table(self.root, read_config(self.home)) if components is None else components
        self.stopping = asyncio.Event()
        self.background = set()

    def background_task(self, coroutine):
        task = asyncio.create_task(coroutine)
        self.background.add(task)
        task.add_done_callback(self.background.discard)
        return task

    async def ensure(self, names):
        for name in names:
            item = self.components[name]
            if self.stopping.is_set() or not item.enabled:
                return {"ok": False, "component": name, "error": "业务正在停止" if self.stopping.is_set() else "组件未启用"}
            result = await self.ensure(item.dependencies)
            if not result["ok"]:
                return result
            async with item.lock:
                if item.task is None or item.task.done():
                    item.task = self.background_task(self.start_component(name, item))
                task = item.task
            result = await asyncio.shield(task)
            if not result["ok"]:
                return result
        return {"ok": True}

    async def start_component(self, name, item):
        try:
            if item.process is None or item.process.returncode is not None:
                if item.output_task is not None:
                    await item.output_task
                item.state, item.exit_code, item.error = "starting", None, None
                if isinstance(item.ready, Path):
                    item.ready.parent.mkdir(parents=True, exist_ok=True)
                    item.ready.unlink(missing_ok=True)
                from core.config import read_config
                settings = read_config(self.home)["logging"]
                directory = Path(settings["dir"])
                directory.mkdir(parents=True, exist_ok=True)
                item.log_file = directory / (name + ".log")
                log = ComponentLog(item.log_file, settings["max_bytes"], settings["backup_count"])
                try:
                    item.process = await asyncio.create_subprocess_exec(*item.command, cwd=self.root,
                        env=dict(self.environment, **item.environment), stdin=subprocess.DEVNULL,
                        stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                        start_new_session=True, preexec_fn=parent_death_signal)
                except BaseException:
                    log.close()
                    raise
                item.started_at = time.monotonic()
                item.output_task = self.background_task(self.watch(item, item.process, log))
            deadline = time.monotonic() + READY_TIMEOUT
            while item.process.returncode is None and not self.stopping.is_set():
                if item.ready is None or (item.ready.exists() if isinstance(item.ready, Path) else item.ready()):
                    item.state, item.error = "running", None
                    return {"ok": True}
                if time.monotonic() >= deadline:
                    await self.stop_component(item)
                    if isinstance(item.ready, Path):
                        item.ready.unlink(missing_ok=True)
                    raise TimeoutError("等待就绪超时（%s秒）" % READY_TIMEOUT)
                await asyncio.sleep(0.05)
            raise RuntimeError("业务正在停止" if self.stopping.is_set() else "进程退出，退出码 %s" % item.process.returncode)
        except (OSError, RuntimeError, subprocess.CalledProcessError) as error:
            item.error = str(error)
            if item.process is None or item.process.returncode is not None:
                item.state = "exited"
            return {"ok": False, "component": name, "error": item.error}

    async def watch(self, item, process, log):
        try:
            while True:
                chunk = await process.stdout.read(64 * 1024)
                if not chunk:
                    break
                if log is not None:
                    try:
                        log.append(chunk)
                    except OSError as error:
                        # 文件写失败后仍消费管道，避免组件因管道写满而停住。
                        with suppress(OSError):
                            log.close()
                        log = None
                        with suppress(OSError):
                            print(f"组件日志写入失败：{item.log_file}：{error}", file=sys.stderr)
        finally:
            if log is not None:
                log.close()
        code = await process.wait()
        if item.process is process:
            item.state, item.exit_code = "exited", code

    def status(self):
        now = time.monotonic()
        return {"pid": os.getpid(), "components": {
            name: {"state": item.state, "pid": item.process.pid if item.process else None,
                   "exit_code": item.exit_code, "error": item.error,
                   "log_file": str(item.log_file) if item.log_file is not None else None,
                   "title": item.title or name, "state_title": state_title(item), "enabled": item.enabled,
                   "uptime_sec": now - item.started_at if item.state == "running" else None}
            for name, item in self.components.items()}}

    async def business_component(self, name):
        delay = RESTART_DELAY
        item = self.components[name]
        while not self.stopping.is_set():
            await self.ensure([name])
            if item.process is not None:
                await item.process.wait()
                if time.monotonic() - item.started_at >= STABLE_SECONDS:
                    delay = RESTART_DELAY
            try:
                await asyncio.wait_for(self.stopping.wait(), delay)
            except asyncio.TimeoutError:
                pass
            delay = min(delay * 2, RESTART_MAX)

    async def handle(self, reader, writer):
        try:
            request = json.loads(await reader.readline())
            result = self.status() if request["op"] == "status" else await self.ensure(request["components"])
            writer.write((json.dumps(result, ensure_ascii=False) + "\n").encode())
            await writer.drain()
        except ConnectionError:
            pass
        finally:
            writer.close()
            try:
                await writer.wait_closed()
            except ConnectionError:
                pass

    async def stop_component(self, item):
        process = item.process
        if process is None:
            return
        if process.returncode is None:
            try:
                process.terminate()
                await asyncio.wait_for(process.wait(), STOP_TIMEOUT)
            except asyncio.TimeoutError:
                process.kill()
                await process.wait()
            except ProcessLookupError:
                await process.wait()
        await item.output_task

    async def stop(self):
        self.stopping.set()
        # 先结束在途创建，保证关闭顺序开始后不会再出现新子进程。
        await asyncio.gather(*(item.task for item in self.components.values() if item.task), return_exceptions=True)
        for name in STOP_ORDER:
            item = self.components.get(name)
            if item is not None:
                await self.stop_component(item)
        await asyncio.gather(*self.background, return_exceptions=True)

    async def run(self):
        from core.clock import CLOCK_OFFSET_ENV, initialize_source_clock_offset

        self.socket_path.parent.mkdir(parents=True, exist_ok=True)
        with (self.home / "run/business.lock").open("a") as lock:
            try:
                fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError:
                print("业务已在运行", flush=True)
                return 1
            if CLOCK_OFFSET_ENV in self.environment:
                initialize_source_clock_offset(Path(self.environment[CLOCK_OFFSET_ENV]))
            self.socket_path.unlink(missing_ok=True)
            server = await asyncio.start_unix_server(self.handle, path=self.socket_path)
            loop = asyncio.get_running_loop()
            for sig in (signal.SIGINT, signal.SIGTERM):
                loop.add_signal_handler(sig, self.stopping.set)
            try:
                for name, item in self.components.items():
                    if item.automatic and item.enabled:
                        self.background_task(self.business_component(name))
                await self.stopping.wait()
            finally:
                server.close()
                await server.wait_closed()
                await self.stop()
                self.socket_path.unlink(missing_ok=True)
        return 0


async def main():
    root = Path(__file__).resolve().parents[1]
    return await Supervisor(root, load_environment(root)).run()


if __name__ == "__main__":
    if not __package__:
        sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
    raise SystemExit(asyncio.run(main()))
