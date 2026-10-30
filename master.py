import json
import logging
import os
import signal
import socket
import subprocess
import sys
import time
from dataclasses import dataclass, field
from pathlib import Path

BASE_DIR = Path(__file__).resolve().parent
LOG_DIR = BASE_DIR / "logs"
VEHICLE_ID = os.environ.get("DRONE_ID", "drone-1")
STATUS_HOST = "127.0.0.1"
STATUS_PORT = int(os.environ.get("DRONE_MASTER_PORT", "5005"))
CHECK_INTERVAL = 0.5
STOP_TIMEOUT = 5.0


@dataclass
class Module:
    name: str
    script: str
    args: list = field(default_factory=list)
    restart: bool = True
    max_restarts: int = 5
    start_delay: float = 0.0
    heartbeat_timeout: float = 0.0
    process: subprocess.Popen = None
    log_file: object = None
    restarts: int = 0
    last_seen: float = 0.0
    next_start: float = 0.0
    failed: bool = False


MODULES = [
    Module("camera", "zed_tracking.py"),
    Module("fsm", "drone_fsm.py", start_delay=1.0),
]

log = logging.getLogger("master")
stop_requested = False


def setup_logging():
    LOG_DIR.mkdir(exist_ok=True)
    fmt = logging.Formatter("%(asctime)s [%(levelname)s] %(message)s")
    log.setLevel(logging.INFO)
    for handler in (logging.FileHandler(LOG_DIR / "master.log"), logging.StreamHandler()):
        handler.setFormatter(fmt)
        log.addHandler(handler)


def request_stop(signum, frame):
    global stop_requested
    log.info("Signal %s received, shutting down", signum)
    stop_requested = True


def start_module(module):
    script = BASE_DIR / module.script
    if not script.exists():
        log.error("[%s] script not found: %s", module.name, script)
        module.failed = True
        return
    if module.log_file is None or module.log_file.closed:
        module.log_file = open(LOG_DIR / (module.name + ".log"), "a", buffering=1)
    env = dict(os.environ)
    env["DRONE_ID"] = VEHICLE_ID
    env["DRONE_MASTER_PORT"] = str(STATUS_PORT)
    env["DRONE_MODULE"] = module.name
    env["PYTHONUNBUFFERED"] = "1"
    module.process = subprocess.Popen(
        [sys.executable, str(script)] + module.args,
        cwd=str(BASE_DIR),
        env=env,
        stdout=module.log_file,
        stderr=subprocess.STDOUT,
        start_new_session=True,
    )
    module.last_seen = time.monotonic()
    log.info("[%s] started (pid %d)", module.name, module.process.pid)


def stop_module(module):
    process = module.process
    if process is None or process.poll() is not None:
        return
    log.info("[%s] stopping", module.name)
    try:
        os.killpg(process.pid, signal.SIGTERM)
        process.wait(timeout=STOP_TIMEOUT)
    except subprocess.TimeoutExpired:
        log.warning("[%s] did not stop in time, killing", module.name)
        os.killpg(process.pid, signal.SIGKILL)
        process.wait()
    except ProcessLookupError:
        pass


def open_status_socket():
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.bind((STATUS_HOST, STATUS_PORT))
    sock.setblocking(False)
    return sock


def read_messages(sock, modules_by_name):
    while True:
        try:
            data, _ = sock.recvfrom(4096)
        except BlockingIOError:
            return
        try:
            message = json.loads(data.decode("utf-8"))
            name = message["module"]
        except (ValueError, KeyError, UnicodeDecodeError):
            log.warning("Ignored malformed status message")
            continue
        module = modules_by_name.get(name)
        if module is None:
            log.warning("Status message from unknown module %r", name)
            continue
        module.last_seen = time.monotonic()
        if message.get("type", "heartbeat") != "heartbeat":
            log.info("[%s] %s", name, message)


def check_module(module, now):
    if module.failed or module.process is None:
        if not module.failed and now >= module.next_start and not stop_requested:
            start_module(module)
        return

    code = module.process.poll()
    if code is None:
        if module.heartbeat_timeout and now - module.last_seen > module.heartbeat_timeout:
            log.error("[%s] no heartbeat for %.1f s, restarting", module.name, module.heartbeat_timeout)
            stop_module(module)
        return

    log.warning("[%s] exited with code %s", module.name, code)
    module.process = None
    if not module.restart:
        module.failed = True
        return
    module.restarts += 1
    if module.restarts > module.max_restarts:
        log.error("[%s] hit restart limit (%d), giving up", module.name, module.max_restarts)
        module.failed = True
        return
    module.next_start = now + 2.0 * module.restarts
    log.info("[%s] restart %d/%d in %.0f s", module.name, module.restarts, module.max_restarts, 2.0 * module.restarts)


def main():
    setup_logging()
    signal.signal(signal.SIGTERM, request_stop)
    signal.signal(signal.SIGINT, request_stop)

    start_time = time.time()
    log.info("Vehicle ID: %s", VEHICLE_ID)
    log.info("System start time: %s", time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(start_time)))

    sock = open_status_socket()
    modules_by_name = {m.name: m for m in MODULES}

    boot = time.monotonic()
    for module in MODULES:
        module.next_start = boot + module.start_delay

    try:
        while not stop_requested:
            now = time.monotonic()
            read_messages(sock, modules_by_name)
            for module in MODULES:
                check_module(module, now)
            time.sleep(CHECK_INTERVAL)
    finally:
        for module in reversed(MODULES):
            stop_module(module)
            if module.log_file is not None:
                module.log_file.close()
        sock.close()
        end_time = time.time()
        log.info("System end time: %s", time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(end_time)))
        log.info("Run time: %.1f s", end_time - start_time)


if __name__ == "__main__":
    main()
