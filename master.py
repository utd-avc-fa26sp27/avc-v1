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

# Folder this file belongs to
BASE_DIR = Path(__file__).resolve().parent

# Log directory
LOG_DIR = BASE_DIR / "logs"

# Vehicle ID for Appendix B. Set DRONE_ID in service file.
VEHICLE_ID = os.environ.get("DRONE_ID", "drone-1")

# Local UDP port for status checks.
STATUS_HOST = "127.0.0.1"
STATUS_PORT = int(os.environ.get("DRONE_MASTER_PORT", "5005"))
CHECK_INTERVAL = 0.5 # Check every 0.5 seconds
STOP_TIMEOUT = 5.0   # Force-stop modules after 5 seconds

# Each program managed by the master
@dataclass
class Module:
    name: str                                   # Short name
    script: str                                 # Name of script
    args: list = field(default_factory=list)    # Any extra args needed to run the script
    restart: bool = True                        # Restart the module if it exits
    max_restarts: int = 5                       # Give up restarting after 5 restart attempts
    start_delay: float = 0.0                    # Delay between boot and first module start
    heartbeat_timeout: float = 0.0              # Restart if module is silent for x seconds. Set to 0 if not used.
    process: subprocess.Popen = None            # The running program
    log_file: object = None                     # Log file
    restarts: int = 0                           # How many restarts have been attempted
    last_seen: float = 0.0                      # Last time a module has been seen
    next_start: float = 0.0                     # Earliest time the master can start or restart a module
    failed: bool = False                        # Set to true if module has been given up on

# TODO: Test these files
MODULES = [
    Module("camera", "zed_tracking.py"),
    Module("fsm", "drone_fsm.py", start_delay=1.0),
]

log = logging.getLogger("master") # Creates logger in registry
stop_requested = False            # Master has not been told to shut down

# Set up logging
def setup_logging():
    LOG_DIR.mkdir(exist_ok=True)                                       # Creates logs folder
    fmt = logging.Formatter("%(asctime)s [%(levelname)s] %(message)s") # Creates log format
    log.setLevel(logging.INFO)                                         # Sets message level to minimum importance

    # Make log messages go to the log file (file handler) and the console (stream handler)
    for handler in (logging.FileHandler(LOG_DIR / "master.log"), logging.StreamHandler()):
        handler.setFormatter(fmt) # Tell each handler how to format
        log.addHandler(handler)   # Connects each handler to the logger

# Tell the master to stop
def request_stop(signum, frame):
    global stop_requested
    log.info("Signal %s received, shutting down", signum)   # Log the stop
    stop_requested = True

# Start a program
def start_module(module):
    script = BASE_DIR / module.script   # Current module script location
    
    # Error handling if script doesn't exist
    if not script.exists():
        log.error("[%s] script not found: %s", module.name, script)
        module.failed = True
        return

    # Open module's log file if it was never opened or if it was closed
    if module.log_file is None or module.log_file.closed:
        module.log_file = open(LOG_DIR / (module.name + ".log"), "a", buffering=1)

    env = dict(os.environ)                      # Creates dictionary of the current environment variables
    env["DRONE_ID"] = VEHICLE_ID                # Drone ID
    env["DRONE_MASTER_PORT"] = str(STATUS_PORT) # Port to send status checks
    env["DRONE_MODULE"] = module.name           # Current module
    env["PYTHONUNBUFFERED"] = "1"               # No buffering

    # Open module as process
    module.process = subprocess.Popen(
        [sys.executable, str(script)] + module.args,    # Command to run
        cwd=str(BASE_DIR),                              # Current working directory is the base
        env=env,                                        # Environment settings from earlier
        stdout=module.log_file,                         # Output to log file
        stderr=subprocess.STDOUT,                       # Standard error output
        start_new_session=True,                         # Starts module as its own process group, CTRL+C only reaches the master. Master can stop each module.
    )
    module.last_seen = time.monotonic() # Update the last time the module has been seen to now
    log.info("[%s] started (pid %d)", module.name, module.process.pid) # Log module start

# Stop a program
def stop_module(module):
    process = module.process

    # Nothing to stop
    if process is None or process.poll() is not None:
        return
    
    log.info("[%s] stopping", module.name) # Log stop

    # Ask modules to stop, then wait
    try:
        os.killpg(process.pid, signal.SIGTERM)
        process.wait(timeout=STOP_TIMEOUT)

    # If it ignores, force-stop
    except subprocess.TimeoutExpired:
        log.warning("[%s] did not stop in time, killing", module.name)
        os.killpg(process.pid, signal.SIGKILL)
        process.wait()

    # If it exits on its own before we ask it, do nothing
    except ProcessLookupError:
        pass

# Open UDP socket for status messages
def open_status_socket():
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.bind((STATUS_HOST, STATUS_PORT))
    sock.setblocking(False)
    return sock

# Read status messages from the UDP socket
def read_messages(sock, modules_by_name):
    while True:
        try:
            data, _ = sock.recvfrom(4096)   # Get message from socket
        except BlockingIOError:
            return
        try:
            message = json.loads(data.decode("utf-8"))  # Decode message
            name = message["module"]                    # Get module name from message
        except (ValueError, KeyError, UnicodeDecodeError):
            log.warning("Ignored malformed status message") # Log corruption
            continue
        
        # Get module
        module = modules_by_name.get(name)
        if module is None:
            log.warning("Status message from unknown module %r", name)
            continue

        # Update status checks/heartbeat
        module.last_seen = time.monotonic()
        if message.get("type", "heartbeat") != "heartbeat":
            log.info("[%s] %s", name, message)

# Start, restart, or give up on module
def check_module(module, now):

    # If module isn't running, start module when time arrives
    if module.failed or module.process is None:
        if not module.failed and now >= module.next_start and not stop_requested:
            start_module(module)
        return

    # Poll the process (None means it's still running)
    code = module.process.poll()

    # Stop module if module has been silent, return if module is healthy
    if code is None:
        if module.heartbeat_timeout and now - module.last_seen > module.heartbeat_timeout:
            log.error("[%s] no heartbeat for %.1f s, restarting", module.name, module.heartbeat_timeout)
            stop_module(module)
        return

    # Clear process and log if exited
    log.warning("[%s] exited with code %s", module.name, code)
    module.process = None

    # If restart not allowed, mark as failed
    if not module.restart:
        module.failed = True
        return

    # Attempt restart
    module.restarts += 1
    if module.restarts > module.max_restarts:
        # If restart limit is hit, give up
        log.error("[%s] hit restart limit (%d), giving up", module.name, module.max_restarts)
        module.failed = True
        return
    
    # Schedule next restart
    module.next_start = now + 2.0 * module.restarts
    log.info("[%s] restart %d/%d in %.0f s", module.name, module.restarts, module.max_restarts, 2.0 * module.restarts)


def main():
    setup_logging()

    # Run request_stop function when OS signals to stop
    signal.signal(signal.SIGTERM, request_stop)
    signal.signal(signal.SIGINT, request_stop)

    # Log vehicle ID and system start time
    start_time = time.time()
    log.info("Vehicle ID: %s", VEHICLE_ID)
    log.info("System start time: %s", time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(start_time)))

    # Set up module communication
    sock = open_status_socket()
    modules_by_name = {m.name: m for m in MODULES}

    # Boot modules
    boot = time.monotonic()
    for module in MODULES:
        module.next_start = boot + module.start_delay

    try:
        # Main loop runs until stop is requested
        while not stop_requested:
            now = time.monotonic()
            read_messages(sock, modules_by_name) # Read any new status messages
            for module in MODULES:
                check_module(module, now)        # Start, restart or give up
            time.sleep(CHECK_INTERVAL)           # Wait half a second
    finally:
        # Stop modules and log files
        for module in reversed(MODULES):
            stop_module(module)
            if module.log_file is not None:
                module.log_file.close()
        
        # End and log
        sock.close()
        end_time = time.time()
        log.info("System end time: %s", time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(end_time)))
        log.info("Run time: %.1f s", end_time - start_time)


if __name__ == "__main__":
    main()
