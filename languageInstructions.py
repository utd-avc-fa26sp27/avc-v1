"""
Small start to the NLP instructions required for this drone. 

No voice, no GPS, no radio, no die, no retrieve blue dice just yet. One command: turn on - > arm.
"""

from __future__ import annotations

import argparse
import time
from typing import Optional

# USB to the Pixhawk: same defaults as the existing UAV scripts.
FC_PORT = "/dev/ttyACM0"
FC_BAUD = 57600

# Typed (and later spoken) phrases that mean "arm the motors".
TURN_ON_PHRASES = {
    "turn on",
    "turnon",
    "on",
    "arm",
}


def parse(text: str) -> Optional[str]:
    """Return a command name, or None if the line is not recognized."""
    phrase = " ".join(text.lower().strip().split())
    if not phrase:
        return None
    if phrase in TURN_ON_PHRASES:
        return "arm"
    return None

# Previously used life-check code 
def connect_fc(port: str, baud: int):
    from pymavlink import mavutil
    print(f"[FC] Connecting {port} @ {baud} ...")
    master = mavutil.mavlink_connection(port, baud=baud)
    master.wait_heartbeat()
    print("[FC] Heartbeat OK.")
    return master

# Start the logic to turn on one of them arms 
def run_command(name: str, master) -> None:
    if name == "arm":
        if master is None:
            print("[dry-run] TURN ON -> would send MAV_CMD_COMPONENT_ARM_DISARM (arm)")
            return
        print("[FC] Arming motors...")
        from pymavlink import mavutil

        master.mav.command_long_send(
            master.target_system,
            master.target_component,
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
            0,
            1,
            0,
            0,
            0,
            0,
            0,
            0,
        )
        time.sleep(2)
        print("[FC] Arm command sent.")
        return
    print(f"[?] Unknown command name: {name}")


def repl(master) -> None:
    mode = "LIVE" if master is not None else "DRY-RUN"
    print(f"Text commands ({mode}). Type 'turn on' to arm. Type 'quit' to exit.")
    while True:
        try:
            line = input("> ")
        except (EOFError, KeyboardInterrupt):
            print()
            break
        if line.strip().lower() in {"quit", "exit", "q"}:
            break
        name = parse(line)
        if name is None:
            print("[?] Not recognized. Try: turn on")
            continue
        run_command(name, master)


def main() -> None:
    parser = argparse.ArgumentParser(description="Text commands for the UAV.")
    parser.add_argument(
        "--execute",
        action="store_true",
        help="Send MAVLink to the flight controller (default is print-only).",
    )
    parser.add_argument("--port", default=FC_PORT, help="Flight controller serial port")
    parser.add_argument("--baud", type=int, default=FC_BAUD, help="MAVLink baud")
    args = parser.parse_args()

    master = None
    if args.execute:
        master = connect_fc(args.port, args.baud)
    try:
        repl(master)
    finally:
        if master is not None and getattr(master, "close", None):
            master.close()


if __name__ == "__main__":
    main()
