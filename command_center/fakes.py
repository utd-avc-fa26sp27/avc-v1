"""Stand-in modules so the hub runs on a laptop before the real ones exist.

Each fake does only what the hub calls (see Modules in hub.py), with simple
believable behavior. When a teammate's real module is ready, it replaces its
fake in the Modules bundle; nothing else in the hub changes.

These are also first-draft CONTRACTS: if a teammate's module can't offer
these calls, that's the conversation to have.
"""

from __future__ import annotations

import math

from command_center.mission_config import MissionConfig, home_position
from command_center.types import CubeColor, Detection, Pose


class FakeFlight:
    """Stands in for the flight wrapper around movement/movement.py.

    movement.py today has: connect, setArm, controlMode, takeoff, land,
    moveRelative, setVelocity. Most of them wait for a reply, so the wrapper
    must not call them on the hub's thread.
    Still needed: go_to, hold, and the status checks below.

    Positions are in the FIELD frame (meters, z up). The real wrapper
    converts to MAVLink NED inside itself; the hub never sees NED.
    Also serves as the pose source (get_pose).
    """

    def __init__(self, speed=1.0, arrive_radius=0.15, arm_fails=False, prepare_time=1.0):
        self.speed = speed                   # m/s
        self.arrive_radius = arrive_radius   # meters
        self.arm_fails = arm_fails           # simulate failing pre-arm checks
        self.prepare_time = prepare_time     # seconds to connect + arm
        self.x = 0.0
        self.y = 0.0
        self.z = 0.0
        self.target = None                   # (x, y, z) being flown to
        self.mode = "LANDED"                 # LANDED, TAKING_OFF, FLYING, LANDING
        self.armed = False
        self.prepare_started_at = None
        self.last_update_time = None
        self.commands_received = []          # for tests: every command, in order

    # -- pre-flight (movement.py: connect, controlMode, setArm) --
    def prepare(self):
        self.commands_received.append(("prepare",))
        self.prepare_started_at = self.last_update_time if self.last_update_time is not None else 0.0

    def preflight_status(self):
        if self.prepare_started_at is None:
            return "PENDING"
        now = self.last_update_time if self.last_update_time is not None else 0.0
        if now - self.prepare_started_at < self.prepare_time:
            return "PENDING"
        if self.arm_fails:
            return "FAILED"
        self.armed = True
        return "READY"

    # -- commands (send-and-return, like movement.py) --
    def takeoff(self, altitude):
        self.commands_received.append(("takeoff", altitude))
        self.armed = True  # contract: re-arms if ArduPilot disarmed after landing
        self.target = (self.x, self.y, altitude)
        self.mode = "TAKING_OFF"

    def go_to(self, x, y, z):
        self.commands_received.append(("go_to", x, y, z))
        self.target = (x, y, z)
        self.mode = "FLYING"

    def hold(self):
        self.commands_received.append(("hold",))
        self.target = (self.x, self.y, self.z)

    def land(self):
        self.commands_received.append(("land",))
        self.target = (self.x, self.y, 0.0)
        self.mode = "LANDING"

    # -- status checks (to be read from MAVLink telemetry) --
    def is_airborne(self):
        """Off the ground (anywhere in the air)."""
        return self.mode != "LANDED" and self.z > 0.1

    def has_arrived(self):
        """Reached the last takeoff altitude or go_to target."""
        return self.mode in ("TAKING_OFF", "FLYING") and self.at_target()

    def has_landed(self):
        return self.mode in ("LANDING", "LANDED") and self.z <= 0.01

    # -- pose source --
    def get_pose(self, now):
        self.advance_to(now)
        return Pose(self.x, self.y, self.z, 0.0, True, now)

    # -- fake physics --
    def at_target(self):
        if self.target is None:
            return True
        return math.dist((self.x, self.y, self.z), self.target) <= self.arrive_radius

    def advance_to(self, now):
        if self.last_update_time is None:
            self.last_update_time = now
            return
        elapsed = now - self.last_update_time
        self.last_update_time = now
        if self.target is None:
            return
        distance = math.dist((self.x, self.y, self.z), self.target)
        step = self.speed * elapsed
        if distance <= step:
            self.x, self.y, self.z = self.target
        else:
            fraction = step / distance
            self.x = self.x + (self.target[0] - self.x) * fraction
            self.y = self.y + (self.target[1] - self.y) * fraction
            self.z = self.z + (self.target[2] - self.z) * fraction
        if self.mode == "LANDING" and self.z <= 0.01:
            self.mode = "LANDED"
            self.armed = False  # ArduPilot disarms after landing


class FakeCamera:
    """Sees cubes (and the start-area marker) within view_radius of the drone.

    home: where the start-area marker is (default: the standard start zone's center).
    """

    def __init__(self, flight, cubes=(), home=None, view_radius=1.0, confidence=0.9):
        self.flight = flight                 # to know where the drone is
        self.cubes = list(cubes)             # list of (CubeColor, x, y)
        self.home = home if home is not None else home_position(MissionConfig())
        self.view_radius = view_radius
        self.confidence = confidence

    def visible(self, x, y):
        return math.hypot(x - self.flight.x, y - self.flight.y) <= self.view_radius

    def get_detections(self, now):
        detections = []
        for color, cube_x, cube_y in self.cubes:
            if self.visible(cube_x, cube_y):
                detections.append(Detection(color, cube_x, cube_y, 0.08, self.confidence, now))
        return detections

    def get_offset(self, target, now):
        """(dx, dy) from the drone to target, or None if it isn't in view."""
        if target == "start":
            target_x, target_y = self.home
            if self.visible(target_x, target_y):
                return (target_x - self.flight.x, target_y - self.flight.y)
            return None
        for color, cube_x, cube_y in self.cubes:
            if color == target and self.visible(cube_x, cube_y):
                return (cube_x - self.flight.x, cube_y - self.flight.y)
        return None


class FakeVoice:
    """Delivers scripted commands at set times, each exactly once.

    script: list of (time_in_seconds, command_dict), e.g.
        [(0.0, {"kind": "target", "color": CubeColor.YELLOW}),
         (0.0, {"kind": "start"})]
    """

    def __init__(self, script=()):
        self.pending = sorted(script, key=lambda item: item[0])

    def get_commands(self, now):
        due = []
        while self.pending and self.pending[0][0] <= now:
            due.append(self.pending.pop(0)[1])
        return due


class FakeClaw:
    """A claw that takes travel_time to move.

    failed_closes: how many close attempts fail (FAULT) before one works.
    drop_at:       mission time when a held cube falls out (None = never).
    """

    def __init__(self, travel_time=0.5, reply_timeout=1.0, failed_closes=0, drop_at=None):
        self.travel_time = travel_time
        self.reply_timeout = reply_timeout
        self.failed_closes_left = failed_closes
        self.drop_at = drop_at
        self.state = "OPEN"
        self.moving_to = None
        self.command_time = None
        self.will_fail = False
        self.holding = False
        self.close_attempts = 0

    def send_open(self, now):
        self.start_moving("OPEN", now)
        self.will_fail = False
        self.holding = False

    def send_close(self, now):
        self.close_attempts = self.close_attempts + 1
        self.start_moving("CLOSED", now)
        self.will_fail = self.failed_closes_left > 0
        if self.will_fail:
            self.failed_closes_left = self.failed_closes_left - 1

    def start_moving(self, final_state, now):
        self.state = "MOVING"
        self.moving_to = final_state
        self.command_time = now

    def get_state(self, now):
        if self.state == "MOVING":
            waited = now - self.command_time
            if self.will_fail and waited >= self.reply_timeout:
                self.state = "FAULT"
            elif not self.will_fail and waited >= self.travel_time:
                self.state = self.moving_to
                self.holding = self.moving_to == "CLOSED"
        return self.state

    def has_cube(self, now):
        if self.holding and self.drop_at is not None and now >= self.drop_at:
            self.holding = False
        return self.holding


class FakePayload:
    """The RFID/NFC reader (Payload). Each read attempt takes read_time.

    failed_reads: how many attempts find no tag before one succeeds.
    reported:     every message sent to the ground station, for tests.
    """

    def __init__(self, message="DELIVER TO START", read_time=0.5, failed_reads=0):
        self.message = message
        self.read_time = read_time
        self.failed_reads_left = failed_reads
        self.started_at = None
        self.attempts = 0
        self.reported = []

    def report_message(self, message):
        self.reported.append(message)

    def start_read(self, now):
        self.attempts = self.attempts + 1
        self.started_at = now

    def get_result(self, now):
        if self.started_at is None or now - self.started_at < self.read_time:
            return None
        self.started_at = None
        if self.failed_reads_left > 0:
            self.failed_reads_left = self.failed_reads_left - 1
            return "FAILED"
        return self.message
