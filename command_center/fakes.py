"""Stand-in modules so the hub runs on a laptop before the real ones exist.

Each fake does only what the hub calls (see Modules in hub.py), with simple
believable behavior. When a teammate's real module is ready, it replaces its
fake in the Modules bundle; nothing else in the hub changes.

These are also first-draft CONTRACTS: if a teammate's module can't offer
these calls, that's the conversation to have.
"""

from __future__ import annotations

import math

from command_center.types import Detection, Pose


class FakeFlight:
    """A drone that flies in straight lines at a fixed speed.

    Also serves as the pose source (get_pose), since in the fake world the
    drone always knows exactly where it is.
    Commands return right away; position updates whenever get_pose is called.
    """

    def __init__(self, speed=1.0, arrive_radius=0.15):
        self.speed = speed                   # m/s
        self.arrive_radius = arrive_radius   # meters
        self.x = 0.0
        self.y = 0.0
        self.z = 0.0
        self.target = None                   # (x, y, z) being flown to
        self.mode = "LANDED"                 # LANDED, TAKING_OFF, FLYING, LANDING
        self.last_update_time = None
        self.commands_received = []          # for tests: every command, in order

    # -- commands from the hub (send-and-return) --
    def takeoff(self, altitude):
        self.commands_received.append(("takeoff", altitude))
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

    # -- status checks --
    def is_airborne(self):
        return self.mode != "LANDED" and self.z > 0.1 and self.at_target()

    def has_arrived(self):
        return self.mode == "FLYING" and self.at_target()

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
        distance = math.dist((self.x, self.y, self.z), self.target)
        return distance <= self.arrive_radius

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


class FakeCamera:
    """Sees a cube when the drone is within view_radius of it (on the floor)."""

    def __init__(self, flight, cubes=(), view_radius=1.0, confidence=0.9):
        self.flight = flight                 # to know where the drone is
        self.cubes = list(cubes)             # list of (CubeColor, x, y)
        self.view_radius = view_radius
        self.confidence = confidence

    def get_detections(self, now):
        detections = []
        for color, cube_x, cube_y in self.cubes:
            distance = math.hypot(cube_x - self.flight.x, cube_y - self.flight.y)
            if distance <= self.view_radius:
                detections.append(Detection(color, cube_x, cube_y, 0.08, self.confidence, now))
        return detections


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
    """A claw that takes travel_time to move, or never answers if broken."""

    def __init__(self, travel_time=0.5, reply_timeout=1.0, broken=False):
        self.travel_time = travel_time
        self.reply_timeout = reply_timeout
        self.broken = broken
        self.state = "OPEN"
        self.moving_to = None
        self.command_time = None

    def send_open(self, now):
        self.start_moving("OPEN", now)

    def send_close(self, now):
        self.start_moving("CLOSED", now)

    def start_moving(self, final_state, now):
        self.state = "MOVING"
        self.moving_to = final_state
        self.command_time = now

    def get_state(self, now):
        if self.state == "MOVING":
            waited = now - self.command_time
            if self.broken and waited >= self.reply_timeout:
                self.state = "FAULT"
            elif not self.broken and waited >= self.travel_time:
                self.state = self.moving_to
        return self.state