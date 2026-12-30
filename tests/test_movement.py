"""movement/movement.py: exactly what it sends to the flight controller today.

Why these exist: this is the code that will fly the drone, and the flight
adapter will be built on it. If a later cleanup changes a sign, a unit or a
limit by accident, one of these tests fails.

What they DON'T prove: that the drone really moves as expected. That needs
ArduPilot's simulator (SITL) and then the lab. See docs/lab_checklist.md.

Nothing real is needed:
    - FakeCube stands in for the flight controller. It builds each message with
      the real MAVLink library (pymavlink), then keeps it instead of sending it.
    - A pretend pyzed stands in for the ZED camera's library.
    - FakeTime stands in for the clock, so a 3-second wait takes no time.

Reminder: in movement.py, "cube" is the Cube Orange flight controller, not the
colored box.
"""

import importlib.util
import math
import os
import sys
import types

import pytest

pytest.importorskip("pymavlink", reason="needs pymavlink (pip install pymavlink)")
np = pytest.importorskip("numpy")
from pymavlink import mavutil  # noqa: E402

mavlink = mavutil.mavlink
MOVEMENT_PATH = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                             "movement", "movement.py")


# -- stand-ins ----------------------------------------------------------------


class FakeTime:
    """Replaces the time module inside movement.py: sleeping just moves the clock."""

    def __init__(self):
        self.now = 1000.0

    def time(self):
        return self.now

    def sleep(self, seconds):
        self.now = self.now + seconds

    def strftime(self, text_format):
        return "12:00:00"


class FakeCube:
    """A pretend flight controller connection.

    sent:    every message movement.py sent, in order
    replies: messages it will answer with, in order
    """

    target_system = 1
    target_component = 1

    def __init__(self, replies=()):
        self.sent = []
        self.replies = list(replies)
        self.heartbeat_waits = 0
        self.mav = mavlink.MAVLink(None, srcSystem=255)
        self.mav.send = self.keep

    def keep(self, message, force_mavlink1=False):
        message.pack(self.mav)          # raises if a value doesn't fit the message
        self.sent.append(message)

    def recv_match(self, type=None, blocking=False):
        assert blocking is False        # a blocking read would hold the shared lock
        for i in range(len(self.replies)):
            if self.replies[i].get_type() == type:
                return self.replies.pop(i)
        return None

    def mode_mapping(self):
        return {"STABILIZE": 0, "GUIDED": 4, "LAND": 9}

    def wait_heartbeat(self):
        self.heartbeat_waits = self.heartbeat_waits + 1


def ack(command, result=mavlink.MAV_RESULT_ACCEPTED):
    return mavlink.MAVLink_command_ack_message(command, result)


def heartbeat(mode_number):
    return mavlink.MAVLink_heartbeat_message(mavlink.MAV_TYPE_QUADROTOR,
                                             mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA,
                                             0, mode_number, 0, 3)


def position(x, y, z):
    return mavlink.MAVLink_local_position_ned_message(0, x, y, z, 0, 0, 0)


@pytest.fixture
def movement(monkeypatch):
    """movement.py, loaded with a pretend pyzed and a pretend clock."""
    fake_sl = types.ModuleType("pyzed.sl")
    fake_pyzed = types.ModuleType("pyzed")
    fake_pyzed.sl = fake_sl
    monkeypatch.setitem(sys.modules, "pyzed", fake_pyzed)
    monkeypatch.setitem(sys.modules, "pyzed.sl", fake_sl)

    spec = importlib.util.spec_from_file_location("movement_under_test", MOVEMENT_PATH)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    monkeypatch.setattr(module, "time", FakeTime())
    return module


def command_params(message):
    return [message.param1, message.param2, message.param3, message.param4,
            message.param5, message.param6, message.param7]


# -- connecting -----------------------------------------------------------------


def test_connect_opens_the_configured_port_and_waits_for_a_heartbeat(movement, monkeypatch):
    cube = FakeCube()
    opened = []

    def open_connection(port, baud):
        opened.append((port, baud))
        return cube

    monkeypatch.setattr(movement.mavutil, "mavlink_connection", open_connection)
    assert movement.connect() is cube
    assert opened == [("/dev/ttyACM0", 921600)]
    assert cube.heartbeat_waits == 1


# -- commands the flight controller answers ---------------------------------------

# (function name, arguments, the command it sends, the command's 7 parameters)
ANSWERED_COMMANDS = [
    ("setArm", (1,), mavlink.MAV_CMD_COMPONENT_ARM_DISARM, [1, 0, 0, 0, 0, 0, 0]),
    ("setArm", (0,), mavlink.MAV_CMD_COMPONENT_ARM_DISARM, [0, 0, 0, 0, 0, 0, 0]),
    ("takeoff", (1.5,), mavlink.MAV_CMD_NAV_TAKEOFF, [0, 0, 0, 0, 0, 0, 1.5]),
    ("land", (), mavlink.MAV_CMD_NAV_LAND, [0, 0, 0, 0, 0, 0, 0]),
    ("returnToLaunch", (), mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH, [0, 0, 0, 0, 0, 0, 0]),
]
COMMAND_NAMES = ["arm", "disarm", "takeoff", "land", "returnToLaunch"]


@pytest.mark.parametrize("name, arguments, command, params", ANSWERED_COMMANDS, ids=COMMAND_NAMES)
def test_command_is_sent_once_and_accepted(movement, name, arguments, command, params):
    cube = FakeCube(replies=[ack(command)])
    assert getattr(movement, name)(cube, *arguments) is True
    assert len(cube.sent) == 1
    message = cube.sent[0]
    assert message.get_type() == "COMMAND_LONG"
    assert message.command == command
    assert command_params(message) == params
    assert (message.target_system, message.target_component) == (1, 1)
    assert message.confirmation == 0


@pytest.mark.parametrize("name, arguments, command, params", ANSWERED_COMMANDS, ids=COMMAND_NAMES)
def test_command_that_is_refused_returns_false(movement, name, arguments, command, params):
    cube = FakeCube(replies=[ack(command, mavlink.MAV_RESULT_DENIED)])
    assert getattr(movement, name)(cube, *arguments) is False


@pytest.mark.parametrize("name, arguments, command, params", ANSWERED_COMMANDS, ids=COMMAND_NAMES)
def test_command_without_an_answer_gives_up_after_3_seconds(movement, name, arguments, command,
                                                            params):
    """The hub can't wait this long: the flight adapter has to allow for it."""
    cube = FakeCube()
    started = movement.time.now
    assert getattr(movement, name)(cube, *arguments) is False
    assert movement.time.now - started == pytest.approx(3.0, abs=0.1)
    assert len(cube.sent) == 1                       # it isn't sent again


def test_an_answer_to_a_different_command_does_not_count(movement):
    cube = FakeCube(replies=[ack(mavlink.MAV_CMD_NAV_LAND)])
    assert movement.setArm(cube, 1) is False
    cube = FakeCube(replies=[ack(mavlink.MAV_CMD_NAV_LAND),
                             ack(mavlink.MAV_CMD_COMPONENT_ARM_DISARM)])
    assert movement.setArm(cube, 1) is True


# -- takeoff height ---------------------------------------------------------------


@pytest.mark.parametrize("altitude", [0, -1, 50.1, 1000])
def test_takeoff_outside_the_limits_sends_nothing(movement, altitude):
    cube = FakeCube()
    assert movement.takeoff(cube, altitude) is False
    assert cube.sent == []


def test_takeoff_exactly_at_the_limit_is_allowed(movement):
    """The limit is 50 m today, far above this mission's 1.3 m (lab checklist, item 7)."""
    assert movement.MAX_ALTITUDE == 50
    cube = FakeCube(replies=[ack(mavlink.MAV_CMD_NAV_TAKEOFF)])
    assert movement.takeoff(cube, 50) is True


# -- flight modes -------------------------------------------------------------------


def test_mode_change_is_confirmed_by_a_heartbeat(movement):
    cube = FakeCube(replies=[heartbeat(0), heartbeat(4)])     # still STABILIZE, then GUIDED
    assert movement.controlMode(cube, "GUIDED") is True
    assert len(cube.sent) == 1
    message = cube.sent[0]
    assert message.get_type() == "SET_MODE"
    assert message.custom_mode == 4
    assert message.base_mode == mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED


def test_mode_change_that_never_happens_gives_up_after_3_seconds(movement):
    cube = FakeCube(replies=[heartbeat(0)])
    started = movement.time.now
    assert movement.controlMode(cube, "GUIDED") is False
    assert movement.time.now - started == pytest.approx(3.0, abs=0.1)


def test_unknown_mode_sends_nothing(movement):
    cube = FakeCube()
    assert movement.controlMode(cube, "NOT_A_MODE") is False
    assert cube.sent == []


# -- moving ---------------------------------------------------------------------------


def test_set_velocity_message(movement):
    cube = FakeCube()
    movement.setVelocity(cube, 0.5, -0.25, 0.125, yawDeg=90)
    assert len(cube.sent) == 1
    message = cube.sent[0]
    assert message.get_type() == "SET_POSITION_TARGET_LOCAL_NED"
    assert message.coordinate_frame == mavlink.MAV_FRAME_BODY_NED
    assert (message.vx, message.vy, message.vz) == (0.5, -0.25, 0.125)     # forward, right, DOWN
    assert message.yaw_rate == pytest.approx(math.pi / 2)                  # degrees -> radians
    # The mask says which fields to IGNORE. In use here: the 3 velocities and the turn rate.
    assert fields_in_use(message.type_mask) == ["vx", "vy", "vz", "yaw_rate"]


def test_move_relative_message(movement):
    cube = FakeCube()
    assert movement.moveRelative(cube, 1.0, -2.0, 0.5) is True
    assert len(cube.sent) == 1
    message = cube.sent[0]
    assert message.get_type() == "SET_POSITION_TARGET_LOCAL_NED"
    assert message.coordinate_frame == mavlink.MAV_FRAME_BODY_NED
    assert (message.x, message.y, message.z) == (1.0, -2.0, 0.5)           # forward, right, DOWN
    assert fields_in_use(message.type_mask) == ["x", "y", "z"]


def test_one_climb_over_the_limit_is_refused(movement):
    cube = FakeCube()
    assert movement.moveRelative(cube, 0, 0, -50.1) is False               # negative = up
    assert cube.sent == []


def test_known_gap_several_climbs_can_pass_the_limit(movement):
    """Not what we want, but what happens today (lab checklist, item 7). Each climb is
    checked alone, so together they can go over. When that's fixed, update this test."""
    cube = FakeCube()
    assert movement.moveRelative(cube, 0, 0, -40) is True
    assert movement.moveRelative(cube, 0, 0, -40) is True
    assert len(cube.sent) == 2


def fields_in_use(type_mask):
    """The fields a SET_POSITION_TARGET mask does NOT ignore."""
    names = ["x", "y", "z", "vx", "vy", "vz", "ax", "ay", "az", "force", "yaw", "yaw_rate"]
    in_use = []
    for bit in range(len(names)):
        ignored = type_mask & (1 << bit)
        if not ignored and names[bit] != "force":      # "force" is a switch, not a field
            in_use.append(names[bit])
    return in_use


# -- position ---------------------------------------------------------------------------


def test_sensor_check_passes_when_a_position_arrives(movement):
    assert movement.checkSensors(FakeCube(replies=[position(0.1, 0.2, -1.0)])) is True


def test_sensor_check_ignores_broken_positions_and_gives_up_after_5_seconds(movement):
    cube = FakeCube(replies=[position(math.nan, 0, 0), position(0, math.inf, 0)])
    started = movement.time.now
    assert movement.checkSensors(cube) is False
    assert movement.time.now - started == pytest.approx(5.0, abs=0.1)


def test_origin_is_sent_in_the_units_mavlink_expects(movement):
    cube = FakeCube()
    movement.setEKFOrigin(cube, lat=32.5, lon=-96.75, alt=200)
    message = cube.sent[0]
    assert message.get_type() == "SET_GPS_GLOBAL_ORIGIN"
    assert (message.latitude, message.longitude) == (325000000, -967500000)   # degrees x 10^7
    assert message.altitude == 200000                                         # millimeters


# -- the ZED camera's position feed -------------------------------------------------------

# How the camera is mounted: facing down, top of the image toward the drone's nose.
# Multiplying by this turns "how the drone is turned" into "how the camera is turned".
DRONE_TO_CAMERA = np.array([[0, 0, 1],
                            [0, 1, 0],
                            [-1, 0, 0]], dtype=float)


def turned_left(degrees):
    """The drone's rotation after turning left (counter-clockwise, seen from above)."""
    c, s = math.cos(math.radians(degrees)), math.sin(math.radians(degrees))
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def nose_up(degrees):
    c, s = math.cos(math.radians(degrees)), math.sin(math.radians(degrees))
    return np.array([[c, 0, -s], [0, 1, 0], [s, 0, c]])


def left_side_up(degrees):
    c, s = math.cos(math.radians(degrees)), math.sin(math.radians(degrees))
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


class NoMoreFrames(Exception):
    """Ends startSensorCollection, which otherwise runs forever."""


class Holder:
    """A value behind .get() and .r, the way pyzed returns them."""

    def __init__(self, value):
        self.r = value

    def get(self):
        return self.r


class FakePose:
    def get_translation(self):
        return Holder(self.place)

    def get_rotation_matrix(self):
        return Holder(self.rotation)


def install_fake_zed(movement, frames, opens=True):
    """frames: [(place, drone rotation), ...], or a string for a frame that fails:
    "no image" or "tracking lost". Place is meters forward, left, up."""
    remaining = list(frames)
    closed = []

    class Camera:
        def open(self, settings):
            return "SUCCESS" if opens else "FAILED"

        def enable_positional_tracking(self, settings):
            pass

        def grab(self):
            if not remaining:
                raise NoMoreFrames()
            self.frame = remaining.pop(0)
            return "FAILED" if self.frame == "no image" else "SUCCESS"

        def get_position(self, pose, reference):
            if self.frame == "tracking lost":
                return "SEARCHING"
            place, rotation = self.frame
            pose.place = np.array(place, dtype=float)
            pose.rotation = rotation @ DRONE_TO_CAMERA
            return "OK"

        def close(self):
            closed.append(True)

    sl = movement.sl
    sl.Camera = Camera
    sl.InitParameters = types.SimpleNamespace
    sl.PositionalTrackingParameters = types.SimpleNamespace
    sl.Pose = FakePose
    sl.COORDINATE_SYSTEM = types.SimpleNamespace(RIGHT_HANDED_Z_UP_X_FWD="z up, x forward")
    sl.UNIT = types.SimpleNamespace(METER="meter")
    sl.ERROR_CODE = types.SimpleNamespace(SUCCESS="SUCCESS")
    sl.POSITIONAL_TRACKING_STATE = types.SimpleNamespace(OK="OK")
    sl.REFERENCE_FRAME = types.SimpleNamespace(WORLD="world")
    return closed


def positions_sent(movement, frames):
    """Run the camera feed over these frames and return the messages it sent."""
    closed = install_fake_zed(movement, frames)
    cube = FakeCube()
    with pytest.raises(NoMoreFrames):
        movement.startSensorCollection(cube)
    assert closed == [True]                      # the camera is released when the feed stops
    for message in cube.sent:
        assert message.get_type() == "VISION_POSITION_ESTIMATE"
    return cube.sent


def test_position_goes_from_forward_left_up_to_forward_right_down(movement):
    message = positions_sent(movement, [((1.0, 2.0, 3.0), turned_left(0))])[0]
    assert (message.x, message.y, message.z) == pytest.approx((1.0, -2.0, -3.0))
    assert (message.roll, message.pitch, message.yaw) == pytest.approx((0, 0, 0))
    assert message.usec == 1000 * 1000000


def test_turning_left_is_sent_as_a_negative_yaw(movement):
    messages = positions_sent(movement, [((0, 0, 0), turned_left(0)),
                                         ((0, 0, 0), turned_left(90))])
    assert messages[1].yaw == pytest.approx(-math.pi / 2)


def test_tilting_is_sent_with_the_autopilots_signs(movement):
    """Autopilot: nose up = positive pitch, left side up (right side down) = positive roll."""
    messages = positions_sent(movement, [((0, 0, 0), nose_up(10)),
                                         ((0, 0, 0), left_side_up(-10))])
    assert messages[0].pitch == pytest.approx(math.radians(10))
    assert messages[1].roll == pytest.approx(math.radians(-10))


def test_the_starting_direction_counts_as_forward(movement):
    """Start turned 90 degrees left, then move that way: it's sent as pure forward."""
    messages = positions_sent(movement, [((0, 0, 0), turned_left(90)),
                                         ((0, 1.0, 0), turned_left(90))])
    assert messages[0].yaw == pytest.approx(0)
    assert (messages[1].x, messages[1].y) == pytest.approx((1.0, 0.0), abs=1e-6)


def test_bad_camera_frames_send_nothing(movement):
    good = ((0, 0, 0), turned_left(0))
    assert len(positions_sent(movement, ["no image", "tracking lost", good])) == 1


def test_a_camera_that_will_not_open_stops_with_a_message(movement):
    install_fake_zed(movement, [], opens=False)
    with pytest.raises(SystemExit, match="ZED open failed"):
        movement.startSensorCollection(FakeCube())
