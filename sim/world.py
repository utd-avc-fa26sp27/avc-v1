"""The simulated world: all the pretend hardware, kept consistent.

The hub, Search and every adapter are real code. What's pretend is the
physical layer: the drone flying, cubes on the floor, and the claw and NFC
boards. SimWorld builds those stand-ins, wires the REAL adapters to them,
and moves the "props" each tick so everything agrees:

    - A cube is on the floor until the claw closes while the drone sits on
      it; then it's carried (the camera stops seeing it on the floor).
    - The NFC tag is in range only while a cube is carried.
    - If the claw opens while carrying, the cube is set down where the drone is.

Analogy: a stage manager. The actors (adapters) are real; the stage manager
moves the props and fires the cues when an actor really picks something up.

Any board can be the REAL one instead (a USB port): claw_port="/dev/ttyUSB0",
nfc_port="/dev/ttyUSB1". The adapters don't change.

    world = SimWorld(config, cubes=[(CubeColor.RED, 3.0, 10.8), ...], model=load_cube_model())
    hub = Hub(world.modules(search, voice), config)
    every tick:  hub.tick(now); world.update(now)

FLIGHT: simulated (command_center/fakes.py FakeFlight) for now.
TODO (next semester): a flight adapter on Hudson's movement/movement.py,
using command_center/field_frame.py to convert field <-> NED. The flight
slot's calls are listed in Modules (hub.py); FakeFlight shows the behavior.
"""

from __future__ import annotations

import math

from command_center.adapters.camera_adapter import CameraAdapter
from command_center.adapters.claw_adapter import ClawAdapter
from command_center.adapters.payload_adapter import PayloadAdapter
from command_center.fakes import FakeFlight
from command_center.hub import Modules
from command_center.mission_config import home_position
from sim.claw_esp32 import SimulatedClawEsp32
from sim.nfc_esp32 import SimulatedNfcEsp32
from sim.photo_camera import SimulatedCamera

GRAB_RADIUS_M = 0.4      # the claw grabs a cube if the drone sits within this of it
ON_GROUND_M = 0.05       # drone height that counts as landed


class Cube:
    def __init__(self, color, x, y):
        self.color = color
        self.x = x
        self.y = y
        self.carried = False


class SimWorld:
    """config: MissionConfig. cubes: [(CubeColor, x, y), ...] in field meters.
    model: the cube model for the camera (sim.photo_camera.load_cube_model()) or None.
    claw_port / nfc_port: a USB port to use the REAL board instead of a simulated one.
    """

    def __init__(self, config, cubes, model=None, claw_port=None, nfc_port=None,
                 nfc_message="DELIVER TO START", flight_speed=1.0, log=print, drone_port=None):
        self.config = config
        self.log = log
        self.now = 0.0
        self.cubes = [Cube(color, x, y) for color, x, y in cubes]
        self.carried = None                       # the Cube in the claw, if any

        self.drone = FakeFlight(speed=flight_speed)

        self.camera_view = SimulatedCamera(self.drone, self.floor_cubes(),
                                           home_position(config), model=model, log=log)
        self.camera = CameraAdapter(self.camera_view, self.drone, log=log)

        self.drone_board = None
        if drone_port:
            # One ESP32 for claw + NFC + voice (drone-esp32/): one port, shared.
            from command_center.adapters.drone_board import DroneBoard, TextClawAdapter
            log("drone board: opening " + drone_port + " (claw + NFC; the ESP32 reboots, ~2 s)")
            self.drone_board = DroneBoard.open(drone_port)
            self.claw_board = None
            self.claw = TextClawAdapter(self.drone_board.view())
            self.claw_label = "real claw (drone board) on " + drone_port
            self.nfc_board = None
            self.payload = PayloadAdapter(self.drone_board.view(), log=log)
            self.nfc_label = "real NFC (drone board) on " + drone_port
        elif claw_port:
            log("claw: opening the REAL claw on " + claw_port + " (the ESP32 reboots, ~2 s)")
            self.claw_board = None
            self.claw = ClawAdapter.open(claw_port)
            self.claw_label = "real claw on " + claw_port
        else:
            self.claw_board = SimulatedClawEsp32()
            self.claw = ClawAdapter(self.claw_board)
            self.claw_label = "claw adapter -> simulated ESP32"

        if drone_port:
            pass                                  # NFC set up with the drone board above
        elif nfc_port:
            log("NFC: opening the REAL reader on " + nfc_port)
            self.nfc_board = None
            self.payload = PayloadAdapter.open(nfc_port, log=log)
            self.nfc_label = "real NFC reader on " + nfc_port
        else:
            self.nfc_board = SimulatedNfcEsp32(tag_in_range=self.holding_a_cube,
                                               message=nfc_message)
            self.payload = PayloadAdapter(self.nfc_board, log=log)
            self.nfc_label = "NFC adapter -> simulated reader"

    # -- what main.py uses -------------------------------------------------------

    def modules(self, search, voice):
        """The hub's plugs: real adapters on this world's hardware."""
        return Modules(search=search, pose_source=self.drone, camera=self.camera,
                       voice=voice, flight=self.drone, claw=self.claw, payload=self.payload)

    def update(self, now):
        """Move the props after each hub tick: pick up or set down cubes."""
        self.now = now
        claw_state = self.claw.get_state(now)
        if self.carried is None and claw_state == "CLOSED" and self.drone.z <= ON_GROUND_M:
            cube = self.cube_under_drone()
            if cube is not None:
                cube.carried = True
                self.carried = cube
                self.camera_view.cubes = self.floor_cubes()
                self.log("world: the claw is holding the %s cube" % color_name(cube.color))
        elif self.carried is not None and claw_state == "OPEN":
            cube = self.carried
            cube.x = self.drone.x
            cube.y = self.drone.y
            cube.carried = False
            self.carried = None
            self.camera_view.cubes = self.floor_cubes()
            self.log("world: the %s cube was set down" % color_name(cube.color))
        if self.carried is not None:              # it travels with the drone
            self.carried.x = self.drone.x
            self.carried.y = self.drone.y

    def close(self):
        if self.drone_board is not None:
            self.drone_board.close()
            return
        if self.claw_board is None:
            self.claw.close()
        if self.nfc_board is None:
            self.payload.close()

    # -- inside ------------------------------------------------------------------

    def holding_a_cube(self):
        return self.carried is not None

    def floor_cubes(self):
        return [(cube.color, cube.x, cube.y) for cube in self.cubes if not cube.carried]

    def cube_under_drone(self):
        for cube in self.cubes:
            if not cube.carried and math.hypot(cube.x - self.drone.x,
                                               cube.y - self.drone.y) <= GRAB_RADIUS_M:
                return cube
        return None


def color_name(color):
    return getattr(color, "value", color)
