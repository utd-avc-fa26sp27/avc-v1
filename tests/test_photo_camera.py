"""Tests for the simulated camera (sim/photo_camera.py).

Most tests use a stand-in model so they run anywhere. The last test runs
Isaac's REAL trained model on every photo; it skips itself if the YOLO
library or best.pt isn't available.
"""

import os

import pytest

from command_center.adapters.camera_adapter import CameraAdapter
from command_center.fakes import FakeClaw, FakeFlight, FakePayload, FakeVoice
from command_center.hub import Hub, Modules, State
from command_center.mission_config import MissionConfig, home_position
from command_center.mission_setup import build_search
from command_center.types import CubeColor, Pose
from sim.photo_camera import WEIGHTS_PATHS, SimulatedCamera, load_cube_model, photos_for

HOME = (0.762, 0.762)


class StubModel:
    """Answers like the real model, from a fixed table; counts how often it runs."""

    def __init__(self, answers=None):
        self.answers = answers or {}       # photo color -> [(color, confidence, box)]
        self.runs = []

    def detect(self, photo_path):
        self.runs.append(os.path.basename(photo_path))
        color = os.path.basename(photo_path).split("_")[0]
        return self.answers.get(color, [(color, 0.95, (0, 0, 10, 10))])


class Drone:
    """A drone that sits wherever the test puts it."""

    def __init__(self, x=5.0, y=5.0, z=1.3, yaw=0.0):
        self.pose = Pose(x, y, z, yaw, True, 0.0)

    def move_to(self, x, y):
        self.pose = Pose(x, y, self.pose.z, self.pose.yaw, True, 0.0)

    def get_pose(self, now):
        return self.pose


def make_camera(model=None, cubes=((CubeColor.RED, 5.3, 5.0),)):
    drone = Drone()
    camera = SimulatedCamera(drone, cubes, HOME, model=model, log=lambda line: None)
    return camera, drone


# -- what's in view --------------------------------------------------------------------


def test_cube_in_view_is_reported_relative_to_the_drone():
    camera, drone = make_camera(StubModel())
    (sighting,) = camera.poll(0.0)
    assert sighting["color"] == "red"
    assert (sighting["forward"], sighting["left"]) == pytest.approx((0.3, 0.0))
    assert sighting["down"] == pytest.approx(1.3 - 0.1524)
    assert sighting["timestamp"] == 0.0


def test_cube_out_of_view_is_not_reported():
    camera, drone = make_camera(StubModel(), cubes=((CubeColor.RED, 9.0, 9.0),))
    assert camera.poll(0.0) == []


def test_start_zone_is_reported_when_in_view():
    camera, drone = make_camera(StubModel(), cubes=())
    drone.move_to(1.0, 1.0)
    (marker,) = camera.poll(0.0)
    assert marker["kind"] == "start_marker"


# -- the model -------------------------------------------------------------------------


def test_model_runs_once_per_visit_not_every_tick():
    model = StubModel()
    camera, drone = make_camera(model)
    for tick in range(20):
        camera.poll(tick * 0.1)
    assert len(model.runs) == 1


def test_a_new_visit_takes_a_new_picture_with_another_photo():
    model = StubModel()
    camera, drone = make_camera(model)
    camera.poll(0.0)
    drone.move_to(9.0, 9.0)           # fly away
    camera.poll(1.0)
    drone.move_to(5.0, 5.0)           # come back
    camera.poll(2.0)
    assert model.runs == ["red_1.jpg", "red_2.jpg"]


def test_what_the_model_says_is_what_the_mission_gets():
    """A mislabel passes through: the real drone would get it wrong too."""
    camera, drone = make_camera(StubModel({"red": [("yellow", 0.6, None)]}))
    (sighting,) = camera.poll(0.0)
    assert sighting["color"] == "yellow"
    assert sighting["confidence"] == 0.6


def test_a_model_miss_means_no_sighting():
    camera, drone = make_camera(StubModel({"red": []}))
    assert camera.poll(0.0) == []


def test_without_a_model_the_true_color_is_used():
    camera, drone = make_camera(model=None)
    (sighting,) = camera.poll(0.0)
    assert sighting["color"] == "red"
    assert camera.last_look.source == "true color (no model)"


def test_every_color_has_photos():
    for color in ("red", "blue", "yellow", "black"):
        assert len(photos_for(color)) >= 1, color


# -- plugged into the hub ---------------------------------------------------------------


def test_whole_mission_with_the_simulated_camera_and_adapter():
    config = MissionConfig()
    flight = FakeFlight()
    model = StubModel()
    camera = SimulatedCamera(flight, [(CubeColor.YELLOW, 9.5, 7.0), (CubeColor.RED, 3.0, 4.0)],
                             home_position(config), model=model, log=lambda line: None)
    hub = Hub(Modules(
        search=build_search(config),
        pose_source=flight,
        camera=CameraAdapter(camera, flight, log=lambda line: None),
        voice=FakeVoice([(0.0, {"kind": "target", "color": CubeColor.YELLOW}),
                         (0.0, {"kind": "start"})]),
        flight=flight,
        claw=FakeClaw(),
        payload=FakePayload(),
    ), config, log=lambda line: None)

    now = 0.0
    while hub.state != State.FINISH and now < 900:
        hub.tick(now)
        now = round(now + 0.1, 6)

    assert hub.cube_retrieved
    assert hub.target_color == CubeColor.YELLOW
    assert abs(flight.x - 9.5) > 5          # flew home with it
    assert "yellow_1.jpg" in model.runs     # the model looked at a real photo


# -- Isaac's real model (skips where unavailable) ---------------------------------------


def test_real_model_recognizes_every_photo():
    pytest.importorskip("ultralytics")
    if not any(os.path.exists(path) for path in WEIGHTS_PATHS):
        pytest.skip("best.pt not in the repo")
    model = load_cube_model(log=lambda line: None)
    for color in ("red", "blue", "yellow", "black"):
        for photo in photos_for(color):
            found = model.detect(photo)
            assert [c for c, conf, box in found] == [color], photo
