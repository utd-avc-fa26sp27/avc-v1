"""Tests for the camera adapter: drone-relative sightings -> field positions."""

import math

import pytest

from command_center.adapters.camera_adapter import CameraAdapter, body_to_field
from command_center.types import CubeColor, Pose


class FakeDetector:
    def __init__(self):
        self.queued = []

    def poll(self, now):
        sightings = self.queued
        self.queued = []
        return sightings


class FixedPose:
    def __init__(self, x, y, z, yaw):
        self.pose = Pose(x, y, z, yaw, True, 0.0)

    def get_pose(self, now):
        return self.pose


def cube(color, forward, left, timestamp, down=1.2, confidence=0.9):
    return {"kind": "cube", "color": color, "forward": forward, "left": left,
            "down": down, "confidence": confidence, "timestamp": timestamp}


def make_adapter(x=5.0, y=5.0, z=1.3, yaw=0.0):
    detector = FakeDetector()
    return CameraAdapter(detector, FixedPose(x, y, z, yaw), log=lambda line: None), detector


# -- the geometry ---------------------------------------------------------------------


def test_facing_plus_x_forward_is_plus_x_and_left_is_plus_y():
    pose = Pose(5.0, 5.0, 1.3, 0.0, True, 0.0)
    assert body_to_field(pose, 1.0, 0.0, 1.2) == pytest.approx((6.0, 5.0, 0.1))
    assert body_to_field(pose, 0.0, 1.0, 1.2) == pytest.approx((5.0, 6.0, 0.1))


def test_facing_plus_y_forward_is_plus_y_and_left_is_minus_x():
    pose = Pose(5.0, 5.0, 1.3, math.pi / 2, True, 0.0)
    assert body_to_field(pose, 1.0, 0.0, 1.2) == pytest.approx((5.0, 6.0, 0.1))
    assert body_to_field(pose, 0.0, 1.0, 1.2) == pytest.approx((4.0, 5.0, 0.1))


# -- get_detections -----------------------------------------------------------------------


def test_sightings_become_field_detections_with_capture_time():
    adapter, detector = make_adapter()
    detector.queued = [cube("RED", 1.0, 0.5, timestamp=9.9)]
    (found,) = adapter.get_detections(10.0)
    assert found.color == CubeColor.RED
    assert (found.x, found.y) == pytest.approx((6.0, 5.5))
    assert found.timestamp == 9.9          # capture time, not "now" (Search contract)
    assert found.confidence == 0.9


def test_only_new_sightings_are_returned_each_cycle():
    adapter, detector = make_adapter()
    detector.queued = [cube("red", 1.0, 0.0, timestamp=0.0)]
    assert len(adapter.get_detections(0.1)) == 1
    assert adapter.get_detections(0.2) == []


def test_unknown_colors_are_skipped_and_noted_once():
    adapter, detector = make_adapter()
    detector.queued = [cube("green", 1.0, 0.0, timestamp=0.0), cube("green", 1.0, 0.0, 0.0)]
    assert adapter.get_detections(0.1) == []
    assert adapter.unknown_colors == ["green"]


# -- get_offset (centering) --------------------------------------------------------------


def test_offset_to_a_recent_cube():
    adapter, detector = make_adapter()
    detector.queued = [cube("yellow", 0.3, -0.2, timestamp=1.0)]
    assert adapter.get_offset(CubeColor.YELLOW, 1.1) == pytest.approx((0.3, -0.2))


def test_offset_is_none_when_the_sighting_is_too_old():
    adapter, detector = make_adapter()
    detector.queued = [cube("yellow", 0.3, -0.2, timestamp=1.0)]
    adapter.get_detections(1.1)
    assert adapter.get_offset(CubeColor.YELLOW, 1.6) is None


def test_offset_is_none_for_a_color_never_seen():
    adapter, detector = make_adapter()
    assert adapter.get_offset(CubeColor.BLUE, 0.0) is None


def test_offset_to_the_start_zone():
    adapter, detector = make_adapter()
    detector.queued = [{"kind": "start_marker", "forward": -0.4, "left": 0.1, "down": 1.0,
                        "timestamp": 2.0}]
    assert adapter.get_offset("start", 2.1) == pytest.approx((-0.4, 0.1))
