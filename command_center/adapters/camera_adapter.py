"""Camera adapter: plugs cube detection into the hub's camera slot.

Outside (what the hub calls, see Modules in hub.py):
    get_detections(now) -> list of Detection: new cube sightings this cycle,
        in the FIELD frame, stamped with the time the image was captured
    get_offset(target, now) -> (dx, dy) meters from the drone to a cube of
        color `target` (a CubeColor), or to the start zone if target ==
        "start"; None if not seen recently

Inside: a DETECTOR that reports what the camera sees RELATIVE TO THE DRONE.
This adapter places those sightings on the field using the drone's pose.

Analogy: the detector is a spotter in the passenger seat ("red cube, two
o'clock, close"); this adapter is the navigator who knows where the car is
and marks the cube on the map.

DETECTOR: any object with poll(now) -> list of new sightings (never waits).
Each sighting is a dict:
    {"kind": "cube", "color": "red", "forward": 0.8, "left": -0.2,
     "down": 1.15, "confidence": 0.92, "timestamp": 12.3}
    {"kind": "start_marker", "forward": 0.4, "left": 0.1, "down": 1.0,
     "timestamp": 12.3}
    forward / left / down: meters from the drone, in the drone's own
        directions (forward = where the nose points, down = toward the floor)
    timestamp: when the image was CAPTURED (hub clock seconds)

Detectors:
    sim/photo_camera.py: SimulatedCamera. Runs Isaac's trained YOLO model
        (best.pt) on real cube photos when the simulated drone is over a cube.
    TODO (next semester): a ZED detector for the real drone, built on Isaac's
        Vision/detection.py (ZEDYOLODetector). It reports PIXEL offsets; turn
        them into meters with the ZED's depth, as Vision/test_model.py
        already does (camera frame -> drone frame: forward = -Y, left = -X,
        down = Z, for a down-facing camera with the image top toward the nose).
        Only one program can open the ZED: share it with the position feed
        (movement / zed_to_cube).
"""

from __future__ import annotations

import math

from command_center.types import CubeColor, Detection


def body_to_field(pose, forward, left, down):
    """Field (x, y, z) of a point seen forward/left/down meters from the drone.

    Field frame: yaw 0 = +x, counter-clockwise positive (Search contract).
    The drone's forward direction is (cos yaw, sin yaw); left is 90 degrees
    counter-clockwise from that: (-sin yaw, cos yaw).
    """
    cos_yaw = math.cos(pose.yaw)
    sin_yaw = math.sin(pose.yaw)
    x = pose.x + forward * cos_yaw - left * sin_yaw
    y = pose.y + forward * sin_yaw + left * cos_yaw
    z = pose.z - down
    return x, y, z


class CameraAdapter:
    """detector: see this file's docstring. pose_source: get_pose(now) -> Pose.
    max_age: seconds a sighting stays usable for get_offset (centering).
    """

    def __init__(self, detector, pose_source, max_age=0.5, log=print):
        self.detector = detector
        self.pose_source = pose_source
        self.max_age = max_age
        self.log = log
        self.latest_cube = {}          # CubeColor -> its newest Detection
        self.latest_marker = None      # (x, y, timestamp) of the start zone
        self.unknown_colors = []       # colors the detector named that we don't know

    # -- what the hub calls -------------------------------------------------

    def get_detections(self, now):
        """This cycle's new cube sightings, in the field frame."""
        return self.refresh(now)

    def get_offset(self, target, now):
        self.refresh(now)
        if target == "start":
            if self.latest_marker is None:
                return None
            x, y, seen_at = self.latest_marker
        else:
            detection = self.latest_cube.get(target)
            if detection is None:
                return None
            x, y, seen_at = detection.x, detection.y, detection.timestamp
        if now - seen_at > self.max_age:
            return None
        pose = self.pose_source.get_pose(now)
        return (x - pose.x, y - pose.y)

    # -- inside -------------------------------------------------------------

    def refresh(self, now):
        """Read new sightings from the detector and place them on the field."""
        sightings = self.detector.poll(now)
        if not sightings:
            return []
        pose = self.pose_source.get_pose(now)
        new_detections = []
        for sighting in sightings:
            x, y, z = body_to_field(pose, sighting["forward"], sighting["left"], sighting["down"])
            if sighting.get("kind") == "start_marker":
                self.latest_marker = (x, y, sighting["timestamp"])
                continue
            try:
                color = CubeColor(str(sighting["color"]).lower())
            except ValueError:
                if sighting["color"] not in self.unknown_colors:
                    self.log("camera: unknown color " + repr(sighting["color"]) + " ignored")
                    self.unknown_colors.append(sighting["color"])
                continue
            detection = Detection(color, x, y, z, sighting["confidence"], sighting["timestamp"])
            self.latest_cube[color] = detection
            new_detections.append(detection)
        return new_detections
