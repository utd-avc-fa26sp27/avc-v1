"""A simulated down-facing camera that runs Isaac's REAL cube model on REAL photos.

When the simulated drone flies within view_radius of a cube, this "takes a
picture": it picks one of the team's photos of a cube that color (sim/photos/)
and runs the trained YOLO model (best.pt) on it. The MODEL decides whether a
cube is there and what color it is; only WHERE it is comes from the
simulation (there's no real camera to measure it). If the model misses or
mislabels, the mission sees exactly that, like the real drone would.

The model runs once each time a cube comes into view (not every tick), so
the simulation stays fast. If the YOLO library (ultralytics) isn't installed,
it falls back to "the true color, 90% sure" and says so in the log.

Plugs into the camera adapter as its detector:

    model = load_cube_model()                        # None if unavailable
    camera = SimulatedCamera(flight, cubes, home=(0.76, 0.76), model=model)
    adapter = CameraAdapter(camera, pose_source=flight)
"""

from __future__ import annotations

import math
import os

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PHOTOS_DIR = os.path.join(REPO_ROOT, "sim", "photos")

# Where the trained model may be: the tidy spot first, then where training left it.
WEIGHTS_PATHS = [
    os.path.join(REPO_ROOT, "Vision", "Model", "best.pt"),
    os.path.join(REPO_ROOT, "Vision", "Training Output", "runs", "dice", "weights", "best.pt"),
]

CUBE_TOP_M = 0.1524          # 6-inch dice: the top face is this high off the floor
FALLBACK_CONFIDENCE = 0.9    # used when the model isn't available


class CubeModel:
    """Isaac's trained YOLO model. detect(photo) -> [(color, confidence, box), ...]

    The model's class names are "die-black", "die-yellow", "die-blue", "die-red";
    the "die-" is dropped so colors match the hub's ("red", ...).
    box: (x1, y1, x2, y2) in photo pixels, for drawing.
    """

    def __init__(self, weights_path, confidence=0.5):
        from ultralytics import YOLO   # only needed when the model is used

        self.weights_path = weights_path
        self.confidence = confidence
        self.yolo = YOLO(weights_path)

    def detect(self, photo_path):
        result = self.yolo.predict(photo_path, conf=self.confidence, verbose=False, device="cpu")[0]
        found = []
        for box in result.boxes:
            name = self.yolo.names[int(box.cls)]
            color = name.replace("die-", "")
            x1, y1, x2, y2 = [float(v) for v in box.xyxy[0]]
            found.append((color, round(float(box.conf), 2), (x1, y1, x2, y2)))
        return found


def load_cube_model(weights_path=None, log=print):
    """The trained model, ready to use, or None (with the reason logged)."""
    if weights_path is None:
        for candidate in WEIGHTS_PATHS:
            if os.path.exists(candidate):
                weights_path = candidate
                break
    if weights_path is None or not os.path.exists(weights_path):
        log("camera: trained model (best.pt) not found; using true colors")
        return None
    try:
        model = CubeModel(weights_path)
    except ImportError:
        log("camera: YOLO library not installed (pip install ultralytics); using true colors")
        return None
    warm_up_photo = photos_for("red")[0]
    model.detect(warm_up_photo)      # the first run is slow; do it before the mission
    log("camera: running the trained model " + os.path.relpath(weights_path, REPO_ROOT))
    return model


def photos_for(color, photos_dir=PHOTOS_DIR):
    """The photos of one color: files named <color>_<n>.jpg."""
    names = sorted(name for name in os.listdir(photos_dir) if name.startswith(color + "_"))
    return [os.path.join(photos_dir, name) for name in names]


class Look:
    """One 'picture' of a cube: which photo was used and what the model found."""

    def __init__(self, true_color, photo, found, source, taken_at):
        self.true_color = true_color
        self.photo = photo
        self.found = found          # [(color, confidence, box), ...]
        self.source = source        # "model" or "true color (no model)"
        self.taken_at = taken_at


class SimulatedCamera:
    """flight: the simulated drone (anything with get_pose(now)).
    cubes: [(CubeColor or color name, x, y), ...] on the floor. The simulation
        may replace this list (a cube picked up leaves the floor).
    home: (x, y) of the start zone's center (the "start" marker).
    model: a CubeModel, or None to use the true colors.
    view_radius: meters from the drone the camera can see.
    """

    def __init__(self, flight, cubes, home, model=None, photos_dir=PHOTOS_DIR,
                 view_radius=1.0, log=print):
        self.flight = flight
        self.cubes = list(cubes)
        self.home = home
        self.model = model
        self.photos_dir = photos_dir
        self.view_radius = view_radius
        self.log = log
        self.looks = {}              # (color, x, y) -> its Look while that cube is in view
        self.photo_counter = {}      # color -> how many photos of it were used (to rotate)
        self.last_look = None        # the newest Look, for the display

    def poll(self, now):
        """What the camera sees right now, relative to the drone."""
        pose = self.flight.get_pose(now)
        sightings = []
        in_view_now = set()
        for color, cube_x, cube_y in self.cubes:
            color_name = getattr(color, "value", color)
            if not self.in_view(pose, cube_x, cube_y):
                continue
            key = (color_name, cube_x, cube_y)
            in_view_now.add(key)
            look = self.looks.get(key)
            if look is None:
                look = self.take_look(color_name, now)
                self.looks[key] = look
            forward, left = self.relative(pose, cube_x, cube_y)
            for seen_color, confidence, box in look.found:
                sightings.append({"kind": "cube", "color": seen_color, "forward": forward,
                                  "left": left, "down": pose.z - CUBE_TOP_M,
                                  "confidence": confidence, "timestamp": now})
        for key in list(self.looks):
            if key not in in_view_now:
                del self.looks[key]              # left the view: next visit is a new picture
        if self.in_view(pose, self.home[0], self.home[1]):
            forward, left = self.relative(pose, self.home[0], self.home[1])
            sightings.append({"kind": "start_marker", "forward": forward, "left": left,
                              "down": pose.z, "timestamp": now})
        return sightings

    def take_look(self, color_name, now):
        """Pick a photo of this color and let the model say what's in it."""
        photos = photos_for(color_name, self.photos_dir)
        used = self.photo_counter.get(color_name, 0)
        self.photo_counter[color_name] = used + 1
        photo = photos[used % len(photos)] if photos else None
        if self.model is not None and photo is not None:
            found = self.model.detect(photo)
            source = "model"
        else:
            found = [(color_name, FALLBACK_CONFIDENCE, None)]
            source = "true color (no model)"
        look = Look(color_name, photo, found, source, now)
        self.last_look = look
        seen = ", ".join("%s %.0f%%" % (c, 100 * conf) for c, conf, _ in found) or "nothing"
        self.log("camera: %s cube in view -> %s saw %s (%s)"
                 % (color_name, source, seen, os.path.basename(photo or "no photo")))
        return look

    def in_view(self, pose, x, y):
        return math.hypot(x - pose.x, y - pose.y) <= self.view_radius

    @staticmethod
    def relative(pose, x, y):
        """(forward, left) meters from the drone to (x, y), in the drone's directions."""
        dx = x - pose.x
        dy = y - pose.y
        forward = dx * math.cos(pose.yaw) + dy * math.sin(pose.yaw)
        left = -dx * math.sin(pose.yaw) + dy * math.cos(pose.yaw)
        return forward, left
