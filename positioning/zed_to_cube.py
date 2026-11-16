import math
import time

import numpy as np
import pyzed.sl as sl
from pymavlink import mavutil

mav = mavutil.mavlink_connection('udpin:127.0.0.1:14551')
mav.wait_heartbeat()
print("Cube heartbeat ok")

zed = sl.Camera()
init = sl.InitParameters()
init.coordinate_system = sl.COORDINATE_SYSTEM.RIGHT_HANDED_Z_UP_X_FWD  # FLU
init.coordinate_units = sl.UNIT.METER
if zed.open(init) != sl.ERROR_CODE.SUCCESS:
    raise SystemExit("ZED open failed")
zed.enable_positional_tracking(sl.PositionalTrackingParameters())

pose = sl.Pose()

# Camera axes (ZED: x = optical axis, y = image-left, z = image-up) expressed in
# the drone body frame (FLU: x = forward, y = left, z = up) for a DOWN-facing
# camera with the top of the image toward the drone's nose.
# Columns are the body axes written in camera coordinates.
R_cb = np.array([[0, 0, -1],
                 [0, 1,  0],
                 [1, 0,  0]], dtype=float)

yaw0 = None
n = 0
while True:
    if zed.grab() != sl.ERROR_CODE.SUCCESS:
        continue
    if zed.get_position(pose, sl.REFERENCE_FRAME.WORLD) != sl.POSITIONAL_TRACKING_STATE.OK:
        continue

    p = pose.get_translation().get()
    R_wc = pose.get_rotation_matrix().r      # camera orientation in ZED world
    R_wb = R_wc @ R_cb                       # drone body orientation in ZED world

    roll = math.atan2(R_wb[2, 1], R_wb[2, 2])
    pitch = -math.asin(max(-1.0, min(1.0, R_wb[2, 0])))
    yaw = math.atan2(R_wb[1, 0], R_wb[0, 0])

    if yaw0 is None:                         # call the starting heading "zero"
        yaw0 = yaw
    c, s = math.cos(yaw0), math.sin(yaw0)
    xw = c * p[0] + s * p[1]
    yw = -s * p[0] + c * p[1]
    yaw = (yaw - yaw0 + math.pi) % (2 * math.pi) - math.pi

    # FLU -> NED/FRD
    x, y, z = xw, -yw, -p[2]
    roll, pitch, yaw = roll, -pitch, -yaw

    mav.mav.vision_position_estimate_send(
        int(time.time() * 1e6), x, y, z, roll, pitch, yaw)
    n += 1
    if n % 30 == 0:
        print("sent x=%.2f y=%.2f z=%.2f yaw=%.2f" % (x, y, z, yaw))
