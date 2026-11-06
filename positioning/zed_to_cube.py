import time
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
n = 0
while True:
    if zed.grab() != sl.ERROR_CODE.SUCCESS:
        continue
    if zed.get_position(pose, sl.REFERENCE_FRAME.WORLD) != sl.POSITIONAL_TRACKING_STATE.OK:
        continue
    t = pose.get_translation().get()
    roll, pitch, yaw = pose.get_euler_angles()   # radians
    # ZED FLU -> ArduPilot NED/FRD
    x, y, z = t[0], -t[1], -t[2]
    roll, pitch, yaw = roll, -pitch, -yaw
    mav.mav.vision_position_estimate_send(
        int(time.time() * 1e6), x, y, z, roll, pitch, yaw)
    n += 1
    if n % 30 == 0:
        print("sent x=%.2f y=%.2f z=%.2f yaw=%.2f" % (x, y, z, yaw))
