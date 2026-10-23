
import pyzed.sl as sl
import time

# Camera object
zed = sl.Camera()

# Initialize camera
init = sl.InitParameters()
init.camera_resolution = sl.RESOLUTION.HD1080
init.coordinate_units = sl.UNIT.METER

# Open camera
status = zed.open(init)
if status != sl.ERROR_CODE.SUCCESS:
    print(f"Camera open failed: {status}")
    raise SystemExit(1)

# Enable positional tracking
tracking = sl.PositionalTrackingParameters()
tracking.enable_imu_fusion = True
status = zed.enable_positional_tracking(tracking)

# Enable positional tracking failed
if status != sl.ERROR_CODE.SUCCESS:
    print(f"Tracking enable failed: {status}")
    zed.close()
    raise SystemExit(1)

runtime = sl.RuntimeParameters()
pose = sl.Pose()

try:
    # Main loop
    while True:
        # Retrieve camera movement
        if zed.grab(runtime) == sl.ERROR_CODE.SUCCESS:
            state = zed.get_position(
                pose, sl.REFERENCE_FRAME.WORLD      # World coordinates
            )

            if state == sl.POSITIONAL_TRACKING_STATE.OK:
                p = pose.get_translation().get()    # Camera's position (x, y, z)
                q = pose.get_orientation().get()    # Camera's orientation: quaternion (x, y, z, w)

                print(
                    f"Position (m): "
                    f"x={p[0]:.3f}, "
                    f"y={p[1]:.3f}, "
                    f"z={p[2]:.3f}"
                )

                print(
                    f"Orientation quaternion: "
                    f"x={q[0]:.3f}, "
                    f"y={q[1]:.3f}, "
                    f"z={q[2]:.3f}, "
                    f"w={q[3]:.3f}"
                )
            else:
                print(f"Tracking state: {state}")

except KeyboardInterrupt:
    pass
finally:
    # End
    zed.disable_posiEnable positional trackingtional_tracking()
    zed.close()

