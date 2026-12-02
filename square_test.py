"""
FLight test: drone ascends to a set altitude, moves in a square then returns to start.

Land button on the controller will stop the script and land the drone.

Uses Hudson's movement module.
"""
import argparse
import importlib.util
import math
import os
import threading
import time

import numpy as np
import pyzed.sl as sl


ALT = 1.3         # cruising altitude in meters
SIDE = 2.0        # each side of the square in meters
ERROR = 0.20      # error in meters where a point is considered reached

LEG_TIMEOUT = 20  # timeout after 20 seconds of trying to reach a point
MAX_FLIGHT = 90   # land after 90 seconds
POS_LOST = 1.0    # zed position considered lost after 1 second

# forward/back = north/south, right/left = east/west
POINTS = [
    ("forward", SIDE, 0.0),
    ("right",   SIDE, SIDE),
    ("back",    0.0,  SIDE),
    ("left",    0.0,  0.0),
    ("start",   0.0,  0.0),
]

R_CB = np.array([[0, 0, -1],
                 [0, 1,  0],
                 [1, 0,  0]], dtype=float)

here = os.path.dirname(os.path.abspath(__file__))                                                           # this script's directory
spec = importlib.util.spec_from_file_location("movement", os.path.join(here, "movement", "movement.py"))    # load movement.py from the movement subdirectory
mv = importlib.util.module_from_spec(spec)                                                                  # creates a module for movement.py
spec.loader.exec_module(mv)                                                                                 # loads movement.py into the module mv

lock = threading.Lock()       # the ZED thread and the main loop both send to the Cube
pos = None                    # position using (north, east, down) coordinates in meters
pos_time = 0.0                # when pos was last updated
flight_start = None
mode = None                   # flight mode number the Cube reports
guided = None                 # number for GUIDED


class PilotTookOver(Exception):
    """Soft Kill Switch: Triggers when the Cube Orange changes from GUIDED mode and stops the script."""


def zed_thread(cube):
    global pos, pos_time
    zed = sl.Camera()                                                       # camera object
    init = sl.InitParameters()                                              # camera parameters
    init.camera_resolution = sl.RESOLUTION.HD720                            # set camera resolution to 720p
    init.camera_fps = 30                                                    # set camera frame rate to 30 fps
    init.depth_mode = sl.DEPTH_MODE.PERFORMANCE                             # set depth mode to performance
    init.coordinate_units = sl.UNIT.METER                                   # set coordinate units to meters                            
    init.coordinate_system = sl.COORDINATE_SYSTEM.RIGHT_HANDED_Z_UP_X_FWD   # x = forward, y = left, z = up
    if zed.open(init) != sl.ERROR_CODE.SUCCESS:                             # failed to open camera
        raise SystemExit("Could not open the ZED")
    zed.enable_positional_tracking(sl.PositionalTrackingParameters())       # turn on positional tracking on the zed
    zpose = sl.Pose()                                                       # makes blank pose to hold position data
    yaw0 = None

    while True:
        # skip the pass if code fails to receive a frame or if tracking fails
        if zed.grab() != sl.ERROR_CODE.SUCCESS:
            continue
        if zed.get_position(zpose, sl.REFERENCE_FRAME.WORLD) != sl.POSITIONAL_TRACKING_STATE.OK:
            continue

        t = zpose.get_translation().get()                       # gets position as [x, y, z] in meters
        
        # turns the camera's orientation into the drone's orientation
        R_wb = zpose.get_rotation_matrix().r @ R_CB

        # roll, pitch, and yaw of the drone in radians
        roll = math.atan2(R_wb[2, 1], R_wb[2, 2])
        pitch = -math.asin(max(-1.0, min(1.0, R_wb[2, 0])))
        yaw = math.atan2(R_wb[1, 0], R_wb[0, 0])

        # the first heading seen is treated as zero
        if yaw0 is None:
            yaw0 = yaw

        # rotates the position so x is forward along the starting heading
        c, s = math.cos(yaw0), math.sin(yaw0)
        xw = c * t[0] + s * t[1]
        yw = -s * t[0] + c * t[1]

        # yaw relative to the starting heading, wrapped to between -pi and pi
        yaw = (yaw - yaw0 + math.pi) % (2 * math.pi) - math.pi
        n, e, d = xw, -yw, -t[2]                                # n = x, e = -y, d = -z
        
        # sends position to the Cube Orange 30 times per second
        with lock:
            cube.mav.vision_position_estimate_send(int(time.time() * 1e6), n, e, d, roll, -pitch, -yaw)
        
        # set position and when the position was last updated
        pos = (n, e, -d)
        pos_time = time.time()


def mode_thread(cube):
    global mode
    while True:
        # check heartbeat of Cube Orange
        with lock:
            hb = cube.recv_match(type="HEARTBEAT", blocking=False)

        # save the mode from the Cube Orange
        if hb is not None and hb.get_srcSystem() == cube.target_system:
            mode = hb.custom_mode

        # check every 50 ms
        time.sleep(0.05)


def check():
    # pilot take over check
    if flight_start and mode is not None and mode != guided:
        raise PilotTookOver(f"mode changed to {mode}")
    
    # position lost check
    if time.time() - pos_time > POS_LOST:
        raise RuntimeError("lost ZED position")

    # flight time check
    if flight_start and time.time() - flight_start > MAX_FLIGHT:
        raise RuntimeError("max flight time")


def go_to(cube, north, east):
    # send target position to the Cube Orange
    with lock:
        cube.mav.set_position_target_local_ned_send(
            0, cube.target_system, cube.target_component,
            mv.mavutil.mavlink.MAV_FRAME_LOCAL_NED,
            0b0000110111111000,          # position only; yaw held
            north, east, -ALT, 0, 0, 0, 0, 0, 0, 0, 0)


def fly_to(cube, name, north, east):
    mv.log(f"-> {name}", "FLIGHT")  # prints where the drone is heading
    t0 = time.time()                # start time of the leg

    # time out check
    while time.time() - t0 < LEG_TIMEOUT:
        check() # safety checks
        go_to(cube, north, east) # send position in a loop in case a message is dropped

        # stop the drone when it has reached the reasonable error of the point it is going to
        if pos and math.hypot(pos[0] - north, pos[1] - east) < ERROR:
            return

        # send next position in 100 ms
        time.sleep(0.1)

    # time out message
    mv.log(f"   timed out on {name}, moving on", "ERROR")


def main():
    argument_parser = argparse.ArgumentParser()             # create argument parser
    argument_parser.add_argument("--mavlink", default=None) # add argument for mavlink connection
    args = argument_parser.parse_args()                        # parse the command line arguments

    # replaces the default mavlink connection with the one provided in the command line arguments
    if args.mavlink:
        mv.MAVLINK_CONNECTION = args.mavlink

    global flight_start, guided
    cube = mv.connect()                     # connect to the Cube Orange
    guided = cube.mode_mapping()["GUIDED"]  # get GUIDED mode number
   
   
    threading.Thread(target=mode_thread, args=(cube,), daemon=True).start() # watch for Cube's heart beat to detect flight mode changes
    threading.Thread(target=zed_thread, args=(cube,), daemon=True).start()  # read camera position and send it to the Cube Orange
    
    # check every 200 ms for position
    while pos is None:
        time.sleep(0.2)

    # wait 2 seconds to receive some positions
    time.sleep(2)

    # set EKF origin to (0, 0, 0) on the Cube Orange
    with lock:
        cube.mav.set_gps_global_origin_send(cube.target_system, 0, 0, 0)

    # flight
    try:
        mv.log("taking off", "FLIGHT")

        # set to GUIDED mode
        with lock:
            mv.guideMode(cube, 1)   
        time.sleep(0.3)

        # arm the Cube Orange
        with lock:
            mv.setArm(cube, 1)      
        time.sleep(1.0)

        # set home position and take off
        with lock:
            mv.setHome(cube, 0.0, 0.0)  # set return to launch home position                  
            mv.takeoff(cube, ALT)       # take off to ALT meters
        time.sleep(1.0)                 # wait a second  
        
        flight_start = time.time()      # start flight timer
        
        # safety checks while drone is taking off until it reaches altitude
        while pos[2] < ALT - 0.15:
            check()
            time.sleep(0.1)

        # flies to each point in the square in order: forward, right, back, left, and return to start
        for name, north, east in POINTS:
            fly_to(cube, name, north, east)

        mv.log("landing", "FLIGHT")

        # land
        with lock:
            mv.land(cube)
        flight_start = None # turns off mode change and flight timer

        # wait until drone is landed or the position is lost
        while pos[2] > 0.1 and time.time() - pos_time < POS_LOST:
            time.sleep(0.1)
        time.sleep(2)

        # disarm the Cube Orange
        with lock:
            mv.setArm(cube, 0)
        mv.log("done", "FLIGHT")

    # pilot take over message
    except PilotTookOver as err:
        mv.log(f"STOPPED: {err}. Not sending anything more.", "ERROR")

    # landing message for max flight time or lost position
    except BaseException as err:
        mv.log(f"LANDING: {err!r}", "ERROR")

        # land the drone if it is still flying
        with lock:
            mv.land(cube)
        raise


if __name__ == "__main__":
    main()