'''
Copyright (c) 2026 Raytheon
Author: Hudson Green
Contributors: Issac
Summary: Contains the methods needed to manually control movement of the drone
'''

# maybe also consider checking out mavsdk: https://github.com/mavlink/MAVSDK-Python

from pymavlink import mavutil
import threading
import time
import math

# from zed_to_cube.py
import numpy as np
import pyzed.sl as sl

# MAVLink connection
MAVLINK_CONNECTION = "/dev/ttyACM0"
MAVLINK_BAUD = 921600
TAG = "MOVEMENT"

# Flight params
MAX_ALTITUDE = 50

# Thread-safety lock for pymavlink serial I/O
_mav_lock = threading.Lock()

def log(msg, prefix="DEBUG"):
	timestamp = time.strftime("%H:%M:%S")
	print(f"{timestamp} [{prefix.upper()}] {msg}\n")


# Connect to the Cube Orange flight controller that is running Ardupilot
def connect():
	cube = mavutil.mavlink_connection(MAVLINK_CONNECTION, baud=MAVLINK_BAUD)
	cube.wait_heartbeat()
	log("Heartbeat received from Cube Orange", "MOVEMENT")
	return cube

def _wait_for_ack(cube, command_id: int, timeout_s: float = 3.0) -> bool:
	deadline = time.time() + timeout_s
	while time.time() < deadline:
		with _mav_lock:
			msg = cube.recv_match(type='COMMAND_ACK', blocking=False)
		if msg and msg.command == command_id:
			if msg.result == mavutil.mavlink.MAV_RESULT_ACCEPTED:
				return True
			log(f"Command {command_id} rejected (result: {msg.result})", "ERROR")
			return False
		time.sleep(0.02)
	log(f"Timed out waiting for ACK on command {command_id}", "ERROR")
	return False

# Validates that ArduPilot is actively fusing VSLAM position data
# DO NOT FLY DRONE IF THIS TEST FAILS
def checkSensors(cube, timeout_s=5):
	start = time.time()
	while time.time() - start < timeout_s:
		with _mav_lock:
			msg = cube.recv_match(type='LOCAL_POSITION_NED', blocking=False)
		if msg and math.isfinite(msg.x) and math.isfinite(msg.y) and math.isfinite(msg.z):
			log(f"VSLAM EKF Healthy -> x={msg.x:.2f}m, y={msg.y:.2f}m, z={msg.z:.2f}m", TAG)
			return True
		time.sleep(0.05)

	log("Sensor Check FAILED! No valid LOCAL_POSITION_NED received from EKF", "ERROR")
	return False

# Defines the drone's origin coordinates based on its current position
# Needed in GPS-denied environments - ensure vision data is already being sent before calling this function
def setEKFOrigin(cube, lat: float = 0.0, lon: float = 0.0, alt: float = 0.0):
	with _mav_lock:
		cube.mav.set_gps_global_origin_send(
			cube.target_system,
			int(lat * 1e7),				# latitude
			int(lon * 1e7),				# longitude
			int(alt * 1000)				# altitude
		)
	log("Set synthetic EKF home origin for vision navigation", TAG)

# Enables/disables motor control of drone
# https://ardupilot.org/copter/docs/common-mavlink-mission-command-messages-mav_cmd.html#mav-cmd-component-arm-disarm
def setArm(cube, armed: int):
	with _mav_lock:
		cube.mav.command_long_send(
			cube.target_system,								# ID of vehicle
			cube.target_component,							# ID of component
			mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,	# command
			0,												# confirmation
			armed, 0, 0, 0, 0, 0, 0							# command params
		)
	if not _wait_for_ack(cube, mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM):
		return False
	if armed == 1:
		log("Armed drone - motors ready", TAG)
	else:
		log("Disarmed drone - motors disabled", TAG)
	return True

# For controlling the mode the drone is in
# https://ardupilot.org/copter/docs/common-mavlink-mission-command-messages-mav_cmd.html#mav-cmd-nav-guided-enable
# def guideMode(cube, enabled: int):
# 	cube.mav.command_long_send(
# 		cube.target_system,								# ID of vehicle
# 		cube.target_component,							# ID of component
# 		mavutil.mavlink.MAV_CMD_NAV_GUIDED_ENABLE,		# command
# 		0,												# confirmation
# 		enabled, 0, 0, 0, 0, 0, 0						# command params
# 	)
# 	if enabled == 1:
# 		cube.mav.command_long_send(
# 			cube.target_system,								# ID of vehicle
# 			cube.target_component,							# ID of component
# 			mavutil.mavlink.MAV_CMD_DO_GUIDED_LIMITS,		# command
# 			0,												# confirmation
# 			# control timeout; min alt; max alt; max dist; _; _; _
# 			0, 0, MAX_ALTITUDE, 0, 0, 0, 0					# command params
# 		)

# For setting the mode the drone is in
# Ex: 'ALT_HOLD', 'GUIDED_NOGPS', 'STABILIZE', 'LAND'
# For moving drone via this library, set to GUIDED (ensure you call setEKFOrigin() first to work without a GPS)
def controlMode(cube, mode: str, timeout_s: float = 3.0):
	modeMap = cube.mode_mapping()
	if modeMap is None or mode not in modeMap:
		log(f"Unknown flight mode \"{mode}\"", TAG)
		return False

	target_mode = modeMap[mode]
	with _mav_lock:
		cube.mav.set_mode_send(
			cube.target_system,
			mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
			target_mode
		)

	deadline = time.time() + timeout_s
	while time.time() < deadline:
		with _mav_lock:
			hb = cube.recv_match(type='HEARTBEAT', blocking=False)
		if hb and hb.custom_mode == target_mode:
			log(f"Flight mode set to \"{mode}\"", TAG)
			return True
		time.sleep(0.05)

	log(f"Failed to verify flight mode \"{mode}\"", "ERROR")
	return False

# Takeoff to specified altitude
# https://ardupilot.org/copter/docs/common-mavlink-mission-command-messages-mav_cmd.html#mav-cmd-nav-takeoff
def takeoff(cube, altitude: float):
	if altitude <= 0 or altitude > MAX_ALTITUDE:
		log(f"Takeoff altitude {altitude}m out of bounds (0-{MAX_ALTITUDE}m)", "ERROR")
		return False
	with _mav_lock:
		cube.mav.command_long_send(
			cube.target_system,								# ID of vehicle
			cube.target_component,							# ID of component
			mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,			# command
			0,												# confirmation
			# pitch/climb; _; _; yaw angle (compass req'd); lat; long; alt
			0, 0, 0, 0, 0, 0, altitude						# command params
		)
	if _wait_for_ack(cube, mavutil.mavlink.MAV_CMD_NAV_TAKEOFF):
		log(f"Altitude set to {altitude}", TAG)
		return True
	return False

# Land drone
# https://ardupilot.org/copter/docs/common-mavlink-mission-command-messages-mav_cmd.html#mav-cmd-nav-land
def land(cube):
	with _mav_lock:
		cube.mav.command_long_send(
			cube.target_system,								# ID of vehicle
			cube.target_component,							# ID of component
			mavutil.mavlink.MAV_CMD_NAV_LAND,				# command
			0,												# confirmation
			# _; _; _; _; lat; lon; alt
			0, 0, 0, 0, 0, 0, 0								# command params
		)
	return _wait_for_ack(cube, mavutil.mavlink.MAV_CMD_NAV_LAND)

# Return to launch (RTL) - flies back to home and lands
# https://ardupilot.org/copter/docs/common-mavlink-mission-command-messages-mav_cmd.html#mav-cmd-nav-return-to-launch
def returnToLaunch(cube):
	with _mav_lock:
		cube.mav.command_long_send(
			cube.target_system,								# ID of vehicle
			cube.target_component,							# ID of component
			mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH,	# command
			0,												# confirmation
			0, 0, 0, 0, 0, 0, 0								# command params (unused)
		)
	if _wait_for_ack(cube, mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH):
		log("Return to launch commanded", TAG)
		return True
	return False

# Set the desired velocity of the drone - should be called repeatedly
# Warning: Will cause movement until safety timeout reached (3 seconds by default I think)
# https://ardupilot.org/dev/docs/copter-commands-in-guided-mode.html#movement-command-details
#   MAV_FRAME_BODY_NED
# vx: Forward (+) / Backward (-) [m/s]
# vy: Right (+) / Left (-) [m/s]
# vz: Down (+) / Up (-) [m/s]  (e.g., -0.5 to climb, 0.5 to descend)
# yawDeg: Clockwise (+) / Counter-Clockwise (-) in degrees/second
def setVelocity(cube, vx: float, vy: float, vz:float, yawDeg: float = 0.0):
	# For ignoring pos, accel, and abs yaw
	typeMask = (
		mavutil.mavlink.POSITION_TARGET_TYPEMASK_X_IGNORE |
		mavutil.mavlink.POSITION_TARGET_TYPEMASK_Y_IGNORE |
		mavutil.mavlink.POSITION_TARGET_TYPEMASK_Z_IGNORE |
		mavutil.mavlink.POSITION_TARGET_TYPEMASK_AX_IGNORE |
		mavutil.mavlink.POSITION_TARGET_TYPEMASK_AY_IGNORE |
		mavutil.mavlink.POSITION_TARGET_TYPEMASK_AZ_IGNORE |
		mavutil.mavlink.POSITION_TARGET_TYPEMASK_YAW_IGNORE
	)
	with _mav_lock:
		cube.mav.set_position_target_local_ned_send(
			0,									# time_boot_ms
			cube.target_system,
			cube.target_component,
			mavutil.mavlink.MAV_FRAME_BODY_NED,	# Body frame: X=fwd, Y=right, Z=down
			typeMask,
			0, 0, 0,							# x, y, z positions (ignored)
			vx, vy, vz,							# vx, vy, vz (m/s)
			0, 0, 0,							# afx, afy, afz accelerations (ignored)
			0,									# yaw (ignored)
			math.radians(yawDeg)				# yaw_rate (rad/s)
		)

# Move drone by a relative amount
# https://ardupilot.org/dev/docs/copter-commands-in-guided-mode.html#movement-command-details
#   MAV_FRAME_BODY_NED
# dx: Forward (+) / Backward (-) in meters
# dy: Right (+) / Left (-) in meters
# dz: Down (+) / Up (-) in meters
def moveRelative(cube, dx: float, dy:float, dz: float):
	if -dz > MAX_ALTITUDE:
		log(f"Climb {-dz}m exceeds MAX_ALTITUDE ({MAX_ALTITUDE}m)", "ERROR")
		return False
	# For ignoring vel, acc, and yaw
	typeMask = (
		mavutil.mavlink.POSITION_TARGET_TYPEMASK_VX_IGNORE |
		mavutil.mavlink.POSITION_TARGET_TYPEMASK_VY_IGNORE |
		mavutil.mavlink.POSITION_TARGET_TYPEMASK_VZ_IGNORE |
		mavutil.mavlink.POSITION_TARGET_TYPEMASK_AX_IGNORE |
		mavutil.mavlink.POSITION_TARGET_TYPEMASK_AY_IGNORE |
		mavutil.mavlink.POSITION_TARGET_TYPEMASK_AZ_IGNORE |
		mavutil.mavlink.POSITION_TARGET_TYPEMASK_YAW_IGNORE |
		mavutil.mavlink.POSITION_TARGET_TYPEMASK_YAW_RATE_IGNORE
	)
	with _mav_lock:
		cube.mav.set_position_target_local_ned_send(
			0,
			cube.target_system,
			cube.target_component,
			mavutil.mavlink.MAV_FRAME_BODY_NED,			# Relative offset from current body position
			typeMask,
			dx, dy, dz,									# Target offset (m)
			0, 0, 0,									# velocities (ignored)
			0, 0, 0,									# accelerations (ignored)
			0, 0										# yaw, yaw_rate (ignored)
		)
	log(f"Relative move commanded: dx={dx}m, dy={dy}m, dz={dz}m", TAG)
	return True

# start camera sensor data transmission to cube
# NOTE: MUST BE RUN IN A SEPARATE THREAD
def startSensorCollection(cube):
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
	R_cb = np.array([[ 0, 0, -1],
					 [ 0, 1,  0],
					 [ 1, 0,  0]], dtype=float)

	yaw0 = None
	n = 0
	try:
		while True:
			if zed.grab() != sl.ERROR_CODE.SUCCESS:
				time.sleep(0.005)
				continue
			if zed.get_position(pose, sl.REFERENCE_FRAME.WORLD) != sl.POSITIONAL_TRACKING_STATE.OK:
				time.sleep(0.005)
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

			with _mav_lock:
				cube.mav.vision_position_estimate_send(
					int(time.time() * 1e6), x, y, z, roll, pitch, yaw)
			n += 1
			if n % 30 == 0:
				log("sent x=%.2f y=%.2f z=%.2f yaw=%.2f" % (x, y, z, yaw))
	finally:
		zed.close()
