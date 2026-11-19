'''
Copyright (c) 2026 Raytheon
Author: Hudson Green
Contributors: Issac
Summary: Contains the methods needed to manually control movement of the drone
'''

# maybe also consider checking out mavsdk: https://github.com/mavlink/MAVSDK-Python

from pymavlink import mavutil
import time
import math

# MAVLink connection
MAVLINK_CONNECTION = "/dev/ttyACM0"
MAVLINK_BAUD = 921600
TAG = "MOVEMENT"

# Flight params
MAX_ALTITUDE = 50

def log(msg, prefix="DEBUG"):
	timestamp = time.strftime("%H:%M:%S")
	print(f"{timestamp} [{prefix.upper()}] {msg}\n")


# Connect to the Cube Orange flight controller that is running Ardupilot
def connect():
	cube = mavutil.mavlink_connection(MAVLINK_CONNECTION, baud=MAVLINK_BAUD)
	cube.wait_heartbeat()
	log("Heartbeat received from Cube Orange", "MOVEMENT")
	return cube

# Validates that OPTICAL_FLOW and DISTANCE_SENSOR messages are actively streaming.
# Obsolete as we are no longer using the sensors. Instead ensure zed_to_cube.py is sending position data
# TODO: Make a check to ensure receiving valid VSLAM info
# def checkSensors(cube, timeout_s=5):
# 	start = time.time()
# 	flow_ok = False
# 	lidar_ok = False
# 	flow_quality = 0
# 	lidar_dist = 0.0

# 	while time.time() - start < timeout_s:
# 		msg = cube.recv_match(type=['OPTICAL_FLOW', 'DISTANCE_SENSOR'], blocking=False)
# 		if msg:
# 			if msg.get_type() == 'OPTICAL_FLOW':
# 				flow_quality = msg.quality  # 0 to 255
# 				flow_ok = flow_quality > 50  # Ensure adequate surface texture/lighting
# 			elif msg.get_type() == 'DISTANCE_SENSOR':
# 				lidar_dist = msg.current_distance / 100.0  # cm to meters
# 				lidar_ok = True

# 		if flow_ok and lidar_ok:
# 			log(f"Sensors Healthy -> Flow Quality: {flow_quality}/255, Lidar Alt: {lidar_dist:.2f}m", TAG)
# 			return True

# 		time.sleep(0.05)

# 	log(f"Sensor Check FAILED! Flow OK: {flow_ok} (Q:{flow_quality}), Lidar OK: {lidar_ok}", "ERROR")
# 	return False

# Defines the drone's origin coordinates based on its current position
# Needed in GPS-denied environments - ensure vision data is already being sent before calling this function
def setEKFOrigin(cube, lat: float = 0.0, lon: float = 0.0, alt: float = 0.0):
	cube.mav.set_gps_global_origin_send(
		cube.target_system,
		int(lat * 1e7),				# latitude
		int(lon * 1e7),				# longitude
		int(alt * 1000)				# altitude
	)
	log("Set synthetic EKF home origin for optical flow navigation", TAG)

# Enables/disables motor control of drone
# https://ardupilot.org/copter/docs/common-mavlink-mission-command-messages-mav_cmd.html#mav-cmd-component-arm-disarm
def setArm(cube, armed: int):
	cube.mav.command_long_send(
		cube.target_system,								# ID of vehicle
		cube.target_component,							# ID of component
		mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,	# command
		0,												# confirmation
		armed, 0, 0, 0, 0, 0, 0								# command params
	)
	if armed == 1:
		log("Armed drone - motors ready", TAG)
	else:
		log("Disarmed drone - motors disabled", TAG)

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
def controlMode(cube, mode: str):
	modeMap = cube.mode_mapping()
	if modeMap is None or mode not in modeMap:
		log(f"Unknonw flight mode \"{mode}\"", TAG)
		return False

	cube.mav.set_mode_send(
		cube.target_system,
		mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
		modeMap[mode]
    )
	log(f"Flight mode set to \"{mode}\"", TAG)
	return True

# Takeoff to specified altitude
# https://ardupilot.org/copter/docs/common-mavlink-mission-command-messages-mav_cmd.html#mav-cmd-nav-takeoff
def takeoff(cube, altitude: float):
	cube.mav.command_long_send(
		cube.target_system,								# ID of vehicle
		cube.target_component,							# ID of component
		mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,			# command
		0,												# confirmation
		# pitch/climb; _; _; yaw angle (compass req'd); lat; long; alt
		0, 0, 0, 0, 0, 0, altitude						# command params
	)
	log(f"Altitude set to {altitude}", TAG)

# Land drone
# https://ardupilot.org/copter/docs/common-mavlink-mission-command-messages-mav_cmd.html#mav-cmd-nav-land
def land(cube):
	cube.mav.command_long_send(
		cube.target_system,								# ID of vehicle
		cube.target_component,							# ID of component
		mavutil.mavlink.MAV_CMD_NAV_LAND,				# command
		0,												# confirmation
		# _; _; _; _; lat; lon; alt
		0, 0, 0, 0, 0, 0, 0								# command params
	)

# Return to launch (RTL) - flies back to home and lands
# https://ardupilot.org/copter/docs/common-mavlink-mission-command-messages-mav_cmd.html#mav-cmd-nav-return-to-launch
def returnToLaunch(cube):
	cube.mav.command_long_send(
		cube.target_system,								# ID of vehicle
		cube.target_component,							# ID of component
		mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH,	# command
		0,												# confirmation
		0, 0, 0, 0, 0, 0, 0								# command params (unused)
	)
	log("Return to launch commanded", TAG)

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
	log("Drone velocity set", TAG)

# Move drone by a relative amount
# https://ardupilot.org/dev/docs/copter-commands-in-guided-mode.html#movement-command-details
#   MAV_FRAME_BODY_OFFSET_NED
# dx: Forward (+) / Backward (-) in meters
# dy: Right (+) / Left (-) in meters
# dz: Down (+) / Up (-) in meters
def moveRelative(cube, dx: float, dy:float, dz: float):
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
	cube.mav.set_position_target_local_ned_send(
		0,
		cube.target_system,
		cube.target_component,
		mavutil.mavlink.MAV_FRAME_BODY_OFFSET_NED,	# Relative offset from current body position
		typeMask,
		dx, dy, dz,									# Target offset (m)
		0, 0, 0,									# velocities (ignored)
		0, 0, 0,									# accelerations (ignored)
		0, 0										# yaw, yaw_rate (ignored)
	)
	log(f"Relative move commanded: dx={dx}m, dy={dy}m, dz={dz}m", TAG)
