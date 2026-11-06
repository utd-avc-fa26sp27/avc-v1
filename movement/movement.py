'''
Copyright (c) 2026 Raytheon
Author: Hudson Green
Contributors: Issac
Summary: Contains the methods needed to manually control movement of the drone
'''

# maybe also consider checking out mavsdk: https://github.com/mavlink/MAVSDK-Python

from pymavlink import mavutil
import time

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
def guideMode(cube, enabled: int):
	cube.mav.command_long_send(
		cube.target_system,								# ID of vehicle
		cube.target_component,							# ID of component
		mavutil.mavlink.MAV_CMD_NAV_GUIDED_ENABLE,		# command
		0,												# confirmation
		enabled, 0, 0, 0, 0, 0, 0						# command params
	)
	if enabled == 1:
		cube.mav.command_long_send(
			cube.target_system,								# ID of vehicle
			cube.target_component,							# ID of component
			mavutil.mavlink.MAV_CMD_DO_GUIDED_LIMITS,		# command
			0,												# confirmation
			# control timeout; min alt; max alt; max dist; _; _; _
			0, 0, MAX_ALTITUDE, 0, 0, 0, 0					# command params
		)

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
