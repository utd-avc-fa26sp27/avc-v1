'''
Copyright (c) 2026 Raytheon
Author: Hudson Green
Contributors: N/A
Summary: Contains the methods needed to manually control movement of the drone
'''

# maybe also consider checking out mavsdk: https://github.com/mavlink/MAVSDK-Python

from pymavlink import mavutil
import time

# MAVLink connection
MAVLINK_CONNECTION = "/dev/ttyACM0"
MAVLINK_BAUD = 921600

def log(msg, prefix="DEBUG"):
	timestamp = time.strftime("%H:%M:%S")
	print(f"{timestamp} [{prefix.upper()}] {msg}\n")


# Connect to the Cube Orange flight controller that is running Ardupilot
def connect():
	cube = mavutil.mavlink_connection(MAVLINK_CONNECTION, baud=MAVLINK_BAUD)
	cube.wait_heartbeat()
	log("Heartbeat received from Cube Orange", "MOVEMENT")
	return cube
