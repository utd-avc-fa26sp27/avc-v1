# movement/movement.py
The main library for controlling the drone from the Jetson. Include this in any script that controls movement.

> [!Note]
> The Command Center doesn't use this file yet: `python main.py` flies a simulated drone. See "What the flight adapter needs" in [command_center.md](command_center.md). Read the flight items in the [lab checklist](lab_checklist.md) before flying.

**It only loads where the ZED SDK is installed.** `movement.py` imports `pyzed`, which comes with the SDK, so on a normal laptop the import fails with `No module named 'pyzed'`. It also needs `pymavlink` and `numpy`.

**Before changing `movement.py`, run its tests.** They work on any laptop, with a pretend flight controller and camera, and check the exact messages it sends today:
```bash
python -m pytest tests/test_movement.py -v
```
Passing means the messages haven't changed. It doesn't prove the drone flies correctly: that needs ArduPilot's simulator, then the lab.

## Project Setup Instructions

Configure flight paramaters inside `movement.py`
- `MAVLINK_CONNECTION`: the serial device corresponding to the Cube Orange
- `MAVLINK_BAUD`: the connection rate in bits/sec
- `MAX_ALTITUDE`: the max altitude the drone should fly in  (meters)

Import the `movement.py` library as follows, in a script run from the repo root. The examples below call it `dc`:
```python
import threading
import time

from movement import movement as dc
```

You must first establish a connection to the Cube Orange flight controller before any other functions may be used:
```python
cube = dc.connect()
```
> [!Caution]
> Only one instance of this should ever exist *on the entire Jetson* at a given time!!! Running other scripts that do this, or doing this multiple times can cause unexpected behavior which could lead to the drone crashing.

The most important thing to remember is that the drone does not have any idea where it is located unless we send VSLAM data collected from the ZED camera. We should create a background thread that handles this:
```python
visionThread = threading.Thread(target=dc.startSensorCollection, args=(cube,), daemon=True)
visionThread.start()

# Give EKF3 a couple seconds to initialize with incoming vision packets
time.sleep(2.0)
```

To ensure that the Cube Orange is receiving proper EKF information (position info), do:
```python
if not dc.checkSensors(cube):
  raise RuntimeError("Error: VSLAM EKF health check failed.")
```
> [!IMPORTANT]
> Never issue flight commands if this check fails.

At this point, the Cube Orange should be receiving valid EKF sensor data. We should set an artificial GPS "origin" as our starting position:
```python
dc.setEKFOrigin(cube)
time.sleep(1.0)
```

At this point, the drone is ready to receive flight commands. To configure it for flight, we need to put it in GUIDED mode and arm the motors:
```python
if dc.controlMode(cube, "GUIDED") and dc.setArm(cube, 1):
  # we are now configured for flight: issue flight commands here
  ...
```

## Which calls wait
The hub runs 10 times a second and can't wait for any of these, so this matters for the flight adapter.

| Function | How long it can take | Returns |
|---|---|---|
| `connect()` | **Forever,** if the flight controller never answers | the connection |
| `checkSensors()` | Up to 5 s | `True` or `False` |
| `controlMode()`, `setArm()`, `takeoff()`, `land()`, `returnToLaunch()` | Up to 3 s, waiting for the flight controller to accept | `True` or `False` |
| `setEKFOrigin()`, `setVelocity()` | Returns right away | nothing |
| `moveRelative()` | Returns right away | `False` if the climb is over the limit, otherwise `True` |
| `startSensorCollection()` | Never returns: run it on its own thread | |

`True` means the flight controller **accepted** the command, not that the drone has finished the move. `moveRelative` doesn't even wait for that: its `True` only means the command was sent.

## General flight commands
### `controlMode(cube, mode: str, timeout_s: float = 3.0)`
- Change the flight mode, e.g. `"GUIDED"` (needed for the commands below) or `"LAND"`
- `cube`: the cube object created by `connect()`
### `setArm(cube, armed: int)`
- Turn the motors on (`1`) or off (`0`)
- `cube`: the cube object created by `connect()`
### `takeoff(cube, altitude: float)`
- Takeoff to specified altitude
- `cube`: the cube object created by `connect()`
- `altitude`: the height we want to set the drone's altitude at in meters (must not exceed `MAX_ALTITUDE`)
### `land(cube)`
- Land the drone at its current horizontal position
- `cube`: the cube object created by `connect()`
### `returnToLaunch(cube)`
- Return to launch (RTL) - flies back to home and lands
- `cube`: the cube object created by `connect()`
### `setVelocity(cube, vx: float, vy: float, vz:float, yawDeg: float = 0.0)`
> [!Note]
> Will cause movement until safety timeout reached (3 seconds by default I think)
- Set the desired velocity of the drone - should be called repeatedly
- `cube`: the cube object created by `connect()`
- `vx`: Forward (+) / Backward (-) [m/s]
- `vy`: Right (+) / Left (-) [m/s]
- `vz`: Down (+) / Up (-) [m/s]  (e.g., -0.5 to climb, 0.5 to descend)
- `yawDeg`: Clockwise (+) / Counter-Clockwise (-) in degrees/second
### `moveRelative(cube, dx: float, dy:float, dz: float)`
- Move drone by a relative amount
- `cube`: the cube object created by `connect()`
- `dx`: Forward (+) / Backward (-) in meters
- `dy`: Right (+) / Left (-) in meters
- `dz`: Down (+) / Up (-) in meters
