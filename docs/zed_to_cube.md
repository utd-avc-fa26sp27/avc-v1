## zed_to_cube.py

> [!Note]
> This functionality has been merged with movement.py - no longer necessary to use this (do NOT use at same time as movement.py)

Feeds visual odometry from the ZED camera into the Cube flight controller so the drone can hold position without GPS.

### What it does
1. Connects to the Cube over MAVLink (`udpin:127.0.0.1:14551`) and waits for a heartbeat.
2. Opens the ZED camera (meters, right-handed Z-up / X-forward, i.e. FLU) and starts positional tracking.
3. For every frame with valid tracking, converts the camera pose into the drone body frame, then into NED/FRD, and sends it to the Cube as a `VISION_POSITION_ESTIMATE` message.
4. Prints the sent `x, y, z, yaw` every 30 frames as a sanity check.

### Requirements
- ZED SDK with the `pyzed` Python API
- `pymavlink`, `numpy`
- A MAVLink endpoint forwarding the Cube's data to UDP port 14551 on the same machine (MAVProxy or mavlink-router). See [Testing with MAVProxy](#testing-with-mavproxy).

### ArduPilot setup
- Enable MAVLink visual odometry (`VISO_TYPE = 1`).
- Set the EKF3 position and yaw sources to ExternalNav (6). The script sends no velocity, so don't use ExternalNav for the velocity source.
- If the camera is not at the Cube's location, set `VISO_POS_X/Y/Z` to the camera's offset from the flight controller. The script sends the camera's position without applying any offset.
- Reboot the Cube after changing parameters.

### Run
1. Start MAVProxy (or mavlink-router) so the Cube's data is forwarded to `127.0.0.1:14551`.
2. Run the script:
```bash
python zed_to_cube.py
```
Start it with the drone on the ground, level, and pointed the way you want "forward" to be, and keep the camera still for the first few seconds. The first valid pose defines the origin and zero heading.

### Testing with MAVProxy

MAVProxy connects to the Cube, forwards MAVLink to `zed_to_cube.py` on UDP port 14551, and lets you see whether the Cube accepts the camera data. **Remove the props before testing.**

**1. Install MAVProxy (once)**
```bash
sudo apt install pipx
pipx install MAVProxy
pipx ensurepath
```
Open a new terminal afterwards. If you get a serial permission error, run `sudo usermod -a -G dialout $USER`, then log out and back in.

**2. Start MAVProxy (terminal 1)**
```bash
mavproxy.py --master=/dev/ttyACM0 --baudrate 115200 --out=127.0.0.1:14551
```
Check the device name with `ls /dev/ttyACM*`. Only one program can use the Cube's serial port, so stop anything else (such as mavlink-router) that is using it first. You should see heartbeat and parameter output in the MAVProxy console.

**3. Check the parameters (terminal 1)**
```
param show VISO_TYPE
param show EK3_SRC1_POSXY
param show EK3_SRC1_YAW
```
`VISO_TYPE` should be 1, and the position and yaw sources should be 6 (ExternalNav).

**4. Run the script (terminal 2)**
```bash
python zed_to_cube.py
```
Let the camera sit still and level for a few seconds. You should see `Cube heartbeat ok`, then `sent x=... y=... z=... yaw=...` lines every second or so.

**5. Confirm the Cube is using the data (terminal 1)**
- Look for `EKF3 IMU0 is using external nav data` and `EKF3 IMU0 initial pos NED = ...` in the console.
- Run `watch LOCAL_POSITION_NED`, then carry the camera around by hand. The values should follow your movement and roughly match what the script prints.
- After a run, you can open the `.bin` log in MAVExplorer or Mission Planner and look for `VISP` messages, which are the vision positions the Cube received.

**What good looks like**
Print roll and pitch too if you want to check those. Holding the camera level and pointing down:
- With the camera held still, `x`, `y` and `z` stay near 0 and yaw stays within a few hundredths of a radian.
- Roll and pitch read about 0.
- Moving forward makes `x` increase.
- Moving left makes `y` decrease.
- Lifting up makes `z` more negative.
- Pitching the nose down makes pitch negative.
- Rotating the camera 90° to the left changes yaw to about -1.57.

If any signs are backwards, check the camera mounting first.

**Troubleshooting**
| Symptom | Likely cause |
|---|---|
| `mavproxy.py: command not found` | Run `pipx ensurepath` and open a new terminal |
| Permission denied on `/dev/ttyACM0` | Add your user to the `dialout` group and log back in |
| Script hangs at "waiting for heartbeat" | MAVProxy isn't running or isn't forwarding to port 14551 |
| Script prints, but the Cube never reports using external nav | Check the `VISO_TYPE` and `EK3_SRC1_*` parameters, then reboot the Cube |
| Yaw jumps around while the camera is still | ZED tracking is unstable (see below) |

**ZED tracking problems**
If you see `[ZED][WARNING] Gravity alignment issues detected` or yaw jumping by large amounts while the camera is still, the ZED's tracking is unstable and the script is not at fault. Common causes are moving the camera during startup, a textureless or too-close surface (a plain table or floor), poor lighting, or a distance outside your camera model's depth range. Hold the camera still for a few seconds after starting the script and point it at a well-lit, textured surface. Printing `pose.pose_confidence` (0 to 100) next to the other values is a quick way to see when tracking is poor. Don't let the Cube use this data in flight until yaw is stable while the camera is still.

### Camera mounting assumption
The script assumes a **down-facing camera with the top of the image toward the drone's nose**. This is encoded in `R_cb`, which maps body axes to camera axes. If the camera is mounted differently (for example, rotated 90°), `R_cb` must be changed or yaw will be offset.

### Coordinate frames
| Frame | Axes | Used for |
|---|---|---|
| ZED camera | x = optical axis, y = image-left, z = image-up | raw pose from the SDK |
| Body (FLU) | x = forward, y = left, z = up | intermediate frame |
| Cube (NED/FRD) | x = forward/north, y = right/east, z = down | what gets sent over MAVLink |

The conversion flips the sign of y and z for position, and of pitch and yaw for attitude. Yaw is re-zeroed at startup, so it is relative to the starting heading, not magnetic north.

### Known limitations
- No covariance or reset counter is sent, so the EKF treats every estimate with the same confidence.
- Frames where tracking is not `OK` are skipped silently, and the script does not check tracking confidence, so poor tracking is still sent to the Cube.
- Yaw is relative to the start pose, not to north.
