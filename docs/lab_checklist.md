# Lab checklist

Known problems and open questions that need real hardware (or ArduPilot's simulator, SITL) to settle. They were found by reading the code in December 2026, when nobody had lab access. **Nothing here has been fixed, and none of it was confirmed on the drone.**

**How to use it:** do the safety steps, then work down the list. Fill in the result, date and your initials. When you find a new hardware problem, add it here.

## Safety first

- **Take the propellers off** for every bench test.
- **Keep fingers out of the claw.** It closes by itself whenever its board starts up or resets.
- **Save the flight controller's current settings to a file** before loading any others.
- **Write down which firmware is on a board** before flashing it. You may not be able to get the old version back.

## Summary

| # | Item | Where to test | Result, date, initials |
|---|---|---|---|
| 1 | Which claw, NFC and voice firmware is on the drone? | Bench | |
| 2 | A second try at closing the claw probably always fails | Bench | |
| 3 | The claw obeys damaged messages | Bench | |
| 4 | `packet_runner.py` may close the claw between commands | Bench | |
| 5 | The hub can't tell if the cube was dropped | Decide, then bench | |
| 6 | Which flight controller settings are right? | Bench | |
| 7 | The altitude limit is 50 m | SITL, then bench | |
| 8 | The position check may pass without the camera | SITL, then bench | |
| 9 | Relative moves need confirming | SITL | |
| 10 | Guessed numbers need measuring | Bench, then flight | |
| 11 | The camera may look too rarely to catch every cube | Bench, then flight | |

Do 1 and 6 first. The other answers depend on them.

## Claw, NFC and voice

### 1. Which firmware is on the drone?

There are two versions, and their wiring differs:

| | `main` | Branch `origin/nlp-akida-kws` |
|---|---|---|
| Boards | Separate claw and NFC boards | One board for claw, NFC and voice (`drone-esp32/`) |
| Claw servo pin | GPIO16 | GPIO17 |
| NFC data pins (SDA) | 27, 32, 33 (three-reader version) | 19, 18, 5 |
| NFC clock pin (SCL) | GPIO22 | GPIO23 |
| Claw messages | Packets, 9600 baud | Plain text, 115200 baud |

The branch is newer and its commit messages report hardware tests, so it may be what's on the drone. That's a guess.

- **Check:** compare the wiring with the table. Open a serial monitor at 115200 and type `status`; the branch's README says its board answers with the claw, reader and network status.
- **Then:** decide whether to merge the branch. Update [claw.md](claw.md) and [NFC_tags.md](NFC_tags.md) to match the drone.
- **Watch out:** the branch's README says an NFC tag containing the text "open" or "close" also moves the claw. Decide whether you want that during a mission.

### 2. A second try at closing the claw probably always fails

- **Where:** `command_center/adapters/claw_adapter.py` (`reply_timeout=1.0`), `command_center/hub.py` (`tick_pickup`), `claw/claw-driver/src/main.cpp` (`RESPONSE_DELAY_MS`)
- **Why:** the firmware waits 0.75 s before answering each command. On a retry, the hub sends "open" and "close" together, so the "close" answer takes about 1.5 s. The adapter gives up after 1.0 s and reports a fault. Every later retry has the same problem.
- **Evidence:** reproduced on a laptop with the real adapter and a pretend board that waits 0.75 s. The first close worked; the retry failed.
- **Check:** with the claw connected, send "open" then "close" back to back and time the second answer.
- **Possible fix:** wait for "open" to finish before sending "close", or allow more time. The unmerged branch uses 3 seconds for its own board, but doesn't change this adapter.

### 3. The claw obeys damaged messages

- **Where:** `claw/claw-driver/src/main.cpp`, `loop()`
- **Why:** each message carries a checksum to detect damage, but the firmware runs the command even when the checksum is wrong.
- **Check:** send a "close" packet with a wrong checksum. The claw should not move. We expect that it will.
- **Possible fix:** only act on `PacketReadStatus::SUCCESS`.

### 4. `packet_runner.py` may close the claw between commands

- **Where:** `claw/claw-jetson/packet_runner.py`, and `setup()` in `claw/claw-driver/src/main.cpp`
- **Why:** the script reopens the serial port for every command. Opening the port resets most ESP32 boards, and the firmware closes the claw when it starts.
- **Check:** open the claw, then choose "set custom position". See if it snaps shut first.
- **Possible fix:** open the port once, before the menu.

### 5. The hub can't tell if the cube was dropped

- **Where:** `has_cube()` in `command_center/adapters/claw_adapter.py`
- **Why:** the claw has no sensor, so "has the cube" only means "the claw was told to close". The drone would fly home empty and report success.
- **Decide:** a sensor on the claw, a camera check, or accept the risk.

## Flight

SITL can test most of this without a drone. Start there. `movement.py` needs the ZED camera's Python library (`pyzed`) just to load, so SITL tests on a laptop need a stand-in for it.

### 6. Which flight controller settings are right?

There are two settings files in `movement/`, and they disagree about how the drone knows where it is:

| Setting | `mav.parm` | `pass2.parm` |
|---|---|---|
| Horizontal position (`EK3_SRC1_POSXY`) | 6, camera | 0, none |
| Horizontal speed (`EK3_SRC1_VELXY`) | 6, camera | 5, optical flow |
| Height (`EK3_SRC1_POSZ`) | 6, camera | 1, barometer |
| Vertical speed (`EK3_SRC1_VELZ`) | 6, camera | 0, none |
| Heading (`EK3_SRC1_YAW`) | 6, camera | 1, compass |
| Optical flow sensor (`FLOW_TYPE`) | 0, off | 6, on |
| Camera position input (`VISO_TYPE`) | 1, on | not in the file |

- **Best guess, unconfirmed:** `mav.parm` matches the current camera-based code. `pass2.parm` looks like an optical flow experiment that was later undone.
- **Also:** [zed_to_cube.md](zed_to_cube.md) says not to take speed from the camera, because the code never sends speed. `mav.parm` does it anyway.
- **Check:** save the settings on the flight controller and compare them with both files. **Don't load either file until you've done this.**
- **Then:** keep one file that matches the drone, and write down its firmware version and date.

### 7. The altitude limit is 50 m

- **Where:** `MAX_ALTITUDE`, `takeoff()` and `moveRelative()` in `movement/movement.py`
- **Why:** the mission flies at about 1.3 m, so a 50 m limit protects nothing. `moveRelative` also limits only each single climb, not the total height.
- **Check:** in SITL, send several climbs in a row and watch the total height.
- **Then:** agree on a limit with ECE. Consider also setting a height limit (fence) on the flight controller.

### 8. The position check may pass without the camera

- **Where:** `checkSensors()` in `movement/movement.py`
- **Why:** it's meant to prove the flight controller is using the camera's position. It only checks that some position arrives, wherever it came from.
- **Check:** run it with the camera input off. It should fail.

### 9. Relative moves need confirming

- **Where:** `moveRelative()` in `movement/movement.py`
- **Why:** it assumes the flight controller measures each move from where the drone is now, and in the direction it faces.
- **Check:** in SITL, turn the drone to face east and send "forward 1 m" twice. It should end 2 m east.

### 10. Guessed numbers need measuring

These are marked `PLACEHOLDER` in the code:

| Setting | Now | Where |
|---|---|---|
| Drone width, propeller tip to tip | 0.6 m | `mission_config.py` |
| Flying height | 1.3 m | `mission_config.py` |
| Centering height | 1.0 m | `mission_config.py` |
| Distance between search lanes | 2.0 m | `mission_config.py` |
| Distance kept from the field edge | 1.0 m | `mission_config.py` |
| How close counts as centered | 0.10 m | `hub.py` |
| Time allowed for centering | 15 s | `hub.py` |
| Hover time before landing | 1.0 s | `hub.py` |
| Claw travel time | 0.5 s | `claw_adapter.py` |
| Time allowed for one NFC read | 2.0 s | `payload_adapter.py` |

`mission_config.py` and `hub.py` are in `command_center/`; the other two are in `command_center/adapters/`. Set the `mission_config.py` values in the files in `config/`, because those override the defaults.

### 11. The camera may look too rarely to catch every cube

- **Where:** `CONFIRMATIONS_NEEDED` in `search/snake_planner.py`, plus the real camera and vision model
- **Why:** Search needs 3 sightings in a row to confirm a cube. If the drone flies too far between looks, it passes the cube before the third one.
- **Evidence:** in the simulation (1 m/s, camera seeing 1 m around the drone), 20 of 20 missions worked with a look every 0.5 s, 4 of 20 with one every 1 s, and none with one every 1.5 s. The simulation now looks 10 times a second whatever the computer's speed, so **it can no longer show this problem**.
- **Check:** on the Jetson, with everything else running, count how many pictures per second the vision model finishes. Measure how much floor the camera sees at flying height.
- **Then:** choose a search speed that gives well over 3 looks at every cube, including cubes near the edge of the view.

## Decisions for the spring team

- **Should the drone read the NFC tag even if the grab fails?** Today it reads the tag only after the claw closes. If the claw fails, there's no message. The message is the main goal and returning the cube is a bonus, so this may be worth changing.
- **How does the NFC message reach the leader?** `main` only prints it.
- **What must the mission log contain?** Check Appendix B of the rules. `main.py` prints its log without saving it, and doesn't include a vehicle ID.

## Questions for the ECE team

**Claw and NFC**
- Which firmware version is on the boards now?
- Is there one ESP32 or several, and which pins are wired?
- Do the NFC readers reach the tag while the claw holds the cube?

**Voice link**
- Does the voice link go through its own ESP32 or the claw's board?
- Which computer runs the message broker, and on which Wi-Fi network?

**Flight controller**
- Which settings are loaded, and when were they last changed?
- Which ArduPilot version is installed?
- Has the drone ever held its position using the camera?
- What are the drone's width and safe maximum height?

**Jetson**
- Which Python version is on it, and what does `pip freeze` print?
