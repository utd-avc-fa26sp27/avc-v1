# Running a mission: `main.py`

`main.py` is the starting point. It builds every part, connects them to the hub, and runs one mission.

**Flight is always simulated.** No option makes the drone fly. `--claw`, `--nfc` and `--voice i2c` do use real hardware, so with `--claw` a real claw moves.

Run it from the repo root. For setup, see the [README](../README.md).

## Common commands

```bash
python main.py --fast --no-model        # quick check: done in seconds, no window
python main.py                          # real speed, text only (about a minute)
python main.py --window                 # real speed, with the live display
python main.py --voice keyboard         # type the leader's sentences yourself
python main.py --config config/changed.json --window    # a different field
```

## What happens in the standard mission

The leader's sentences are scripted in `sim/scenario.py`:

| Seconds after launch | The leader says |
|---|---|
| 0.5 | Retrieve the red box and bring it back to the starting zone. |
| 1.0 | Avoid the northeast quarter of the field. (Always the quarter opposite the start corner) |
| 2.0 | turn on |
| 38 | Change of plans, the black one is the target now. |

The drone goes after red first. It passes the black cube on the way and remembers where it was, so after the change of plans it flies straight back to it.

## Reading the output

```
[41.0 s] LAND -> PICKUP (landed_at_cube)
```

This means: 41 seconds into the mission, the hub moved from LAND to PICKUP because the drone landed at the cube. `[-- s]` means the mission clock hasn't started; it starts when the drone is ready to take off.

The run ends with a summary. A good standard run looks like this:

```
Mission summary
  states:   STANDBY -> TAKEOFF -> SEARCH -> ... -> LAND -> FINISH
  target:   black
  NFC:      DELIVER TO START
  cube:     carrying the black cube
  landing:  inside the start zone (0.46 m)
```

The landing number is how much room the drone had to spare inside the start zone.

**The program exits with code 0 even if the mission goes badly** (for example, no cube found). Read the summary; don't rely on the exit code. Code 1 means hardware couldn't be opened or `ffmpeg` is missing. Code 2 means the options don't work together.

## Every option

### Mission settings

These override the settings file. All settings are described in [config.md](config.md).

| Option | What it does |
|---|---|
| `--config FILE` | Load a settings file, e.g. `config/standard.json` |
| `--field WIDTHxLENGTH` | Field size in meters, west-east by south-north, e.g. `11x12` |
| `--start-corner` | `SW`, `SE`, `NW` or `NE` |
| `--time-limit SECONDS` | The drone lands where it is when time runs out |
| `--target COLOR` | Start with a target: `red`, `blue`, `yellow` or `black`. The scripted leader still asks for red, then black |

A bad value stops the program before the mission. The useful message is at the bottom of the error text.

### The leader

| Option | What it does |
|---|---|
| `--voice script` | The scripted sentences above (default) |
| `--voice keyboard` | Type sentences, pressing Enter after each. The drone waits for a target **and** a start command such as `turn on` |
| `--voice i2c` | Real voice commands from the BrainChip path, plus the keyboard. Jetson only |
| `--llm [URL]` | Understand sentences with a local language model instead of fixed patterns. Needs `llama-server` running; default address `http://127.0.0.1:8081`. If it doesn't answer, the fixed patterns are used |

Sentences to try with `--voice keyboard`:

```
Retrieve the red box and bring it back to the starting zone.
Avoid the northeast quarter of the field.
turn on
Change of plans, the black one is the target now.
Abort the mission, remain undetected.
```

### Real boards

| Option | What it does |
|---|---|
| `--claw PORT` | Use the real claw, e.g. `/dev/ttyUSB0`. **It closes when the board starts up**, so keep fingers clear |
| `--nfc PORT` | Use the real NFC reader, e.g. `/dev/ttyUSB1` |

- **Read the [lab checklist](lab_checklist.md) first.**
- **Don't combine these with `--fast`, `--record` or `--stills`.** Those skip through time much faster than a real board can answer, so the hub would report a claw fault. The program doesn't stop you.
- **On a slow computer with `--window`, the simulated drone can fly past cubes** when a real board is connected. Real boards need the real clock, so missed cycles can't be caught up. If it happens, add `--speed 0.5`.
- If a port can't be opened, the program lists the ports it can see and common fixes.

### Simulation

| Option | What it does |
|---|---|
| `--no-model` | Skip the vision model and use each cube's true color. Starts faster |
| `--speed M_PER_S` | Simulated drone speed (default 1.0) |
| `--fast` | Don't wait in real time. Scripted leader only |

### Display and recording

| Option | What it does |
|---|---|
| `--window` | Live window. Has no effect with `--fast` |
| `--record FILE.mp4` | Save a video. Needs `ffmpeg`. Scripted leader only |
| `--video-speed N` | How many times faster than real time the video plays (default 2) |
| `--stills PREFIX` | Save pictures, e.g. `frames/shot` makes `frames/shot_020.0.png`. Scripted leader only |
| `--still-times LIST` | When to take the pictures, in seconds (default `5,20,38,45`). A final picture is always added |

Use only one of `--record`, `--stills` and `--fast` at a time. Don't commit videos or `frames/`.

## How the code is organized

| Piece | Job |
|---|---|
| `make_parser()` | Defines the options |
| `Mission` | Builds the settings, simulated world, voice, search and hub, and connects them |
| `MissionLog` | Prints every log line and keeps it in memory |
| `run_real_time()` | Runs 10 cycles a second, like the drone would. If drawing the window is slow, it catches up without skipping any camera looks |
| `run_fast()` | Runs the same cycles without waiting. Also used by tests, videos and pictures |

Each cycle does the same three things: deliver any leader sentence that's due, let the hub decide (`hub.tick`), then update the simulated world.

## What it doesn't do yet

- **Fly.** `movement/movement.py` needs a flight adapter. `FakeFlight` in `command_center/fakes.py` shows how one should behave, and `Modules` in `command_center/hub.py` lists the calls. `movement.py` can't be connected directly: several of its functions wait up to 3 seconds for a reply, and the hub must never wait.
- **Use the ZED camera.** The simulation uses stored photos.
- **Save its log.** Lines are only printed. The competition rules (Appendix B) require a mission log. To keep one for now: `python main.py | tee my_run.log`
- **Send the NFC message to the leader.** It's only printed.
- **Start from the right spot.** The simulated drone starts at the field corner (0, 0). The real one is meant to start at the center of the start zone (see `command_center/field_frame.py`).
- **Copy the claw's delay.** The simulated claw answers instantly; the real one takes 0.75 seconds. This hides a known problem: item 2 of the [lab checklist](lab_checklist.md).
