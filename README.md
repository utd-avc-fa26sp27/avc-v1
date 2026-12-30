# avc-v1

Software for UTD's entry in Raytheon's Autonomous Vehicle Challenge (AVC), 2026-2027 (CS-4485 capstone).

A drone searches a field for a colored cube, picks it up with a claw, reads its NFC tag, and lands back in the start zone. It takes spoken commands from a "leader."

**Where it stands (January 2027):** the whole mission runs as a simulation on a laptop. It has not flown. Connecting the flight code to the Command Center is the main job for spring.

## Quick start

You need Git and Python 3.10 or newer. No drone, camera or other hardware. The clone is large (over 1 GB) because it includes the vision training photos.

```bash
git clone git@github.com:utd-avc-fa26sp27/avc-v1.git
cd avc-v1
python3 -m venv .venv
source .venv/bin/activate          # Windows: .venv\Scripts\activate
pip install -r requirements-laptop.txt
```

Then, from the repo root:

```bash
python main.py --fast --no-model    # a full mission in seconds, text only
python main.py --window             # the live demo, about a minute (needs a display)
python -m pytest -q                 # all tests
```

The first command worked if the summary at the end says the states finish with `FINISH` and the landing is `inside the start zone`.

**Want the real vision model too?** Run `pip install ultralytics` (a large download, because it brings in PyTorch). Without it, the simulated camera uses each cube's true color and two tests are skipped. `requirements.txt` is the full list, including libraries only the Jetson needs.

Every option is explained in [docs/main.md](docs/main.md).

## What is real and what is simulated

| Part | In `python main.py` | Real hardware |
|---|---|---|
| Mission logic, search pattern, understanding commands | Real code | Same code |
| Flight and position | **Simulated** | `movement/movement.py` exists but is **not connected to the hub yet** |
| Camera | Real vision model on stored photos; cube positions are simulated | The ZED camera is not connected to the hub yet |
| Claw | Real adapter, simulated board | `--claw PORT` |
| NFC reader | Real adapter, simulated board | `--nfc PORT` |
| Leader's voice | Scripted sentences | `--voice keyboard` to type them, `--voice i2c` for the BrainChip path |

## How it fits together

One program, the **hub**, decides what the drone is doing. It talks to every other part through a small translator called an **adapter**.

```
 leader's voice ─► voice adapter ──┐
 camera ─────────► camera adapter ─┤            ┌─► search (where to fly next)
                                   ├─► HUB ─────┼─► flight (simulated for now)
 NFC reader ─────► payload adapter ┤            └─► claw adapter ─► claw
 position ─────────────────────────┘
```

The hub runs 10 times a second and **must never wait**. Every call to another part returns immediately with an answer or "not yet." If one call waited, the emergency landing check would freeze too.

| Folder | What's in it |
|---|---|
| `main.py` | Starting point: builds everything and runs a mission |
| `command_center/` | The hub, mission settings, and `adapters/` |
| `search/` | The back-and-forth ("snake") search pattern and avoid zones |
| `nlp/` | Turns the leader's sentences into commands |
| `sim/` | The pretend cubes, claw board, NFC board, camera and display |
| `config/` | Mission settings files (field size, start corner, time limit) |
| `tests/` | Automated tests |
| `movement/` | Flight code (ArduPilot over MAVLink) and flight controller settings |
| `positioning/` | Older camera-position script, now merged into `movement/movement.py`. **Never run both at once** |
| `Vision/` | Cube detection: trained model, training photos, ZED camera scripts |
| `claw/` | Claw firmware (ESP32) and the Jetson code that talks to it |
| `NFC tags/` | NFC reader firmware (ESP32) |
| `nlp-pi/`, `nlp-jetson/` | The Raspberry Pi and Jetson halves of the BrainChip voice path |
| `demo/` | An older demo. Use `main.py` instead |
| `tools/` | Small scripts for sending test packets to a serial port |

## Words that confuse newcomers

| Word | Meaning here |
|---|---|
| **Cube** | Two things! In `movement/` and `positioning/`, `cube` is the **Cube Orange flight controller**. Everywhere else it's the **colored box** the drone picks up |
| Die, dice, box | The colored cube again. The vision model's labels are `die-red`, `die-blue`, ... |
| Hub, Command Center | The program that runs the mission (`command_center/hub.py`) |
| Adapter | Translator between the hub and one part of the drone |
| Leader | The person giving spoken commands |
| Payload | In the code, the NFC reader and its message |
| Field frame | Our coordinates: meters from the start corner, z is **up** |
| NED | The flight controller's coordinates: north, east, **down** |
| FLU | Forward, left, up: the axes the ZED scripts use before converting to NED |
| MAVLink | The message format used to talk to the flight controller |
| ArduPilot | The software running on the flight controller |
| SITL | "Software in the loop": ArduPilot's simulator, for testing flight code without a drone |
| ESP32 | The small boards that run the claw and the NFC readers |
| Jetson | The computer on the drone |
| BrainChip, AKD1000 | The chip on the Raspberry Pi that recognizes single spoken words |
| `PLACEHOLDER` | In a comment: a guess, until someone measures it |

## Before you change something

- **Run the tests and `python main.py --fast --no-model` before every commit.** Both must pass. GitHub also runs them on every pull request: look for the green check or red X before merging.
- **Don't change message formats** (claw packets, NFC serial lines, voice packets) on one side only. The boards' firmware must match.
- **Simulated boards must print exactly what the real firmware prints.** That's what lets a real board replace a simulated one.
- **Passing tests doesn't prove hardware works.** Changes to serial, I2C, MAVLink or camera code need a check in the lab.
- **Don't edit the hardware modules** (`movement/`, `Vision/`, `nlp-pi/`, `nlp-jetson/`) until you can test on hardware. Their authors have graduated. Put changes in an adapter instead.
- **Known problems go in [docs/lab_checklist.md](docs/lab_checklist.md).** Read it before connecting anything.
- **The Jetson probably runs Python 3.10** (unconfirmed), so avoid newer features such as `tomllib`.

## Unmerged work: voice, claw and NFC

The branch `origin/nlp-akida-kws` has 16 commits from December 2026 that are **not on `main`**. It moves the claw, three NFC readers and the voice link onto one ESP32 (`drone-esp32/`), with different pins from `main`. Its commit messages report some hardware testing.

**Find out which firmware is on the drone before flashing either version.** See item 1 of the [lab checklist](docs/lab_checklist.md).

## Docs

| Doc | About |
|---|---|
| [main.md](docs/main.md) | Running missions: every option, and reading the output |
| [lab_checklist.md](docs/lab_checklist.md) | Known problems and what to check on hardware |
| [command_center.md](docs/command_center.md) | How the hub works, and what the flight adapter needs |
| [adapters/README.md](command_center/adapters/README.md) | The adapters: what works and what's missing |
| [config.md](docs/config.md) | Mission settings |
| [search.md](docs/search.md), [search-interface-contract.md](docs/search-interface-contract.md) | The search pattern |
| [nlp.md](docs/nlp.md), [nlp-pi/README.md](nlp-pi/README.md) | Understanding the leader, and the BrainChip voice path |
| [movement.md](docs/movement.md), [zed_to_cube.md](docs/zed_to_cube.md) | Flight code, and position from the ZED camera |
| [claw.md](docs/claw.md), [NFC_tags.md](docs/NFC_tags.md) | Claw and NFC firmware |

## Contacts and earlier projects

Points of contact: marta.tatu@rtx.com (primary), trey.williams@rtx.com

Discord: https://discord.gg/4rYfFcpkMe

Earlier teams' repos:
- 25-26 AVC: https://github.com/hassetyo/RTX2526AVC
- 25-26 AVC (fall semester): https://github.com/RileyHMckinney/drone2526
- Earlier AVC: https://github.com/enorda/drone
