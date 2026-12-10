"""Mission launcher: builds every module, plugs it into the hub, and runs the mission.

This is the "master file" (requirement MP-02). Today the drone's flight and
the cubes are simulated; every other piece of code is the team's real code:

    Command Center hub + mission settings ... real (command_center/)
    Search .................................. real (search/)
    Leader's Intent (NLP) ................... real (nlp/), plus the BrainChip I2C path
    Camera .................................. real adapter + Isaac's trained model
                                              on real cube photos (sim/photo_camera.py)
    Claw .................................... real adapter + simulated board, or the REAL claw
    NFC ..................................... real adapter + simulated reader, or the REAL reader
    Flight + position ....................... simulated (TODO next semester: movement.py)

Run from the repo root:

    python main.py                          # whole mission, scripted leader, all simulated
    python main.py --voice keyboard         # type the leader's sentences yourself
    python main.py --voice i2c              # BrainChip keyword path over I2C (Jetson) + keyboard
    python main.py --voice mqtt             # the leader's voice from the Pi over Wi-Fi + keyboard
    python main.py --claw /dev/ttyUSB0      # the REAL claw closes when the drone picks up
    python main.py --nfc /dev/ttyUSB1       # the REAL NFC reader
    python main.py --voice i2c --drone-board /dev/ttyUSB0 --window
                                            # ONE drone ESP32: real claw + NFC + voice (drone-esp32/)
    python main.py --config config/changed.json --start-corner NE
    python main.py --llm                    # Ani's local model (llama-server) instead of regex
    python main.py --fast                   # simulated time: no waiting, done in seconds

The display (the weekly demos' look, plus the camera's view):
    python main.py --window                 # live window
    python main.py --record mission.mp4     # backup video, rendered without waiting (needs ffmpeg)
    python main.py --stills frames/shot     # a few PNG frames (slides, checking the look)

Sentences to type with --voice keyboard:
    Retrieve the red box and bring it back to the starting zone.
    turn on
    Avoid the northeast quarter of the field.
    Change of plans, the black one is the target now.
    Abort the mission, remain undetected.
"""

from __future__ import annotations

import argparse
import sys
import time

from command_center.adapters.i2c_voice_source import I2cVoiceSource
from command_center.adapters.mqtt_voice_source import MqttVoiceSource
from command_center.hub import Hub, State, run
from command_center.mission_config import add_config_options, config_from_options, describe
from command_center.mission_setup import build_search, build_voice
from nlp.languageInstructions import regex_only
from nlp.llm_intent import DEFAULT_URL
from sim.photo_camera import load_cube_model
from sim.scenario import leader_script, place_cubes
from sim.world import SimWorld

LIMIT_SECONDS = 900          # a simulated mission never runs longer than this


class MissionLog:
    """Collects every log line (for the display and tests) and prints it."""

    def __init__(self, echo=True):
        self.lines = []
        self.echo = echo

    def __call__(self, line):
        self.lines.append(line)
        if self.echo:
            print(line, flush=True)


class Mission:
    """Everything one run needs, built from the command-line options."""

    def __init__(self, args, log=None, background_voice=True):
        self.args = args
        self.log = log if log is not None else MissionLog()
        self.config = config_from_options(args)
        self.log("Mission settings:\n" + describe(self.config))

        model = None if args.no_model else load_cube_model(log=self.log)
        self.world = SimWorld(self.config, place_cubes(self.config), model=model,
                              claw_port=args.claw, nfc_port=args.nfc, drone_port=args.drone_board,
                              flight_speed=args.speed, log=self.log)

        interpreter = None if args.llm else regex_only
        self.voice = build_voice(self.config, interpreter=interpreter,
                                 llm_url=args.llm or DEFAULT_URL, log=self.log,
                                 background=background_voice)
        self.voice_label = "local model (" + args.llm + ")" if args.llm else "regex parser"

        self.search = build_search(self.config)
        self.hub = Hub(self.world.modules(self.search, self.voice), self.config, log=self.log)

        self.script = leader_script(self.config) if args.voice == "script" else []
        self.next_line = 0
        self.i2c = None

    def start_inputs(self):
        """Start listening to the leader (keyboard and/or I2C), as chosen."""
        if self.args.voice == "i2c":          # hardware first: fail before prompting
            self.i2c = I2cVoiceSource(self.voice, log=self.log)
            self.i2c.start()
        if self.args.voice == "mqtt":         # the Pi's voice over Wi-Fi
            self.i2c = MqttVoiceSource(self.voice, host=self.args.broker, log=self.log)
            self.i2c.start()
        if self.args.voice in ("keyboard", "i2c", "mqtt"):
            print("Type the leader's sentences here (Enter after each).", flush=True)
            self.voice.listen_to_console()

    def say_scripted_lines(self, seconds_since_launch, interpret_now):
        """Hand the scripted sentences to the voice adapter when they're due."""
        while (self.next_line < len(self.script)
               and self.script[self.next_line][0] <= seconds_since_launch):
            self.voice.hear(self.script[self.next_line][1])
            self.next_line = self.next_line + 1
            if interpret_now:
                self.voice.understand_waiting()

    def release_at_finish(self):
        """Demo: open the real claw once the drone has landed at the start with the cube."""
        if not getattr(self.args, "release_at_finish", False) or not self.hub.cube_retrieved:
            return
        claw = self.world.claw
        now = time.monotonic()
        claw.send_open(now)
        while claw.get_state(time.monotonic()) == "MOVING" and time.monotonic() - now < 3:
            time.sleep(0.05)
        self.log("claw: released the cube at the start zone (" + claw.get_state(time.monotonic()) + ")")

    def close(self):
        if self.i2c is not None:
            self.i2c.stop()
        self.voice.close()
        self.world.close()

    def summary(self):
        hub = self.hub
        lines = ["", "=" * 60, "Mission summary"]
        lines.append("  states:   " + " -> ".join(state.name for state in hub.state_history))
        lines.append("  target:   " + (hub.target_color.value if hub.target_color else "none"))
        lines.append("  NFC:      " + (hub.nfc_message or "no message read"))
        carried = self.world.carried
        lines.append("  cube:     " + ("carrying the " + carried.color.value + " cube"
                                       if carried else "no cube"))
        if hub.landing_margin is not None:
            verdict = "inside" if hub.landing_margin >= 0 else "OUTSIDE"
            lines.append("  landing:  %s the start zone (%.2f m)" % (verdict, hub.landing_margin))
        lines.append("=" * 60)
        return "\n".join(lines)


def run_real_time(mission, on_tick=None, step=0.1, ticks_per_second=10):
    """Run paced to real time, 10 ticks a second, like the drone would.

    Fixed-step clock: every tick moves the simulation (drone, camera, Search) forward
    by exactly `step` seconds, however long the tick took on the wall clock. If the
    computer falls behind (window redraws, Whisper or the LLM busy on a Pi), the
    mission runs in slow motion for a moment instead of jumping ahead, so the camera
    never skips past a die between looks. (With a wall-clock step, ~1 tick a second
    made the simulated drone fly past every die.) Pacing never catches up.
    Call mission.start_inputs() first (keyboard / I2C / MQTT listening)."""
    period = 1.0 / ticks_per_second
    sim_now = 0.0
    next_wall = time.monotonic()
    while mission.hub.state != State.FINISH:
        mission.say_scripted_lines(sim_now, interpret_now=False)
        mission.hub.tick(sim_now)
        mission.world.update(sim_now)
        if on_tick is not None:
            on_tick(mission, sim_now)
        sim_now = round(sim_now + step, 6)
        next_wall = next_wall + period
        delay = next_wall - time.monotonic()
        if delay > 0:
            time.sleep(delay)
        else:
            next_wall = time.monotonic()      # behind: carry on, don't try to catch up
    mission.release_at_finish()


def run_fast(mission, on_tick=None, step=0.1):
    """Run in simulated time: no waiting (tests, quick checks, recording video).
    Returns the mission time it stopped at."""
    now = 0.0
    while mission.hub.state != State.FINISH and now < LIMIT_SECONDS:
        mission.say_scripted_lines(now, interpret_now=True)
        mission.hub.tick(now)
        mission.world.update(now)
        if on_tick is not None and on_tick(mission, now) is False:
            break
        now = round(now + step, 6)
    return now


# -- the display ------------------------------------------------------------------


def run_window(mission):
    """Real time, with the live window (redrawn ~5 times a second)."""
    import matplotlib.pyplot as plt

    from sim.view import MissionView

    plt.ion()
    view = MissionView(plt, mission)
    plt.show(block=False)
    last_draw = [0.0]

    def redraw(mission, now):
        view.track()                              # every tick: the trail stays smooth
        wall = time.monotonic()
        if wall - last_draw[0] >= 0.25:           # redraw ~4 times a second (wall clock)
            last_draw[0] = wall
            view.draw(now)
            plt.pause(0.001)

    run_real_time(mission, on_tick=redraw)
    view.draw(time.monotonic())
    plt.ioff()
    print("Close the window to exit.", flush=True)
    plt.show()


def record_video(mission, path, video_speed=2.0, fps=30):
    """Render the scripted mission to an MP4, in simulated time (no waiting)."""
    import os

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.animation import FFMpegWriter, writers

    from sim.view import MissionView

    if not writers.is_available("ffmpeg"):
        print("Recording needs ffmpeg: sudo apt install ffmpeg (Mac: brew install ffmpeg).")
        return False
    view = MissionView(plt, mission)
    temporary = path + ".partial.mp4"
    writer = FFMpegWriter(fps=fps, codec="libx264", extra_args=["-pix_fmt", "yuv420p", "-crf", "20"])
    writer.setup(view.figure, temporary, dpi=100)

    def frame(mission, now):
        view.track()
        view.draw(now)
        writer.grab_frame()

    run_fast(mission, on_tick=frame, step=video_speed / fps)
    for hold in range(fps * 3):          # hold the final picture for 3 seconds
        writer.grab_frame()
    writer.finish()
    os.replace(temporary, path)
    print("Saved " + path, flush=True)
    return True


def save_stills(mission, prefix, times):
    """Save PNG frames at the given mission times, plus the final picture."""
    import os

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    from sim.view import BG, MissionView

    folder = os.path.dirname(prefix)
    if folder:
        os.makedirs(folder, exist_ok=True)
    wanted = sorted(times)
    view = MissionView(plt, mission)

    def frame(mission, now):
        view.track()
        if wanted and now >= wanted[0]:
            view.draw(now)
            path = prefix + "_%05.1f.png" % wanted.pop(0)
            view.figure.savefig(path, dpi=100, facecolor=BG)
            print("Saved " + path, flush=True)

    end = run_fast(mission, on_tick=frame)
    path = prefix + "_final.png"
    view.draw(end)
    view.figure.savefig(path, dpi=100, facecolor=BG)
    print("Saved " + path, flush=True)


def available_serial_ports():
    """The serial ports this computer has right now (names only)."""
    try:
        from serial.tools import list_ports
    except ImportError:
        return []
    return [port.device for port in list_ports.comports()]


def hardware_help(error, args):
    """A plain explanation when a real board can't be opened."""
    lines = ["", "Couldn't open the real hardware:", "  " + str(error), ""]
    if args.claw or args.nfc:
        ports = available_serial_ports()
        lines.append("  Serial ports on this computer: " + (", ".join(ports) if ports else "none"))
        lines.append("  - Is the ESP32 plugged in? Linux names: /dev/ttyUSB0, /dev/ttyACM0;"
                     " Windows: COM3; Mac: /dev/cu.usbserial-...")
        lines.append("  - WSL can't see USB devices until you attach them"
                     " (usbipd on Windows), or run natively.")
        lines.append("  - 'Permission denied': sudo usermod -a -G dialout $USER, then log in again.")
    if args.voice == "i2c":
        lines.append("  - --voice i2c only works on the Jetson (needs smbus2 and /dev/i2c-1).")
    lines.append("  Without --claw / --nfc / --voice i2c, everything is simulated and runs anywhere.")
    return "\n".join(lines)


def make_parser():
    parser = argparse.ArgumentParser(description="Run the drone mission (simulated flight).")
    add_config_options(parser)
    parser.add_argument("--broker", default="wormpi-desktop.local,172.20.10.5", metavar="HOSTS",
                        help="the Pi's MQTT broker for --voice mqtt; comma-separated, tried in order")
    parser.add_argument("--release-at-finish", action="store_true",
                        help="open the real claw after landing at the start (drops the cube; demo)")
    parser.add_argument("--voice", choices=["script", "keyboard", "i2c", "mqtt"], default="script",
                        help="where the leader's commands come from (default: the demo script)")
    parser.add_argument("--llm", nargs="?", const=DEFAULT_URL, default="", metavar="URL",
                        help="use Ani's local model (llama-server) instead of the regex parser")
    parser.add_argument("--claw", default="", metavar="PORT",
                        help="REAL claw ESP32 serial port, e.g. /dev/ttyUSB0")
    parser.add_argument("--drone-board", default="", metavar="PORT",
                        help="the ONE drone ESP32 for claw + NFC + voice (drone-esp32/), e.g. /dev/ttyUSB0")
    parser.add_argument("--nfc", default="", metavar="PORT",
                        help="REAL NFC reader ESP32 serial port, e.g. /dev/ttyUSB1")
    parser.add_argument("--no-model", action="store_true",
                        help="skip Isaac's YOLO model (use the cubes' true colors)")
    parser.add_argument("--speed", type=float, default=1.0, help="simulated drone speed, m/s")
    parser.add_argument("--fast", action="store_true",
                        help="simulated time: no waiting (only with --voice script)")
    parser.add_argument("--window", action="store_true", help="show the live mission window")
    parser.add_argument("--record", default="", metavar="FILE.mp4",
                        help="render the scripted mission to a video (no waiting)")
    parser.add_argument("--video-speed", type=float, default=2.0,
                        help="the video plays this many times faster than real time")
    parser.add_argument("--stills", default="", metavar="PREFIX",
                        help="save PNG frames, e.g. frames/shot -> frames/shot_020.0.png")
    parser.add_argument("--still-times", default="5,20,38,45",
                        help="mission times (seconds) for --stills, comma-separated")
    return parser


def main(argv=None):
    args = make_parser().parse_args(argv)
    simulated_time = args.fast or bool(args.record) or bool(args.stills)
    if simulated_time and args.voice != "script":
        print("--fast, --record and --stills only work with the scripted leader (--voice script).")
        return 2
    try:
        mission = Mission(args, background_voice=not simulated_time)
    except (OSError, ImportError) as error:    # a real board that isn't there (or a missing library)
        print(hardware_help(error, args))
        return 1
    try:
        if args.record:
            if not record_video(mission, args.record, args.video_speed):
                return 1
        elif args.stills:
            times = [float(value) for value in args.still_times.split(",") if value.strip()]
            save_stills(mission, args.stills, times)
        elif args.fast:
            run_fast(mission)
        else:
            try:
                mission.start_inputs()
            except (OSError, ImportError) as error:
                print(hardware_help(error, args))
                return 1
            print("Mission running. Ctrl+C to stop.\n", flush=True)
            if args.window:
                run_window(mission)
            else:
                run_real_time(mission)
    except KeyboardInterrupt:
        print("\nStopped by hand.")
    finally:
        mission.close()
    print(mission.summary())
    return 0


if __name__ == "__main__":
    sys.exit(main())
