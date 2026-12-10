"""Leader's Intent on the Pi: hold SPACE, speak, release -> Whisper -> LLM -> commands.

    cd ~/avc && python3 nlp-pi/ptt_leader.py              # llama-server must be on :8081
    python3 nlp-pi/ptt_leader.py --device plughw:2,0 --model base.en

Commands are printed and logged (Appendix B) to logs/leader_<date>.jsonl with the
transcript, timings and how they were interpreted. With --send they also go to the
drone over MQTT (nlp-pi/link.py -> ESP32 -> Jetson's I2cVoiceSource).
"""
import argparse
import json
import os
import re
import select
import subprocess
import sys
import termios
import threading
import time
import tty
import wave

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from nlp.llm_intent import DEFAULT_URL, interpret  # noqa: E402

CHUNK_BYTES = 1600          # 50 ms at 16 kHz, 16-bit mono
RELEASE_TIMEOUT_S = 0.55    # no Space key-repeat for this long = released
WHISPER = os.path.expanduser("~/whisper.cpp/build/bin/whisper-cli")
MODELS = os.path.expanduser("~/whisper.cpp/models")
# Biases Whisper toward the words the judges will use.
PROMPT = ("Leader's intent for a drone. Retrieve the blue, red, yellow or black box, cube or die. "
          "Avoid the northeast, northwest, southeast, southwest quarter of the field. "
          "Return to the starting zone. Target has changed. Abort the mission. "
          "Open the claw. Close the claw. Turn on.")


def find_mic(preferred="IC800"):
    """ALSA device of the webcam mic (card numbers change with USB order)."""
    out = subprocess.run(["arecord", "-l"], capture_output=True, text=True).stdout
    cards = re.findall(r"^card (\d+): .*?\[(.*?)\]", out, flags=re.M)
    for number, name in cards:
        if preferred.lower() in name.lower():
            return f"plughw:{number},0"
    usb = [n for n, name in cards if "hdmi" not in name.lower()]
    return f"plughw:{usb[0]},0" if usb else None


def warm_up(url):
    """One throwaway LLM call, so the leader's first real command isn't the slow one."""
    from nlp.llm_intent import ask_llm
    t = time.monotonic()
    try:
        ask_llm("Keep out of the eastern half and fetch the blue die.", url, 60)
        return time.monotonic() - t
    except Exception:  # noqa: BLE001 - no LLM: regex still works
        return None


def watch_drone(client):
    """Print what the drone's ESP32 reports (drone/status, drone/claw)."""
    def on_message(c, userdata, msg):
        text = msg.payload.decode(errors="replace")
        if msg.topic == "drone/status":
            mark = "ONLINE" if text == "online" else "OFFLINE"
            print(f"\r  [drone] {mark}                    ")
        elif msg.topic == "drone/claw":
            print(f"\r  [drone] claw {text.upper()} \u2713              ")
        elif msg.topic == "drone/nfc":
            print(f"\r  [drone] NFC message: {text}              ")
    topics = [("drone/status", 1), ("drone/claw", 1), ("drone/nfc", 1)]
    client.on_message = on_message
    client.on_connect = lambda c, userdata, flags, rc: c.subscribe(topics)   # also after reconnects
    client.subscribe(topics)


def transcribe(path, model):
    cmd = [WHISPER, "-m", os.path.join(MODELS, f"ggml-{model}.bin"), "-f", path, "-l", "en",
           "-t", "4", "-nt", "-np", "-ac", "768", "--prompt", PROMPT]
    out = subprocess.run(cmd, capture_output=True, text=True)
    if out.returncode != 0:
        raise RuntimeError(out.stderr.strip()[-200:])
    return " ".join(out.stdout.split())


def save_wav(path, pcm):
    with wave.open(path, "wb") as w:
        w.setnchannels(1)
        w.setsampwidth(2)
        w.setframerate(16000)
        w.writeframes(pcm)


def handle(pcm, args, log_file, clip_dir):
    stamp = time.strftime("%H%M%S")
    path = os.path.join(clip_dir, f"{stamp}.wav")
    save_wav(path, pcm)
    entry = {"time": time.strftime("%Y-%m-%d %H:%M:%S"), "clip": path, "audio_s": round(len(pcm) / 32000, 2)}

    t0 = time.monotonic()
    try:
        text = transcribe(path, args.model)
    except RuntimeError as e:
        print(f"[whisper failed] {e}")
        return
    entry["stt_s"] = round(time.monotonic() - t0, 2)
    entry["heard"] = text
    print(f'heard ({entry["stt_s"]:.1f}s): "{text}"')
    if not text or text.startswith("["):   # [BLANK_AUDIO] etc.
        print("  (nothing heard)\n")
        return

    t1 = time.monotonic()
    res = interpret(text, args.llm, args.timeout)
    entry.update(interpret_s=round(time.monotonic() - t1, 2), source=res.source,
                 commands=res.commands, notes=res.notes, llm_raw=res.llm_raw)
    total = time.monotonic() - t0
    entry["total_s"] = round(total, 2)
    if res.commands:
        for c in res.commands:
            print("  ->", json.dumps(c))
    else:
        print("  -> no command")
    print(f"  [{res.source}, interpret {entry['interpret_s']:.1f}s, total {total:.1f}s]"
          + (f"  notes: {'; '.join(res.notes)}" if res.notes else "") + "\n")
    if args.sender is not None and res.commands:
        try:
            entry["sent"] = args.sender.send(res.commands)
            print(f"  sent {len(entry['sent'])} packet(s) to the drone\n")
        except Exception as e:  # noqa: BLE001 - never crash the leader's console
            entry["send_error"] = repr(e)
            print(f"  [SEND FAILED] {e}\n")
    log_file.write(json.dumps(entry) + "\n")
    log_file.flush()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--device", default=None, help="ALSA mic, e.g. plughw:2,0 (default: find the IC800 webcam)")
    ap.add_argument("--model", default="base.en", help="Whisper model: base.en or small.en")
    ap.add_argument("--llm", default=DEFAULT_URL, help="llama-server URL")
    ap.add_argument("--timeout", type=float, default=15.0, help="seconds to wait for the LLM before regex fallback")
    ap.add_argument("--send", action="store_true", help="send commands to the drone over MQTT")
    ap.add_argument("--broker", default="localhost", help="MQTT broker (the Pi's own mosquitto)")
    args = ap.parse_args()
    args.sender = None
    if args.send:
        from link import Sender
        args.sender = Sender(args.broker)
        watch_drone(args.sender.client)
    if args.device is None:
        args.device = find_mic()
        if args.device is None:
            sys.exit("No USB microphone found (arecord -l). Plug in the webcam and run again.")
    print("Warming up the language model...", flush=True)
    secs = warm_up(args.llm)
    print(f"  ready ({secs:.1f} s)" if secs is not None else "  LLM not running: simple commands still work (regex)")

    root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    clip_dir = os.path.join(root, "logs", "clips")
    os.makedirs(clip_dir, exist_ok=True)
    log_path = os.path.join(root, "logs", time.strftime("leader_%Y-%m-%d.jsonl"))
    log_file = open(log_path, "a")

    rec = subprocess.Popen(["arecord", "-D", args.device, "-f", "S16_LE", "-r", "16000",
                            "-c", "1", "-t", "raw", "-q"], stdout=subprocess.PIPE)
    state = {"recording": False}
    chunks = []
    lock = threading.Lock()

    def reader():
        while True:
            chunk = rec.stdout.read(CHUNK_BYTES)
            if not chunk:
                return
            with lock:
                if state["recording"]:
                    chunks.append(chunk)

    threading.Thread(target=reader, daemon=True).start()

    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd)
    print(f"Whisper {args.model}, mic {args.device}, LLM {args.llm}. Log: {log_path}")
    print("Sending to the drone over MQTT (" + args.broker + ")." if args.send else "Not sending (add --send).")
    print("HOLD SPACE and speak, RELEASE to interpret. 'q' quits.\n")
    last_space = 0.0
    try:
        tty.setcbreak(fd)
        while True:
            if select.select([sys.stdin], [], [], 0.05)[0]:
                ch = sys.stdin.read(1)
                if ch == " ":
                    last_space = time.monotonic()
                    if not state["recording"]:
                        with lock:
                            chunks.clear()
                            state["recording"] = True
                        sys.stdout.write("[REC] listening...\r")
                        sys.stdout.flush()
                elif ch.lower() == "q":
                    break
            if state["recording"] and time.monotonic() - last_space > RELEASE_TIMEOUT_S:
                with lock:
                    state["recording"] = False
                    pcm = b"".join(chunks)
                sys.stdout.write("                   \r")
                if len(pcm) < CHUNK_BYTES * 4:
                    print("[SKIP] too short")
                    continue
                handle(pcm, args, log_file, clip_dir)
                # Drop Space presses that queued up while we were busy.
                while select.select([sys.stdin], [], [], 0)[0]:
                    sys.stdin.read(1)
    except KeyboardInterrupt:
        pass
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old)
        rec.terminate()
        log_file.close()


if __name__ == "__main__":
    main()
