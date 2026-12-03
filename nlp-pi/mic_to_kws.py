"""Push-to-talk wrapper for Inland IC800 -> kws_server.py.
Hold SPACEBAR to record; release to classify on the AKD1000 and send via MQTT."""
import argparse
import select
import struct
import subprocess
import sys
import termios
import threading
import time
import tty

# 50 ms chunks at 16 kHz, 16-bit (2 bytes) mono PCM = 1,600 bytes
CHUNK_BYTES = 1600
# Time without a spacebar repeat before treating the key as released
# (0.55s bridges the default OS key-repeat delay when holding Space over SSH)
RELEASE_TIMEOUT_S = 0.55


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--device", default="plughw:1,0",
        help="ALSA capture device from `arecord -l` (e.g., plughw:1,0)"
    )
    args = parser.parse_args()

    kws = subprocess.Popen(
        [sys.executable, "kws_server.py"],
        stdin=subprocess.PIPE,
        stdout=subprocess.PIPE,
        text=False,
    )

    while True:
        line = kws.stdout.readline().decode(errors="ignore").strip()
        if not line:
            print("kws_server.py exited unexpectedly.")
            return
        print(f"[KWS] {line}")
        if line == "READY":
            break

    rec = subprocess.Popen(
        [
            "arecord",
            "-D", args.device,
            "-f", "S16_LE",
            "-r", "16000",
            "-c", "1",
            "-t", "raw",
            "-q",
        ],
        stdout=subprocess.PIPE,
    )

    recording = False
    audio_chunks = []
    lock = threading.Lock()
    stop_event = threading.Event()

    def audio_reader():
        """Continuously drain the mic so audio stays live with zero lag."""
        while not stop_event.is_set():
            chunk = rec.stdout.read(CHUNK_BYTES)
            if not chunk:
                break
            with lock:
                if recording:
                    audio_chunks.append(chunk)

    t = threading.Thread(target=audio_reader, daemon=True)
    t.start()

    # Put terminal in cbreak mode so Space is read immediately without pressing Enter
    fd = sys.stdin.fileno()
    old_settings = termios.tcgetattr(fd)

    print(f"\nReady on {args.device}.")
    print("HOLD [SPACEBAR] to speak a command, RELEASE to send. Press 'q' or Ctrl+C to quit.\n")

    last_space = 0.0
    try:
        tty.setcbreak(fd)
        while True:
            # Check for keypresses every 50 ms
            rlist, _, _ = select.select([sys.stdin], [], [], 0.05)
            if rlist:
                ch = sys.stdin.read(1)
                if ch == " ":
                    last_space = time.monotonic()
                    if not recording:
                        with lock:
                            audio_chunks.clear()
                            recording = True
                        sys.stdout.write("\r[REC] Listening... (release SPACE to send)   ")
                        sys.stdout.flush()
                elif ch.lower() == "q":
                    print("\nQuitting...")
                    break

            # Detect key release after repeat stream stops
            if recording and (time.monotonic() - last_space) > RELEASE_TIMEOUT_S:
                with lock:
                    recording = False
                    pcm = b"".join(audio_chunks)
                    audio_chunks.clear()

                sys.stdout.write("\r[PROCESSING]                                  \r")
                sys.stdout.flush()

                if len(pcm) >= CHUNK_BYTES * 2:
                    kws.stdin.write(struct.pack("<I", len(pcm)) + pcm)
                    kws.stdin.flush()
                    result = kws.stdout.readline().decode(errors="ignore").strip()
                    print(result)
                else:
                    print("[SKIP] Clip too short.")
    except KeyboardInterrupt:
        print("\nStopping...")
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)
        stop_event.set()
        rec.terminate()
        kws.terminate()


if __name__ == "__main__":
    main()
