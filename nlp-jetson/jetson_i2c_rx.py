import json
import time
from pathlib import Path
from smbus2 import SMBus, i2c_msg

I2C_BUS = 1             # Jetson Orin Nano 40-pin header: Pin 3 (SDA), Pin 5 (SCL)
ESP32_ADDR = 0x08
BUF_LEN = 128
POLL_INTERVAL_S = 0.1   # 10 Hz poll rate
OUTPUT_FILE = Path("packets.txt")

def read_command(bus: SMBus) -> dict | None:
    raw = b""
    try:
        msg = i2c_msg.read(ESP32_ADDR, BUF_LEN)
        bus.i2c_rdwr(msg)
        raw = bytes(msg)

        # Ignore empty/idle bus reads (all 0x00 or 0xFF)
        if not any(b not in (0x00, 0xFF) for b in raw):
            return None

        text = raw.decode("utf-8", errors="ignore")
        start = text.find("{")
        end = text.rfind("}")
        if start == -1 or end == -1 or end <= start:
            return None

        return json.loads(text[start : end + 1])
    except OSError as e:
        print(f"[i2c] Bus error: {e}")
        return None
    except json.JSONDecodeError as e:
        print(f"[i2c] JSON parse error: {e} | raw={raw[:64]!r}")
        return None

def main():
    with SMBus(I2C_BUS) as bus:
        print(f"Listening on /dev/i2c-{I2C_BUS} (0x{ESP32_ADDR:02x}) -> logging to {OUTPUT_FILE.resolve()}")
        try:
            while True:
                cmd = read_command(bus)
                if cmd:
                    line = json.dumps(cmd)
                    with OUTPUT_FILE.open("a", encoding="utf-8") as f:
                        f.write(line + "\n")
                    print(f"[jetson] Saved -> {line}")
                time.sleep(POLL_INTERVAL_S)
        except KeyboardInterrupt:
            print("\nStopped.")


if __name__ == "__main__":
    main()
