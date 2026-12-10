#!/bin/bash
# Jetson side of the voice demo: James's simulated mission (main.py) with the
# leader's voice arriving over I2C, and the REAL claw + NFC on the drone ESP32 (drone-esp32/).
#
#   ./nlp-jetson/start_demo.sh                 # find the ESP32's port, open the window
#   ./nlp-jetson/start_demo.sh /dev/ttyUSB1    # pick the port yourself
#   ./nlp-jetson/start_demo.sh "" --no-model   # skip the camera model (faster start)
#
# Needs: smbus2, pyserial, matplotlib (pip install -r requirements.txt).
cd "$(dirname "$0")/.." || exit 1
PORT="$1"; shift 2>/dev/null
ok()   { printf '  \e[32m[ok]\e[0m %s\n' "$1"; }
warn() { printf '  \e[33m[!!]\e[0m %s\n' "$1"; }

echo "=== AVC mission demo (Jetson) ==="
if [ -z "$PORT" ]; then
    PORT=$(ls /dev/ttyUSB* /dev/ttyACM* 2>/dev/null | head -1)
fi
if [ -z "$PORT" ]; then
    warn "no ESP32 serial port found: plug the drone ESP32's USB into the Jetson"; exit 1
fi
ok "drone ESP32 (claw + NFC) on $PORT"

SUDO=""
if [ ! -w /dev/i2c-1 ]; then
    warn "no permission for /dev/i2c-1: running with sudo (or: sudo usermod -aG i2c \$USER, log out/in)"
    SUDO="sudo -E"
fi
if command -v i2cdetect >/dev/null; then
    if $SUDO i2cdetect -y -r 1 2>/dev/null | grep -q " 08"; then ok "ESP32 answers on I2C 0x08"
    else warn "ESP32 not seen on I2C bus 1 (check SDA pin 3 -> GPIO21, SCL pin 5 -> GPIO22, GND)"; fi
fi

echo "  Opening the claw port resets the ESP32: it rejoins Wi-Fi in a few seconds."
echo "  On the Pi: double-click 'AVC Voice Demo' (or nlp-pi/start_demo.sh)."
echo "  Say \"retrieve the red box\", then \"turn on\"; the real claw closes at pickup."
echo
exec $SUDO python3 main.py --voice i2c --drone-board "$PORT" --window "$@"
