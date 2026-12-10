#!/bin/bash
# James's simulated mission on the Pi, driven by the leader's voice (MQTT on this Pi)
# and the REAL claw + NFC on the drone ESP32 plugged into the Pi's USB.
# Desktop icon: "AVC Mission Demo". Use with "AVC Voice Demo" (push-to-talk) open too.
cd "$(dirname "$0")/.." || exit 1
PORT=/dev/drone-esp32                                   # udev symlink for the ESP32's USB chip
[ -e "$PORT" ] || PORT=$(ls /dev/ttyUSB* /dev/ttyACM* 2>/dev/null | head -1)
echo "=== AVC mission demo (simulation + real claw) ==="
if [ -z "$PORT" ]; then
    echo "  [!!] drone ESP32 not found: plug its USB into the Pi, then run again"; exit 1
fi
echo "  [ok] drone ESP32 on $PORT (the board restarts when the port opens; ~15 s to rejoin Wi-Fi)"
echo "  In the AVC Voice Demo window, say: \"retrieve the red box\" ... then \"turn on\""
echo "  The claw opens at the start, closes at pickup, and drops the cube at the finish."
echo
exec python3 main.py --voice mqtt --broker localhost --drone-board "$PORT" \
    --release-at-finish --no-model --window "$@"
