#!/bin/bash
# James's simulated mission on the Pi, driven by the leader's voice (MQTT on this Pi)
# and the REAL claw + NFC on the drone ESP32 plugged into the Pi's USB.
# Desktop icon: "AVC Mission Demo". Use with "AVC Voice Demo" (push-to-talk) open too.
cd "$(dirname "$0")/.." || exit 1
mkdir -p logs
exec > >(tee -a logs/mission.log) 2>&1           # everything shown is also saved (troubleshooting)
echo "--- $(date) ---"
PORT=/dev/drone-esp32                                   # udev symlink for the ESP32's USB chip
[ -e "$PORT" ] || PORT=$(ls /dev/ttyUSB* /dev/ttyACM* 2>/dev/null | head -1)
echo "=== AVC mission demo (simulation + real claw) ==="
if pgrep -f "main.py .*--drone-board" >/dev/null; then
    echo "  [!!] the mission demo is ALREADY running (only one program can use the claw)."
    echo "       Use the open window, or close it first (Ctrl+C in its terminal), then start again."
    exit 1
fi
if [ -z "$PORT" ]; then
    echo "  [!!] drone ESP32 not found: plug its USB into the Pi, then run again"; exit 1
fi
echo "  [ok] drone ESP32 on $PORT (the board restarts when the port opens; ~15 s to rejoin Wi-Fi)"
echo "  In the AVC Voice Demo window, say: \"retrieve the red box\" ... then \"turn on\""
echo "  The claw opens at the start, closes at pickup, and drops the cube at the finish."
echo
python3 -u main.py --voice mqtt --broker localhost --drone-board "$PORT" \
    --release-at-finish --no-model --window "$@"
