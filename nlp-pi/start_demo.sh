#!/bin/bash
# One-click voice demo on the Pi: checks everything, starts the LLM, waits for the
# drone's ESP32, then opens push-to-talk. Desktop icon: "AVC Voice Demo".
cd "$(dirname "$0")/.." || exit 1
mkdir -p logs
exec > >(tee -a logs/voice_demo.log) 2>&1        # everything shown is also saved (troubleshooting)
echo "--- $(date) ---"
MODEL="$HOME/models/qwen2.5-1.5b-instruct-q4_k_m.gguf"
ok()   { printf '  \e[32m[ok]\e[0m %s\n' "$1"; }
warn() { printf '  \e[33m[!!]\e[0m %s\n' "$1"; }

echo "=========================================="
echo "   AVC Leader's Intent - voice demo"
echo "=========================================="

if arecord -l 2>/dev/null | grep -q "card"; then
    ok "microphone: $(arecord -l | grep '^card' | grep -vi hdmi | head -1 | sed 's/^card [0-9]*: [^[]*\[\([^]]*\)\].*/\1/')"
else
    warn "no microphone found: plug in the webcam, then run again"
fi

if systemctl is-active --quiet mosquitto; then ok "MQTT broker running"; else
    warn "MQTT broker not running: sudo systemctl start mosquitto"; fi

IP=$(ip -4 -br addr show wlan0 | awk '{print $3}' | cut -d/ -f1)
WIFI=$(nmcli -t -f active,ssid dev wifi | sed -n 's/^yes://p')
if [ -n "$IP" ]; then ok "Wi-Fi \"$WIFI\", Pi at $IP (drone looks for wormpi-desktop.local, else 172.20.10.5)"
else warn "Pi is not on Wi-Fi: connect it to the hotspot"; fi

if pgrep -x llama-server >/dev/null; then ok "language model already running"; else
    echo "  ... starting the language model"
    nohup "$HOME/llama.cpp/build/bin/llama-server" -m "$MODEL" --host 127.0.0.1 --port 8081 \
        -c 4096 --parallel 1 -t 4 > "$HOME/llama-server.log" 2>&1 < /dev/null &
    for i in $(seq 60); do
        curl_ok=$(python3 -c "import urllib.request; urllib.request.urlopen('http://127.0.0.1:8081/health', timeout=2); print(1)" 2>/dev/null)
        [ "$curl_ok" = 1 ] && break; sleep 1
    done
    [ "$curl_ok" = 1 ] && ok "language model started" || warn "language model did not start (simple commands still work)"
fi

echo "  ... waiting for the drone's ESP32 (up to 60 s; power it on now)"
python3 - <<'PY'
import time, paho.mqtt.client as mqtt
state = {"s": None}
c = mqtt.Client(mqtt.CallbackAPIVersion.VERSION1) if hasattr(mqtt, "CallbackAPIVersion") else mqtt.Client()
c.on_message = lambda cl, u, m: state.update(s=m.payload.decode())
c.connect("localhost", 1883, 30); c.subscribe("drone/status", 1); c.loop_start()
end = time.time() + 60
while time.time() < end and state["s"] != "online":
    time.sleep(0.5)
print("  \033[32m[ok]\033[0m drone ESP32 online" if state["s"] == "online"
      else "  \033[33m[!!]\033[0m drone ESP32 not seen yet (it may still connect; status shows below)")
PY

echo
echo "Say for example:  \"close the claw\"  /  \"open the claw\""
echo "                  \"retrieve the red box\" then \"turn on\" (James's simulated mission)"
echo
python3 -u nlp-pi/ptt_leader.py --send
echo "[push-to-talk ended with code $?]"
