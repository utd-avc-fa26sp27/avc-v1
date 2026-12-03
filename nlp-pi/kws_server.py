"""Read 16 kHz mono int16 PCM clips from stdin (4-byte LE length prefix),
classify on the AKD1000, and publish JSON packets over MQTT."""
import sys, struct, time, os, json, numpy as np
import paho.mqtt.client as mqtt

os.environ["TF_CPP_MIN_LOG_LEVEL"] = "3"
import tensorflow as tf
from tensorflow.python.ops import gen_audio_ops as audio_ops
import akida
from cnn2snn import convert, set_akida_version, AkidaVersion
from akida_models.kws.model_ds_cnn import ds_cnn_kws_pretrained

# --- MQTT Config ---
BROKER = "localhost"
PORT = 1883
TOPIC = "pi/data"

if hasattr(mqtt, "CallbackAPIVersion"):
    mqtt_client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2)
else:
    mqtt_client = mqtt.Client()

mqtt_client.connect(BROKER, PORT, 60)
mqtt_client.loop_start()

# --- Filtering & Payload Mapping ---
RMS_THRESHOLD = 0.02   # Increase if room/fan noise triggers false positives
COOLDOWN_SEC = 1.5     # Minimum seconds between published packets

# Map AKD1000 keywords to your drone's JSON schema (unmapped words still send as raw KWS)
COMMAND_MAP = {
    "stop": {"cmd": "abort", "stealth": False},
    "on":   {"cmd": "arm"},
    "go":   {"cmd": "retrieve", "color": "red", "region": None},
}

LABELS = {0: "_silence_", 1: "bed", 2: "bird", 3: "cat", 4: "dog", 5: "down", 6: "eight", 7: "five", 8: "four", 9: "go",
          10: "happy", 11: "house", 12: "learn", 13: "left", 14: "marvin", 15: "nine", 16: "no", 17: "off", 18: "on",
          19: "one", 20: "right", 21: "seven", 22: "sheila", 23: "six", 24: "stop", 25: "three", 26: "tree", 27: "two",
          28: "up", 29: "visual", 30: "wow", 31: "yes", 32: "zero"}
MIN, MAX = -39.44708440780639, 16.3944679546356
SR = 16000


def features(pcm):
    a = pcm.astype(np.float32) / 32768.0
    if len(a) > SR:
        best = max(range(0, len(a) - SR + 1, 1600), key=lambda s: np.sum(a[s:s+SR] ** 2))
        a = a[best:best+SR]
    a = np.pad(a, (0, max(0, SR - len(a))))
    spec = audio_ops.audio_spectrogram(tf.constant(a[:, None]), window_size=640, stride=320, magnitude_squared=True)
    mfcc = audio_ops.mfcc(spec, SR, dct_coefficient_count=10).numpy()[0]
    q = np.clip(np.round((mfcc - MIN) / (MAX - MIN) * 255), 0, 255).astype(np.uint8)
    return q[None, :, :, None]


with set_akida_version(AkidaVersion.v1):
    model = convert(ds_cnn_kws_pretrained())
model.map(akida.devices()[0])

out = sys.stdout
out.write("READY\n")
out.flush()
inp = sys.stdin.buffer
last_sent = 0.0

try:
    while True:
        hdr = inp.read(4)
        if len(hdr) < 4:
            break
        n = struct.unpack("<I", hdr)[0]
        pcm = np.frombuffer(inp.read(n), dtype="<i2")
        x = features(pcm)

        t = time.perf_counter()
        try:
            pot = model.predict(x).reshape(-1)
        except RuntimeError:
            out.write("chip timed out (0.4% hang), say it again\n")
            out.flush()
            continue

        ms = (time.perf_counter() - t) * 1000
        top = np.argsort(pot)[::-1][:3]
        word = LABELS[top[0]]
        rms = float(np.sqrt(np.mean((pcm.astype(np.float32) / 32768) ** 2)))

        status = f"heard: {word.upper():10s} (chip {ms:.1f} ms, rms {rms:.3f})"

        now = time.time()
        if word != "_silence_" and rms >= RMS_THRESHOLD and (now - last_sent) >= COOLDOWN_SEC:
            packet = COMMAND_MAP.get(word, {"cmd": "kws", "word": word})
            payload = json.dumps(packet)
            info = mqtt_client.publish(TOPIC, payload, qos=1)
            info.wait_for_publish()
            last_sent = now
            status += f"  --> SENT: {payload}"

        out.write(status + "\n")
        out.flush()
finally:
    mqtt_client.loop_stop()
    mqtt_client.disconnect()
