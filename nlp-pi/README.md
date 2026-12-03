# nlp-pi: speech recognition on the BrainChip AKD1000

Runs on the ground-side Raspberry Pi 5 with the AKD1000 M.2 card. Hold the spacebar, say one
word, and the chip classifies it. Recognized commands go out as JSON over MQTT.

```
USB mic -> mic_to_kws.py -> kws_server.py (AKD1000) -> MQTT "pi/data"
        -> ESP32 (Wi-Fi) -> I2C 0x08 -> nlp-jetson/jetson_i2c_rx.py
```

## Files

- `mic_to_kws.py`: push-to-talk front end. Records 16 kHz mono from an ALSA device with
  `arecord`, starts `kws_server.py`, and sends each clip to it.
- `kws_server.py`: loads the pretrained DS-CNN keyword-spotting model (33 classes) onto the
  AKD1000, classifies each clip, and publishes a packet to the MQTT broker on `localhost:1883`,
  topic `pi/data`.

## Run

```
cd nlp-pi
~/akida_env/bin/python mic_to_kws.py --device plughw:1,0   # find the device with: arecord -l
```

Needs: the Akida driver (`/dev/akida0`), `akida`, `cnn2snn`, `akida_models`, TensorFlow,
`paho-mqtt`, and an MQTT broker (e.g. mosquitto) running on the Pi.

On the Jetson (receiving side):

```
tio /dev/ttyUSB0 -b 115200          # ESP32 serial log
cd ~/Desktop/i2c_nlp && source .venv/bin/activate
python jetson_i2c_rx.py             # same as nlp-jetson/jetson_i2c_rx.py; appends to packets.txt
```

## Packets

| Word   | Packet                                                 |
|--------|--------------------------------------------------------|
| stop   | `{"cmd": "abort", "stealth": false}`                   |
| on     | `{"cmd": "arm"}`                                       |
| go     | `{"cmd": "retrieve", "color": "red", "region": null}`  |
| other  | `{"cmd": "kws", "word": "<word>"}`                     |

A packet is sent only if the clip is louder than `RMS_THRESHOLD` (0.02) and at least
`COOLDOWN_SEC` (1.5 s) has passed since the last one. Packets must stay under 128 bytes (the
Jetson reads a 128-byte I2C buffer).

## Known behavior

- About 0.4% of chip inferences stall for 5 s and time out. The server prints
  "chip timed out" and keeps going; say the word again.
- The model only knows its 33 training words: yes, no, up, down, left, right, on, off, stop,
  go, zero to nine, bed, bird, cat, dog, happy, house, marvin, sheila, tree, wow, learn, visual.
