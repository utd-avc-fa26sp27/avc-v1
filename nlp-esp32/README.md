# nlp-esp32: MQTT -> I2C bridge

Carries Leader's Intent commands from the ground Pi to the Jetson:

```
Pi: nlp-pi/ptt_leader.py --send -> mosquitto, topic pi/data
  -> ESP32 (this sketch, Wi-Fi) -> I2C target 0x08 (SDA 21, SCL 22)
  -> Jetson I2C bus 1 (header pin 3 SDA, pin 5 SCL, plus GND)
  -> command_center/adapters/i2c_voice_source.py -> VoiceAdapter.hear_commands() -> hub
```

## Flash

1. `cp mqtt_i2c_bridge/secrets.h.example mqtt_i2c_bridge/secrets.h`, fill in the Wi-Fi
   name, password and the Pi's IP. `secrets.h` is git-ignored: never commit it.
2. Arduino IDE (ESP32 board package, library **PubSubClient**): open
   `mqtt_i2c_bridge/mqtt_i2c_bridge.ino`, board "ESP32 Dev Module", upload.
3. Serial monitor at 115200 (or `tio /dev/ttyUSB0 -b 115200`): you should see the
   Wi-Fi scan, `WiFi connected`, `connected!` (MQTT), then `Queued for Jetson ...`
   for every command.

## Behavior

- Each MQTT message is padded to 128 bytes; the Jetson reads 128 bytes at a time and
  each read removes one message. Messages over 127 bytes are cut off.
- The send buffer holds 8 messages. If it is full, the message is dropped and the
  serial log says `DROPPED`. The Pi sender spaces packets 0.3 s apart anyway.
- The broker address is fixed in `secrets.h`. If the Pi's IP changes, update and reflash.

`original/mqtt_i2c_bridge_original.ino` is the version Shane shared on Discord (Wi-Fi name and
password redacted), kept for reference. Flash `mqtt_i2c_bridge/` instead.
