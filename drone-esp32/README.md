# drone-esp32: claw + 3x NFC + Leader's Intent voice link on one board

The drone's claw + NFC ESP32 (servo gripper + 3x M5Stack Unit NFC U216), with the
voice link from the ground Pi merged in. Replaces the separate MQTT->I2C bridge.

```
Pi: ptt_leader.py --send --(Wi-Fi, MQTT pi/data)--> drone-esp32
      "open/close the claw"  -> servo moves right here
      every voice message    -> I2C target 0x08 (Wire1) -> Jetson i2c_voice_source.py -> hub
drone-esp32 --> Pi: drone/status (online/offline), drone/claw, drone/nfc (tag text for the leader)
Jetson main.py --drone-board PORT <--(USB serial, text, 115200)--> claw commands + NFC lines
```

## Wiring

| ESP32 pin | Goes to |
|-----------|---------|
| GPIO17    | claw servo signal (servo power from its own 5-6 V supply, common ground) |
| GPIO23    | SCL of all three NFC units |
| GPIO19 / GPIO18 / GPIO5 | SDA of the TOP / LEFT / RIGHT NFC unit |
| GPIO21    | Jetson header pin 3 (I2C SDA) - voice messages |
| GPIO22    | Jetson header pin 5 (I2C SCL) |
| GND       | Jetson GND (pin 6), servo ground, NFC ground |
| USB       | Jetson USB: claw/NFC serial (115200) + power |

## Build and flash

1. `cp include/secrets.h.example include/secrets.h`, fill in the Wi-Fi name, password
   (2.4 GHz only: iPhone -> Personal Hotspot -> Maximize Compatibility) and the Pi's IP
   (fallback; the board looks for `wormpi-desktop.local` first). Never commit secrets.h.
2. `pio run -t upload` from this folder (PlatformIO). Uses the huge_app partition (3 MB).
3. `pio device monitor` (115200): NFC readers ready, `Wi-Fi: connected`,
   `Voice: connected to the Pi (MQTT)`. Type `status` for claw, readers, Wi-Fi, MQTT.

## Serial commands (unchanged)

`open`, `close`, `toggle`, `status`. A tag whose text record says "open"/"close" also
drives the claw. Every move prints `Gripper OPEN|CLOSE (<source>)`, source = serial,
voice, startup, or the reader name.
