# drone-esp32: claw + Leader's Intent link on one board

Replaces two ESP32s: the claw driver (`claw/claw-driver`) and the MQTT->I2C bridge
(`nlp-esp32`). Same pins and protocols as both, so nothing on the Jetson changes.

```
Pi: ptt_leader.py --send --(Wi-Fi, MQTT pi/data)--> drone-esp32
      "open/close the claw" -> servo moves right here
      every message         -> I2C target 0x08 -> Jetson (i2c_voice_source.py -> hub)
Jetson ClawAdapter --(USB serial, packet protocol, 9600)--> drone-esp32 -> servo (as before)
```

## Wiring

| ESP32 pin | Goes to |
|-----------|---------|
| GPIO16    | claw servo signal (servo power from the drone's 5-6 V rail, common ground) |
| GPIO21    | Jetson header pin 3 (I2C SDA) |
| GPIO22    | Jetson header pin 5 (I2C SCL) |
| GND       | Jetson GND (pin 6) and servo ground |
| USB       | Jetson USB: claw serial link + power |

## Build and flash

1. `cp include/secrets.h.example include/secrets.h` and fill in the Wi-Fi name, password
   (2.4 GHz only: iPhone -> Personal Hotspot -> Maximize Compatibility) and the Pi's IP.
   `secrets.h` is git-ignored: never commit it.
2. With PlatformIO: `pio run -t upload` from this folder (or the VS Code PlatformIO button).

Bench test with a serial monitor: set `DEBUG_LOG 1` in `src/main.cpp`, reflash,
`pio device monitor`. Set it back to 0 for flight (logs share the Jetson's serial line).

## Behavior

- The claw starts CLOSED on boot (as claw-driver) and works over serial immediately;
  Wi-Fi and MQTT connect in the background and reconnect by themselves.
- Voice `{"cmd":"claw","action":"open"|"close"}` moves the claw at once and sends a
  `claw_opened`/`claw_closed` packet on serial (ClawAdapter ignores unrequested replies).
- Every MQTT message is also queued for the Jetson over I2C (8 messages, 128 bytes each).
- Jetson serial commands (`open`, `close`, `set_position N`) work exactly as in claw-driver.
