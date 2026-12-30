# Adapters

An adapter is a small plug between the hub and another part of the drone.

**Analogy:** a travel plug adapter. The charger (the module) and the wall socket (the hub) both work; they just don't fit. The adapter sits in between, and neither side changes.

Each adapter has **the hub's calls on the outside** (see `Modules` in `../hub.py`) and **calls into the module's own code on the inside**. That way the module's code can stay as its author wrote it.

## Status

| Adapter | Plugs in | State |
|---|---|---|
| `voice_adapter.py` | The leader's sentences, through `nlp/` | Works. Typed or scripted sentences |
| `i2c_voice_source.py` | Single spoken words from the BrainChip path (`nlp-jetson/jetson_i2c_rx.py`). Feeds `voice_adapter.py` | Tested with a pretend I2C bus. Jetson only |
| `camera_adapter.py` | Cube sightings | Works with the simulated camera. **A detector for the ZED camera is still needed** |
| `claw_adapter.py` | The claw's ESP32, through `claw/claw-jetson/packet.py` | Works with the simulated board. `--claw PORT` for the real one. Retries have a known problem (below) |
| `payload_adapter.py` | The NFC reader's ESP32 | Works with the simulated board. `--nfc PORT` for the real one. **Sending the message to the leader is still needed** |
| Flight | `movement/movement.py` | **Not written yet.** See "What the flight adapter needs" in [command_center.md](../../docs/command_center.md) |

The unmerged branch `origin/nlp-akida-kws` has two more: `drone_board.py` (claw and NFC on one board) and `mqtt_voice_source.py` (voice over Wi-Fi).

## Testing them

The tests replace the hardware with pretend serial ports and a pretend I2C bus, so they run on any laptop:

```bash
python -m pytest tests/test_claw_adapter.py tests/test_payload_adapter.py \
                 tests/test_voice_adapter.py tests/test_camera_adapter.py \
                 tests/test_i2c_voice_source.py -v
```

Passing means the adapter's logic is right. It doesn't prove the real board works: check that in the lab.

## Rules every adapter follows

- **Never wait.** Send and return; check progress on the next call. A wait freezes the hub, including the emergency check.
- **Field coordinates** (meters from the start-zone corner) on the hub side.
- **Capture time, not "now,"** on anything seen by a sensor.

## Known limits

- **A retried claw command probably always fails.** The firmware waits 0.75 s before each answer, and a retry sends two commands at once. Item 2 of the [lab checklist](../../docs/lab_checklist.md).
- **The claw firmware acts on damaged messages** (a bad checksum). Item 3.
- **`has_cube()` can't notice a dropped cube.** The claw has no sensor, so it only means "closed." Item 5.
- `claw/claw-jetson/` and `nlp-jetson/` have hyphens, so Python can't import them by name. The adapters load those files by path. If you rename a folder, update the path at the top of its adapter.
