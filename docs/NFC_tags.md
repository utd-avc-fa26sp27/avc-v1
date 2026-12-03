# NFC tags/ [Sriram]
ESP32 code for reading NFC tags with the M5Stack Unit NFC (U216, ST25R3916 chip). When a tag comes into range, the ESP32 prints its UID and NFC Forum type, then the text or URL records stored on it, to serial.

```
NFC tags/
├── UnitNFC_NDEF_Continuous/    one reader (use this for most testing)
├── UnitNFC_3Reader_SDASwitch/  three readers on one ESP32 (TOP, LEFT, RIGHT)
├── common/nfc_logic.h          logic shared by both sketches (unit tested)
└── NFC_UnitTests/              PC-side tests: no ESP32 or reader needed
```

Both sketches:
- detect NFC Forum **Type 2** (NTAG, Ultralight), **Type 4** (ISO-DEP, e.g. DESFire) and **Type 5** (ICODE SLIX, ST25DV) tags
- decode NDEF **Text** records (UTF-8, with the language code removed) and **URI** records. Any other record type is printed as a one-line summary.
- report each tag **once**. Nothing repeats while the same tag stays in range, even if the connection drops out briefly from vibration. A tag is reported again only after it has left the field and come back.

# Setup
Use the [PlatformIO IDE](https://marketplace.visualstudio.com/items?itemName=platformio.platformio-ide) extension for VSCode, the same as for the claw. Open `avc-v1.code-workspace`. Both sketches are already listed as workspace folders, so PlatformIO picks them up.

Each sketch folder is its own PlatformIO project. The `.ino` file is the source (`src_dir = .`), so there is no `src/` folder. The board is `esp32doit-devkit-v1`. Libraries (M5Unified, M5UnitUnified, M5Unit-NFC, M5Utility) download automatically on the first build.

To flash: plug in the ESP32, open the sketch's folder, then click the right arrow in the bottom bar (or run "PlatformIO: Upload"). If you get a connection error, hold the BOOT button on the ESP32 while it uploads.

To see the output, open the serial monitor (plug icon in the bottom bar) at **115200 baud**.

> [!Note]
> Both sketches include `../common/nfc_logic.h`, so keep the folder structure as it is. Moving a sketch folder somewhere else breaks the build.

# Wiring
The Unit NFC uses I2C (it is found at address `0x50`) and is powered from **5V**.

| Unit NFC | ESP32 (`UnitNFC_NDEF_Continuous`) |
|----------|-----------------------------------|
| SDA | GPIO27 |
| SCL | GPIO22 |
| 5V | 5V (VIN) |
| GND | GND |

For `UnitNFC_3Reader_SDASwitch`, every reader shares SCL, 5V and GND, and each reader gets its own SDA pin:

| Reader | SDA | SCL |
|--------|-----|-----|
| TOP | GPIO27 | GPIO22 (shared) |
| LEFT | GPIO32 | GPIO22 (shared) |
| RIGHT | GPIO33 | GPIO22 (shared) |

All three readers have the same I2C address (`0x50`), so they can't share one bus. The sketch switches the ESP32's I2C peripheral to one reader's SDA pin at a time ("software mux") and polls the readers in turn.

# `UnitNFC_NDEF_Continuous`
One reader. Waits for a tag, reports it once, then checks every 100 ms that it is still there until it leaves.

Example output (UID and chip name will differ for your tag):
```
=== Unit NFC NDEF reader (Type 2/4/5) ===
Ready. Tap a tag...
Tag UID:04A1B2C3D4E580  NFC Forum Type 2  (NTAG215, NFC-A)
  [1] TEXT: Hello Drone!
Tag removed. Waiting for a tag...
```

> [!Note]
> While a tag is in range, `loop()` is blocked inside `waitForRemoval()`. If you add other work to this sketch, it won't run until the tag is removed.

### Configuration (top of the `.ino`)
- `PIN_SDA` / `PIN_SCL`: I2C pins (27 / 22)
- `I2C_FREQ`: I2C clock, 350 kHz. The ST25R3916 needs fast I2C.
- `PRESENCE_CHECK_MS`: how often to check that the tag is still there (100 ms)
- `REMOVE_AFTER_MISSES`: how many checks in a row must miss before the tag counts as gone (3). Raise it if a tag that hasn't moved keeps getting reported again on a vibrating drone.

# `UnitNFC_3Reader_SDASwitch`
Three readers. Each pass polls TOP, LEFT, then RIGHT, then waits 200 ms. Every reader tracks its own tag, so each reader reports a tag once, and the readers don't block each other. Every line starts with the reader's name.

Example output (UID and chip name will differ for your tag):
```
=== 3x Unit NFC (SDA-switched) ===
[TOP] SDA=GPIO27: ready
[LEFT] SDA=GPIO32: ready
[RIGHT] SDA=GPIO33: no reader at 0x50
[LEFT] Tag UID:04A1B2C3D4E580  NFC Forum Type 2  (NTAG215, NFC-A)
[LEFT] [1] TEXT: Hello Drone!
[LEFT] Tag removed
```

A reader that fails at startup (`no reader at 0x50` or `found but init failed`) is skipped. The other readers keep working.

### Configuration (top of the `.ino`)
- The readers and their SDA pins: `Reader top("TOP", 27), left("LEFT", 32), right("RIGHT", 33);`
- `PIN_SCL`: shared clock pin (22)
- `I2C_FREQ`: 350 kHz
- `READ_INTERVAL_MS`: pause after each full pass over the readers (200 ms)
- `REMOVE_AFTER_MISSES`: missed passes in a row before a tag counts as gone (3). With 3 readers plus the 200 ms pause, a removal takes about 1 second to be reported.

# Serial output reference
Every line either sketch can print about a tag (the 3-reader sketch adds a `[NAME] ` prefix):

| Line | Meaning |
|------|---------|
| `Tag UID:<uid>  NFC Forum Type <n>  (<chip>, NFC-A/NFC-V)` | a new tag was detected |
| `  [n] TEXT: <text>` | an NDEF Text record |
| `  [n] URL:  <url>` | an NDEF URI record (the `https://` etc. prefix is expanded) |
| `  [n] Type <t>: <payload>` | some other Well-known record |
| `  [n] Other record: TNF=<n> type=<t> size=<bytes>` | a record that isn't Well-known (e.g. MIME). Its contents aren't printed. |
| `Tag is not NDEF formatted` | a blank or unformatted tag |
| `No NDEF message on tag` / `NDEF message is empty` | formatted, but nothing written to it |
| `Not an NFC Forum tag (no NDEF support) - ignored` | e.g. a MIFARE Classic card |
| `Tag seen but not identified - hold it flat and still` | the tag moved during the read. Present it again. |
| `Failed to check NDEF format` / `Failed to read NDEF message` | a read error, usually because the tag was pulled away mid-read |
| `Tag removed` | the tag left the field. The next tag will be reported. |

> [!Caution]
> This output is plain text meant for people reading the serial monitor. There's no packet format like the claw's. Any code that reads it on the Jetson has to parse these lines, so if you change their wording, update that code too.

# `common/nfc_logic.h`
The code both sketches share. It has no Arduino or I2C code in it, so it can be tested on a PC. Change behavior here, not separately in each sketch.

#### `const char *forumTypeName(NFCForumTag t)`
- returns `"Type 1"` to `"Type 5"`, or `"Unknown"`

#### `PresenceTracker(int remove_after = 3)`
- decides when a tag that was already reported has really left
- `bool update(bool seen)`: call once per presence check. Returns true exactly once, when the tag has been missed `remove_after` times in a row. A single successful check resets the count.
- `void reset()`: clears the miss count (called when a new tag is detected)
- `int misses()`: the current number of misses in a row
- a `remove_after` below 1 is treated as 1

#### `std::string describeRecord(const Record &r)`
- returns the text printed for one NDEF record (`TEXT: ...`, `URL:  ...`, etc., as in the table above)

# `NFC_UnitTests`
Tests that run on your computer. They need no ESP32 and no reader. Run them from the folder:
```bash
cd "NFC tags/NFC_UnitTests"
pio test
```
The first run downloads the M5 libraries. If it stops with `M5Unit-NFC not downloaded yet`, run `pio pkg install` in that folder, then `pio test` again.

M5Unit-NFC only builds for the ESP32, so `build_m5_ndef.py` compiles just its NDEF decoding files (which don't touch hardware) for the PC. The tests therefore check the same decoder the board runs. The library versions are set to match the sketches' `platformio.ini`. If you change a version in one place, change it in all three.

What's covered:
- `test_nfc_logic`: tag type names, and `PresenceTracker`, including a model of the sketch loop that confirms a tag that stays in range is reported once, even with dropouts, and is reported again after it is removed and brought back
- `test_ndef_decode`: real tag memory (the "Hello Drone!" NTAG215), UTF-8 text, language codes, URLs, multiple records, non-Well-known records and empty messages. It also checks that broken tags are rejected without crashing: truncated reads, records that claim to be longer than the message, unknown data, blank memory, and 5000 random buffers.

# Troubleshooting
- **`Unit NFC init FAILED - check wiring`** / **`no reader at 0x50`**: check SDA/SCL (they're easy to swap), check that the reader has 5V, and check the pin numbers in the `.ino`.
- **A tag is never detected**: hold it flat against the reader and centered. Type 5 tags are found only after the NFC-A check misses, so they can take a moment longer.
- **The same tag is reported over and over**: the connection is dropping out for longer than `REMOVE_AFTER_MISSES` checks. Raise that value or mount the tag closer to the reader.
- **Garbled characters in the output**: set the serial monitor to 115200 baud.
- **`#include "nfc_logic.h"` not found**: the sketch was built from outside `NFC tags/`, or the `-I../common` line in `platformio.ini` was removed.
