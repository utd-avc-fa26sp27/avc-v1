Essentially, The Jetson Python code issues a command such as open or close, which is then transmitted to the ESP32 via a packet. From there, the ESP32 directly controls the claw's servo to open or close.

# claw/claw-driver [Hudson Green]
> you may [contact me](https://www.linkedin.com/in/hkgr/) if you have questions, but try and figure it out yourself and read these docs first - don't expect a quick response

The code that lives on the ESP32 for directly controlling the claw. To work on this code, please use the [PlatformIO IDE](https://marketplace.visualstudio.com/items?itemName=platformio.platformio-ide) extension with VSCode. However, you really should not need to modify the ESP32 side of the code (other than the configuration variables in main.cpp) as it's pretty much done.

To flash code to the ESP32, plug it into your computer, and click on the little right arrow at the bottom of VSCode or click "PlatformIO: Upload." You may have to hold a button on the ESP32 for it to successfully flash to the microcontroller if you get a connection error when attempting to flash code.

# Commands
- `open`: opens the claw
- `close`: closes the claw
- `set_position <amount>`: sets the claw to a custom position, between 0-100

# Packets
commands are transmitted to the ESP32 via a packet system. The command is encapsulated into a packet, sent over UART to the ESP32, where it is then unwrapped and processed. The ESP32 then sends a packet back containing a response code
## Packet Structure
The packet bytestream is little-endian (due to the ESP32, so do keep this in mind)
Note that 0xAAAB is always in this order regardless of endianness.
> [!Caution]
> It is generally unwise to change/refactor the way packets are formatted or the size of attributes without considering the necessary modifications within the rest of the code to accommodate these changes. Remember the max size of the entire packet must fit within Serial's output buffer.

| Preamble Part A | Preamble Part B | Payload Size | Sequence No (optional, unused) | Checksum | Payload |
|-----------------|-----------------|--------------|--------------------------------|----------|---------|
| 0xAA (1 byte) | 0xAB (1 byte) | 2 bytes | 2 bytes | 2 bytes | 120 bytes |

## Info on packets for ESP32 End (C++)
### `PacketOut`

#### `void setPayload(const uint8_t *payload, uint16_t size)`
> [!Note]
> stores only a reference to payload
- sets a bytestream to be the payload - note that the size is constrained to 120 bytes
- `payload`: the bytestream you wish to set as the payload of the packet
- `size`: the size of the payload bytestream in bytes
#### `void PacketOut::setPayload(const char *str)`
> [!Note]
> stores only a reference to payload
- sets a c string to be the payload (ensure null terminated) - note that the size is constrained to 120 bytes
- `str`: The string you wish to set as the payload of the packet
#### `bool sendPacket(uint16_t sequenceNo = 0)`
- sends the packet over UART
- returns true if successful, false if not (such as if Serial.availableForWrite() cannot fit the packet)
- `sequenceNo`: the sequence number you want to use for the packet (optional)

### `PacketIn`

#### `PacketReadStatus readPacket()`
- reads in a packet from UART
- returns a packet read status
  - `PacketReadStatus::SUCCESS` - packet read in successfully and valid checksum (data is valid)
  - `PacketReadStatus::ERROR_BUFFER_MIN_NOT_MET` - if there isn't enough bytes in the UART buffer
  - `PacketReadStatus::ERROR_NO_PREAMBLE_IN_BUFFER` - if no preamble could be located in the UART buffer (no valid packet received)
  - `PacketReadStatus::ERROR_INVALID_PAYLOAD_SIZE` - if the specified payload size in the received packet exceeds 120 bytes
  - `PacketReadStatus::ERROR_CHECKSUM_MISMATCH` - if the payload doesn't match the given checksum (note packet can still be read even with bad checksum, but data corruption exists)

### `PacketIn` AND `PacketOut`

#### `void printPacket(HardwareSerial &serialOut)`
- prints the contents of the packet to specified HW serial device (do NOT use same UART as what is used for the packet data transmission)
- `serialOut`: please see Arduino docs on HardwareSerial - the device to print out to

#### `uint8_t *getPayload()`
> [!Note]
> returns only a reference to payload
- get the contents of the payload as a bytestream
- returns bytestream of payload

#### `const char *getPayloadString()`
> [!Note]
> returns only a reference to payload - do not modify
- get the contents of the payload as a c-string
- returns c-string of payload

#### `size_t getPayloadSize()`
- get the size of the payload
- returns the size of the payload in bytes

# claw/claw-jetson [Sriram & Hudson]
Contains the code needed to interface with the claw from the jetson side
## `packet.py` [Sriram]
These mirror the packet system for the ESP32. See the ESP32 docs above for packet formatting.

Requires `pyserial` (`pip install pyserial`). Most code only needs `ClawSerial`:

```python
from packet import ClawSerial

with ClawSerial("/dev/ttyUSB0") as claw:   # macOS: something like /dev/cu.usbserial-0001
    print(claw.command("open"))            # -> "claw_opened"
    print(claw.command("set_position 50")) # -> "claw_position 50.00"
    print(claw.command("close"))           # -> "claw_closed"
```

You can also test the connection directly with `python packet.py [port]`, which opens and then closes the claw.

### ESP32 responses
Every command gets exactly one reply packet whose payload is a string:
| Command | Reply |
|---------|-------|
| `open` | `claw_opened` |
| `close` | `claw_closed` |
| `set_position <amount>` | `claw_position <amount>` (as a float, e.g. `claw_position 50.00`) |
| anything else | `invalid_command` |

> [!Note]
> The ESP32 waits `RESPONSE_DELAY_MS` (750 ms, set in `main.cpp`) for the claw to move before replying. Keep your read timeout above that (the default is 1 second). If you raise `RESPONSE_DELAY_MS`, raise the timeout too, or you will get `None` back.

### `ClawSerial`
Keeps one serial connection open to the ESP32. Create it once and reuse it: each new connection resets the ESP32 and waits `bootDelay` seconds.

#### `ClawSerial(port="/dev/ttyUSB0", baud=9600, timeout=1.0, bootDelay=2.0)`
- opens the serial port, waits for the ESP32 to boot, then clears anything already in the input buffer
- `port`: the serial device the ESP32 is plugged into
- `baud`: must match `BAUD_RATE` in `claw-driver/src/main.cpp`
- `timeout`: pyserial read timeout in seconds
- `bootDelay`: seconds to wait after opening the port (opening the port resets most ESP32 dev boards)
- can be used as a context manager (`with ClawSerial(...) as claw:`), which closes the port when the block ends. Otherwise call `close()` yourself.

#### `str | None command(message, sequenceNo=0, timeout=1.0)`
- sends `message` and waits for the reply. This is what you usually want.
- returns the reply's payload string, or `None` if no valid reply arrived within `timeout` seconds

#### `sendMessage(message, sequenceNo=0)`
- wraps a string in a packet (adding the null terminator the firmware expects) and sends it
- `message`: the command string, e.g. `"open"`
- `sequenceNo`: optional, ignored by the ESP32

#### `str | None readMessage(timeout=1.0)`
- returns the payload string of the next valid packet from the ESP32, or `None` on timeout

#### `sendPacket(packet)` / `Packet | None readPacket(timeout=1.0)`
- the same as the two methods above, but with `Packet` objects instead of strings. Use these if you need to send raw bytes rather than a string.

#### `close()`
- closes the serial port

### `Packet`
A header plus payload. Mirrors `Packet` in `packet.hpp`.

#### `Packet(payload=b"", sequence=0)`
- builds a packet from raw bytes and calculates the header (size and checksum) for you
- raises `ValueError` if the payload is longer than `MAX_PAYLOAD_BYTES` (120)

#### `Packet.fromString(message, sequence=0)`
- builds a packet from a string, UTF-8 encoded and null terminated (so the longest string that fits is 119 bytes)

#### `bytes toBytes()`
- returns the full packet (header + payload) as it is sent over UART

#### `bool validateChecksum()`
- returns true if the payload matches the checksum in the header

#### `str getPayloadString()`
- returns the payload as a string, up to the first null terminator

### `PacketParser`
Finds packets in a stream of incoming bytes. `ClawSerial` uses it for you, so you only need it if you are reading the bytes yourself.

The ESP32 also prints plain text (debug output, `NAK`) on the same serial line, so the parser skips anything before a preamble. It also drops packets that have a payload size over 120 or a bad checksum.

#### `feed(data)`
- adds received bytes to the internal buffer

#### `Packet | None nextPacket()`
- returns the next valid packet in the buffer, or `None` if a full one hasn't arrived yet

### Module-level helpers
- `MAX_PAYLOAD_BYTES = 120`, `PREAMBLE = b"\xAA\xAB"`, `DEFAULT_BAUD = 9600`: these must match the firmware (`packet.hpp` and `main.cpp`)
- `calculateChecksum(payload)`: the sum of all payload bytes, inverted, kept to 8 bits. The header's checksum field is 2 bytes, but only the low byte is used.
- `PacketHeader`: packs and unpacks the 8-byte header (`toBytes()` / `PacketHeader.fromBytes(data)`)

## `packet-runner.py` [Hudson Green]
This tool is useful for issuing commands from the Jetson to the ESP32 to control the claw.

Simply run `python packet_runner.py` and you will be presented with options on controlling the claw. Ensure that the ESP32 is connected via USB to the Jetson.
You can do the following with this test tool:
- Open the claw
- Close the claw
- Set a custom claw position from 0-100 (Where 0 is completely open and 100 is completely closed)
