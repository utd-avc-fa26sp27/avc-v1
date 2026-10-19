import serial
import sys
import termios
import tty
import select
import time

PORT = "/dev/ttyUSB0"
BAUD = 9600
FILE = "packet.bin"

if len(sys.argv) == 2:
    FILE = sys.argv[1]

ser = serial.Serial(
    port=PORT,
    baudrate=9600,
    bytesize=serial.EIGHTBITS,
    parity=serial.PARITY_NONE,
    stopbits=serial.STOPBITS_ONE,
    timeout=0.1,
    write_timeout=2
)

#time.sleep(2)
ser.reset_input_buffer()

# Send binary file
with open(FILE, "rb") as f:
    data = f.read()

ser.write(data)
ser.flush()

print(data.hex(" "))
print(f"Sent {len(data)} bytes")
print("Serial terminal started. Press Ctrl+C to exit.")

# Save terminal settings
old_settings = termios.tcgetattr(sys.stdin)

try:
    # Put terminal into raw mode so we can read individual keystrokes
    tty.setraw(sys.stdin.fileno())

    while True:
        # Check for incoming serial data
        if ser.in_waiting:
            data = ser.read(ser.in_waiting)

            try:
                print(data.decode("utf-8"), end="", flush=True)
            except UnicodeDecodeError:
                print(
                    data.decode("utf-8", errors="replace"),
                    end="",
                    flush=True
                )

        # Check for keyboard input without blocking
        readable, _, _ = select.select([sys.stdin], [], [], 0)

        if sys.stdin in readable:
            char = sys.stdin.read(1)

            # Ctrl+C
            if char == "\x03":
                break

            # Enter
            if char in ("\r", "\n"):
                ser.write(b"\r\n")
                print()
            else:
                ser.write(char.encode("utf-8"))

except KeyboardInterrupt:
    pass

finally:
    # Restore terminal settings
    termios.tcsetattr(
        sys.stdin,
        termios.TCSADRAIN,
        old_settings
    )

    ser.close()
    print("\nSerial port closed.")
