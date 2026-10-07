import serial
import sys
import msvcrt
import threading
import time

PORT = "COM4"
BAUD = 9600
FILE = "packet.bin"
if len(sys.argv) == 2:
    FILE = sys.argv[1]

ser = serial.Serial(PORT, BAUD, timeout=0.1)
ser.dtr = False
ser.rts = False
time.sleep(2)
ser.reset_input_buffer()

# Send binary file
with open(FILE, "rb") as f:
    data = f.read()

ser.write(data)
ser.flush()
print(data.hex(" "))

print(f"Sent {len(data)} bytes")
print("Serial terminal started. Press Ctrl+C to exit.")

try:
    while True:
        # Display incoming serial data
        if ser.in_waiting:
            data = ser.read(ser.in_waiting)

            try:
                print(data.decode("utf-8"), end="", flush=True)
                #print(data.hex(), end="", flush=True)
            except UnicodeDecodeError:
                # Ignore invalid UTF-8 bytes
                print(data.decode("utf-8", errors="replace"),
                      end="", flush=True)

        # Read keyboard input
        if msvcrt.kbhit():
            char = msvcrt.getwch()

            # Ctrl+C
            if char == "\x03":
                break

            # Enter
            if char == "\r":
                ser.write(b"\r\n")
                print()
            else:
                ser.write(char.encode("utf-8"))

except KeyboardInterrupt:
    pass

finally:
    ser.close()
    print("\nSerial port closed.")
