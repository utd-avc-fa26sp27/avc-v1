'''
Copyright (c) 2026 Raytheon - All rights reserved
Author: Hudson Green
Contributors: N/A
Summary: A working demo to issue commands directly to the claw mechanism
'''

import packet

while True:
    print("Menu")
    print("  1) Open claw")
    print("  2) Close claw")
    print("  3) Set custom position")
    print("  Q) Exit program")

    option = input("Select an option: ")
    match option.lower():
        case "1":
            command = "open"
        case "2":
            command = "close"
        case "3":
            val = input("Please enter position val (0-100): ")
            command = f"set_position {val}"
        case "q":
            break
        case _:
            print("Invalid command")
            continue

    claw = packet.ClawSerial(port="/dev/ttyUSB0")
    claw.sendMessage(f"{command}")

    print(f"Command \"{command}\" sent")

    res = claw.readMessage()
    print(f"Response: {res}")

