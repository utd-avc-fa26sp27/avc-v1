/**
 * Copyright (c) 2026 Raytheon
 * Author: Hudson Green
 * Contributors: N/A
 * Summary: Controls the servo for the claw. Jetson can communicate with this over serial.
 */

#include "packet.hpp"

#include <Servo.h>

#define PINOUT_SERVO 16     // GPIO pin for the servo PWM output
#define BAUD_RATE 9600      // Please set this to the desired rate in bits/sec (set to 115200bps in prod)

static Servo claw;

static char currCommand = '\0';

void setup() {

    // For communication between self and jetson
    Serial.begin(BAUD_RATE);

    // Set the servo pin to PINOUT_SERVO
    if(claw.attach(PINOUT_SERVO) == INVALID_SERVO) {
        Serial.println("Critical Error: Could not initialize PINOUT_SERVO");
        return;
    }

    // default to close on (re)boot
    claw.write(0);

}

void loop() {

    // WIP: untested
    Packet pktIn;
    if(pktIn.readPacket()) {
        currCommand = pktIn.getPayload()[0];
        pktIn.printPacket();
    }

    Packet pktOut;

    // Process commands
    switch(currCommand) {
        // Claw commanded to be open
    case 'o':
    case 'O':
        claw.write(180);    // set servo position to 180 degrees
        pktOut.setPayload("arm_opened");
        pktOut.sendPacket();
        break;
        // Claw commanded to be closed
    case 'c':
    case 'C':
        claw.write(0);      // set servo position to 0 degrees
        pktOut.setPayload("arm_closed");
        pktOut.sendPacket();
        break;
    default:
        currCommand = '\0';
        break;
    }

    // reset current command to avoid repetition
    currCommand = '\0';

}
