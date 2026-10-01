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
    Packet pkt;
    if(readPacket(pkt)) {
        currCommand = pkt.payload[0];
        Serial.println("=========RECEIVE PACKET=========");
        Serial.printf("Preamble: 0x%02X 0x%02X\n", pkt.header.preamble[0], pkt.header.preamble[1]);
        Serial.printf("Payload size: %u\n", (unsigned int)pkt.header.payloadSize);
        Serial.printf("Sequence: %u\n", (unsigned int)pkt.header.sequence);
        Serial.printf("CRC: %u\n", (unsigned int)pkt.header.crc);
        Serial.printf("------------Payload-------------");
        for(int i = 0; i < pkt.header.payloadSize; ++i) {
            if(i % 32 == 0) Serial.println();
            Serial.printf("%c", (char)pkt.payload[i]);
        }
        Serial.println("\n===========END PACKET===========\n");
    }

    // Process commands
    switch(currCommand) {
        // Claw commanded to be open
    case 'o':
    case 'O':
        claw.write(180);    // set servo position to 180 degrees
        Serial.println("set_open");
        break;
        // Claw commanded to be closed
    case 'c':
    case 'C':
        claw.write(0);      // set servo position to 0 degrees
        Serial.println("set_close");
        break;
    default:
        currCommand = '\0';
        break;
    }

    // reset current command to avoid repetition
    //currCommand = '\0';

}
