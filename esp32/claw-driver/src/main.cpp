/**
 * Copyright (c) 2026 Raytheon
 * Author: Hudson Green
 * Contributors: N/A
 * Summary: Controls the servo for the claw. Jetson can communicate with this over serial.
 */

#include "packet.hpp"

#include <ESP32Servo.h>

#define PINOUT_SERVO 16     // GPIO pin for the servo PWM output
#define BAUD_RATE 9600      // Please set this to the desired rate in bits/sec (set to 115200bps in prod)

static const int FULL_OPEN_US = 700;
static const int FULL_CLOSE_US = 1700;

static Servo claw;

void setup() {

    // For communication between self and jetson
    //Packet::begin(9600, false);
    Serial.begin(9600);

    claw.setPeriodHertz(50);
    claw.attach(PINOUT_SERVO, FULL_OPEN_US, FULL_CLOSE_US);

    claw.writeMicroseconds(FULL_CLOSE_US);

}

void loop() {

    Packet pktIn;
    PacketReadStatus pktStat = pktIn.readPacket();
    if(pktStat != PacketReadStatus::SUCCESS) {

        return;
    }

    String cmd = pktIn.getPayloadString();

    //Serial.printf("cmd: %s\n", cmd);

    Packet pktOut;
    if(cmd.equals("open")) {
        claw.writeMicroseconds(FULL_OPEN_US);
        pktOut.setPayload("claw_opened");
        pktOut.sendPacket();
    } else if(cmd.equals("close")) {
        claw.writeMicroseconds(FULL_CLOSE_US);
        pktOut.setPayload("claw_closed");
        pktOut.sendPacket();
    } else {
        pktOut.setPayload("invalid_command");
        pktOut.sendPacket();
    }

}
