/**
 * Copyright (c) 2026 Raytheon
 * Author: Hudson Green https://linkedin.com/in/hkgr/
 * Contributors: N/A
 * Summary: Controls the servo for the claw. Jetson can communicate with this over serial.
 */

#include "packet.hpp"

#include <ESP32Servo.h>

#define PINOUT_SERVO 16     // GPIO pin for the servo PWM output
#define BAUD_RATE 9600      // Please set this to the desired rate in bits/sec (set to 115200bps in prod)

static const int FULL_OPEN_US = 825;   // lower is moer open
static const int FULL_CLOSE_US = 1700;

static Servo claw;

void processCommand(String command);
void setClawPosition(float position);

void setup() {

    // For communication between self and jetson
    //Packet::begin(9600, false);
    Serial.begin(BAUD_RATE);

    claw.setPeriodHertz(50);
    claw.attach(PINOUT_SERVO, FULL_OPEN_US, FULL_CLOSE_US);

    claw.writeMicroseconds(FULL_CLOSE_US);

}

void loop() {

    // Read in a packet
    PacketIn pktIn;
    PacketReadStatus pktStat = pktIn.readPacket();
    // Ensure that we got a valid packet (or even got one at all)
    if(pktStat == PacketReadStatus::SUCCESS || pktStat == PacketReadStatus::ERROR_CHECKSUM_MISMATCH) {
        String cmd = pktIn.getPayloadString();
        processCommand(cmd);
        return;
    }

}

void processCommand(String command) {
    // Check for the command contained in the packet and send a response
    PacketOut pktOut;
    if(command.equals("open")) {
        // Open the claw and send response
        claw.writeMicroseconds(FULL_OPEN_US);
        delay(750);
        pktOut.setPayload("claw_opened");
        pktOut.sendPacket();
    } else if(command.equals("close")) {
        // Close the claw and send response
        claw.writeMicroseconds(FULL_CLOSE_US);
        delay(750);
        pktOut.setPayload("claw_closed");
        pktOut.sendPacket();
    } else if(command.startsWith("set_position")) {
        // Set the claw to a custom position (0-100)
        float val = command.substring(command.indexOf(' ')).toFloat();

        setClawPosition(val);
        delay(750);
        String res = "claw_position ";
        res.concat(String(val));
        pktOut.setPayload(res.c_str());
        pktOut.sendPacket();
    } else {
        pktOut.setPayload("invalid_command");
        pktOut.sendPacket();
    }
}

void setClawPosition(float position) {
    int val = FULL_OPEN_US + (position / 100.0f * (FULL_CLOSE_US - FULL_OPEN_US));
    claw.writeMicroseconds(val);
}
