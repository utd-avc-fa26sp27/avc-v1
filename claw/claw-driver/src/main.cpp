/**
 * Copyright (c) 2026 Raytheon
 * Author: Hudson Green https://linkedin.com/in/hkgr/
 * Contributors: N/A
 * Summary: Controls the servo for the claw. Jetson can communicate with this over serial.
 */

#include "packet.hpp"

#include <ESP32Servo.h>

/** BEGIN CLAW CONFIG - FEEL FREE TO MODIFY THIS AS NEEDED **/
static const int PINOUT_SERVO = 16;         // GPIO pin for the servo PWM output
static const int BAUD_RATE = 9600;          // Please set this to the desired rate in bits/sec (set to 115200bps in prod)

// lower number = moer open - may want to tweak this if claw design changes
static const int FULL_OPEN_US = 825;        // for PWM when claw is open
static const int FULL_CLOSE_US = 1700;      // for PWM when claw is closed
static const int CLAW_PERIOD = 50;          // period in Hz

static const int RESPONSE_DELAY_MS = 750;   // delay before a response is sent when receiving an incoming command (in ms)
/** END CLAW CONFIG - YOU SHOULDN'T NEED TO MODIFY ANYTHING PAST HERE **/

static Servo claw;

void processCommand(String command);
void setClawPosition(float position);

void setup() {

    // For communication between self and jetson
    //Packet::begin(9600, false);
    Serial.begin(BAUD_RATE);

    // Set up servo for claw
    claw.setPeriodHertz(CLAW_PERIOD);
    claw.attach(PINOUT_SERVO, FULL_OPEN_US, FULL_CLOSE_US);

    // Keep closed on startup/reboot of ESP32
    // I made it closed by default in case it reboots unexpectedly while holding a payload, it will clamp back down
    claw.writeMicroseconds(FULL_CLOSE_US);

}

void loop() {

    /* basically we just keep on trying to read in incoming packets */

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

/**
 * When a packet is received, the contents are passed to this function
 */
void processCommand(String command) {
    // Check for the command contained in the packet and send a response
    PacketOut pktOut;   // this is so we can send a response back to the Jetson over serial
    if(command.equals("open")) {                        // open cmd
        // Open the claw and send response
        claw.writeMicroseconds(FULL_OPEN_US);

        // give claw time to move before sending response
        delay(RESPONSE_DELAY_MS);

        pktOut.setPayload("claw_opened");
        pktOut.sendPacket();
    } else if(command.equals("close")) {                // close cmd
        // Close the claw and send response
        claw.writeMicroseconds(FULL_CLOSE_US);

        delay(RESPONSE_DELAY_MS);

        pktOut.setPayload("claw_closed");
        pktOut.sendPacket();
    } else if(command.startsWith("set_position")) {     // custom claw position cmd
        // Set the claw to a custom position (0-100) (higher vals mean more closed)
        float val = command.substring(command.indexOf(' ')).toFloat();

        setClawPosition(val);
        delay(RESPONSE_DELAY_MS);

        // format response msg: claw_position <position_val>
        String res = "claw_position ";
        res.concat(String(val));

        pktOut.setPayload(res.c_str());
        pktOut.sendPacket();
    } else {
        pktOut.setPayload("invalid_command");
        pktOut.sendPacket();
    }
}

/**
 * Used by the custom claw position command to set a position between 0 and 100
 * Note: 0 is completely open and 100 is completely closed
 */
void setClawPosition(float position) {
    int val = FULL_OPEN_US + (position / 100.0f * (FULL_CLOSE_US - FULL_OPEN_US));
    claw.writeMicroseconds(val);
}
