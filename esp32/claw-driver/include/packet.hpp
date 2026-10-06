/**
 * Copyright (c) 2026 Raytheon
 * Author: Hudson Green
 * Contributors: N/A
 * Summary: A basic packet for sending data over serial
 */

#ifndef PACKET_HPP
#define PACKET_HPP

#include <Arduino.h>

#define MAX_PAYLOAD_BYTES 256
#define PREAMBLE_PART1 (uint8_t)0xAA
#define PREAMBLE_PART2 (uint8_t)0xAB

// Warning to future devs: don't forget about struct padding if you modify this header
#pragma pack(push, 1)
struct PacketHeader {
    // Leave as array to make it endian-agnostic (although packets should be little-endian like the esp32)
    const uint8_t preamble[2] = { PREAMBLE_PART1, PREAMBLE_PART2 };     	// 1010 1010 1010 1011
    uint16_t payloadSize;
	uint16_t sequence;
    uint16_t crc;
};
#pragma pack(pop)
static_assert(sizeof(PacketHeader) == 8, "Packet header must be 8 bytes - ensure there is no struct padding by compiler");

class Packet {

private:
    PacketHeader m_header;
    uint8_t m_payload[MAX_PAYLOAD_BYTES] = {0};
public:
    Packet();

    bool readPacket();
    bool sendPacket();
    void printPacket();

    void setPayload(const uint8_t payload[MAX_PAYLOAD_BYTES], uint16_t size);
    void setPayload(const char* str);

    uint8_t *getPayload();
    const char *getPayloadString();
    uint16_t getPayloadSize();

};

#endif
