/**
 * Copyright (c) 2026 Raytheon
 * Author: Hudson Green https://linkedin.com/in/hkgr/
 * Contributors: N/A
 * Summary: A basic packet for sending/receiving data over serial. See packet.cpp to 
 *          see how each function is implemented.
 */

#ifndef PACKET_HPP
#define PACKET_HPP

#include <Arduino.h>

static constexpr uint8_t PREAMBLE_PART1 = 0xAA;
static constexpr uint8_t PREAMBLE_PART2 = 0xAB;

enum class PacketReadStatus {
    SUCCESS,
    ERROR_BUFFER_MIN_NOT_MET,
    ERROR_NO_PREAMBLE_IN_BUFFER,
    ERROR_INVALID_PAYLOAD_SIZE,
    ERROR_CHECKSUM_MISMATCH
};

// Warning to future devs: don't forget about struct padding if you modify this header
#pragma pack(push, 1)
struct PacketHeader {
    // Leave as array to make it endian-agnostic (although packets should be little-endian like the esp32)
    const uint8_t preamble[2] = { PREAMBLE_PART1, PREAMBLE_PART2 };     	// 1010 1010 1010 1011
    uint16_t payloadSize = 0;
	uint16_t sequence = 0;  // not implemented
    uint16_t checksum = 0;
};
#pragma pack(pop)
static_assert(sizeof(PacketHeader) == 8, "Packet header must be 8 bytes - ensure there is no struct padding by compiler");

static constexpr size_t MAX_PAYLOAD_BYTES = 128 - sizeof(PacketHeader);

class Packet {
protected:
    //inline static uint16_t s_currSequenceNo = 0;
    //inline static bool s_isMaster = false;
    PacketHeader m_header;
    uint8_t m_payload[MAX_PAYLOAD_BYTES] = {0};
public:
    //static bool begin(unsigned long baud, bool isMaster = false);
    
    bool validateChecksum();
    virtual void printPacket(HardwareSerial &serialOut);

    uint8_t *getPayload();
    const char *getPayloadString();
    size_t getPayloadSize();
};

// For reading in packets
class PacketIn : public Packet {
public:
    PacketReadStatus readPacket();
};

// For outputting a packet
class PacketOut : public Packet {
public:
    bool sendPacket(uint16_t sequenceNo = 0);

    void setPayload(const uint8_t *payload, uint16_t size);
    void setPayload(const char *str);
};

#endif
