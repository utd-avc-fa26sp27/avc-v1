/**
 * Copyright (c) 2026 Raytheon
 * Author: Hudson Green
 * Contributors: N/A
 * Summary: A basic packet for sending data over serial
 */

#include "packet.hpp"

/**
 * Called when packet parsing fails or packet is otherwise invalid
 */
void onInvalidPacket() {
	Serial.println("NAK");
}

/**
 * Will consume until it finds a preamble, and then consume that preamble
 */
bool consumeThruPreamble() {
	uint8_t currByte = 0;
	// Ensure there are at least 2 bytes, which is the size of our preamble
	while(Serial.available() >= 2) {
		// Keep consuming while its not the first part of the preamble
		currByte = Serial.read();
		if(currByte == PREAMBLE_PART1) {
			// Match for part 1: consume next byte and check if part 2
			currByte = Serial.read();
			if(currByte == PREAMBLE_PART2) {
				return true;
			}
			// Wasn't part 2, loop as normal
		}
	}
	Serial.println("Warning: Couldn't locate preamble");
	return false;
}

/**
 * Reads the next available packet and places its data in pkt
 * @param pkt the packet we want to put data into
 * @return `true` if packet successfully read, `false` if not
 */
bool readPacket(Packet &pkt) {

	if(Serial.available() < sizeof(PacketHeader))
		return false;

	// Search for preamble & consume it
	if(!consumeThruPreamble())
		return false;

	// We have a valid preamble at this point: Load in rest of packet header
	// (using offsets in a struct is probably dangerous, but it should work for now)
	Serial.readBytes(
		reinterpret_cast<char*>(&pkt.header) + sizeof(pkt.header.preamble), 
		sizeof(PacketHeader) - sizeof(pkt.header.preamble)
	);

	/* Validate header */

	// Check if payload size is invalid
	if(pkt.header.payloadSize > MAX_PAYLOAD_BYTES) {
		onInvalidPacket();
		return false;
	}

	// Load in packet body
	Serial.readBytes(pkt.payload, pkt.header.payloadSize);

	// TODO: Validate checksum

	
	// Ack sequence number back
	Serial.printf("ACK%u\n", pkt.header.sequence);

	return true;

}

void printPacket(Packet pkt) {
	Serial.println("=========RECEIVE PACKET=========");
	Serial.printf("Preamble:              0x%02X 0x%02X\n", pkt.header.preamble[0], pkt.header.preamble[1]);
	Serial.printf("Payload size: %18u\n", (unsigned int)pkt.header.payloadSize);
	Serial.printf("Sequence:     %18u\n", (unsigned int)pkt.header.sequence);
	Serial.printf("CRC:          %18u\n", (unsigned int)pkt.header.crc);
	Serial.printf("------------Payload-------------");
	for(int i = 0; i < pkt.header.payloadSize; ++i) {
		if(i % 32 == 0) Serial.println();
		Serial.printf("%c", (char)pkt.payload[i]);
	}
	Serial.println("\n===========END PACKET===========\n");
}
