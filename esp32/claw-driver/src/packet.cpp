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

Packet::Packet() {

}

/**
 * Reads the next available packet and places its data in pkt
 * @param pkt the packet we want to put data into
 * @return `true` if packet successfully read, `false` if not
 */
bool Packet::readPacket() {

	if(Serial.available() < sizeof(PacketHeader))
		return false;

	// Search for preamble & consume it
	if(!consumeThruPreamble())
		return false;

	// We have a valid preamble at this point: Load in rest of packet header
	// (using offsets in a struct is probably dangerous, but it should work for now)
	Serial.readBytes(
		reinterpret_cast<char*>(&this->m_header) + sizeof(this->m_header.preamble), 
		sizeof(PacketHeader) - sizeof(this->m_header.preamble)
	);

	/* Validate header */

	// Check if payload size is invalid
	if(this->m_header.payloadSize > MAX_PAYLOAD_BYTES) {
		onInvalidPacket();
		return false;
	}

	// Load in packet body
	Serial.readBytes(this->m_payload, this->m_header.payloadSize);

	// TODO: Validate checksum

	
	// Ack sequence number back
	Serial.printf("ACK%u\n", this->m_header.sequence);

	return true;

}

bool Packet::sendPacket() {

	uint16_t packetSize = sizeof(PacketHeader) + sizeof(uint8_t) * this->m_header.payloadSize;

	if(Serial.availableForWrite() < packetSize) {
		return false;
	}

	// Write header
	Serial.write(reinterpret_cast<char*>(&this->m_header), sizeof(PacketHeader));

	// Write body
	Serial.write(this->m_payload, this->m_header.payloadSize);

	// Increment sequence number
	//currSequenceNo += this->m_header.payloadSize;

	return true;

}

void Packet::printPacket() {
	Serial.println("=========RECEIVE PACKET=========");
	Serial.printf("Preamble:              0x%02X 0x%02X\n", this->m_header.preamble[0], this->m_header.preamble[1]);
	Serial.printf("Payload size: %18u\n", (unsigned int)this->m_header.payloadSize);
	Serial.printf("Sequence:     %18u\n", (unsigned int)this->m_header.sequence);
	Serial.printf("CRC:          %18u\n", (unsigned int)this->m_header.crc);
	Serial.printf("------------Payload-------------");
	for(int i = 0; i < this->m_header.payloadSize; ++i) {
		if(i % 32 == 0) Serial.println();
		Serial.printf("%c", (char)this->m_payload[i]);
	}
	Serial.println("\n===========END PACKET===========\n");
}

void Packet::setPayload(uint8_t *payload, uint16_t size) {
	for(size_t i = 0; i < size; ++i) {
		this->m_payload[i] = payload[i];
	}
	this->m_header.payloadSize = constrain(size, 0, MAX_PAYLOAD_BYTES);
}

void Packet::setPayload(const char* str) {
	this->setPayload(reinterpret_cast<uint8_t *>(&str), strlen(str));
	Serial.printf("Debug: packet body: %s", getPayloadString());
}

uint8_t *Packet::getPayload() {
	return this->m_payload;
}

const char *Packet::getPayloadString() {
	return reinterpret_cast<const char *>(this->getPayload());
}

uint16_t Packet::getPayloadSize() {
	return this->m_header.payloadSize;
}
