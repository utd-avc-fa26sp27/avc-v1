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
		Serial.printf("p%02H ", currByte);
		if(currByte == PREAMBLE_PART1) {
			// Match for part 1: consume next byte and check if part 2
			currByte = Serial.read();
			Serial.printf("l%02H\n", currByte);
			if(currByte == PREAMBLE_PART2) {
				return true;
			}
			// Wasn't part 2, loop as normal
		}
	}
	Serial.println("Warning: Couldn't locate preamble");
	return false;
}

uint8_t calculateChecksum(const uint8_t *data, size_t size) {
	uint8_t checksum = 0;

	for(size_t i = 0; i < size; ++i) {
		checksum += data[i];
	}

	return ~checksum;
}

/**
 * NOTE: You may not use Serial if you use this packet system
 */
/*bool Packet::begin(unsigned long baud, bool isMaster) {
	Serial.begin(baud);
	//Packet::s_currSequenceNo = 0;
	//Packet::s_isMaster = isMaster;

	// Are we initiating the handshake or not
	Packet ping;
	Packet pong;
	if(isMaster) {
		// Send 1st part of handshake
		ping.setPayload("PING");
		ping.sendPacket();
		// Await response packet
		while(!pong.readPacket());
		return String(pong.getPayloadString()).equals("PONG");
	} else {
		// Await for initial ping
		while(!ping.readPacket());
		if(String(ping.getPayloadString()).equals("PING")) {
			pong.setPayload("PONG");
			pong.sendPacket();
		} else return false;
	}
	return true;
}*/

/**
 * Reads the next available packet and places its data in pkt
 * @param pkt the packet we want to put data into
 * @return `true` if packet successfully read, `false` if not
 */
bool Packet::readPacket() {

	// Guard: Ensure there exists enough bytes for a packet header
	if(Serial.available() < sizeof(PacketHeader))
		return false;
	// Guard: Search for preamble & consume it
	if(!consumeThruPreamble())
		return false;

	// We have a valid preamble at this point: Load in rest of packet header
	// (using offsets in a struct is probably dangerous, but it should work for now)
	Serial.readBytes(
		reinterpret_cast<char*>(&this->m_header) + sizeof(this->m_header.preamble), 
		sizeof(PacketHeader) - sizeof(this->m_header.preamble)
	);

	/* Validate header */

	// Guard: Check if payload size is invalid
	if(this->m_header.payloadSize > MAX_PAYLOAD_BYTES) {
		onInvalidPacket();
		return false;
	}

	// Load in packet body
	Serial.readBytes(this->m_payload, this->m_header.payloadSize);
	
	// Ack sequence number back
	//Serial.printf("ACK%u\n", this->m_header.sequence);
	
	//this->printPacket();

	return this->validateChecksum();

}

bool Packet::sendPacket() {

	uint16_t packetSize = sizeof(PacketHeader) + sizeof(uint8_t) * this->m_header.payloadSize;

	if(Serial.availableForWrite() < packetSize) {
		return false;
	}

	// Calculate checksum of payload only
	this->m_header.checksum = calculateChecksum(this->getPayload(), this->getPayloadSize());

	// Write header
	Serial.write(reinterpret_cast<char*>(&this->m_header), sizeof(PacketHeader));

	// Write body
	Serial.write(this->m_payload, this->getPayloadSize());

	// Increment sequence number
	//currSeqNo += this->getPayloadSize();

	return true;

}

bool Packet::validateChecksum() {
	uint8_t checksum = this->m_header.checksum;
	for(size_t i = 0; i < this->getPayloadSize(); ++i) {
		checksum += this->getPayload()[i];
	}
	return checksum == 0xFF;
}

void Packet::printPacket() {
	Serial.println("=============PACKET=============");
	Serial.printf("Preamble:              0x%02X 0x%02X\n", this->m_header.preamble[0], this->m_header.preamble[1]);
	Serial.printf("Payload size: %18u\n", (unsigned int)this->m_header.payloadSize);
	Serial.printf("Sequence:     %18u\n", (unsigned int)this->m_header.sequence);
	Serial.printf("Checksum:     %04X\n", (unsigned int)this->m_header.checksum);
	Serial.printf("------------Payload-------------");
	for(int i = 0; i < this->m_header.payloadSize; ++i) {
		if(i % 32 == 0) Serial.println();
		Serial.printf("%c", (char)this->m_payload[i]);
	}
	Serial.println("\n===========END PACKET===========\n");
}

void Packet::setPayload(const uint8_t *payload, uint16_t size) {
	for(size_t i = 0; i < size; ++i) {
		this->m_payload[i] = payload[i];
	}
	this->m_header.checksum = calculateChecksum(payload, size);
	this->m_header.payloadSize = constrain(size, 0, MAX_PAYLOAD_BYTES);
}

void Packet::setPayload(const char* str) {
	this->setPayload(reinterpret_cast<const uint8_t *>(str), strlen(str) + 1);
}

uint8_t *Packet::getPayload() {
	return this->m_payload;
}

const char *Packet::getPayloadString() {
	return reinterpret_cast<char *>(this->getPayload());
}

size_t Packet::getPayloadSize() {
	return this->m_header.payloadSize;
}
