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
/*bool consumeThruPreamble() {
	if(Serial.available() < 2) return false;
	uint8_t currByte = 0;
	// Ensure there are at least 2 bytes, which is the size of our preamble
	while(Serial.available() > 0) {
		// Keep consuming while its not the first part of the preamble
		currByte = Serial.read();
		Serial.printf("p%02x ", currByte);
		if(currByte == PREAMBLE_PART1) {
			// Match for part 1: consume next byte and check if part 2
			currByte = Serial.read();
			Serial.printf("l%02x\n", currByte);
			if(currByte == PREAMBLE_PART2) {
				return true;
			}
			// Wasn't part 2, loop as normal
		}
	}
	Serial.println("Warning: Couldn't locate preamble");
	return false;
}*/
// Redesign as state machine
enum class PreambleState {
	STATE_SEARCH_AA,
	STATE_SEARCH_AB,
	STATE_COMPLETE
};
bool consumeThruPreamble() {
	// Start off searching for 0xAA
	PreambleState state = PreambleState::STATE_SEARCH_AA;

	// loop until we consumed 0xAAAB
	while(state != PreambleState::STATE_COMPLETE) {
		// Recall: Serial.read() is non-blocking; returns -1 if empty
		//uint8_t byte = Serial.read();
		uint8_t byte;
		Serial.readBytes(&byte, 1);
		switch(state) {
		case PreambleState::STATE_SEARCH_AA:
			// Search for 0xAA
			if(byte == 0xAA)
				state = PreambleState::STATE_SEARCH_AB;
			break;
		case PreambleState::STATE_SEARCH_AB:
			// Search for 0xAB, otherwise, go back to initial state
			if(byte == 0xAB)
				state = PreambleState::STATE_COMPLETE;
			else
				state = PreambleState::STATE_SEARCH_AA;
			break;
		}
	}
	if(state == PreambleState::STATE_COMPLETE)
		return true;
	return false;
}

/**
 * Sums up all bits and inverts them 
 * (might want to replace with better error checking)
 * @param data the data we want to generate a checksum for
 * @param size the size of the data in bytes
 * @return the checksum
 */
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
PacketReadStatus Packet::readPacket() {

	// Guard: Ensure there exists enough bytes for a packet header
	if(Serial.available() < sizeof(PacketHeader))
		return PacketReadStatus::ERROR_BUFFER_MIN_NOT_MET;
	// Guard: Search for preamble & consume it
	if(!consumeThruPreamble())
		return PacketReadStatus::ERROR_NO_PREAMBLE_IN_BUFFER;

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
		return PacketReadStatus::ERROR_INVALID_PAYLOAD_SIZE;
	}

	// Load in packet body
	Serial.readBytes(this->m_payload, this->m_header.payloadSize);
	
	// Ack sequence number back
	//Serial.printf("ACK%u\n", this->m_header.sequence);
	
	//this->printPacket();

	if(this->validateChecksum()) {
		return PacketReadStatus::SUCCESS;
	} else {
		return PacketReadStatus::ERROR_CHECKSUM_MISMATCH;
	}

	//return this->validateChecksum();

}

/**
 * Sends the packet over serial
 * @param sequenceNo The sequence number to assign to the packet
 */
bool Packet::sendPacket(uint16_t sequenceNo) {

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

/**
 * Prints the packet to specified serial device
 * @param serialOut the serial device to output to
 */
void Packet::printPacket(HardwareSerial &serialOut) {
	serialOut.println("=============PACKET=============");
	serialOut.printf("Preamble:                 0x%04X\n", static_cast<uint16_t>(this->m_header.preamble[0]) << 8 | this->m_header.preamble[1]);
	serialOut.printf("Payload size: %18u\n", (unsigned int)this->m_header.payloadSize);
	serialOut.printf("Sequence:     %18u\n", (unsigned int)this->m_header.sequence);
	serialOut.printf("Checksum:                 0x%04X\n", (unsigned int)this->m_header.checksum);
	serialOut.printf("------------Payload-------------");
	for(int i = 0; i < this->m_header.payloadSize; ++i) {
		if(i % 32 == 0) serialOut.println();
		serialOut.printf("%c", (char)this->m_payload[i]);
	}
	serialOut.println("\n===========END PACKET===========\n");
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
