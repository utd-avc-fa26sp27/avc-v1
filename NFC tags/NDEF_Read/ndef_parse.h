#pragma once

// NDEF parsing for NTAG215 tags: extracts the NDEF message from the
// TLV area of tag memory and decodes NFC Forum Text (UTF-8) records.
//
// Kept separate from NDEF_Read.ino so it can be unit tested on a
// computer (see test/test_ndef). The test supplies stand-ins for
// String and Serial before including this file.

#ifdef ARDUINO
#include <Arduino.h>
#endif

#include <stdint.h>
#include <string.h>

#ifndef NTAG215_MEMORY_SIZE
#define NTAG215_MEMORY_SIZE 504
#endif

// -----------------------------------------------------
// EXTRACT NDEF MESSAGE FROM TLV
// -----------------------------------------------------

bool extractNDEF(
  uint8_t *memory,
  uint8_t *ndef,
  uint16_t &ndefLength
) {

  uint16_t i = 0;

  while (i < NTAG215_MEMORY_SIZE) {

    uint8_t tlvType = memory[i++];

    // Null TLV
    if (tlvType == 0x00) {
      continue;
    }

    // Terminator TLV
    if (tlvType == 0xFE) {
      break;
    }

    // NDEF Message TLV
    if (tlvType == 0x03) {

      if (i >= NTAG215_MEMORY_SIZE) {
        return false;
      }

      uint16_t length = memory[i++];

      // Extended length format
      if (length == 0xFF) {

        if (i + 1 >= NTAG215_MEMORY_SIZE) {
          return false;
        }

        length =
          ((uint16_t)memory[i] << 8) |
          memory[i + 1];

        i += 2;
      }

      if (length == 0 ||
          length > NTAG215_MEMORY_SIZE - i) {
        return false;
      }

      memcpy(
        ndef,
        memory + i,
        length
      );

      ndefLength = length;

      return true;
    }

    // Skip other TLVs
    if (i >= NTAG215_MEMORY_SIZE) {
      return false;
    }

    uint16_t length = memory[i++];

    if (length == 0xFF) {

      if (i + 1 >= NTAG215_MEMORY_SIZE) {
        return false;
      }

      length =
        ((uint16_t)memory[i] << 8) |
        memory[i + 1];

      i += 2;
    }

    if (length > NTAG215_MEMORY_SIZE - i) {
      return false;
    }

    i += length;
  }

  return false;
}

// -----------------------------------------------------
// PARSE NDEF TEXT RTD RECORDS
// -----------------------------------------------------

bool parseNDEF(
  uint8_t *ndef,
  uint16_t ndefLength,
  String &textOutput
) {

  uint16_t pos = 0;

  bool foundText = false;

  while (pos < ndefLength) {

    // Need at least the header and type length bytes
    if (pos + 2 > ndefLength) {
      return foundText;
    }

    uint8_t header = ndef[pos++];

    bool shortRecord = header & 0x10;
    bool hasID = header & 0x08;

    uint8_t typeLength = ndef[pos++];

    uint32_t payloadLength;

    // Read payload length
    if (shortRecord) {

      if (pos >= ndefLength) {
        return false;
      }

      payloadLength = ndef[pos++];

    } else {

      if (pos + 4 > ndefLength) {
        return false;
      }

      payloadLength =
        ((uint32_t)ndef[pos] << 24) |
        ((uint32_t)ndef[pos + 1] << 16) |
        ((uint32_t)ndef[pos + 2] << 8) |
        ndef[pos + 3];

      pos += 4;
    }

    uint8_t idLength = 0;

    if (hasID) {

      if (pos >= ndefLength) {
        return false;
      }

      idLength = ndef[pos++];
    }

    if (typeLength > ndefLength - pos) {
      return false;
    }

    uint8_t *type = ndef + pos;

    pos += typeLength;

    if (idLength > ndefLength - pos) {
      return false;
    }

    pos += idLength;

    if (payloadLength > ndefLength - pos) {
      return false;
    }

    uint8_t *payload = ndef + pos;

    // NFC Forum Text RTD has record type "T"
    if (typeLength == 1 && type[0] == 'T') {

      if (payloadLength >= 1) {

        uint8_t status = payload[0];

        bool utf16 = status & 0x80;

        uint8_t languageLength = status & 0x3F;

        if (languageLength + 1 <= payloadLength) {

          if (!utf16) {

            uint16_t textLength =
              payloadLength - 1 - languageLength;

            Serial.print("NDEF Text: ");

            Serial.write(
              payload + 1 + languageLength,
              textLength
            );

            Serial.println();

            // Store decoded UTF-8 text
            textOutput = "";

            for (uint16_t j = 0;
                 j < textLength;
                 j++) {

              textOutput +=
                (char)payload[1 + languageLength + j];
            }

            foundText = true;

          } else {

            Serial.println(
              "UTF-16 Text RTD encountered; "
              "UTF-8 parser skipped it."
            );
          }
        }
      }
    }

    pos += payloadLength;

    // ME = Message End
    if (header & 0x40) {
      break;
    }
  }

  return foundText;
}
