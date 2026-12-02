#include <Adafruit_PN532.h>

// ---------------- UART CONFIGURATION ----------------

#define PN532_RX 16
#define PN532_TX 17

HardwareSerial pn532Serial(2);
Adafruit_PN532 nfc(pn532Serial);

// ---------------- TAG CONFIGURATION ----------------

#define NTAG215_MEMORY_SIZE 504

uint8_t memoryData[NTAG215_MEMORY_SIZE];

// -----------------------------------------------------
// READ NTAG215 USER MEMORY
// -----------------------------------------------------

bool readTagMemory(uint8_t *memory) {

  uint8_t pageData[16];

  for (uint16_t offset = 0;
       offset < NTAG215_MEMORY_SIZE;
       offset += 16) {

    // Each read retrieves 4 pages (16 bytes)
    uint8_t page = 4 + (offset / 4);

    if (!nfc.ntag2xx_ReadPage(page, pageData)) {
      Serial.println("Memory read failed!");
      return false;
    }

    uint16_t bytesToCopy =
      NTAG215_MEMORY_SIZE - offset;

    if (bytesToCopy > 16) {
      bytesToCopy = 16;
    }

    memcpy(
      memory + offset,
      pageData,
      bytesToCopy
    );
  }

  return true;
}

// -----------------------------------------------------
// IDENTIFY NTAG215-COMPATIBLE TAG
// -----------------------------------------------------

bool identifyNTAG215() {

  uint8_t cc[16];

  // Page 3 contains the Capability Container
  if (!nfc.ntag2xx_ReadPage(3, cc)) {
    return false;
  }

  Serial.print("Capability Container: ");

  for (int i = 0; i < 4; i++) {
    Serial.printf("%02X ", cc[i]);
  }

  Serial.println();

  if (cc[0] == 0xE1 &&
      cc[1] == 0x10 &&
      cc[2] == 0x3E) {

    Serial.println("Technology: NFC Forum Type 2 Tag");
    Serial.println("Tag model: NTAG215-compatible");

    return true;
  }

  Serial.println("Not an initialized NTAG215-format tag.");

  return false;
}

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

// -----------------------------------------------------
// SETUP
// -----------------------------------------------------

void setup() {

  Serial.begin(115200);

  pn532Serial.begin(
    115200,
    SERIAL_8N1,
    PN532_RX,
    PN532_TX
  );

  Serial.println("Starting PN532...");

  nfc.begin();

  uint32_t version = nfc.getFirmwareVersion();

  if (!version) {

    Serial.println("PN532 not detected!");

    while (true) {
      delay(1000);
    }
  }

  Serial.print("Found PN532, firmware: ");
  Serial.println((version >> 16) & 0xFF, HEX);

  nfc.SAMConfig();

  Serial.println("Ready. Place a compatible tag near the antenna.");
}

// -----------------------------------------------------
// MAIN LOOP
// -----------------------------------------------------

void loop() {

  uint8_t uid[7];
  uint8_t uidLength;

  bool found = nfc.readPassiveTargetID(
    PN532_MIFARE_ISO14443A,
    uid,
    &uidLength,
    1000
  );

  if (!found) {
    return;
  }

  Serial.println("\n---------------------------");
  Serial.println("NFC TAG DETECTED");
  Serial.println("---------------------------");

  // Display UID
  Serial.print("UID: ");

  for (uint8_t i = 0; i < uidLength; i++) {
    Serial.printf("%02X ", uid[i]);
  }

  Serial.println();

  Serial.println("RF technology: ISO14443-A");

  // Verify tag format
  if (!identifyNTAG215()) {

    Serial.println("Tag rejected.");

    delay(1500);
    return;
  }

  // Read tag memory
  Serial.println("\nReading tag memory...");

  if (!readTagMemory(memoryData)) {

    Serial.println("Unable to read tag.");

    delay(1500);
    return;
  }

  // Extract NDEF message
  uint8_t ndefData[NTAG215_MEMORY_SIZE];

  uint16_t ndefLength = 0;

  if (!extractNDEF(
        memoryData,
        ndefData,
        ndefLength)) {

    Serial.println("No valid NDEF message found.");

    delay(1500);
    return;
  }

  Serial.print("NDEF message length: ");
  Serial.println(ndefLength);

  // Parse NDEF Text RTD
  String tagText = "";

  if (!parseNDEF(
        ndefData,
        ndefLength,
        tagText)) {

    Serial.println("No supported UTF-8 Text RTD found.");

    delay(1500);
    return;
  }

  // Display all decoded text
  Serial.println("\n---------------------------");
  Serial.println("NDEF CONTENT:");
  Serial.println(tagText);
  Serial.println("---------------------------");

  delay(1500);
}
