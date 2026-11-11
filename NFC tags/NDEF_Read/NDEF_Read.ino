#include <Adafruit_PN532.h>

// ---------------- UART CONFIGURATION ----------------

#define PN532_RX 16
#define PN532_TX 17

HardwareSerial pn532Serial(2);
Adafruit_PN532 nfc(pn532Serial);

// ---------------- TAG CONFIGURATION ----------------

#define NTAG215_MEMORY_SIZE 504

uint8_t memoryData[NTAG215_MEMORY_SIZE];

#include "ndef_parse.h"

// -----------------------------------------------------
// READ NTAG215 USER MEMORY
// -----------------------------------------------------

bool readTagMemory(uint8_t *memory) {

  uint8_t pageData[4];

  for (uint16_t offset = 0;
       offset < NTAG215_MEMORY_SIZE;
       offset += 4) {

    // ntag2xx_ReadPage() returns one page (4 bytes) per call
    uint8_t page = 4 + (offset / 4);

    if (!nfc.ntag2xx_ReadPage(page, pageData)) {
      Serial.println("Memory read failed!");
      return false;
    }

    memcpy(
      memory + offset,
      pageData,
      4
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
