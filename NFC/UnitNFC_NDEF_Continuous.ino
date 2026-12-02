// M5Stack Unit NFC (U216) on ESP32 - continuously read NDEF text/URL from NTAG/Ultralight tags
// Serial: 115200 baud
// Wiring: SDA=GPIO27, SCL=GPIO22, 5V, GND

#include <Arduino.h>
#include <M5Unified.h>
#include <M5UnitUnified.h>
#include <M5UnitUnifiedNFC.h>
#include <M5Utility.h>
#include <Wire.h>
#include <string>

using namespace m5::nfc;        // common NFC types
using namespace m5::nfc::a;     // NFC-A (ISO 14443-3A)
using namespace m5::nfc::ndef;  // NDEF (TLV, Record, TNF)

constexpr int PIN_SDA = 27;
constexpr int PIN_SCL = 22;
constexpr uint32_t I2C_FREQ = 350000;        // ST25R3916 needs fast I2C
constexpr uint32_t READ_INTERVAL_MS = 500;   // how often to re-read while the tag stays on

namespace {
m5::unit::UnitUnified Units;
m5::unit::UnitNFC unit{};
m5::nfc::NFCLayerA nfc_a{unit};
bool nfc_ready = false;
}  // namespace

void readNdef()
{
    bool valid{};
    if (!nfc_a.ndefIsValidFormat(valid)) {
        Serial.println("  Failed to check NDEF format");
        return;
    }
    if (!valid) {
        Serial.println("  Tag is not NDEF formatted (no message on it)");
        return;
    }

    TLV msg;
    if (!nfc_a.ndefRead(msg)) {
        Serial.println("  Failed to read NDEF message");
        return;
    }
    if (!msg.isMessageTLV()) {
        Serial.println("  No NDEF message on tag");
        return;
    }

    int n = 0;
    for (auto&& r : msg.records()) {
        ++n;
        if (r.tnf() == TNF::Wellknown) {
            std::string s = r.payloadAsString();
            if (strcmp(r.type(), "T") == 0) {
                Serial.printf("  [%d] TEXT: %s\n", n, s.c_str());
            } else if (strcmp(r.type(), "U") == 0) {
                Serial.printf("  [%d] URL:  %s\n", n, s.c_str());
            } else {
                Serial.printf("  [%d] Type %s: %s\n", n, r.type(), s.c_str());
            }
        } else {
            Serial.printf("  [%d] Other record: TNF=%u type=%s size=%u\n",
                          n, (unsigned)r.tnf(), r.type(), (unsigned)r.payloadSize());
        }
    }
    if (n == 0) Serial.println("  NDEF message is empty");
}

void setup()
{
    Serial.begin(115200);
    delay(1500);
    Serial.println("\n=== Unit NFC NDEF reader ===");

    Wire.begin(PIN_SDA, PIN_SCL, I2C_FREQ);
    nfc_ready = Units.add(unit, Wire) && Units.begin();
    Serial.println(nfc_ready ? "Ready. Tap a tag..." : "Unit NFC init FAILED - check wiring");
}

void loop()
{
    if (!nfc_ready) { delay(1000); return; }
    Units.update();

    PICC picc{};
    if (!nfc_a.detect(picc)) return;  // no tag in the field yet

    if (!(nfc_a.identify(picc) && nfc_a.reactivate(picc))) {
        Serial.println("Tag seen but not identified - hold it flat and still");
        nfc_a.deactivate();
        return;
    }

    Serial.printf("Tag UID:%s  Type:%s\n", picc.uidAsString().c_str(), picc.typeAsString().c_str());
    if (!picc.supportsNDEF()) {
        Serial.println("  This tag type does not support NDEF");
        nfc_a.deactivate();
        return;
    }

    // Keep reading the same tag for as long as it stays next to the reader
    do {
        readNdef();
        delay(READ_INTERVAL_MS);
        Units.update();
    } while (nfc_a.reactivate(picc));  // fails once the tag leaves the field

    nfc_a.deactivate();
    Serial.println("Tag removed. Waiting for a tag...");
}
