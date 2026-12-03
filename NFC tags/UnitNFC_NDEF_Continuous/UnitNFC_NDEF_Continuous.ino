// M5Stack Unit NFC (U216) on ESP32 - detect a tag, identify its NFC Forum type (2/4/5), read NDEF text/URL
// Each tag is reported once; nothing repeats until it leaves the field and a tag is presented again.
// Serial: 115200 baud
// Wiring: SDA=GPIO27, SCL=GPIO22, 5V, GND
//
// The ST25R3916 polls one radio technology at a time, so each pass checks:
//   NFC-A (ISO 14443A)  -> NFC Forum Type 2 (NTAG/Ultralight) and Type 4 (ISO-DEP, e.g. DESFire)
//   NFC-V (ISO 15693)   -> NFC Forum Type 5 (ICODE SLIX, ST25DV, ...)

#include <Arduino.h>
#include <M5Unified.h>
#include <M5UnitUnified.h>
#include <M5UnitUnifiedNFC.h>
#include <M5Utility.h>
#include <Wire.h>
#include <string>

#include "nfc_logic.h"  // shared, unit-tested logic (NFC tags/common/)

using namespace m5::nfc;        // common NFC types (NFC, NFCForumTag, layers)
using namespace m5::nfc::ndef;  // NDEF (TLV, Record, TNF)

constexpr int PIN_SDA = 27;
constexpr int PIN_SCL = 22;
constexpr uint32_t I2C_FREQ = 350000;        // ST25R3916 needs fast I2C
constexpr uint32_t PRESENCE_CHECK_MS = 100;  // how often to check the tag is still there
constexpr int REMOVE_AFTER_MISSES = 3;       // consecutive misses before the tag counts as gone
                                             // (ignores brief dropouts from vibration/movement)

namespace {
m5::unit::UnitUnified Units;
m5::unit::UnitNFC unit{};
m5::nfc::NFCLayerA nfc_a{unit};  // Type 2 / Type 4
m5::nfc::NFCLayerV nfc_v{unit};  // Type 5
bool nfc_ready = false;
}  // namespace

// Switch the reader's radio to NFC-A or NFC-V (skipped if already there)
bool useMode(NFC mode)
{
    if (unit.isNFCMode(mode)) return true;
    return unit.configureNFCMode(mode);
}

// Works with either layer (NFCLayerA or NFCLayerV): both expose the same NDEF calls
template <class Layer> void readNdef(Layer& nfc)
{
    bool valid{};
    if (!nfc.ndefIsValidFormat(valid)) {
        Serial.println("  Failed to check NDEF format");
        return;
    }
    if (!valid) {
        Serial.println("  Tag is not NDEF formatted (no message on it)");
        return;
    }

    TLV msg;
    if (!nfc.ndefRead(msg)) {
        Serial.println("  Failed to read NDEF message");
        return;
    }
    if (!msg.isMessageTLV()) {
        Serial.println("  No NDEF message on tag");
        return;
    }

    int n = 0;
    for (auto&& r : msg.records()) {
        Serial.printf("  [%d] %s\n", ++n, nfclogic::describeRecord(r).c_str());
    }
    if (n == 0) Serial.println("  NDEF message is empty");
}

// Stay silent while the same tag remains in range; only watch for it leaving
template <class Layer, class Picc> void waitForRemoval(Layer& nfc, const Picc& picc)
{
    nfclogic::PresenceTracker presence(REMOVE_AFTER_MISSES);
    do {
        delay(PRESENCE_CHECK_MS);
        Units.update();
    } while (!presence.update(nfc.reactivate(picc)));
    nfc.deactivate();
    Serial.println("Tag removed. Waiting for a tag...");
}

// NFC-A: Type 2 and Type 4 tags. Returns true if a tag was found.
bool pollNfcA()
{
    if (!useMode(NFC::A)) return false;

    a::PICC picc{};
    if (!nfc_a.detect(picc)) return false;

    if (!(nfc_a.identify(picc) && nfc_a.reactivate(picc))) {
        Serial.println("Tag seen but not identified - hold it flat and still");
        nfc_a.deactivate();
        return true;
    }

    const NFCForumTag forum = picc.nfcForumTagType();
    Serial.printf("Tag UID:%s  NFC Forum %s  (%s, NFC-A)\n",
                  picc.uidAsString().c_str(), nfclogic::forumTypeName(forum), picc.typeAsString().c_str());

    if (picc.supportsNDEF()) {
        readNdef(nfc_a);  // report this tag exactly once
    } else {
        Serial.println("  Not an NFC Forum tag (no NDEF support) - ignored");
    }
    waitForRemoval(nfc_a, picc);
    return true;
}

// NFC-V: Type 5 tags. Returns true if a tag was found.
bool pollNfcV()
{
    if (!useMode(NFC::V)) return false;

    v::PICC picc{};
    if (!nfc_v.detect(picc)) return false;

    if (!nfc_v.reactivate(picc)) {
        Serial.println("Type 5 tag seen but could not be selected - hold it flat and still");
        nfc_v.deactivate();
        return true;
    }

    Serial.printf("Tag UID:%s  NFC Forum %s  (%s, NFC-V)\n",
                  picc.uidAsString().c_str(), nfclogic::forumTypeName(picc.nfcForumTagType()),
                  picc.typeAsString().c_str());

    readNdef(nfc_v);  // report this tag exactly once
    waitForRemoval(nfc_v, picc);
    return true;
}

void setup()
{
    Serial.begin(115200);
    delay(1500);
    Serial.println("\n=== Unit NFC NDEF reader (Type 2/4/5) ===");

    Wire.begin(PIN_SDA, PIN_SCL, I2C_FREQ);
    nfc_ready = Units.add(unit, Wire) && Units.begin();
    Serial.println(nfc_ready ? "Ready. Tap a tag..." : "Unit NFC init FAILED - check wiring");
}

void loop()
{
    if (!nfc_ready) { delay(1000); return; }
    Units.update();

    if (pollNfcA()) return;  // Type 2 / Type 4
    pollNfcV();              // Type 5
}
