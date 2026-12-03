// 3x M5Stack Unit NFC (U216) on ESP32 - "software mux" by switching SDA pins
// Shared SCL, one SDA pin per reader. Reads NDEF text/URL once per tag per reader;
// nothing repeats while the same tag stays in range.
// Identifies the NFC Forum tag type on each reader:
//   NFC-A (ISO 14443A) -> Type 2 (NTAG/Ultralight) and Type 4 (ISO-DEP, e.g. DESFire)
//   NFC-V (ISO 15693)  -> Type 5 (ICODE SLIX, ST25DV, ...)
// Serial: 115200 baud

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

constexpr int PIN_SCL = 22;                 // shared by all readers
constexpr uint32_t I2C_FREQ = 350000;
constexpr uint32_t READ_INTERVAL_MS = 200;  // pause after each full pass
constexpr int REMOVE_AFTER_MISSES = 3;      // consecutive missed passes before a tag counts as gone

struct Reader {
    const char* name;
    int sda;
    m5::unit::UnitUnified units;
    m5::unit::UnitNFC unit{};
    m5::nfc::NFCLayerA nfc;    // Type 2 / Type 4
    m5::nfc::NFCLayerV nfc_v;  // Type 5
    a::PICC picc{};            // current tag when tag_tech == NFC::A
    v::PICC picc_v{};          // current tag when tag_tech == NFC::V
    bool ready = false;
    NFC tag_tech = NFC::None;  // NFC::None = no tag in range
    nfclogic::PresenceTracker presence{REMOVE_AFTER_MISSES};
    Reader(const char* n, int s) : name(n), sda(s), nfc(unit), nfc_v(unit) {}
};

Reader top("TOP", 27), left("LEFT", 32), right("RIGHT", 33);
Reader* readers[] = {&top, &left, &right};

// Point the I2C peripheral at this reader's SDA pin
void selectReader(const Reader& r)
{
    static int current_sda = -1;
    if (current_sda == r.sda) return;
    Wire.end();
    Wire.begin(r.sda, PIN_SCL, I2C_FREQ);
    current_sda = r.sda;
}

// Switch this reader's radio to NFC-A or NFC-V (skipped if already there)
bool useMode(Reader& r, NFC mode)
{
    if (r.unit.isNFCMode(mode)) return true;
    return r.unit.configureNFCMode(mode);
}

// Works with either layer (NFCLayerA or NFCLayerV): both expose the same NDEF calls
template <class Layer> void readNdef(const Reader& r, Layer& nfc)
{
    bool valid{};
    if (!nfc.ndefIsValidFormat(valid)) { Serial.printf("[%s] Failed to check NDEF format\n", r.name); return; }
    if (!valid) { Serial.printf("[%s] Tag is not NDEF formatted\n", r.name); return; }

    TLV msg;
    if (!nfc.ndefRead(msg)) { Serial.printf("[%s] Failed to read NDEF message\n", r.name); return; }
    if (!msg.isMessageTLV()) { Serial.printf("[%s] No NDEF message on tag\n", r.name); return; }

    int n = 0;
    for (auto&& rec : msg.records()) {
        Serial.printf("[%s] [%d] %s\n", r.name, ++n, nfclogic::describeRecord(rec).c_str());
    }
    if (n == 0) Serial.printf("[%s] NDEF message is empty\n", r.name);
}

void initReader(Reader& r)
{
    selectReader(r);
    Wire.beginTransmission(0x50);
    bool present = (Wire.endTransmission() == 0);
    r.ready = present && r.units.add(r.unit, Wire) && r.units.begin();
    Serial.printf("[%s] SDA=GPIO%d: %s\n", r.name, r.sda,
                  r.ready ? "ready" : (present ? "found but init failed" : "no reader at 0x50"));
}

// Same tag already reported: stay silent, only watch for it leaving
void checkStillPresent(Reader& r)
{
    const bool present = (r.tag_tech == NFC::A) ? r.nfc.reactivate(r.picc)
                                                : r.nfc_v.reactivate(r.picc_v);
    if (!r.presence.update(present)) return;  // still there, or only a brief dropout

    if (r.tag_tech == NFC::A) r.nfc.deactivate();
    else r.nfc_v.deactivate();
    r.tag_tech = NFC::None;
    Serial.printf("[%s] Tag removed\n", r.name);
}

// NFC-A: Type 2 and Type 4 tags. Returns true if a tag was found.
bool detectNfcA(Reader& r)
{
    if (!useMode(r, NFC::A)) return false;

    a::PICC p{};
    if (!r.nfc.detect(p)) return false;
    if (!(r.nfc.identify(p) && r.nfc.reactivate(p))) {
        Serial.printf("[%s] Tag seen but not identified - hold it flat and still\n", r.name);
        r.nfc.deactivate();
        return true;
    }
    r.picc = p;
    r.tag_tech = NFC::A;
    r.presence.reset();
    Serial.printf("[%s] Tag UID:%s  NFC Forum %s  (%s, NFC-A)\n", r.name, p.uidAsString().c_str(),
                  nfclogic::forumTypeName(p.nfcForumTagType()), p.typeAsString().c_str());
    if (p.supportsNDEF()) readNdef(r, r.nfc);
    else Serial.printf("[%s] Not an NFC Forum tag (no NDEF support) - ignored\n", r.name);
    return true;
}

// NFC-V: Type 5 tags. Returns true if a tag was found.
bool detectNfcV(Reader& r)
{
    if (!useMode(r, NFC::V)) return false;

    v::PICC p{};
    if (!r.nfc_v.detect(p)) return false;
    if (!r.nfc_v.reactivate(p)) {
        Serial.printf("[%s] Type 5 tag seen but could not be selected - hold it flat and still\n", r.name);
        r.nfc_v.deactivate();
        return true;
    }
    r.picc_v = p;
    r.tag_tech = NFC::V;
    r.presence.reset();
    Serial.printf("[%s] Tag UID:%s  NFC Forum %s  (%s, NFC-V)\n", r.name, p.uidAsString().c_str(),
                  nfclogic::forumTypeName(p.nfcForumTagType()), p.typeAsString().c_str());
    readNdef(r, r.nfc_v);
    return true;
}

void pollReader(Reader& r)
{
    if (!r.ready) return;
    selectReader(r);
    r.units.update();

    if (r.tag_tech != NFC::None) {
        checkStillPresent(r);
        return;
    }
    if (detectNfcA(r)) return;  // Type 2 / Type 4
    detectNfcV(r);              // Type 5
}

void setup()
{
    Serial.begin(115200);
    delay(1500);
    Serial.println("\n=== 3x Unit NFC (SDA-switched) ===");
    for (auto* r : readers) initReader(*r);
}

void loop()
{
    for (auto* r : readers) pollReader(*r);  // one reader at a time
    delay(READ_INTERVAL_MS);
}