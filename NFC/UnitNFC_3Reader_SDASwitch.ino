// 3x M5Stack Unit NFC (U216) on ESP32 - "software mux" by switching SDA pins
// Shared SCL, one SDA pin per reader. Continuously reads NDEF text/URL.
// Serial: 115200 baud

#include <Arduino.h>
#include <M5Unified.h>
#include <M5UnitUnified.h>
#include <M5UnitUnifiedNFC.h>
#include <M5Utility.h>
#include <Wire.h>
#include <string>

using namespace m5::nfc;
using namespace m5::nfc::a;
using namespace m5::nfc::ndef;

constexpr int PIN_SCL = 22;                 // shared by all readers
constexpr uint32_t I2C_FREQ = 350000;
constexpr uint32_t READ_INTERVAL_MS = 200;  // pause after each full pass

struct Reader {
    const char* name;
    int sda;
    m5::unit::UnitUnified units;
    m5::unit::UnitNFC unit{};
    m5::nfc::NFCLayerA nfc;
    PICC picc{};
    bool ready = false;
    bool has_tag = false;
    Reader(const char* n, int s) : name(n), sda(s), nfc(unit) {}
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

void readNdef(Reader& r)
{
    bool valid{};
    if (!r.nfc.ndefIsValidFormat(valid)) { Serial.printf("[%s] Failed to check NDEF format\n", r.name); return; }
    if (!valid) { Serial.printf("[%s] Tag is not NDEF formatted\n", r.name); return; }

    TLV msg;
    if (!r.nfc.ndefRead(msg)) { Serial.printf("[%s] Failed to read NDEF message\n", r.name); return; }
    if (!msg.isMessageTLV()) { Serial.printf("[%s] No NDEF message on tag\n", r.name); return; }

    int n = 0;
    for (auto&& rec : msg.records()) {
        ++n;
        if (rec.tnf() == TNF::Wellknown) {
            std::string s = rec.payloadAsString();
            if (strcmp(rec.type(), "T") == 0)      Serial.printf("[%s] [%d] TEXT: %s\n", r.name, n, s.c_str());
            else if (strcmp(rec.type(), "U") == 0) Serial.printf("[%s] [%d] URL:  %s\n", r.name, n, s.c_str());
            else                                   Serial.printf("[%s] [%d] Type %s: %s\n", r.name, n, rec.type(), s.c_str());
        } else {
            Serial.printf("[%s] [%d] Other record: TNF=%u type=%s size=%u\n",
                          r.name, n, (unsigned)rec.tnf(), rec.type(), (unsigned)rec.payloadSize());
        }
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

void pollReader(Reader& r)
{
    if (!r.ready) return;
    selectReader(r);
    r.units.update();

    if (r.has_tag) {
        if (r.nfc.reactivate(r.picc)) {   // same tag still there -> read again
            readNdef(r);
        } else {
            r.nfc.deactivate();
            r.has_tag = false;
            Serial.printf("[%s] Tag removed\n", r.name);
        }
        return;
    }

    PICC p{};
    if (!r.nfc.detect(p)) return;
    if (!(r.nfc.identify(p) && r.nfc.reactivate(p))) {
        Serial.printf("[%s] Tag seen but not identified - hold it flat and still\n", r.name);
        r.nfc.deactivate();
        return;
    }
    r.picc = p;
    r.has_tag = true;
    Serial.printf("[%s] Tag UID:%s  Type:%s\n", r.name, p.uidAsString().c_str(), p.typeAsString().c_str());
    if (p.supportsNDEF()) readNdef(r);
    else Serial.printf("[%s] This tag type does not support NDEF\n", r.name);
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