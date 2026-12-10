// Drone ESP32: claw + 3x NFC readers + the Leader's Intent voice link, on one board.
//
// Base: the claw + NFC demo sketch on the drone's ESP32 (servo gripper + 3x M5Stack
// Unit NFC U216), kept as it was:
//   - NFC: shared SCL (GPIO23), one SDA pin per reader ("software mux" by re-pointing
//          Wire): TOP = GPIO19, LEFT = GPIO18, RIGHT = GPIO5
//   - Claw: servo signal on GPIO17, Serial commands "open" / "close" / "toggle" / "status"
//   - A tag with an NDEF text record "open" or "close" can drive the claw
//   - Serial: 115200 baud, newline line ending; the same text lines as before, so the
//     Jetson's PayloadAdapter (command_center/adapters/payload_adapter.py) reads them as-is
//
// Added: the voice link from the ground Pi (merged from the MQTT->I2C bridge sketch):
//   - joins Wi-Fi, subscribes to MQTT "pi/data" on the Pi (found as wormpi-desktop.local,
//     else MQTT_SERVER from secrets.h); never blocks the claw or NFC
//   - voice {"cmd":"claw","action":"open"|"close"} moves the claw right here
//   - every voice message is queued for the Jetson as I2C target 0x08 on the SECOND I2C
//     controller (Wire1: SDA GPIO21, SCL GPIO22), so the NFC readers keep Wire to themselves.
//     The Jetson's command_center/adapters/i2c_voice_source.py reads it.
//   - reports to the Pi: drone/status ("online"/"offline"), drone/claw ("opened"/"closed"),
//     drone/nfc (each tag's text: the secret message goes to the leader)
//
// Wi-Fi name/password and the Pi's address: include/secrets.h (git-ignored).

#include <Arduino.h>
#include <M5Unified.h>
#include <M5UnitUnified.h>
#include <M5UnitUnifiedNFC.h>
#include <M5Utility.h>
#include <Wire.h>
#include <ESP32Servo.h>
#include <ESPmDNS.h>
#include <PubSubClient.h>
#include <WiFi.h>
#include <string>
#include <algorithm>

#include "secrets.h"   // WIFI_SSID, WIFI_PASSWORD, MQTT_SERVER

using namespace m5::nfc;
using namespace m5::nfc::a;
using namespace m5::nfc::ndef;

struct Reader;

// ---------------- Config (claw + NFC, unchanged) ----------------
constexpr int      PIN_SCL          = 23;      // shared by all readers
constexpr int      PIN_SDA_TOP      = 19;
constexpr int      PIN_SDA_LEFT     = 18;
constexpr int      PIN_SDA_RIGHT    = 5;
constexpr uint32_t I2C_FREQ         = 350000;
constexpr uint32_t READ_INTERVAL_MS = 200;

constexpr int SERVO_PIN     = 17;
// Calibrated limits from Hudson's claw-driver (claw/claw-driver/src/main.cpp). Lower = more
// open. The demo sketch's 500/2500 us drove the servo past the claw's travel and strained
// the frame. attach() below also clamps every command to this range.
constexpr int FULL_OPEN_US  = 825;
constexpr int FULL_CLOSE_US = 1700;

constexpr bool TAGS_CONTROL_CLAW = true;       // false = NFC is read-only

// ---------------- Config (voice link) ----------------
constexpr uint16_t MQTT_PORT      = 1883;
const char* const  VOICE_TOPIC    = "pi/data";
const char* const  STATUS_TOPIC   = "drone/status";
const char* const  CLAW_TOPIC     = "drone/claw";
const char* const  NFC_TOPIC      = "drone/nfc";
const char* const  MQTT_CLIENT_ID = "drone-esp32";
const char* const  PI_HOSTNAME    = "wormpi-desktop";
constexpr int      JETSON_I2C_ADDR  = 0x08;
constexpr int      JETSON_SDA       = 21;
constexpr int      JETSON_SCL       = 22;
constexpr int      I2C_MSG_LEN      = 128;     // the Jetson reads 128 bytes at a time
constexpr int      I2C_QUEUE_BYTES  = 1024;    // 8 messages queued

WiFiClient   wifiClient;
PubSubClient mqtt(wifiClient);
IPAddress    brokerIp;
uint32_t     lastMqttAttempt = 0;
bool         wifiWasUp = false;

void publish(const char* topic, const char* text, bool retain)
{
    if (mqtt.connected()) mqtt.publish(topic, text, retain);
}

// ---------------- Claw ----------------
Servo clampServo;
bool  clawClosed = false;

void setClaw(bool close, const char* source)
{
    clampServo.writeMicroseconds(close ? FULL_CLOSE_US : FULL_OPEN_US);
    clawClosed = close;
    Serial.printf("Gripper %s (%s)\n", close ? "CLOSE" : "OPEN", source);
    publish(CLAW_TOPIC, close ? "closed" : "opened", true);
}

// ---------------- NFC readers ----------------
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

Reader top("TOP", PIN_SDA_TOP), left("LEFT", PIN_SDA_LEFT), right("RIGHT", PIN_SDA_RIGHT);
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

// Prints every record; returns the first TEXT record (lowercased) in firstText
void readNdef(Reader& r, std::string& firstText)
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
            if (strcmp(rec.type(), "T") == 0) {
                Serial.printf("[%s] [%d] TEXT: %s\n", r.name, n, s.c_str());
                // The secret message goes to the leader (drone/nfc on the Pi's console)
                char line[160];
                snprintf(line, sizeof(line), "[%s] %s", r.name, s.c_str());
                publish(NFC_TOPIC, line, false);
                if (firstText.empty()) {
                    firstText = s;
                    std::transform(firstText.begin(), firstText.end(), firstText.begin(), ::tolower);
                }
            }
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
    Serial.printf("[%s] SDA=GPIO%d SCL=GPIO%d: %s\n", r.name, r.sda, PIN_SCL,
                  r.ready ? "ready" : (present ? "found but init failed" : "no reader at 0x50"));
}

void pollReader(Reader& r)
{
    if (!r.ready) return;
    selectReader(r);
    r.units.update();

    // Tag already read: just check it's still there (no re-read / no serial spam)
    if (r.has_tag) {
        if (!r.nfc.reactivate(r.picc)) {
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

    if (!p.supportsNDEF()) { Serial.printf("[%s] This tag type does not support NDEF\n", r.name); return; }

    std::string text;
    readNdef(r, text);

    if (TAGS_CONTROL_CLAW && !text.empty()) {
        if (text.find("close") != std::string::npos)     setClaw(true,  r.name);
        else if (text.find("open") != std::string::npos) setClaw(false, r.name);
    }
}

// ---------------- Serial commands (non-blocking) ----------------
void handleCommand(String cmd)
{
    cmd.trim();
    cmd.toLowerCase();

    if (cmd == "open")        setClaw(false, "serial");
    else if (cmd == "close")  setClaw(true,  "serial");
    else if (cmd == "toggle") setClaw(!clawClosed, "serial");
    else if (cmd == "status") {
        Serial.printf("Gripper: %s (servo GPIO%d)\n", clawClosed ? "CLOSED" : "OPEN", SERVO_PIN);
        for (auto* r : readers)
            Serial.printf("  [%s] SDA=GPIO%d %s, %s\n", r->name, r->sda,
                          r->ready ? "ready" : "offline",
                          r->has_tag ? "tag present" : "no tag");
        Serial.printf("  Wi-Fi: %s (signal %d dBm), MQTT: %s\n",
                      WiFi.status() == WL_CONNECTED ? WiFi.localIP().toString().c_str() : "not connected",
                      (int)WiFi.RSSI(), mqtt.connected() ? "connected" : "not connected");
    }
    else Serial.println("Unknown command. Use 'open', 'close', 'toggle' or 'status'.");
}

void handleSerial()
{
    static String line;
    while (Serial.available() > 0) {
        char c = (char)Serial.read();
        if (c == '\n' || c == '\r') {
            if (line.length() > 0) { handleCommand(line); line = ""; }
        } else if (line.length() < 32) {
            line += c;
        }
    }
}

// ---------------- Voice link (Wi-Fi + MQTT + I2C to the Jetson) ----------------

// True if the JSON text has "key":"value" (with or without a space after the colon)
bool hasField(const char* json, const char* key, const char* value)
{
    char a[48], b[48];
    snprintf(a, sizeof(a), "\"%s\":\"%s\"", key, value);
    snprintf(b, sizeof(b), "\"%s\": \"%s\"", key, value);
    return strstr(json, a) != nullptr || strstr(json, b) != nullptr;
}

void onVoiceMessage(char* topic, byte* payload, unsigned int length)
{
    uint8_t msg[I2C_MSG_LEN] = {0};
    unsigned int len = min(length, (unsigned int)(I2C_MSG_LEN - 1));
    memcpy(msg, payload, len);
    const char* text = (const char*)msg;

    // Voice claw command: act now
    if (hasField(text, "cmd", "claw")) {
        if (hasField(text, "action", "open"))       setClaw(false, "voice");
        else if (hasField(text, "action", "close")) setClaw(true,  "voice");
    }

    // Every voice message also goes to the Jetson (hub's voice slot)
    size_t queued = Wire1.slaveWrite(msg, I2C_MSG_LEN);
    if (queued != I2C_MSG_LEN) Serial.println("Voice: I2C queue to Jetson full, message dropped");
}

void serviceNetwork()
{
    bool wifiUp = WiFi.status() == WL_CONNECTED;
    if (wifiUp != wifiWasUp) {
        if (wifiUp) Serial.printf("Wi-Fi: connected, IP %s, signal %d dBm\n", WiFi.localIP().toString().c_str(), (int)WiFi.RSSI());
        else        Serial.println("Wi-Fi: lost, reconnecting");
        wifiWasUp = wifiUp;
    }
    if (!wifiUp) return;               // auto-reconnect runs in the background
    static bool mqttWasUp = false;
    if (mqtt.connected()) { mqtt.loop(); mqttWasUp = true; return; }
    if (mqttWasUp) {
        Serial.printf("Voice: lost the Pi (rc=%d, signal %d dBm), reconnecting\n", mqtt.state(), (int)WiFi.RSSI());
        mqttWasUp = false;
    }

    uint32_t now = millis();
    if (lastMqttAttempt != 0 && now - lastMqttAttempt < 3000) return;
    lastMqttAttempt = now;

    // Alternate: the Pi found by name (mDNS), then the fixed address from secrets.h.
    static bool useName = true;
    String target = MQTT_SERVER;
    if (useName) {
        if (brokerIp == IPAddress()) brokerIp = MDNS.queryHost(PI_HOSTNAME, 1000);
        if (brokerIp != IPAddress()) target = brokerIp.toString();
    }
    useName = !useName;
    static char host[40];
    strncpy(host, target.c_str(), sizeof(host) - 1);
    mqtt.setServer(host, MQTT_PORT);

    // Last will: the broker announces "offline" for us if we drop off
    if (mqtt.connect(MQTT_CLIENT_ID, STATUS_TOPIC, 1, true, "offline")) {
        mqtt.subscribe(VOICE_TOPIC, 1);
        mqtt.publish(STATUS_TOPIC, "online", true);
        mqtt.publish(CLAW_TOPIC, clawClosed ? "closed" : "opened", true);
        Serial.printf("Voice: connected to the Pi (MQTT at %s)\n", host);
    } else {
        Serial.printf("Voice: MQTT connect to %s failed (rc=%d), retrying\n", host, mqtt.state());
        brokerIp = IPAddress();        // look the Pi up again next time
    }
}

// ---------------- Main ----------------
void setup()
{
    Serial.begin(115200);
    delay(1500);
    Serial.println("\n=== Claw + 3x Unit NFC + voice link ===");

    clampServo.setPeriodHertz(50);
    clampServo.attach(SERVO_PIN, FULL_OPEN_US, FULL_CLOSE_US);
    setClaw(false, "startup");   // start fully open

    for (auto* r : readers) initReader(*r);

    // I2C target for the Jetson on the second controller (setBufferSize before begin)
    Wire1.setBufferSize(I2C_QUEUE_BYTES);
    Wire1.begin((uint8_t)JETSON_I2C_ADDR, JETSON_SDA, JETSON_SCL, 100000);

    // Wi-Fi: start connecting, never wait (claw and NFC work without it)
    WiFi.mode(WIFI_STA);
    WiFi.setAutoReconnect(true);
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
    WiFi.setSleep(false);                 // power saving drops incoming packets (MQTT kept timing out)
    WiFi.setTxPower(WIFI_POWER_17dBm);    // was 11 dBm in the bridge sketch: too weak, ~50% ping loss
    MDNS.begin("drone-esp32");
    mqtt.setCallback(onVoiceMessage);
    mqtt.setKeepAlive(30);                // seconds; more slack on a phone hotspot
    mqtt.setSocketTimeout(5);

    Serial.println("Commands: open | close | toggle | status");
    if (TAGS_CONTROL_CLAW) Serial.println("Tags with a text record 'open' or 'close' also drive the claw.");
    Serial.printf("Voice: Wi-Fi \"%s\", Pi %s.local (else %s); Jetson I2C 0x%02X on GPIO%d/%d\n",
                  WIFI_SSID, PI_HOSTNAME, MQTT_SERVER, JETSON_I2C_ADDR, JETSON_SDA, JETSON_SCL);
}

void loop()
{
    handleSerial();     // claw commands respond right away
    serviceNetwork();   // voice link (never blocks for long)

    static uint32_t last_poll = 0;
    if (millis() - last_poll >= READ_INTERVAL_MS) {
        last_poll = millis();
        for (auto* r : readers) {
            pollReader(*r);   // one reader at a time
            handleSerial();   // check for commands between readers
            if (mqtt.connected()) mqtt.loop();
        }
    }
}
