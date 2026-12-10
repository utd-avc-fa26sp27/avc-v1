/**
 * Drone ESP32: one board for the claw and the Leader's Intent link.
 *
 * Merges two boards:
 *   - claw/claw-driver (Hudson): claw servo on GPIO16, controlled by the Jetson over
 *     USB serial with the packet protocol (packet.hpp/.cpp copied unchanged). The
 *     Jetson's ClawAdapter keeps working exactly as before.
 *   - nlp-esp32 MQTT->I2C bridge (Hudson/Shane): joins Wi-Fi, subscribes to the Pi's
 *     MQTT topic "pi/data", and queues each message for the Jetson as I2C target 0x08
 *     (SDA 21, SCL 22), so command_center/adapters/i2c_voice_source.py keeps working.
 *
 * New: a voice claw command from the Pi, {"cmd":"claw","action":"open"|"close"},
 * moves the servo right here, without waiting for the Jetson. The message is still
 * forwarded over I2C, and a "claw_opened"/"claw_closed" packet is sent on serial
 * (the Jetson's ClawAdapter ignores replies it didn't ask for).
 *
 * The claw never waits for Wi-Fi: Wi-Fi and MQTT (re)connect in the background, so
 * serial claw control works from power-on even with no network.
 *
 * Wi-Fi name/password and the Pi's address: include/secrets.h (git-ignored), from
 * include/secrets.h.example.
 */

#include <Arduino.h>
#include <ESP32Servo.h>
#include <ESPmDNS.h>
#include <PubSubClient.h>
#include <WiFi.h>
#include <Wire.h>

#include "packet.hpp"
#include "secrets.h"   // WIFI_SSID, WIFI_PASSWORD, MQTT_SERVER

/** CLAW CONFIG (from claw-driver) **/
static const int PINOUT_SERVO = 16;         // GPIO pin for the servo PWM output
static const int BAUD_RATE = 9600;          // must match ClawAdapter.open(baud=9600) on the Jetson
static const int FULL_OPEN_US = 825;        // lower = more open
static const int FULL_CLOSE_US = 1700;
static const int CLAW_PERIOD = 50;          // Hz
static const int RESPONSE_DELAY_MS = 750;   // let the claw move before replying to the Jetson

/** LINK CONFIG (from the MQTT->I2C bridge) **/
static const uint16_t MQTT_PORT = 1883;
static const char *MQTT_TOPIC = "pi/data";
static const char *MQTT_CLIENT_ID = "drone-esp32";
static const char *STATUS_TOPIC = "drone/status";   // "online", or "offline" (broker sends it if we drop)
static const char *CLAW_TOPIC = "drone/claw";       // "opened" / "closed" after every move
static const char *PI_HOSTNAME = "wormpi-desktop";  // the Pi, found by name (mDNS); MQTT_SERVER is the fallback
#define I2C_SLAVE_ADDR   0x08
#define I2C_SDA_PIN      21
#define I2C_SCL_PIN      22
#define I2C_MSG_LEN      128    // one message; the Jetson reads 128 bytes at a time
#define I2C_QUEUE_BYTES  1024   // 8 messages queued

// Text logs share the Jetson's serial line. The Jetson's packet parser skips them,
// but keep them off in flight; set to 1 for bench tests with a serial monitor.
#define DEBUG_LOG 0
#if DEBUG_LOG
#define LOG(...) Serial.printf(__VA_ARGS__)
#else
#define LOG(...)
#endif

static Servo claw;
static WiFiClient wifiClient;
static PubSubClient mqtt(wifiClient);
static unsigned long lastMqttAttempt = 0;
static bool wifiWasUp = false;
static IPAddress brokerIp;          // from mDNS; empty until found

// ---------------------------------------------------------------- claw

static void setClawPosition(float position) {   // 0 = open, 100 = closed
    int us = FULL_OPEN_US + (position / 100.0f * (FULL_CLOSE_US - FULL_OPEN_US));
    claw.writeMicroseconds(us);
}

static void reply(const char *text) {
    PacketOut pktOut;
    pktOut.setPayload(text);
    pktOut.sendPacket();
}

/** Tell the Pi where the claw is (shown on the presenter's console). */
static void reportClaw(const char *state) {
    if (mqtt.connected()) {
        mqtt.publish(CLAW_TOPIC, state, true);
    }
}

/** A command from the Jetson over serial (unchanged from claw-driver). */
static void processCommand(String command) {
    if (command.equals("open")) {
        claw.writeMicroseconds(FULL_OPEN_US);
        delay(RESPONSE_DELAY_MS);
        reply("claw_opened");
        reportClaw("opened");
    } else if (command.equals("close")) {
        claw.writeMicroseconds(FULL_CLOSE_US);
        delay(RESPONSE_DELAY_MS);
        reply("claw_closed");
        reportClaw("closed");
    } else if (command.startsWith("set_position")) {
        float val = command.substring(command.indexOf(' ')).toFloat();
        setClawPosition(val);
        delay(RESPONSE_DELAY_MS);
        String res = "claw_position ";
        res.concat(String(val));
        reply(res.c_str());
    } else {
        reply("invalid_command");
    }
}

// ---------------------------------------------------------------- voice link

/** True if the JSON text has "key":"value" (with or without spaces after the colon). */
static bool hasField(const char *json, const char *key, const char *value) {
    char a[48], b[48];
    snprintf(a, sizeof(a), "\"%s\":\"%s\"", key, value);
    snprintf(b, sizeof(b), "\"%s\": \"%s\"", key, value);
    return strstr(json, a) != nullptr || strstr(json, b) != nullptr;
}

static void onMqttMessage(char *topic, byte *payload, unsigned int length) {
    uint8_t msg[I2C_MSG_LEN] = {0};
    unsigned int len = min(length, (unsigned int)(I2C_MSG_LEN - 1));
    memcpy(msg, payload, len);
    const char *text = (const char *)msg;

    // Voice claw command: act now.
    if (hasField(text, "cmd", "claw")) {
        if (hasField(text, "action", "open")) {
            claw.writeMicroseconds(FULL_OPEN_US);
            reply("claw_opened");
            reportClaw("opened");
            LOG("voice: claw OPEN\n");
        } else if (hasField(text, "action", "close")) {
            claw.writeMicroseconds(FULL_CLOSE_US);
            reply("claw_closed");
            reportClaw("closed");
            LOG("voice: claw CLOSE\n");
        }
    }

    // Every message also goes to the Jetson over I2C (hub's voice slot).
    size_t queued = Wire.slaveWrite(msg, I2C_MSG_LEN);
    LOG("%s %s\n", queued == I2C_MSG_LEN ? "queued for Jetson:" : "I2C QUEUE FULL, dropped:", text);
}

/** Keep Wi-Fi and MQTT up without ever blocking the claw. */
static void serviceNetwork() {
    bool wifiUp = WiFi.status() == WL_CONNECTED;
    if (wifiUp != wifiWasUp) {
        LOG(wifiUp ? "wifi: connected, IP %s\n" : "wifi: lost%s\n",
            wifiUp ? WiFi.localIP().toString().c_str() : "");
        wifiWasUp = wifiUp;
    }
    if (!wifiUp) {
        return;   // WiFi.setAutoReconnect(true) keeps trying in the background
    }
    if (mqtt.connected()) {
        mqtt.loop();
        return;
    }
    unsigned long now = millis();
    if (lastMqttAttempt != 0 && now - lastMqttAttempt < 3000) {
        return;
    }
    lastMqttAttempt = now;

    // Find the Pi by name, so a new hotspot address doesn't break the link.
    if (brokerIp == IPAddress()) {
        IPAddress found = MDNS.queryHost(PI_HOSTNAME, 1000);
        if (found != IPAddress()) {
            brokerIp = found;
            LOG("mdns: %s.local is %s\n", PI_HOSTNAME, found.toString().c_str());
        }
    }
    if (brokerIp != IPAddress()) {
        mqtt.setServer(brokerIp, MQTT_PORT);
    } else {
        mqtt.setServer(MQTT_SERVER, MQTT_PORT);
    }

    // Last will: the broker announces "offline" for us if we drop off.
    if (mqtt.connect(MQTT_CLIENT_ID, STATUS_TOPIC, 1, true, "offline")) {
        mqtt.subscribe(MQTT_TOPIC, 1);
        mqtt.publish(STATUS_TOPIC, "online", true);
        LOG("mqtt: connected, subscribed to %s\n", MQTT_TOPIC);
    } else {
        LOG("mqtt: connect failed, rc=%d (retry in 3 s)\n", mqtt.state());
        brokerIp = IPAddress();   // look the Pi up again next time
    }
}

// ---------------------------------------------------------------- main

void setup() {
    Serial.begin(BAUD_RATE);

    // Claw first, so it works even if the network never comes up.
    claw.setPeriodHertz(CLAW_PERIOD);
    claw.attach(PINOUT_SERVO, FULL_OPEN_US, FULL_CLOSE_US);
    claw.writeMicroseconds(FULL_CLOSE_US);   // closed on boot: a reboot mid-carry keeps the cube

    // I2C target for the Jetson. setBufferSize must come before begin().
    Wire.setBufferSize(I2C_QUEUE_BYTES);
    Wire.begin((uint8_t)I2C_SLAVE_ADDR, I2C_SDA_PIN, I2C_SCL_PIN, 100000);

    // Wi-Fi: start connecting, don't wait.
    WiFi.mode(WIFI_STA);
    WiFi.setAutoReconnect(true);
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
    WiFi.setTxPower(WIFI_POWER_11dBm);   // as in the bridge sketch
    MDNS.begin("drone-esp32");

    mqtt.setServer(MQTT_SERVER, MQTT_PORT);
    mqtt.setCallback(onMqttMessage);
    LOG("drone-esp32 up: claw GPIO%d, I2C 0x%02X, wifi \"%s\", broker %s\n",
        PINOUT_SERVO, I2C_SLAVE_ADDR, WIFI_SSID, MQTT_SERVER);
}

void loop() {
    serviceNetwork();

    PacketIn pktIn;
    PacketReadStatus status = pktIn.readPacket();
    if (status == PacketReadStatus::SUCCESS || status == PacketReadStatus::ERROR_CHECKSUM_MISMATCH) {
        processCommand(pktIn.getPayloadString());
    }
}
