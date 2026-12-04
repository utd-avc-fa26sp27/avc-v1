// MQTT -> I2C bridge (Hudson + Shane): the Pi publishes Leader's Intent commands on
// MQTT "pi/data"; this ESP32 hands them to the Jetson as an I2C target at 0x08.
//
// Each message is padded to I2C_MSG_LEN bytes and queued in the I2C send buffer.
// The Jetson reads I2C_MSG_LEN bytes at a time (command_center/adapters/
// remote_voice_adapter.py I2CSource, or nlp-jetson/jetson_i2c_rx.py); a read
// takes the message out of the buffer, so each one is delivered once.
// Messages longer than I2C_MSG_LEN - 1 bytes are cut off (and their JSON breaks).
//
// Wi-Fi name/password and the broker address live in secrets.h (not committed):
// copy secrets.h.example to secrets.h and fill it in before flashing.
//
// Changes from the version shared on Discord (2026-12-03):
//   - credentials moved to secrets.h
//   - I2C buffer 128 -> 1024 bytes: queues 8 messages instead of 1, so a burst
//     no longer drops the 2nd message (it used to wait ~50 ms, then vanish)
//   - removed onI2CRequest()/i2cBuffer: never registered, so never ran

#include <WiFi.h>
#include <PubSubClient.h>
#include <Wire.h>
#include "secrets.h"   // WIFI_SSID, WIFI_PASSWORD, MQTT_SERVER

const uint16_t mqtt_port = 1883;
const char* mqtt_topic = "pi/data";

#define I2C_SLAVE_ADDR   0x08
#define I2C_SDA_PIN      21
#define I2C_SCL_PIN      22
#define I2C_MSG_LEN      128    // one message; must match the Jetson's read length
#define I2C_QUEUE_BYTES  1024   // send buffer: 1024 / 128 = 8 messages

WiFiClient espClient;
PubSubClient client(espClient);

void callback(char* topic, byte* payload, unsigned int length) {
  uint8_t txBuf[I2C_MSG_LEN] = {0};
  unsigned int copyLen = min(length, (unsigned int)(I2C_MSG_LEN - 1));
  memcpy(txBuf, payload, copyLen);

  // Queue it in the I2C target's send buffer; the Jetson's next read gets it.
  size_t queued = Wire.slaveWrite(txBuf, I2C_MSG_LEN);

  Serial.print(queued == I2C_MSG_LEN ? "Queued for Jetson [" : "DROPPED (I2C queue full) [");
  Serial.print(topic);
  Serial.print("]: ");
  Serial.write(payload, copyLen);
  Serial.println();
}

void reconnect() {
  while (!client.connected()) {
    Serial.print("Connecting to MQTT broker...");
    if (client.connect("ESP32_Client_01")) {
      Serial.println("connected!");
      client.subscribe(mqtt_topic, 1);
    } else {
      Serial.print("failed, rc=");
      Serial.print(client.state());
      Serial.println(" - retrying in 5 seconds");
      delay(5000);
    }
  }
}

void scanAndPrintNetworks() {
  WiFi.setAutoReconnect(false);
  WiFi.disconnect(true, true);
  delay(500);

  Serial.println("Scanning visible 2.4 GHz networks...");
  int n = WiFi.scanNetworks();
  if (n < 0) {
    Serial.printf("Scan failed with error code: %d\n", n);
  } else if (n == 0) {
    Serial.println("No 2.4 GHz networks found.");
  } else {
    for (int i = 0; i < n; i++) {
      Serial.printf("  %d: %s (%d dBm)\n", i + 1, WiFi.SSID(i).c_str(), WiFi.RSSI(i));
    }
  }
  WiFi.scanDelete();
}

void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("Starting up...");

  // I2C target (slave). setBufferSize must come before begin().
  Wire.setBufferSize(I2C_QUEUE_BYTES);
  Wire.begin((uint8_t)I2C_SLAVE_ADDR, I2C_SDA_PIN, I2C_SCL_PIN, 100000);
  Serial.printf("I2C target ready at 0x%02X (SDA=%d, SCL=%d)\n", I2C_SLAVE_ADDR, I2C_SDA_PIN, I2C_SCL_PIN);

  WiFi.mode(WIFI_STA);
  scanAndPrintNetworks();

  Serial.print("Connecting to ");
  Serial.println(WIFI_SSID);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  WiFi.setTxPower(WIFI_POWER_11dBm);

  while (WiFi.status() != WL_CONNECTED) {
    delay(1000);
    Serial.print("Status: ");
    Serial.println(WiFi.status());
  }
  Serial.println("WiFi connected. IP: " + WiFi.localIP().toString());

  client.setServer(MQTT_SERVER, mqtt_port);
  client.setCallback(callback);
}

void loop() {
  if (!client.connected()) {
    reconnect();
  }
  client.loop();
}
