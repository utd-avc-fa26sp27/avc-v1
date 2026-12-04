// Shane's original MQTT -> I2C bridge, as shared on Discord 2026-12-03.
// Reference copy only: Wi-Fi name and password redacted, nothing else changed.
// The maintained version is ../mqtt_i2c_bridge/mqtt_i2c_bridge.ino.

#include <WiFi.h>
#include <PubSubClient.h>
#include <Wire.h>

// Network credentials
const char* ssid = "YOUR_WIFI_NAME";      // redacted
const char* password = "YOUR_WIFI_PASSWORD";  // redacted

// Raspberry Pi IP address and MQTT port
const char* mqtt_server = "172.20.10.5";
const uint16_t mqtt_port = 1883;
const char* mqtt_topic = "pi/data";

// I2C Target (Slave) settings for Jetson Orin Nano
#define I2C_SLAVE_ADDR 0x08
#define I2C_SDA_PIN    21
#define I2C_SCL_PIN    22
#define I2C_BUF_LEN    128

WiFiClient espClient;
PubSubClient client(espClient);

// Shared RAM buffer between MQTT callback and I2C ISR
portMUX_TYPE i2cMux = portMUX_INITIALIZER_UNLOCKED;
char i2cBuffer[I2C_BUF_LEN] = {0};

// Fires automatically when the Jetson reads from 0x08
void onI2CRequest() {
  char outBuf[I2C_BUF_LEN];
  portENTER_CRITICAL_ISR(&i2cMux);
  memcpy(outBuf, i2cBuffer, I2C_BUF_LEN);
  memset(i2cBuffer, 0, I2C_BUF_LEN); // Clear after read so each packet transfers once
  portEXIT_CRITICAL_ISR(&i2cMux);

  Wire.write((const uint8_t*)outBuf, I2C_BUF_LEN);
}

void callback(char* topic, byte* payload, unsigned int length) {
  uint8_t txBuf[I2C_BUF_LEN] = {0};
  unsigned int copyLen = min(length, (unsigned int)(I2C_BUF_LEN - 1));
  memcpy(txBuf, payload, copyLen);

  // Pre-load the I2C slave TX buffer so the Jetson gets it with zero clock-stretching
  Wire.slaveWrite(txBuf, I2C_BUF_LEN);

  Serial.print("Queued for Jetson [");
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
      Serial.println(" — retrying in 5 seconds");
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

  // Start I2C as Target (Slave)
  // In setup(), replace Wire.begin(...) and Wire.onRequest(...) with:
  Wire.setBufferSize(128);
  Wire.begin((uint8_t)I2C_SLAVE_ADDR, I2C_SDA_PIN, I2C_SCL_PIN, 100000);
  Serial.printf("I2C Slave ready at 0x%02X (SDA=%d, SCL=%d)\n", I2C_SLAVE_ADDR, I2C_SDA_PIN, I2C_SCL_PIN);

  WiFi.mode(WIFI_STA);
  scanAndPrintNetworks();

  Serial.print("Connecting to ");
  Serial.println(ssid);
  WiFi.setAutoReconnect(true);
  WiFi.begin(ssid, password);
  WiFi.setTxPower(WIFI_POWER_11dBm);

  while (WiFi.status() != WL_CONNECTED) {
    delay(1000);
    Serial.print("Status: ");
    Serial.println(WiFi.status());
  }

  Serial.println("WiFi connected. IP: " + WiFi.localIP().toString());

  client.setServer(mqtt_server, mqtt_port);
  client.setCallback(callback);
}

void loop() {
  if (!client.connected()) {
    reconnect();
  }
  client.loop();
}
