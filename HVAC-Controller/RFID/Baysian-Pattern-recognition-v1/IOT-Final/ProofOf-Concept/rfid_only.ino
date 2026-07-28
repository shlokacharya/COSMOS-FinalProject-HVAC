#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <PubSubClient.h>
#include "secrets.h"   // needs: ssid, password, mqtt_server, mqtt_port, mqtt_user, mqtt_pass

// ---------------------------------------------------------------------------
// LED wiring -- GPIO2, your external LED
// ---------------------------------------------------------------------------
constexpr uint8_t LED_PIN = 2;

// ---------------------------------------------------------------------------
// MQTT (HiveMQ Cloud) -- listens for Room A's activation decisions,
// published by the Bayesian model running on your PC
// ---------------------------------------------------------------------------
WiFiClientSecure espClient;
PubSubClient mqttClient(espClient);
const char *ROOM_A_ACTIVATE_TOPIC = "hvac/room/A/activate";

void connectWifi() {
  WiFi.begin(ssid, password);
  Serial.print("Connecting to WiFi");
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }
  Serial.println("\nWiFi connected.");
}

void mqttCallback(char *topic, byte *payload, unsigned int length) {
  String msg;
  for (unsigned int i = 0; i < length; i++) msg += (char)payload[i];

  Serial.print("[MQTT] Room A activation update: ");
  Serial.println(msg);

  // Payload looks like: {"activate": true}  or  {"activate": false}
  bool shouldBeActive = msg.indexOf("true") != -1;

  digitalWrite(LED_PIN, shouldBeActive ? HIGH : LOW);
  Serial.print("[LED] Room A is now ");
  Serial.println(shouldBeActive ? "ACTIVE -> LED ON" : "OFF -> LED OFF");
}

void connectMqtt() {
  while (!mqttClient.connected()) {
    Serial.print("Connecting to HiveMQ...");
    if (mqttClient.connect("esp32-led-roomA", mqtt_user, mqtt_pass)) {
      Serial.println("connected.");
      mqttClient.subscribe(ROOM_A_ACTIVATE_TOPIC);
      Serial.print("Subscribed to ");
      Serial.println(ROOM_A_ACTIVATE_TOPIC);
    } else {
      Serial.printf("failed, rc=%d\n", mqttClient.state());
      delay(2000);
    }
  }
}

void setup() {
  Serial.begin(115200);

  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);

  connectWifi();
  espClient.setInsecure();
  mqttClient.setServer(mqtt_server, mqtt_port);
  mqttClient.setCallback(mqttCallback);
  connectMqtt();

  Serial.println("Room A LED board ready. Waiting for activation updates...");
}

void loop() {
  if (!mqttClient.connected()) connectMqtt();
  mqttClient.loop();
}
