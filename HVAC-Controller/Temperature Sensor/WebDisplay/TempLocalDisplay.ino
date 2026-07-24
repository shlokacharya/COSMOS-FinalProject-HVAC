#include <WiFi.h>
#include <WebServer.h>
#include "DHT.h"

#define DHTPIN 32
#define DHTTYPE DHT11
DHT dht(DHTPIN, DHTTYPE);

// --- The ESP32 creates its OWN WiFi network with these credentials ---
const char* ap_ssid = "ESP32-TempSensor";   // <-- this is the network name you'll connect to
const char* ap_password = "temp1234";        // <-- must be at least 8 characters

WebServer server(80);

float latestTemp = NAN;
float latestHumidity = NAN;
unsigned long startTime = 0;

void setCORSHeaders() {
  server.sendHeader("Access-Control-Allow-Origin", "*");
}

void handleData() {
  setCORSHeaders();
  unsigned long elapsed = (millis() - startTime) / 1000;

  String json = "{";
  json += "\"time_s\":" + String(elapsed) + ",";
  json += "\"temperature_C\":" + String(latestTemp, 2) + ",";
  json += "\"humidity_pct\":" + String(latestHumidity, 2);
  json += "}";

  server.send(200, "application/json", json);
}

void setup() {
  Serial.begin(115200);
  dht.begin();

  // --- Create the Access Point instead of connecting to an existing network ---
  WiFi.softAP(ap_ssid, ap_password);

  IPAddress apIP = WiFi.softAPIP();
  Serial.println("Access Point created!");
  Serial.print("Network name (SSID): ");
  Serial.println(ap_ssid);
  Serial.print("Password: ");
  Serial.println(ap_password);
  Serial.print("ESP32 IP address: ");
  Serial.println(apIP);
  Serial.println("^^^ Connect your laptop/phone to the network above, then use this IP in the dashboard ^^^");

  server.on("/data", handleData);
  server.begin();

  startTime = millis();
}

void loop() {
  server.handleClient();

  static unsigned long lastRead = 0;
  if (millis() - lastRead >= 2000) {
    lastRead = millis();
    float h = dht.readHumidity();
    float t = dht.readTemperature();
    if (!isnan(h) && !isnan(t)) {
      latestHumidity = h;
      latestTemp = t;
    }
  }
}
