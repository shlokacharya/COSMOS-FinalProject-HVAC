/*
  Hardware bridge for the two-room Bayesian HVAC system.

  This board does ONLY physical I/O -- reading the RFID reader and the
  three ultrasonic zones, and moving the two servos + Peltier pin.
  ALL decision-making (the Bayesian model, room activity state machine,
  servo angle logic) now runs on your PC, in bayesian_model_v2.py.

  MQTT topics this board PUBLISHES (sensor events):
    hvac/checkin              {"room":"A"} or {"room":"B"}
    hvac/ultrasonic/zone1     {"occupied":true/false}   (Room B - 2a)
    hvac/ultrasonic/zone2     {"occupied":true/false}   (Room B - 2b)
    hvac/ultrasonic/zone3     {"occupied":true/false}   (Room A - 1)

  MQTT topics this board SUBSCRIBES to (commands from the PC):
    hvac/servo/main           {"angle":135}
    hvac/servo/roomB          {"angle":45}
    hvac/ac                   {"duty":255}   (PWM duty, 0-255)
*/

#include <SPI.h>
#include <MFRC522.h>
#include <ESP32Servo.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <PubSubClient.h>
#include <DHT.h>
#include "secrets.h"   // needs: ssid, password, mqtt_server, mqtt_port, mqtt_user, mqtt_pass

// ---------------------------------------------------------------------------
// RFID reader
// ---------------------------------------------------------------------------
constexpr uint8_t RFID_SS_PIN = 21;
constexpr uint8_t RFID_RST_PIN = 22;
constexpr uint8_t RFID_SCK_PIN = 5;
constexpr uint8_t RFID_MISO_PIN = 19;
constexpr uint8_t RFID_MOSI_PIN = 23;
MFRC522 rfid(RFID_SS_PIN, RFID_RST_PIN);

struct AuthorizedCard {
  const char *name;
  const char *uid;
  char room;   // 'A' or 'B'
};

const AuthorizedCard AUTHORIZED_CARDS[] = {
  {"Person A", "39 74 FF 1F", 'A'},
  {"Person B", "E3 67 6F 9E", 'B'}
};
constexpr size_t AUTHORIZED_CARD_COUNT =
  sizeof(AUTHORIZED_CARDS) / sizeof(AUTHORIZED_CARDS[0]);

String lastRfidUid;
bool rfidCardRemoved = true;
uint32_t lastRfidScanMs = 0;
constexpr uint32_t SAME_CARD_COOLDOWN_MS = 2000;

// ---------------------------------------------------------------------------
// Airflow servos
// ---------------------------------------------------------------------------
const int ROOM_SELECTOR_SERVO_PIN = 25;
Servo roomSelectorServo;
int currentServoAngle = -1;

const int ROOM1_SERVO_PIN = 26;
Servo room1Servo;
int currentRoomBServoAngle = -1;

// ---------------------------------------------------------------------------
// Temperature sensors (DHT11)
// ---------------------------------------------------------------------------
constexpr uint8_t DHT_ROOM1_PIN = 4;
constexpr uint8_t DHT_ROOM2_PIN = 32;
constexpr uint8_t DHT_TYPE = DHT11;

DHT dhtRoom1(DHT_ROOM1_PIN, DHT_TYPE);
DHT dhtRoom2(DHT_ROOM2_PIN, DHT_TYPE);

constexpr unsigned long DHT_READ_INTERVAL_MS = 2000;
unsigned long lastDhtReadMs = 0;

// ---------------------------------------------------------------------------
// Peltier power -- REAL PWM control (0-255 duty)
// ---------------------------------------------------------------------------
constexpr uint8_t PELTIER_POWER_SIGNAL_PIN = 18;
constexpr uint32_t PELTIER_PWM_FREQ_HZ = 5000;
constexpr uint8_t PELTIER_PWM_RESOLUTION_BITS = 8;
uint8_t currentPeltierDuty = 0;

// ---------------------------------------------------------------------------
// Three ultrasonic zones:
// Zone 1 = 2a (Room B)
// Zone 2 = 2b (Room B)
// Zone 3 = 1  (Room A)
// ---------------------------------------------------------------------------
#define TRIG1 27
#define ECHO1 33
#define TRIG2 12
#define ECHO2 35
#define TRIG3 14
#define ECHO3 34

const float FILTER_ALPHA = 0.50F;
const unsigned long SAMPLE_RATE = 250;    // Reads once every 1000ms (1 second)
const unsigned long ECHO_TIMEOUT = 10000;  // 25ms timeout (~4 meters)
const float SOUND_SPEED = 0.0343F;
const int SENSOR_DELAY_MS = 30;             // 30ms gap between pings
const int REQUIRED_OCCUPIED_VOTES = 6; 
const unsigned long OCCUPANCY_WINDOW = 2500;    
const unsigned long OCCUPIED_REPUBLISH_INTERVAL_MS = 2000;  // re-send "still occupied"
                                                              // this often, so Python's
                                                              // timer keeps refreshing
const float HYSTERESIS = 2.0F;

const float ROOM_A_MAX_DISTANCE = 30.0F;   // Room 1
const float ROOM_B_MAX_DISTANCE = 15.0F;   // Room 2a & 2b

struct Zone {
  float filtered = 30.0F;
  bool occupied = false;

  unsigned long occupiedVoteTimes[REQUIRED_OCCUPIED_VOTES * 2];
  unsigned long emptyVoteTimes[REQUIRED_OCCUPIED_VOTES * 2];

  int occupiedIndex = 0;
  int emptyIndex = 0;

  unsigned long lastPublishMs = 0;   // for periodic "still occupied" republishing
};

Zone zone1, zone2, zone3;
unsigned long lastUltrasonicSampleMs = 0;

// ---------------------------------------------------------------------------
// MQTT
// ---------------------------------------------------------------------------
WiFiClientSecure espClient;
PubSubClient mqttClient(espClient);

const char *CHECKIN_TOPIC = "hvac/checkin";
const char *ZONE1_TOPIC = "hvac/ultrasonic/zone1";
const char *ZONE2_TOPIC = "hvac/ultrasonic/zone2";
const char *ZONE3_TOPIC = "hvac/ultrasonic/zone3";
const char *MAIN_SERVO_TOPIC = "hvac/servo/main";
const char *ROOMB_SERVO_TOPIC = "hvac/servo/roomB";
const char *AC_TOPIC = "hvac/ac";
const char *ROOM1_TEMP_TOPIC = "hvac/temp/room1";
const char *ROOM2_TEMP_TOPIC = "hvac/temp/room2";

void connectWifi() {
  WiFi.begin(ssid, password);
  Serial.print("Connecting to WiFi");
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }
  Serial.println("\nWiFi connected.");
}

void setServoAngle(int angle) {
  if (currentServoAngle == angle) return;
  currentServoAngle = angle;
  roomSelectorServo.write(angle);
  Serial.printf("[SERVO] main -> %d degrees\n", angle);
}

void setRoomBServoAngle(int angle) {
  if (currentRoomBServoAngle == angle) return;
  currentRoomBServoAngle = angle;
  room1Servo.write(angle);
  Serial.printf("[SERVO] Room B split -> %d degrees\n", angle);
}

void mqttCallback(char *topic, byte *payload, unsigned int length) {
  String msg;
  for (unsigned int i = 0; i < length; i++) msg += (char)payload[i];
  String t = String(topic);

  if (t == MAIN_SERVO_TOPIC) {
    int idx = msg.indexOf(':');
    int angle = msg.substring(idx + 1).toInt();
    setServoAngle(angle);
  } else if (t == ROOMB_SERVO_TOPIC) {
    int idx = msg.indexOf(':');
    int angle = msg.substring(idx + 1).toInt();
    setRoomBServoAngle(angle);
  } else if (t == AC_TOPIC) {
    int idx = msg.indexOf(':');
    int duty = msg.substring(idx + 1).toInt();
    duty = constrain(duty, 0, 255);
    currentPeltierDuty = duty;
    ledcWrite(PELTIER_POWER_SIGNAL_PIN, duty);
    Serial.printf("[PELTIER] PWM duty -> %d/255\n", duty);
  }
}

void connectMqtt() {
  while (!mqttClient.connected()) {
    Serial.print("Connecting to HiveMQ...");
    if (mqttClient.connect("esp32-hvac-bridge", mqtt_user, mqtt_pass)) {
      Serial.println("connected.");
      mqttClient.subscribe(MAIN_SERVO_TOPIC);
      mqttClient.subscribe(ROOMB_SERVO_TOPIC);
      mqttClient.subscribe(AC_TOPIC);
    } else {
      Serial.printf("failed, rc=%d\n", mqttClient.state());
      delay(2000);
    }
  }
}

// ---------------------------------------------------------------------------
// RFID handling
// ---------------------------------------------------------------------------
String readRfidUid() {
  String uid = "";
  for (byte i = 0; i < rfid.uid.size; ++i) {
    if (rfid.uid.uidByte[i] < 0x10) uid += '0';
    uid += String(rfid.uid.uidByte[i], HEX);
    if (i + 1 < rfid.uid.size) uid += ' ';
  }
  uid.toUpperCase();
  return uid;
}

const AuthorizedCard *findAuthorizedCard(const String &uid) {
  for (size_t i = 0; i < AUTHORIZED_CARD_COUNT; ++i) {
    if (uid.equalsIgnoreCase(AUTHORIZED_CARDS[i].uid)) return &AUTHORIZED_CARDS[i];
  }
  return nullptr;
}

void serviceRfidReader() {
  if (!rfid.PICC_IsNewCardPresent()) {
    rfidCardRemoved = true;
    return;
  }

  Serial.println("[RFID] Card presence detected, attempting to read serial...");

  if (!rfid.PICC_ReadCardSerial()) {
    Serial.println("[RFID] ReadCardSerial() FAILED.");
    return;
  }

  String scannedUid = readRfidUid();
  uint32_t nowMs = millis();

  bool sameCardTooSoon = scannedUid == lastRfidUid &&
    ((!rfidCardRemoved) || (lastRfidScanMs != 0 && nowMs - lastRfidScanMs < SAME_CARD_COOLDOWN_MS));

  if (sameCardTooSoon) {
    rfid.PICC_HaltA();
    rfid.PCD_StopCrypto1();
    return;
  }

  rfidCardRemoved = false;
  lastRfidUid = scannedUid;
  lastRfidScanMs = nowMs;

  const AuthorizedCard *card = findAuthorizedCard(scannedUid);
  if (card == nullptr) {
    Serial.print("[RFID] Unknown card. UID: ");
    Serial.println(scannedUid);
  } else {
    String json = "{\"room\":\"" + String(card->room) + "\"}";
    mqttClient.publish(CHECKIN_TOPIC, json.c_str());
    Serial.printf("[RFID] %s scanned -> Room %c (published)\n", card->name, card->room);
  }

  rfid.PICC_HaltA();
  rfid.PCD_StopCrypto1();
}

// ---------------------------------------------------------------------------
// Ultrasonic zones
// ---------------------------------------------------------------------------
float getDistance(int trigPin, int echoPin) {
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);
  unsigned long duration = pulseIn(echoPin, HIGH, ECHO_TIMEOUT);
  if (duration == 0) return -1.0F;
  return duration * SOUND_SPEED / 2.0F;
}

void processReading(Zone &zone, float rawDistance, float maxDistance, bool useHysteresis, const char *topic, const char *zoneLabel) {
  if (rawDistance < 0.0F) return;

  zone.filtered = FILTER_ALPHA * rawDistance + (1.0F - FILTER_ALPHA) * zone.filtered;

  bool occupiedVote;

  if (useHysteresis && zone.occupied) {
    occupiedVote = zone.filtered <= maxDistance + HYSTERESIS;
  } else {
    occupiedVote = zone.filtered <= maxDistance;
  }

  unsigned long currentTime = millis();

  if (occupiedVote) {
    zone.occupiedVoteTimes[zone.occupiedIndex] = currentTime;
    zone.occupiedIndex++;
    if (zone.occupiedIndex >= REQUIRED_OCCUPIED_VOTES * 2) zone.occupiedIndex = 0;
  } else {
    zone.emptyVoteTimes[zone.emptyIndex] = currentTime;
    zone.emptyIndex++;
    if (zone.emptyIndex >= REQUIRED_OCCUPIED_VOTES * 2) zone.emptyIndex = 0;
  }

  int occupiedVotes = 0;
  int emptyVotes = 0;

  for (int i = 0; i < REQUIRED_OCCUPIED_VOTES * 2; i++) {
    if (currentTime - zone.occupiedVoteTimes[i] <= OCCUPANCY_WINDOW) occupiedVotes++;
    if (currentTime - zone.emptyVoteTimes[i] <= OCCUPANCY_WINDOW) emptyVotes++;
  }

  bool previousState = zone.occupied;

  if (occupiedVotes >= REQUIRED_OCCUPIED_VOTES) zone.occupied = true;
  if (emptyVotes >= REQUIRED_OCCUPIED_VOTES) zone.occupied = false;

  bool stateChanged = (zone.occupied != previousState);
  bool dueForHeartbeat = zone.occupied &&
                          (currentTime - zone.lastPublishMs >= OCCUPIED_REPUBLISH_INTERVAL_MS);

  if (stateChanged || dueForHeartbeat) {
    String json = String("{\"occupied\":") + (zone.occupied ? "true" : "false") + "}";
    mqttClient.publish(topic, json.c_str());
    zone.lastPublishMs = currentTime;

    if (stateChanged) {
      Serial.printf("[STATE CHANGE] Zone %s -> %s\n", zoneLabel, zone.occupied ? "occupied" : "clear");
    } else {
      Serial.printf("[HEARTBEAT] Zone %s still occupied (republished)\n", zoneLabel);
    }
  }
}

void serviceUltrasonicSensors() {
  unsigned long nowMs = millis();
  if (nowMs - lastUltrasonicSampleMs < SAMPLE_RATE) return;
  lastUltrasonicSampleMs = nowMs;

  float d1 = getDistance(TRIG1, ECHO1); // Zone 2a
  delay(SENSOR_DELAY_MS);
  
  float d2 = getDistance(TRIG2, ECHO2); // Zone 2b
  delay(SENSOR_DELAY_MS);
  
  float d3 = getDistance(TRIG3, ECHO3); // Zone 1

  // Clean serial log showing 2a, 2b, and 1 respectively
  Serial.printf("[ULTRASONIC] Distances: Zone 2a=%.1f cm | Zone 2b=%.1f cm | Zone 1=%.1f cm\n", d1, d2, d3);

  processReading(zone1, d1, ROOM_B_MAX_DISTANCE, true, ZONE1_TOPIC, "2a");
  processReading(zone2, d2, ROOM_B_MAX_DISTANCE, true, ZONE2_TOPIC, "2b");
  processReading(zone3, d3, ROOM_A_MAX_DISTANCE, false, ZONE3_TOPIC, "1");
}

// ---------------------------------------------------------------------------
// Temperature sensors
// ---------------------------------------------------------------------------
void serviceTemperatureSensors() {
  unsigned long nowMs = millis();
  if (nowMs - lastDhtReadMs < DHT_READ_INTERVAL_MS) return;
  lastDhtReadMs = nowMs;

  float temp1 = dhtRoom1.readTemperature();
  float hum1 = dhtRoom1.readHumidity();
  if (!isnan(temp1) && !isnan(hum1)) {
    String json = "{\"temp_c\":" + String(temp1, 1) + ",\"humidity\":" + String(hum1, 1) + "}";
    mqttClient.publish(ROOM1_TEMP_TOPIC, json.c_str());
  }

  float temp2 = dhtRoom2.readTemperature();
  float hum2 = dhtRoom2.readHumidity();
  if (!isnan(temp2) && !isnan(hum2)) {
    String json = "{\"temp_c\":" + String(temp2, 1) + ",\"humidity\":" + String(hum2, 1) + "}";
    mqttClient.publish(ROOM2_TEMP_TOPIC, json.c_str());
  }
}

void setup() {
  Serial.begin(115200);

  pinMode(TRIG1, OUTPUT);
  pinMode(ECHO1, INPUT);
  pinMode(TRIG2, OUTPUT);
  pinMode(ECHO2, INPUT);
  pinMode(TRIG3, OUTPUT);
  pinMode(ECHO3, INPUT);

  digitalWrite(TRIG1, LOW);
  digitalWrite(TRIG2, LOW);
  digitalWrite(TRIG3, LOW);

  SPI.begin(RFID_SCK_PIN, RFID_MISO_PIN, RFID_MOSI_PIN, RFID_SS_PIN);
  rfid.PCD_Init();
  rfid.PCD_SetAntennaGain(MFRC522::RxGain_max);

  roomSelectorServo.attach(ROOM_SELECTOR_SERVO_PIN);
  room1Servo.attach(ROOM1_SERVO_PIN);
  setServoAngle(60);
  setRoomBServoAngle(60);

  for (int i = 0; i < REQUIRED_OCCUPIED_VOTES * 2; i++) {
    zone1.occupiedVoteTimes[i] = 0;
    zone1.emptyVoteTimes[i] = 0;
    zone2.occupiedVoteTimes[i] = 0;
    zone2.emptyVoteTimes[i] = 0;
    zone3.occupiedVoteTimes[i] = 0;
    zone3.emptyVoteTimes[i] = 0;
  }

  dhtRoom1.begin();
  dhtRoom2.begin();

  ledcAttach(PELTIER_POWER_SIGNAL_PIN, PELTIER_PWM_FREQ_HZ, PELTIER_PWM_RESOLUTION_BITS);
  ledcWrite(PELTIER_POWER_SIGNAL_PIN, 0);

  connectWifi();
  espClient.setInsecure();
  mqttClient.setServer(mqtt_server, mqtt_port);
  mqttClient.setCallback(mqttCallback);
  connectMqtt();

  Serial.println("Hardware bridge ready.");
}

void loop() {
  if (!mqttClient.connected()) connectMqtt();
  mqttClient.loop();

  serviceRfidReader();
  serviceUltrasonicSensors();
  serviceTemperatureSensors();
}
