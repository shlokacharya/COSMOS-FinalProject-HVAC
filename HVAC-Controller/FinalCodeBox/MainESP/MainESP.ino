/*
  Hardware bridge for the two-room Bayesian HVAC system.

  This board does ONLY physical I/O -- reading the RFID reader and the
  three ultrasonic zones, and moving the two servos + Peltier pin.
  ALL decision-making (the Bayesian model, room activity state machine,
  servo angle logic) now runs on your PC, in bayesian_model_v2.py.

  MQTT topics this board PUBLISHES (sensor events):
    hvac/checkin              {"room":"A"} or {"room":"B"}
    hvac/ultrasonic/zone1     {"occupied":true/false}   (Room B left)
    hvac/ultrasonic/zone2     {"occupied":true/false}   (Room B right)
    hvac/ultrasonic/zone3     {"occupied":true/false}   (Room A)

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
// Airflow servos (identical pins/angles to the original sketch)
// ---------------------------------------------------------------------------
const int ROOM_SELECTOR_SERVO_PIN = 25;
Servo roomSelectorServo;
int currentServoAngle = -1;

const int ROOM1_SERVO_PIN = 26;
Servo room1Servo;
int currentRoomBServoAngle = -1;

// ---------------------------------------------------------------------------
// Temperature sensors (DHT11) -- one per room, matching your wiring sheet
// ---------------------------------------------------------------------------
constexpr uint8_t DHT_ROOM1_PIN = 4;
constexpr uint8_t DHT_ROOM2_PIN = 32;
constexpr uint8_t DHT_TYPE = DHT11;

DHT dhtRoom1(DHT_ROOM1_PIN, DHT_TYPE);
DHT dhtRoom2(DHT_ROOM2_PIN, DHT_TYPE);

constexpr unsigned long DHT_READ_INTERVAL_MS = 2000;  // DHT11 can't be read faster than ~1Hz
unsigned long lastDhtReadMs = 0;

// ---------------------------------------------------------------------------
// Peltier power -- REAL PWM control (0-255 duty), matching how your
// original Peltier characterization data was actually collected
// ---------------------------------------------------------------------------
constexpr uint8_t PELTIER_POWER_SIGNAL_PIN = 18;
//constexpr uint8_t PELTIER_PWM_CHANNEL = 0;
constexpr uint32_t PELTIER_PWM_FREQ_HZ = 5000;
constexpr uint8_t PELTIER_PWM_RESOLUTION_BITS = 8;   // 0-255 duty range
uint8_t currentPeltierDuty = 0;

// ---------------------------------------------------------------------------
// Three ultrasonic zones
// zone1 = Room B left, zone2 = Room B right, zone3 = Room A
// ---------------------------------------------------------------------------
#define TRIG1 27
#define ECHO1 33
#define TRIG2 12
#define ECHO2 35
#define TRIG3 14
#define ECHO3 34

const float FILTER_ALPHA = 0.50F;
const unsigned long SAMPLE_RATE = 250;
const unsigned long ECHO_TIMEOUT = 10000;
const float SOUND_SPEED = 0.0343F;
const int SENSOR_DELAY = 500;
const float MOVEMENT_THRESHOLD = 0.3F;
const int REQUIRED_OCCUPIED_VOTES = 6;
const float HYSTERESIS = 2.0;

const float ROOM_A_MAX_DISTANCE = 15.0F;   // Room A zone
const float ROOM_B_MAX_DISTANCE = 30.0F;   // Room B zones (left + right)

struct Zone {
  float filtered = 30.0F;
  bool occupied = false;
  uint8_t nearVotes = 0;
  uint8_t clearVotes = 0;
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
// RFID handling -- publishes a check-in event on every valid scan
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
    Serial.println("[RFID] Card detected but ReadCardSerial() FAILED -- "
                    "antenna sees something, but couldn't read its UID.");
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
// Ultrasonic zones -- publishes only on occupied-state CHANGES, using the
// same filtering + vote-based hysteresis as the original sketch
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

void processReading(Zone &zone, float rawDistance, float maxDistance, const char *topic) {
  if (rawDistance < 0.0F) return;

  float oldFiltered = zone.filtered;
  zone.filtered = FILTER_ALPHA * rawDistance + (1.0F - FILTER_ALPHA) * zone.filtered;

  bool movementDetected =
    zone.filtered <= (maxDistance - HYSTERESIS) &&
    fabs(zone.filtered - oldFiltered) >= MOVEMENT_THRESHOLD;

  bool wasOccupied = zone.occupied;

  if (movementDetected) {
    zone.nearVotes++;
    zone.clearVotes = 0;
  } else if (zone.filtered > maxDistance) {
    zone.clearVotes++;
    zone.nearVotes = 0;
  }

  if (zone.nearVotes >= REQUIRED_OCCUPIED_VOTES) zone.occupied = true;
  if (zone.clearVotes >= REQUIRED_OCCUPIED_VOTES) zone.occupied = false;

  if (zone.occupied != wasOccupied) {
    String json = String("{\"occupied\":") + (zone.occupied ? "true" : "false") + "}";
    mqttClient.publish(topic, json.c_str());
    Serial.printf("[ULTRASONIC] %s -> %s (published)\n", topic,
                  zone.occupied ? "occupied" : "clear");
  }
}

void serviceUltrasonicSensors() {
  unsigned long nowMs = millis();
  if (nowMs - lastUltrasonicSampleMs < SAMPLE_RATE) return;
  lastUltrasonicSampleMs = nowMs;

  float d1 = getDistance(TRIG1, ECHO1);
  delayMicroseconds(SENSOR_DELAY);
  float d2 = getDistance(TRIG2, ECHO2);
  delayMicroseconds(SENSOR_DELAY);
  float d3 = getDistance(TRIG3, ECHO3);
  Serial.printf("Raw distances: Z1=%.2f cm, Z2=%.2f cm, Z3=%.2f cm\n", d1, d2, d3);

  processReading(zone1, d1, ROOM_B_MAX_DISTANCE, ZONE1_TOPIC);
  processReading(zone2, d2, ROOM_B_MAX_DISTANCE, ZONE2_TOPIC);
  processReading(zone3, d3, ROOM_A_MAX_DISTANCE, ZONE3_TOPIC);
}

// ---------------------------------------------------------------------------
// Temperature sensors -- reads both DHT11s and publishes their readings
// ---------------------------------------------------------------------------
void serviceTemperatureSensors() {
  unsigned long nowMs = millis();
  if (nowMs - lastDhtReadMs < DHT_READ_INTERVAL_MS) return;
  lastDhtReadMs = nowMs;

  float temp1 = dhtRoom1.readTemperature();
  float hum1 = dhtRoom1.readHumidity();
  if (isnan(temp1) || isnan(hum1)) {
    Serial.println("[TEMP] Room 1 DHT11 read failed (check wiring).");
  } else {
    String json = "{\"temp_c\":" + String(temp1, 1) +
                  ",\"humidity\":" + String(hum1, 1) + "}";
    mqttClient.publish(ROOM1_TEMP_TOPIC, json.c_str());
    Serial.printf("[TEMP] Room 1: %.1f C, %.1f%% humidity (published)\n", temp1, hum1);
  }

  float temp2 = dhtRoom2.readTemperature();
  float hum2 = dhtRoom2.readHumidity();
  if (isnan(temp2) || isnan(hum2)) {
    Serial.println("[TEMP] Room 2 DHT11 read failed (check wiring).");
  } else {
    String json = "{\"temp_c\":" + String(temp2, 1) +
                  ",\"humidity\":" + String(hum2, 1) + "}";
    mqttClient.publish(ROOM2_TEMP_TOPIC, json.c_str());
    Serial.printf("[TEMP] Room 2: %.1f C, %.1f%% humidity (published)\n", temp2, hum2);
  }
}

void setup() {
  pinMode(TRIG1, OUTPUT);
  pinMode(ECHO1, INPUT);

  pinMode(TRIG2, OUTPUT);
  pinMode(ECHO2, INPUT);

  pinMode(TRIG3, OUTPUT);
  pinMode(ECHO3, INPUT);
  Serial.begin(115200);

  SPI.begin(RFID_SCK_PIN, RFID_MISO_PIN, RFID_MOSI_PIN, RFID_SS_PIN);
  rfid.PCD_Init();

  // Self-test: confirms the reader is actually responding over SPI,
  // BEFORE you ever try scanning a card. Without this, a wiring problem
  // looks identical to "just haven't scanned a card yet" -- total silence.
  byte version = rfid.PCD_ReadRegister(MFRC522::VersionReg);
  Serial.print("[RFID] MFRC522 firmware version register: 0x");
  Serial.println(version, HEX);
  if (version == 0x00 || version == 0xFF) {
    Serial.println("[RFID] WARNING: reader is NOT responding. Check wiring:");
    Serial.println("        SS=21 RST=22 SCK=5 MISO=19 MOSI=23, 3.3V power, common GND.");
  } else {
    Serial.println("[RFID] Reader detected and responding correctly.");
  }

  // Force maximum antenna gain -- SPI communication with the chip can work
  // perfectly while the antenna itself is under-powered, which would make
  // card detection unreliable or completely silent even though the reader
  // chip itself is fine.
  rfid.PCD_SetAntennaGain(MFRC522::RxGain_max);
  Serial.println("[RFID] Antenna gain set to maximum.");

  roomSelectorServo.attach(ROOM_SELECTOR_SERVO_PIN);
  room1Servo.attach(ROOM1_SERVO_PIN);
  setServoAngle(90);
  setRoomBServoAngle(90);

  dhtRoom1.begin();
  dhtRoom2.begin();
  Serial.println("[TEMP] DHT11 sensors initialized (Room 1 = GPIO4, Room 2 = GPIO32).");

  ledcAttach(PELTIER_POWER_SIGNAL_PIN, PELTIER_PWM_FREQ_HZ, PELTIER_PWM_RESOLUTION_BITS);
  ledcWrite(PELTIER_POWER_SIGNAL_PIN, 0);
  Serial.println("[PELTIER] PWM configured, starting at duty 0.");

  connectWifi();
  espClient.setInsecure();
  mqttClient.setServer(mqtt_server, mqtt_port);
  mqttClient.setCallback(mqttCallback);
  connectMqtt();

  Serial.println("Hardware bridge ready. All decisions now made on your PC.");
}

void loop() {
  if (!mqttClient.connected()) connectMqtt();
  mqttClient.loop();

  serviceRfidReader();
  serviceUltrasonicSensors();
  serviceTemperatureSensors();

  // Temporary heartbeat -- confirms loop() is genuinely still running,
  // rather than silently stuck or crashed somewhere.
  static uint32_t lastHeartbeatMs = 0;
  if (millis() - lastHeartbeatMs >= 3000) {
    lastHeartbeatMs = millis();
    Serial.println("[HEARTBEAT] loop() is running.");
  }
}
