/*
  Hardware bridge for the two-room Bayesian HVAC system.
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
// 1. Data Structures (Must be declared FIRST before any function prototypes)
// ---------------------------------------------------------------------------
enum ControlMode {
  MODE_MANUAL,
  MODE_FEEDFORWARD,
  MODE_FEEDBACK
};

struct AuthorizedCard {
  const char *name;
  const char *uid;
  char room;   // 'A' or 'B'
};

struct Zone {
  float filtered = 30.0F;
  bool occupied = false;
  unsigned long occupiedVoteTimes[12];
  unsigned long emptyVoteTimes[12];
  int occupiedIndex = 0;
  int emptyIndex = 0;
};

// ---------------------------------------------------------------------------
// 2. Global Variables & Constants
// ---------------------------------------------------------------------------
ControlMode activeControlMode = MODE_MANUAL; // Default startup mode

int manualDutyTarget = 0;
float feedforwardDeltaT = 0.0F;

float Kp = 100.0F;
float Ki = 0.02F;
float Kd = 0.0F;
float prevTer2 = 0.0F;
unsigned long lastPidTimeMs = 0;
float Integ_ter2 = 0.0F;
float ter2 = 0.0F;
float temp2Target = 24.5F;

// RFID reader
constexpr uint8_t RFID_SS_PIN = 21;
constexpr uint8_t RFID_RST_PIN = 22;
constexpr uint8_t RFID_SCK_PIN = 5;
constexpr uint8_t RFID_MISO_PIN = 19;
constexpr uint8_t RFID_MOSI_PIN = 23;
MFRC522 rfid(RFID_SS_PIN, RFID_RST_PIN);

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

// Airflow servos
const int ROOM_SELECTOR_SERVO_PIN = 25;
Servo roomSelectorServo;
int currentServoAngle = -1;

const int ROOM1_SERVO_PIN = 26;
Servo room1Servo;
int currentRoomBServoAngle = -1;

// Temperature sensors (DHT11)
constexpr uint8_t DHT_ROOM1_PIN = 4;
constexpr uint8_t DHT_ROOM2_PIN = 32;
constexpr uint8_t DHT_TYPE = DHT11;

DHT dhtRoom1(DHT_ROOM1_PIN, DHT_TYPE);
DHT dhtRoom2(DHT_ROOM2_PIN, DHT_TYPE);

constexpr unsigned long DHT_READ_INTERVAL_MS = 2000;
unsigned long lastDhtReadMs = 0;

// Peltier power PWM
constexpr uint8_t PELTIER_POWER_SIGNAL_PIN = 18;
constexpr uint32_t PELTIER_PWM_FREQ_HZ = 5000;
constexpr uint8_t PELTIER_PWM_RESOLUTION_BITS = 8;
uint8_t currentPeltierDuty = 0;

// Ultrasonic zones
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
const int SENSOR_DELAY_MS = 30;
const int REQUIRED_OCCUPIED_VOTES = 6; 
const unsigned long OCCUPANCY_WINDOW = 2500;    
const float HYSTERESIS = 2.0F;

const float ROOM_A_MAX_DISTANCE = 30.0F;
const float ROOM_B_MAX_DISTANCE = 15.0F;

Zone zone1, zone2, zone3;
unsigned long lastUltrasonicSampleMs = 0;

// MQTT Topics
WiFiClientSecure espClient;
PubSubClient mqttClient(espClient);

const char *CHECKIN_TOPIC = "hvac/checkin";
const char *ZONE1_TOPIC = "hvac/ultrasonic/zone1";
const char *ZONE2_TOPIC = "hvac/ultrasonic/zone2";
const char *ZONE3_TOPIC = "hvac/ultrasonic/zone3";
const char *MAIN_SERVO_TOPIC = "hvac/servo/main";
const char *ROOMB_SERVO_TOPIC = "hvac/servo/roomB";
const char *AC_TOPIC = "hvac/ac";
const char *FEEDFORWARD_TOPIC = "hvac/peltier/feedforward";
const char *ROOM1_TEMP_TOPIC = "hvac/temp/room1";
const char *ROOM2_TEMP_TOPIC = "hvac/temp/room2";
const char *PELTIER_DUTY_TOPIC = "hvac/peltier/duty";   
const char *TARGET_TEMP_TOPIC = "hvac/peltier/target_temp";  
const char *KP_TOPIC = "hvac/peltier/kp";
const char *KI_TOPIC = "hvac/peltier/ki";
const char *KD_TOPIC = "hvac/peltier/kd";

// ---------------------------------------------------------------------------
// 3. Helper Functions
// ---------------------------------------------------------------------------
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

int calcFeedforwardPWM(float deltaT) {
  float pwmFloat = 156.24138F * deltaT - 4.67931F;
  int duty = (int)round(pwmFloat);
  return constrain(duty, 0, 255);
}

const AuthorizedCard *findAuthorizedCard(const String &uid) {
  for (size_t i = 0; i < AUTHORIZED_CARD_COUNT; ++i) {
    if (uid.equalsIgnoreCase(AUTHORIZED_CARDS[i].uid)) return &AUTHORIZED_CARDS[i];
  }
  return nullptr;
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
    manualDutyTarget = constrain(duty, 0, 255);
    activeControlMode = MODE_MANUAL;
    Serial.printf("[MODE CHANGE] Switched to MANUAL MODE -> Target PWM=%d/255\n", manualDutyTarget);
  } else if (t == FEEDFORWARD_TOPIC) {
    int idx = msg.indexOf(':');
    feedforwardDeltaT = msg.substring(idx + 1).toFloat();
    activeControlMode = MODE_FEEDFORWARD;
    Serial.printf("[MODE CHANGE] Switched to FEEDFORWARD MODE -> ΔT=%.2f C\n", feedforwardDeltaT);
  } else if (t == TARGET_TEMP_TOPIC) {
    int idx = msg.indexOf(':');
    temp2Target = msg.substring(idx + 1).toFloat();
    activeControlMode = MODE_FEEDBACK;
    Serial.printf("[MODE CHANGE] Switched to FEEDBACK MODE -> Target Temp=%.2f C\n", temp2Target);
  } else if (t == KP_TOPIC) {
    int idx = msg.indexOf(':');
    Kp = msg.substring(idx + 1).toFloat();
    activeControlMode = MODE_FEEDBACK;
    Serial.printf("[MODE CHANGE] Switched to FEEDBACK MODE -> Kp=%.4f\n", Kp);
  } else if (t == KI_TOPIC) {
    int idx = msg.indexOf(':');
    Ki = msg.substring(idx + 1).toFloat();
    activeControlMode = MODE_FEEDBACK;
    Serial.printf("[MODE CHANGE] Switched to FEEDBACK MODE -> Ki=%.4f\n", Ki);
  } else if (t == KD_TOPIC) {
    int idx = msg.indexOf(':');
    Kd = msg.substring(idx + 1).toFloat();
    activeControlMode = MODE_FEEDBACK;
    Serial.printf("[MODE CHANGE] Switched to FEEDBACK MODE -> Kd=%.4f\n", Kd);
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
      mqttClient.subscribe(FEEDFORWARD_TOPIC);
      mqttClient.subscribe(TARGET_TEMP_TOPIC);
      mqttClient.subscribe(KP_TOPIC);
      mqttClient.subscribe(KI_TOPIC);
      mqttClient.subscribe(KD_TOPIC);
    } else {
      Serial.printf("failed, rc=%d\n", mqttClient.state());
      delay(2000);
    }
  }
}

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

void serviceRfidReader() {
  if (!rfid.PICC_IsNewCardPresent()) {
    rfidCardRemoved = true;
    return;
  }

  if (!rfid.PICC_ReadCardSerial()) return;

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

  String json = String("{\"occupied\":") + (zone.occupied ? "true" : "false") + "}";
  mqttClient.publish(topic, json.c_str());

  if (zone.occupied != previousState) {
    Serial.printf("[STATE CHANGE] Zone %s -> %s\n", zoneLabel, zone.occupied ? "occupied" : "clear");
  }
}

void serviceUltrasonicSensors() {
  unsigned long nowMs = millis();
  if (nowMs - lastUltrasonicSampleMs < SAMPLE_RATE) return;
  lastUltrasonicSampleMs = nowMs;

  float d1 = getDistance(TRIG1, ECHO1); 
  delay(SENSOR_DELAY_MS);
  float d2 = getDistance(TRIG2, ECHO2); 
  delay(SENSOR_DELAY_MS);
  float d3 = getDistance(TRIG3, ECHO3); 

  processReading(zone1, d1, ROOM_B_MAX_DISTANCE, true, ZONE1_TOPIC, "2a");
  processReading(zone2, d2, ROOM_B_MAX_DISTANCE, true, ZONE2_TOPIC, "2b");
  processReading(zone3, d3, ROOM_A_MAX_DISTANCE, false, ZONE3_TOPIC, "1");
}

void servicePeltierControl(float currentRoom2Temp) {
  int calculatedDuty = 0;

  switch (activeControlMode) {
    case MODE_MANUAL:
      calculatedDuty = manualDutyTarget;
      Integ_ter2 = 0.0F;
      prevTer2 = 0.0F;
      break;

    case MODE_FEEDFORWARD:
      calculatedDuty = calcFeedforwardPWM(feedforwardDeltaT);
      Integ_ter2 = 0.0F;
      prevTer2 = 0.0F;
      break;

    case MODE_FEEDBACK:
      ter2 = currentRoom2Temp - temp2Target;
      Integ_ter2 += ter2;

      unsigned long nowMs = millis();
      float dt = (lastPidTimeMs == 0) ? 0 : (nowMs - lastPidTimeMs) / 1000.0F;
      lastPidTimeMs = nowMs;
      float derivative = (dt > 0) ? (ter2 - prevTer2) / dt : 0.0F;
      prevTer2 = ter2;

      calculatedDuty = (int)round(Kp * ter2 + Ki * Integ_ter2 + Kd * derivative);
      calculatedDuty = constrain(calculatedDuty, 0, 255);
      break;
  }

  currentPeltierDuty = calculatedDuty;
  ledcWrite(PELTIER_POWER_SIGNAL_PIN, currentPeltierDuty);

  String dutyJson = "{\"duty\":" + String(currentPeltierDuty) + "}";
  mqttClient.publish(PELTIER_DUTY_TOPIC, dutyJson.c_str());
}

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
    servicePeltierControl(temp2);
  }
}

void serviceModeSwitch() {
  if (!Serial.available()) return;
  String line = Serial.readStringUntil('\n');
  line.trim();
  line.toLowerCase();

  if (line == "manual") {
    activeControlMode = MODE_MANUAL;
    Serial.println("[MODE] Switched to MANUAL MODE.");
  } else if (line == "feedforward") {
    activeControlMode = MODE_FEEDFORWARD;
    Serial.println("[MODE] Switched to FEEDFORWARD MODE.");
  } else if (line == "feedback") {
    activeControlMode = MODE_FEEDBACK;
    Serial.println("[MODE] Switched to FEEDBACK MODE (PID active).");
  } else if (line.length() > 0) {
    Serial.println("[MODE] Unrecognized command. Type 'manual', 'feedforward', or 'feedback'.");
  }
}

// ---------------------------------------------------------------------------
// Setup & Loop
// ---------------------------------------------------------------------------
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

  for (int i = 0; i < 12; i++) {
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
  Serial.println("Currently in MANUAL MODE (Open-Loop default, Duty = 0/255).");
}

void loop() {
  if (!mqttClient.connected()) connectMqtt();
  mqttClient.loop();

  serviceRfidReader();
  serviceUltrasonicSensors();
  serviceTemperatureSensors();
  serviceModeSwitch();
}
