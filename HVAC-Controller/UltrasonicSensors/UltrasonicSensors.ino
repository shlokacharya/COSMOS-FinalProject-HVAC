#include <ESP32Servo.h>

/*
  ESP32 Dual Ultrasonic HVAC Demo
*/

#define TRIG1 27
#define ECHO1 33

#define TRIG2 25
#define ECHO2 26

#define TRIG3 14
#define ECHO3 12

// Servo controlling airflow within Room 1
const int ROOM1_SERVO_PIN = 13;
Servo room1Servo;

// Servo controlling airflow between Room 1 and Room 2
const int ROOM_SELECTOR_SERVO_PIN = 15;
Servo roomSelectorServo;

const float HYSTERESIS = 2.0;

const float FILTER_ALPHA = 0.50;

const unsigned long OCCUPANCY_WINDOW = 2500;
const int REQUIRED_OCCUPIED_VOTES = 6;

const unsigned long SAMPLE_RATE = 250; //250 ms

const int TRIGGER_PULSE_TIME = 10;
const unsigned long ECHO_TIMEOUT = 10000;
const float SOUND_SPEED = 0.0343;
const int SENSOR_DELAY = 500;

const bool SERIAL_PLOTTER = false;

const float INITIAL_FILTERED_DISTANCE = 30.0;

const float MOVEMENT_THRESHOLD = 0.3;
const unsigned long NO_MOVEMENT_TIMEOUT = 300000; // 5 minutes

const float ROOM1_MIN_DISTANCE = 2.0;
const float ROOM1_MAX_DISTANCE = 15.0;
const float ROOM2_MIN_DISTANCE = 2.0;
const float ROOM2_MAX_DISTANCE = 30.0;

bool acOn = false;
unsigned long lastMovementTime = 0;

// Zone Structure

struct Zone
{
  float filtered = INITIAL_FILTERED_DISTANCE;

  bool occupied = false;

  unsigned long occupiedVoteTimes[REQUIRED_OCCUPIED_VOTES * 2];
  unsigned long emptyVoteTimes[REQUIRED_OCCUPIED_VOTES * 2];

  int occupiedIndex = 0;
  int emptyIndex = 0;
};

Zone zone1;
Zone zone2;
Zone zone3;

// Distance Reading

float getDistance(int trigPin, int echoPin)
{
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);

  digitalWrite(trigPin, HIGH);
  delayMicroseconds(TRIGGER_PULSE_TIME);

  digitalWrite(trigPin, LOW);

  long duration = pulseIn(echoPin, HIGH, ECHO_TIMEOUT);

  if (duration == 0)
  {
    return -1;
  }

  return duration * SOUND_SPEED / 2.0;
}

// Update Occupancy Voting

void updateOccupancy(Zone &zone, float maxDistance)
{
  bool occupiedVote;

  if (zone.occupied)
  {
    occupiedVote = (zone.filtered < maxDistance + HYSTERESIS);
  }
  else
  {
    occupiedVote = (zone.filtered < maxDistance);
  }

  unsigned long currentTime = millis();

  if (occupiedVote)
  {
    zone.occupiedVoteTimes[zone.occupiedIndex] = currentTime;

    zone.occupiedIndex++;

    if (zone.occupiedIndex >= REQUIRED_OCCUPIED_VOTES * 2)
    {
      zone.occupiedIndex = 0;
    }
  }
  else
  {
    zone.emptyVoteTimes[zone.emptyIndex] = currentTime;

    zone.emptyIndex++;

    if (zone.emptyIndex >= REQUIRED_OCCUPIED_VOTES * 2)
    {
      zone.emptyIndex = 0;
    }
  }

  int occupiedVotes = 0;
  int emptyVotes = 0;

  for (int i = 0; i < REQUIRED_OCCUPIED_VOTES * 2; i++)
  {
    if (currentTime - zone.occupiedVoteTimes[i] <= OCCUPANCY_WINDOW)
    {
      occupiedVotes++;
    }

    if (currentTime - zone.emptyVoteTimes[i] <= OCCUPANCY_WINDOW)
    {
      emptyVotes++;
    }
  }

  if (occupiedVotes >= REQUIRED_OCCUPIED_VOTES)
  {
    zone.occupied = true;
  }

  if (emptyVotes >= REQUIRED_OCCUPIED_VOTES)
  {
    zone.occupied = false;
  }
}

// Process Sensor Reading

void processReading(Zone &zone, float rawDistance, float minDistance, float maxDistance)
{
  if (rawDistance < 0)
  {
    return;
  }

  float oldFiltered = zone.filtered;

  zone.filtered = FILTER_ALPHA * rawDistance + (1.0 - FILTER_ALPHA) * zone.filtered;

  if (zone.filtered >= minDistance && zone.filtered <= maxDistance && abs(zone.filtered - oldFiltered) >= MOVEMENT_THRESHOLD)
  {
    lastMovementTime = millis();
  }

  updateOccupancy(zone, maxDistance);
}

void updateAC()
{
  if (millis() - lastMovementTime <= NO_MOVEMENT_TIMEOUT)
  {
    if (!acOn)
    {
      acOn = true;
    }
  }
  else
  {
    if (acOn)
    {
      acOn = false;
    }
  }
}

// Setup

void setup()
{
  Serial.begin(115200);

  pinMode(TRIG1, OUTPUT);
  pinMode(ECHO1, INPUT);

  pinMode(TRIG2, OUTPUT);
  pinMode(ECHO2, INPUT);

  pinMode(TRIG3, OUTPUT);
  pinMode(ECHO3, INPUT);

  room1Servo.attach(ROOM1_SERVO_PIN);
  room1Servo.write(90);

  roomSelectorServo.attach(ROOM_SELECTOR_SERVO_PIN);
  roomSelectorServo.write(90);

  for (int i = 0; i < REQUIRED_OCCUPIED_VOTES * 2; i++)
  {
    zone1.occupiedVoteTimes[i] = 0;
    zone1.emptyVoteTimes[i] = 0;

    zone2.occupiedVoteTimes[i] = 0;
    zone2.emptyVoteTimes[i] = 0;

    zone3.occupiedVoteTimes[i] = 0;
    zone3.emptyVoteTimes[i] = 0;
  }
}

// Main Loop

void loop()
{
  float rawDistance1 = getDistance(TRIG1, ECHO1);

  delayMicroseconds(SENSOR_DELAY);

  float rawDistance2 = getDistance(TRIG2, ECHO2);

  delayMicroseconds(SENSOR_DELAY);

  float rawDistance3 = getDistance(TRIG3, ECHO3);

  processReading(zone1, rawDistance1, ROOM1_MIN_DISTANCE, ROOM1_MAX_DISTANCE);
  processReading(zone2, rawDistance2, ROOM1_MIN_DISTANCE, ROOM1_MAX_DISTANCE);
  processReading(zone3, rawDistance3, ROOM2_MIN_DISTANCE, ROOM2_MAX_DISTANCE);

  updateAC();

  if (SERIAL_PLOTTER)
  {
    // Serial Plotter mode:
    // Raw 1, Filtered 1, Raw 2, Filtered 2, Raw 3, Filtered 3, Baseline
    Serial.print(rawDistance1);
    Serial.print(",");

    Serial.print(zone1.filtered);
    Serial.print(",");

    Serial.print(rawDistance2);
    Serial.print(",");

    Serial.print(zone2.filtered);
    Serial.print(",");

    Serial.print(rawDistance3);
    Serial.print(",");

    Serial.print(zone3.filtered);
    Serial.print(",");

    Serial.println(ROOM1_MAX_DISTANCE);
  }
  else
  {
    Serial.print("Zone 1 Raw: ");
    Serial.print(rawDistance1, 1);
    Serial.print(" cm\t");

    Serial.print("Zone 1 Filtered: ");
    Serial.print(zone1.filtered, 1);
    Serial.print(" cm\t");

    Serial.print("Zone 1 Occupied: ");
    Serial.println(zone1.occupied ? "YES" : "NO");

    Serial.print("Zone 2 Raw: ");
    Serial.print(rawDistance2, 1);
    Serial.print(" cm\t");

    Serial.print("Zone 2 Filtered: ");
    Serial.print(zone2.filtered, 1);
    Serial.print(" cm\t");

    Serial.print("Zone 2 Occupied: ");
    Serial.println(zone2.occupied ? "YES" : "NO");

    Serial.print("Zone 3 Raw: ");
    Serial.print(rawDistance3, 1);
    Serial.print(" cm\t");

    Serial.print("Zone 3 Filtered: ");
    Serial.print(zone3.filtered, 1);
    Serial.print(" cm\t");

    Serial.print("Zone 3 Occupied: ");
    Serial.println(zone3.occupied ? "YES" : "NO");

    Serial.print("Room 1 Servo: ");

    if (zone1.occupied && !zone2.occupied)
    {
      Serial.println("ZONE 1");
      room1Servo.write(135);
    }
    else if (!zone1.occupied && zone2.occupied)
    {
      Serial.println("ZONE 2");
      room1Servo.write(45);
    }
    else
    {
      Serial.println("MIDDLE");
      room1Servo.write(90);
    }

    Serial.print("Room Selector Servo: ");

    if ((zone1.occupied || zone2.occupied) && !zone3.occupied)
    {
      Serial.println("ROOM 1");
      roomSelectorServo.write(135);
    }
    else if (!(zone1.occupied || zone2.occupied) && zone3.occupied)
    {
      Serial.println("ROOM 2");
      roomSelectorServo.write(45);
    }
    else
    {
      Serial.println("MIDDLE");
      roomSelectorServo.write(90);
    }

    Serial.print("AC: ");
    Serial.println(acOn ? "ON" : "OFF");

    Serial.println("--------------------------------------");
  }

  delay(SAMPLE_RATE);
}