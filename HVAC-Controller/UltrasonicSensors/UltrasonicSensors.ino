#include <ESP32Servo.h>

/*
  ESP32 Dual Ultrasonic HVAC Demo
*/

#define TRIG1 27
#define ECHO1 33

#define TRIG2 25
#define ECHO2 26

// Servo controlling airflow within Room 1
const int ROOM1_SERVO_PIN = 13;
Servo room1Servo;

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

const float ROOM_MAX_DISTANCE = 15.0;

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

void processReading(Zone &zone, float rawDistance, float maxDistance)
{
  if (rawDistance < 0)
  {
    return;
  }

  zone.filtered = FILTER_ALPHA * rawDistance + (1.0 - FILTER_ALPHA) * zone.filtered;

  updateOccupancy(zone, maxDistance);
}

// Setup

void setup()
{
  Serial.begin(115200);

  pinMode(TRIG1, OUTPUT);
  pinMode(ECHO1, INPUT);

  pinMode(TRIG2, OUTPUT);
  pinMode(ECHO2, INPUT);

  room1Servo.attach(ROOM1_SERVO_PIN);
  room1Servo.write(90);

  for (int i = 0; i < REQUIRED_OCCUPIED_VOTES * 2; i++)
  {
    zone1.occupiedVoteTimes[i] = 0;
    zone1.emptyVoteTimes[i] = 0;

    zone2.occupiedVoteTimes[i] = 0;
    zone2.emptyVoteTimes[i] = 0;
  }
}

// Main Loop

void loop()
{
  float rawDistance1 = getDistance(TRIG1, ECHO1);

  delayMicroseconds(SENSOR_DELAY);

  float rawDistance2 = getDistance(TRIG2, ECHO2);

  processReading(zone1, rawDistance1, ROOM_MAX_DISTANCE);
  processReading(zone2, rawDistance2, ROOM_MAX_DISTANCE);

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

    Serial.println(ROOM_MAX_DISTANCE);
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

    Serial.println("--------------------------------------");
  }

  delay(SAMPLE_RATE);
}