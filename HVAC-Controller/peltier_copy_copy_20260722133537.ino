#include "DHT.h"

// --- PIN DEFINITIONS ---
const int PELTIER_PIN = 18; // PWM output pin for Peltier MOSFET
#define DHTPIN 4            // Data pin for DHT sensor (GPIO 4)
#define DHTTYPE DHT11       // Change to DHT22 if sensor is white

// Initialize DHT sensor
DHT dht(DHTPIN, DHTTYPE);

// --- GLOBAL VARIABLES ---
int currentPwm = 0;              // Stores active PWM value (0 - 255)
unsigned long lastSensorRead = 0; // Timer tracking for sensor updates
const long sensorInterval = 2000; // Read sensor every 2 seconds

void setup() {
  Serial.begin(115200);
  
  // Configure Peltier Pin
  pinMode(PELTIER_PIN, OUTPUT);
  analogWrite(PELTIER_PIN, 0); // Start OFF for safety
  
  // Start DHT Sensor
  dht.begin();
  delay(2000); // CRITICAL: Allow DHT sensor 2 seconds to warm up on boot!
  
  Serial.println("=========================================");
  Serial.println("   Smart HVAC Peltier Control Online     ");
  Serial.println("=========================================");
  Serial.println("Type a PWM value (0 to 255) to adjust power.");
}

void loop() {
  // -------------------------------------------------------------
  // 1. LISTEN FOR SERIAL INPUT
  // -------------------------------------------------------------
  if (Serial.available() > 0) {
    int input = Serial.parseInt();
    
    // Clear leftover newline characters (\n)
    while (Serial.available() > 0) {
      Serial.read();
    }

    // Clamp input between 0 and 255 and apply to MOSFET
    currentPwm = constrain(input, 0, 255);
    analogWrite(PELTIER_PIN, currentPwm);
    
    float percentage = (currentPwm / 255.0) * 100.0;
    Serial.println();
    Serial.print(">>> POWER CHANGED -> PWM: ");
    Serial.print(currentPwm);
    Serial.print(" (");
    Serial.print(percentage, 1);
    Serial.println("%) <<<");
    Serial.println();
  }

  // -------------------------------------------------------------
  // 2. TIMED SENSOR & STATUS PRINTING (Every 2 Seconds)
  // -------------------------------------------------------------
  unsigned long currentMillis = millis();
  
  if (currentMillis - lastSensorRead >= sensorInterval) {
    lastSensorRead = currentMillis;
    
    // Attempt 1st read
    float humidity = dht.readHumidity();
    float temperature = dht.readTemperature();

    // RETRY LOGIC: If read failed due to Peltier interference, wait 50ms and try once more
    if (isnan(temperature) || isnan(humidity)) {
      delay(50);
      humidity = dht.readHumidity();
      temperature = dht.readTemperature();
    }

    float percentage = (currentPwm / 255.0) * 100.0;

    Serial.print("Time: ");
    Serial.print(currentMillis / 1000);
    Serial.print("s | Temp: ");
    
    if (isnan(temperature) || isnan(humidity)) {
      Serial.print("ERROR");
    } else {
      Serial.print(temperature, 1);
      Serial.print(" °C | Humidity: ");
      Serial.print(humidity, 1);
      Serial.print(" %");
    }

    Serial.print(" | Peltier PWM: ");
    Serial.print(currentPwm);
    Serial.print(" (");
    Serial.print(percentage, 1);
    Serial.println("%)");
  }
}