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

// --- PID VARIABLES ---
bool pidEnabled = true;           // true = PID controls PWM automatically,
                                   // false = manual PWM override (old behavior)

float Kp = 128.0;   // scaled so 2 degrees C error = full PWM range (0-255)
float Ki = 0.0;
float Kd = 0.0;

float target_temperature = NAN;   // set via Serial ('T:value' or 'ambient' at startup)

float integral = 0;
float previous_error = 0;
bool haveLastError = false;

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
  Serial.println("PID mode is ON by default.");
  Serial.println("Commands:");
  Serial.println("  T:value   -> set target temperature (C), enables PID mode");
  Serial.println("  P:value   -> set Kp, enables PID mode");
  Serial.println("  I:value   -> set Ki, enables PID mode");
  Serial.println("  D:value   -> set Kd, enables PID mode");
  Serial.println("  A plain number (0-255) -> MANUAL override, disables PID mode");
  Serial.println("  MANUAL    -> switch to manual mode without changing PWM");
  Serial.println("  AUTO      -> switch back to PID mode");
  Serial.println();

  // --- Measure ambient temperature as a reference before asking for target ---
  Serial.println("Measuring ambient temperature (Peltier stays off)...");
  float sum = 0;
  int validReadings = 0;
  for (int i = 0; i < 10; i++) {
    float t = dht.readTemperature();
    if (!isnan(t)) {
      sum += t;
      validReadings++;
    }
    delay(1000);
  }
  float measured_ambient = (validReadings > 0) ? (sum / validReadings) : 22.0;
  Serial.print("Measured ambient: ");
  Serial.print(measured_ambient);
  Serial.println(" C");

  Serial.println("Enter your target temperature (C), or type 'ambient' to use the measured value:");
  while (Serial.available() == 0) {
    delay(100);
  }
  String input = Serial.readStringUntil('\n');
  input.trim();

  if (input.equalsIgnoreCase("ambient")) {
    target_temperature = measured_ambient;
  } else {
    target_temperature = input.toFloat();
    if (target_temperature == 0 && input != "0") {
      Serial.println("Could not parse input, defaulting to measured ambient.");
      target_temperature = measured_ambient;
    }
  }

  Serial.print("Target temperature set to: ");
  Serial.print(target_temperature);
  Serial.println(" C");
  Serial.println("Type a PWM value (0 to 255) to adjust power manually, or use P:/I:/D:/T: to tune PID.");
}

void loop() {
  // -------------------------------------------------------------
  // 1. LISTEN FOR SERIAL INPUT (manual override OR PID tuning)
  // -------------------------------------------------------------
  if (Serial.available() > 0) {
    String line = Serial.readStringUntil('\n');
    line.trim();

    if (line.length() > 0) {
      int colonIndex = line.indexOf(':');
      char prefix = line.charAt(0);

      if (line.equalsIgnoreCase("AUTO")) {
        pidEnabled = true;
        Serial.println(">>> PID mode ENABLED <<<");
      }
      else if (line.equalsIgnoreCase("MANUAL")) {
        pidEnabled = false;
        Serial.println(">>> MANUAL mode ENABLED (PWM held at current value) <<<");
      }
      else if (colonIndex != -1 && (prefix == 'P' || prefix == 'p' ||
                                     prefix == 'I' || prefix == 'i' ||
                                     prefix == 'D' || prefix == 'd' ||
                                     prefix == 'T' || prefix == 't')) {
        float value = line.substring(colonIndex + 1).toFloat();
        pidEnabled = true;  // any gain/target change re-enables PID mode

        if (prefix == 'P' || prefix == 'p') {
          Kp = value;
          Serial.print("Kp updated to: "); Serial.println(Kp);
        } else if (prefix == 'I' || prefix == 'i') {
          Ki = value;
          Serial.print("Ki updated to: "); Serial.println(Ki);
        } else if (prefix == 'D' || prefix == 'd') {
          Kd = value;
          Serial.print("Kd updated to: "); Serial.println(Kd);
        } else if (prefix == 'T' || prefix == 't') {
          target_temperature = value;
          Serial.print("Target updated to: "); Serial.println(target_temperature);
        }
      }
      else {
        // Fallback: treat as a plain PWM number -> MANUAL override (original behavior)
        int input = line.toInt();
        currentPwm = constrain(input, 0, 255);
        analogWrite(PELTIER_PIN, currentPwm);
        pidEnabled = false;

        float percentage = (currentPwm / 255.0) * 100.0;
        Serial.println();
        Serial.print(">>> MANUAL POWER CHANGE -> PWM: ");
        Serial.print(currentPwm);
        Serial.print(" (");
        Serial.print(percentage, 1);
        Serial.println("%) <<<");
        Serial.println();
      }
    }
  }

  // -------------------------------------------------------------
  // 2. TIMED SENSOR READ, PID CALCULATION, AND STATUS PRINTING
  // -------------------------------------------------------------
  unsigned long currentMillis = millis();

  if (currentMillis - lastSensorRead >= sensorInterval) {
    float dt = (currentMillis - lastSensorRead) / 1000.0;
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

    float error = NAN;

    if (!isnan(temperature) && !isnan(humidity)) {
      if (pidEnabled) {
        error = temperature - target_temperature;

        integral += error * dt;
        integral = constrain(integral, -50, 50);  // anti-windup -- rescale if Ki grows large

        float derivative = 0;
        if (haveLastError && dt > 0) {
          derivative = (error - previous_error) / dt;
        }
        previous_error = error;
        haveLastError = true;

        float output = Kp*error + Ki*integral + Kd*derivative;
        currentPwm = constrain((int)output, 0, 255);
        analogWrite(PELTIER_PIN, currentPwm);
      }
      // if pidEnabled is false, currentPwm stays whatever manual value was last set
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

    Serial.print(" | Mode: ");
    Serial.print(pidEnabled ? "PID" : "MANUAL");
    Serial.print(" | Target: ");
    Serial.print(target_temperature);
    Serial.print(" C | Error: ");
    Serial.print(isnan(error) ? 0 : error);
    Serial.print(" | Peltier PWM: ");
    Serial.print(currentPwm);
    Serial.print(" (");
    Serial.print(percentage, 1);
    Serial.print("%)");
    Serial.print(" | Kp="); Serial.print(Kp);
    Serial.print(" Ki="); Serial.print(Ki);
    Serial.print(" Kd="); Serial.println(Kd);
  }
}
