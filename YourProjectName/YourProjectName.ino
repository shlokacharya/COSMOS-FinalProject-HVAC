/*
  ============================================================
  Project Name : YourProjectName
  Description  : Blinks an onboard/external LED at a fixed interval.
                 This sketch is a starting template — replace the
                 placeholders below with your own project details.
  Author       : Your Name
  Created      : YYYY-MM-DD
  License      : See LICENSE file in repo root
  Repo         : https://github.com/YourUsername/YourRepoName
  ============================================================

  HOW TO USE THIS TEMPLATE:
  1. Rename this file and its parent folder to match your project
     name (Arduino requires the .ino file and folder to match).
  2. Update the header block above with your project details.
  3. Change LED_PIN and BLINK_INTERVAL_MS below as needed.
  4. Add your own logic below the comment markers in loop().

  FILE STRUCTURE NOTE:
  This project splits code across multiple files:
    - YourProjectName.ino  -> main sketch (setup/loop)
    - mymodule.h            -> declares functions other files can use
    - mymodule.cpp          -> implements those functions
  All three files must sit in the same sketch folder. The Arduino
  IDE will show mymodule.h and mymodule.cpp as extra tabs automatically.
*/

// ----------------------------
// Libraries
// Add any libraries at the top of your code
// ----------------------------
#include "mymodule.h"   // Brings in blinkPattern() declared in mymodule.h

// ----------------------------
// Global Variables
// Available to all functions
// const = unchangeable in code
// ----------------------------
const int LED_PIN = 2;            // Pin the LED is connected to (2 = built-in LED on ESP32)
const int BLINK_INTERVAL_MS = 1000; // Time in milliseconds between blinks (1000ms = 1 second)

// ----------------------------
// setup()
// Runs once when the board powers on or resets.
// Use this to configure pins and initialize anything you need.
// ----------------------------
void setup() {
  pinMode(LED_PIN, OUTPUT);   // Set the LED pin as an output

  Serial.begin(115200);       // Optional: lets you see messages in the Serial Monitor
  Serial.println("YourProjectName started.");
}

// ----------------------------
// loop()
// Runs repeatedly after setup() finishes. This is where your
// main program logic lives.
// ----------------------------
void loop() {
  digitalWrite(LED_PIN, HIGH);   // Turn the LED on
  delay(BLINK_INTERVAL_MS);      // Wait

  digitalWrite(LED_PIN, LOW);    // Turn the LED off
  delay(BLINK_INTERVAL_MS);      // Wait

  // ---- Add your own code below this line ----

  // Example: call a function defined in mymodule.cpp
  blinkPattern(LED_PIN, 3, 100);  // Quick triple-blink pattern

}


// --------------------------
// Helper functions
// Functions defined directly in this file go here.
// Functions shared across files instead live in mymodule.cpp,
// declared in mymodule.h, and called via the #include above.
// --------------------------