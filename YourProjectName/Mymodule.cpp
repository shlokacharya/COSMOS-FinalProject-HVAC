/*
  ============================================================
  mymodule.cpp
  Implementation file — the actual code behind the functions
  declared in mymodule.h. This is where the logic lives.
  ============================================================
*/

#include "mymodule.h"

// ----------------------------
// blinkPattern()
// Blinks the LED on the given pin a set number of times.
// Not declared "static", so it's visible to other files —
// its prototype in mymodule.h is what makes that possible.
// ----------------------------
void blinkPattern(int pin, int times, int delayMs) {
  for (int i = 0; i < times; i++) {
    digitalWrite(pin, HIGH);
    delay(delayMs);
    digitalWrite(pin, LOW);
    delay(delayMs);
  }
}