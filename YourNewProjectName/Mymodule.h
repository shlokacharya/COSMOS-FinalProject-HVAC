/*
  ============================================================
  mymodule.h
  Header file — declares what other files (like your .ino)
  are allowed to see and call from mymodule.cpp.
  ============================================================
*/

#ifndef MYMODULE_H   // Prevents this file from being included twice
#define MYMODULE_H

#include <Arduino.h>  // Gives access to Arduino types (e.g. pin functions)

// ----------------------------
// Public function declarations
// Anything listed here can be called from other files that
// #include "mymodule.h"
// ----------------------------
void blinkPattern(int pin, int times, int delayMs);

#endif