#include "reset.h"

resetPzem::resetPzem(int pin, int limit)
{
  resetPin = pin;
  maxStuckLimit = limit;
  lastValue = -1;
  stuckCounter = 0;

  resetState = 0;
  resetTimer = 0;
  resetting = false;
}

void resetPzem::begin()
{
  pinMode(resetPin, OUTPUT);
  digitalWrite(resetPin, LOW);
}

void resetPzem::check(float value)
{
  int currentValue = (int)value;

  if (abs(currentValue - lastValue) < 10)
  {
    stuckCounter++;
  }
  else
  {
    stuckCounter = 0;
  }

  lastValue = currentValue;

  if (stuckCounter >= maxStuckLimit && !resetting)
  {
    // Serial.println("Reset Sensor Hardware");
    resetting = true;
    resetState = 1;
    resetTimer = millis();
    digitalWrite(resetPin, HIGH);
  }
}

void resetPzem::resetHardware()
{
  if (!resetting) return;

  if (resetState == 1 && millis() - resetTimer >= 2000)
  {
    digitalWrite(resetPin, LOW);
    resetTimer = millis();
    resetState = 2;
  }

  else if (resetState == 2 && millis() - resetTimer >= 2000)
  {
    stuckCounter = 0;
    lastValue = -1;

    resetting = false;
    resetState = 0;

    // Serial.println("Reset Complete");
  }
}