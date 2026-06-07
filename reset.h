#ifndef resetPzem_H
#define resetPzem_H
#include <Arduino.h>
class resetPzem {

  private:
    int resetPin;
    int lastValue;
    int stuckCounter;
    int maxStuckLimit;

    unsigned long resetTimer;
    bool resetting;
    int resetState;
    
  public:
    resetPzem(int pin, int limit = 20);

    void begin();
    void check(float value);
    void resetHardware();
};

#endif