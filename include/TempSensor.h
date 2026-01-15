#ifndef TEMPSENSOR_H
#define TEMPSENSOR_H

#include <Arduino.h>

class TempSensor {
public:
  explicit TempSensor(uint8_t pin);
  void begin();
  // Non-blocking-style read: requests conversion when needed and returns last known value
  float readTemperature();

private:
  const uint8_t _pin;
  uint8_t _deviceCount;
  bool _awaitingConversion;
  unsigned long _lastRequestMillis;
  uint16_t _conversionDelayMs;
  uint8_t _resolution;
  float _lastTemp;

  static unsigned int convDelayForRes(uint8_t res);
};

#endif // TEMPSENSOR_H
