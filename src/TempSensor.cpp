#include "TempSensor.h"
#include <OneWire.h>
#include <DallasTemperature.h>

static OneWire* _oneWirePtr = nullptr;
static DallasTemperature* _sensorsPtr = nullptr;

TempSensor::TempSensor(uint8_t pin)
  : _pin(pin),
    _deviceCount(0),
    _awaitingConversion(false),
    _lastRequestMillis(0),
    _conversionDelayMs(750),
    _resolution(12),
    _lastTemp(25.0f)
{
  // allocate OneWire & Dallas objects at runtime so header remains declaration-only
  _oneWirePtr = new OneWire(pin);
  _sensorsPtr = new DallasTemperature(_oneWirePtr);
}

unsigned int TempSensor::convDelayForRes(uint8_t res) {
  switch (res) {
    case 9: return 94;
    case 10: return 188;
    case 11: return 375;
    case 12:
    default: return 750;
  }
}

void TempSensor::begin() {
  pinMode(_pin, INPUT_PULLUP);
  _sensorsPtr->begin();
  _sensorsPtr->setWaitForConversion(false);
  _deviceCount = _sensorsPtr->getDeviceCount();
  if (_deviceCount == 0) {
    Serial.println("TempSensor: No DS18B20 found");
  } else {
    _resolution = 12;
    _sensorsPtr->setResolution(_resolution);
    _conversionDelayMs = convDelayForRes(_resolution);
    Serial.printf("TempSensor: found %u device(s). res=%u delay=%u\n", _deviceCount, _resolution, _conversionDelayMs);
  }
}

float TempSensor::readTemperature() {
  if (_deviceCount == 0) return _lastTemp;
  unsigned long now = millis();
  if (!_awaitingConversion) {
    _sensorsPtr->requestTemperatures();
    _awaitingConversion = true;
    _lastRequestMillis = now;
    return _lastTemp;
  }
  if (_awaitingConversion && (now - _lastRequestMillis >= _conversionDelayMs)) {
    float t = _sensorsPtr->getTempCByIndex(0);
    _awaitingConversion = false;
    if (t == DEVICE_DISCONNECTED_C) {
      Serial.println("TempSensor: read error, returning last temp");
      return _lastTemp;
    }
    if (t < -50 || t > 125) {
      Serial.println("TempSensor: invalid temp reading");
      return NAN;
    }
    _lastTemp = t;
    return t;
  }
  // conversion still running -> return last known
  return _lastTemp;
}
