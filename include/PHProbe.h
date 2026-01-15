#ifndef PHPROBE_H
#define PHPROBE_H

#include <Arduino.h>

class PHProbe {
public:
  struct Calibration {
  uint16_t sig;
  float refPH1;
  float refMV1;
  float refPH2;
  float refMV2;
  float slope;        // legacy: pH per mV (kept for compatibility/diagnostics)
  float intercept;    // legacy: pH intercept (kept for compatibility/diagnostics)
  float E0_mV;           // electrode offset E0 (mV) at calibration temperature
  float S_use_mV_per_pH; // the chosen slope in mV per pH used for computations (usually negative)
  float calTempK;        // calibration temp in Kelvin
  bool valid;

  Calibration() : sig(0),
                  refPH1(0.0f), refMV1(0.0f),
                  refPH2(0.0f), refMV2(0.0f),
                  slope(NAN), intercept(NAN),
                  E0_mV(NAN), S_use_mV_per_pH(NAN), calTempK(NAN),
                  valid(false) {}
};

  explicit PHProbe(uint8_t analogPin);
  void begin();

  // Read a single averaged mV value (blocking sampling)
  float readFilteredMV();

  // Blocking: wait for a stable measurement for calibration. Returns measured mV (>0) or <=0 on failure.
  float waitForStableMeasurement();

  // Add a calibration point (keeps up to two points; computes linear mapping)
  // Now accepts the temperature (°C) at which the calibration was measured.
  void addCalibrationPoint(float refPH, float measuredMV, float tempC);

  void resetCalibration();
  void saveCalibration();
  void loadCalibration();

  // Convert mV to pH using calibration, compensated for current temperature (°C).
  float mVtoPH(float mv, float tempC) const;

  Calibration getCalibration() const { return _cal; }

private:
  uint8_t _pin;
  Calibration _cal;

  // helpers
  float readADCmV_avg(int sampleCount = 60, int drop = 5, int delayMs = 4);
  void computeCalibrationFromTwoPoints();

  // EEPROM constants
  static const uint16_t EEPROM_SIG;
  static const int EEPROM_ADDR;

  // ADC constants for ESP8266
  static const int ADC_MAX_READING;
  static const float ADC_REF_VOLTAGE;
  static const float VOLTAGE_DIVIDER_RATIO;
};

#endif // PHPROBE_H
