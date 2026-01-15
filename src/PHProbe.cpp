#include "PHProbe.h"
#include <EEPROM.h>
#include <math.h>

const uint16_t PHProbe::EEPROM_SIG = 0x5048;
const int PHProbe::EEPROM_ADDR = 200;

const int PHProbe::ADC_MAX_READING = 1023;
const float PHProbe::ADC_REF_VOLTAGE = 1.0f; // approx ADC ref on many ESP8266 boards
const float PHProbe::VOLTAGE_DIVIDER_RATIO = 3.3f; // adjust if your front-end divides 0-3.3V -> 0-1.0V

// Physical constant: slope magnitude at 25°C (mV per pH). Negative sign - Nernst slope is negative.
static constexpr float SLOPE_25C_MV_PER_pH = -59.1579f; // mV/pH at 25°C

PHProbe::PHProbe(uint8_t analogPin) : _pin(analogPin) {}

void PHProbe::begin() {
  pinMode(_pin, INPUT);
  loadCalibration();
}

// trimmed mean / selection sort approach as before
float PHProbe::readADCmV_avg(int sampleCount, int drop, int delayMs) {
  if (sampleCount <= 2*drop + 1) sampleCount = 2*drop + 1;
  uint16_t samplesArr[sampleCount];
  for (int i = 0; i < sampleCount; ++i) {
    samplesArr[i] = analogRead(_pin);
    delay(delayMs);
    yield();
  }
  // sort (selection)
  for (int i = 0; i < sampleCount - 1; ++i) {
    int minIdx = i;
    for (int j = i + 1; j < sampleCount; ++j)
      if (samplesArr[j] < samplesArr[minIdx]) minIdx = j;
    if (minIdx != i) {
      uint16_t t = samplesArr[i];
      samplesArr[i] = samplesArr[minIdx];
      samplesArr[minIdx] = t;
    }
  }
  uint32_t sum = 0;
  int validCount = sampleCount - 2*drop;
  for (int i = drop; i < sampleCount - drop; ++i) sum += samplesArr[i];
  float avgRaw = (float)sum / (float)validCount;
  float volts = (avgRaw / (float)ADC_MAX_READING) * ADC_REF_VOLTAGE * VOLTAGE_DIVIDER_RATIO;
  return volts * 1000.0f; // mV
}

float PHProbe::readFilteredMV() {
  // Slightly longer averaging for display/read stability
  return readADCmV_avg(50, 5, 3);
}

float PHProbe::waitForStableMeasurement() {
  // gather several averaged rounds and check p2p and stddev
  const int rounds = 8;
  float vals[rounds];
  for (int r = 0; r < rounds; ++r) {
    vals[r] = readADCmV_avg(30, 5, 4);
    delay(200);
    yield();
  }
  float minv = vals[0], maxv = vals[0], sum = 0.0f;
  for (int r = 0; r < rounds; ++r) {
    if (vals[r] < minv) minv = vals[r];
    if (vals[r] > maxv) maxv = vals[r];
    sum += vals[r];
  }
  float avg = sum / rounds;
  float var = 0.0f;
  for (int r = 0; r < rounds; ++r) {
    float d = vals[r] - avg;
    var += d * d;
  }
  float stddev = sqrt(var / rounds);
  float p2p = maxv - minv;
  Serial.printf("PHProbe: stability check avg=%.2f mV p2p=%.2f stddev=%.2f\n", avg, p2p, stddev);
  // Tunable thresholds; tighten for more precise scenes
  if (p2p <= 15.0f && stddev <= 4.0f) {
    float ssum = 0.0f;
    int scnt = 0;
    for (int i = 0; i < 12; ++i) {
      float v = readADCmV_avg(10, 2, 3);
      if (fabs(v - avg) <= 20.0f) { ssum += v; ++scnt; }
      delay(20);
      yield();
    }
    if (scnt > 0) return ssum / scnt;
    return -1.0f;
  }
  return -1.0f;
}

// New robust calibration logic:
//  - require both points measured at similar temperatures (within tolerance)
//  - compute measured slope (S_meas = deltaE / delta_pH), compute theoretical slope at cal temp
//  - pick slope to use: if measured close to theoretical (e.g. 10%), prefer theoretical, else use measured
//  - compute E0 = average(Ei - S_use * pHi) and store S_use and E0
void PHProbe::addCalibrationPoint(float refPH, float measuredMV, float tempC) {
  float tempK = tempC + 273.15f;
  const float TEMP_TOLERANCE_C = 1.5f; // enforce both cal points within ±1.5°C for robustness

  if (_cal.refPH1 == 0.0f && _cal.refPH2 == 0.0f) {
    // store first point
    _cal.refPH1 = refPH;
    _cal.refMV1 = measuredMV;
    _cal.calTempK = tempK;
    _cal.valid = false;
    Serial.printf("PHProbe: stored first cal point pH=%.2f mV=%.2f at %.2f C\n", refPH, measuredMV, tempC);
    // We don't compute final calibration until second point exists
  } else if (_cal.refPH1 != 0.0f && _cal.refPH2 == 0.0f) {
    if (fabs(_cal.refPH1 - refPH) < 0.05f) {
      Serial.println("PHProbe: calibration pH too close to existing point");
      return;
    }
    // ensure temperature compatibility
    float prevTempC = _cal.calTempK - 273.15f;
    if (fabs(prevTempC - tempC) > TEMP_TOLERANCE_C) {
      Serial.printf("PHProbe: calibration temps differ by >%.1f°C (%.2f vs %.2f). Rejecting. Take both points at similar temp.\n",
                    TEMP_TOLERANCE_C, prevTempC, tempC);
      return;
    }
    _cal.refPH2 = refPH;
    _cal.refMV2 = measuredMV;
    // compute measured slope in mV per pH (S_meas)
    float dpH = (_cal.refPH2 - _cal.refPH1);
    float dE = (_cal.refMV2 - _cal.refMV1);
    if (fabs(dpH) < 1e-6f) {
      Serial.println("PHProbe: calibration pH delta too small");
      return;
    }
    float S_meas = dE / dpH; // mV per pH (should be negative)
    // theoretical slope at calibration temp
    float S_theo = SLOPE_25C_MV_PER_pH * (_cal.calTempK / 298.15f); // mV/pH
    // decide whether to prefer theoretical or measured slope
    float ratio = S_meas / S_theo;
    float ratioAbsDev = fabs(ratio - 1.0f);
    const float RATIO_THRESHOLD = 0.10f; // 10% tolerance
    float S_use = S_meas;
    bool usedTheoretical = false;
    if (ratioAbsDev <= RATIO_THRESHOLD) {
      // electrode behaves near-ideal: prefer theoretical slope (less noisy)
      S_use = S_theo;
      usedTheoretical = true;
    } else {
      // electrode deviates: use measured slope
      S_use = S_meas;
      usedTheoretical = false;
    }
    // compute E0 for both points and average to reduce noise
    float E0_1 = _cal.refMV1 - S_use * _cal.refPH1;
    float E0_2 = _cal.refMV2 - S_use * _cal.refPH2;
    float E0_mean = (E0_1 + E0_2) * 0.5f;
    // store calibration results
    _cal.E0_mV = E0_mean;
    _cal.S_use_mV_per_pH = S_use;
    _cal.slope = 1.0f / S_use;            // legacy pH per mV (note sign)
    _cal.intercept = - (_cal.E0_mV * _cal.slope); // legacy intercept such that pH = slope*mV + intercept
    _cal.valid = true;
    Serial.printf("PHProbe: stored second point. S_meas=%.3f mV/pH S_theo=%.3f mV/pH -> using %s; E0=%.2f mV\n",
                  S_meas, S_theo, usedTheoretical ? "theoretical" : "measured", _cal.E0_mV);
  } else {
    // Both points present: user replacing second point — require same-temp
    float prevTempC = _cal.calTempK - 273.15f;
    if (fabs(prevTempC - tempC) > TEMP_TOLERANCE_C) {
      Serial.printf("PHProbe: new calibration temp differs from stored cal temp >%.1f°C; reject to avoid mixing.\n", TEMP_TOLERANCE_C);
      return;
    }
    _cal.refPH2 = refPH;
    _cal.refMV2 = measuredMV;
    // recompute using same logic as above
    float dpH = (_cal.refPH2 - _cal.refPH1);
    float dE = (_cal.refMV2 - _cal.refMV1);
    if (fabs(dpH) < 1e-6f) { Serial.println("PHProbe: calibration pH delta too small"); return; }
    float S_meas = dE / dpH;
    float S_theo = SLOPE_25C_MV_PER_pH * (_cal.calTempK / 298.15f);
    float ratio = S_meas / S_theo;
    float S_use = (fabs(ratio - 1.0f) <= 0.10f) ? S_theo : S_meas;
    float E0_1 = _cal.refMV1 - S_use * _cal.refPH1;
    float E0_2 = _cal.refMV2 - S_use * _cal.refPH2;
    float E0_mean = (E0_1 + E0_2) * 0.5f;
    _cal.E0_mV = E0_mean;
    _cal.S_use_mV_per_pH = S_use;
    _cal.slope = 1.0f / S_use;
    _cal.intercept = - (_cal.E0_mV * _cal.slope);
    _cal.valid = true;
    Serial.printf("PHProbe: replaced second point; S_use=%.3f E0=%.2f\n", S_use, _cal.E0_mV);
  }
  saveCalibration();
}

void PHProbe::computeCalibrationFromTwoPoints() {
  // Not used with the new flow (we compute in addCalibrationPoint),
  // but keep for compatibility in case older code calls it.
  if (_cal.refPH1 == 0.0f || _cal.refPH2 == 0.0f) { _cal.valid = false; return; }
  float dpH = (_cal.refPH2 - _cal.refPH1);
  float dE = (_cal.refMV2 - _cal.refMV1);
  if (fabs(dpH) < 1e-6f || fabs(dE) < 1e-6f) { _cal.valid = false; return; }
  float S_meas = dE / dpH;
  float S_theo = SLOPE_25C_MV_PER_pH * (_cal.calTempK / 298.15f);
  float S_use = S_meas;
  if (fabs(S_meas / S_theo - 1.0f) <= 0.10f) S_use = S_theo;
  float E0_1 = _cal.refMV1 - S_use * _cal.refPH1;
  float E0_2 = _cal.refMV2 - S_use * _cal.refPH2;
  _cal.E0_mV = (E0_1 + E0_2) * 0.5f;
  _cal.S_use_mV_per_pH = S_use;
  _cal.slope = 1.0f / S_use;
  _cal.intercept = - (_cal.E0_mV * _cal.slope);
  _cal.valid = true;
  Serial.printf("PHProbe: computeCalibrationFromTwoPoints S_use=%.3f E0=%.2f\n", S_use, _cal.E0_mV);
}

void PHProbe::resetCalibration() {
  _cal = Calibration();
  saveCalibration();
  Serial.println("PHProbe: calibration reset");
}

void PHProbe::saveCalibration() {
  _cal.sig = EEPROM_SIG;
  EEPROM.put(EEPROM_ADDR, _cal);
  EEPROM.commit();
  Serial.println("PHProbe: saved calibration to EEPROM");
}

void PHProbe::loadCalibration() {
  EEPROM.get(EEPROM_ADDR, _cal);
  if (_cal.sig != EEPROM_SIG) {
    _cal = Calibration();
    Serial.println("PHProbe: no calibration in EEPROM");
  } else {
    Serial.printf("PHProbe: loaded calibration valid=%d calTempK=%.2f E0=%.2f S_use=%.3f\n",
                  _cal.valid ? 1 : 0, _cal.calTempK, _cal.E0_mV, _cal.S_use_mV_per_pH);
  }
}

// mV -> pH, using stored E0 and scaling S_use by T_now/T_cal
float PHProbe::mVtoPH(float mv, float tempC) const {
  if (!_cal.valid) return NAN;
  float TnowK = tempC + 273.15f;
  float TcalK = _cal.calTempK;
  // sanity
  if (isnan(_cal.S_use_mV_per_pH) || fabs(_cal.S_use_mV_per_pH) < 1e-6f) return NAN;

  // scale slope proportionally to Kelvin ratio (Nernst)
  float S_runtime = _cal.S_use_mV_per_pH;
  if (!isnan(TcalK) && TcalK > 0.0f) {
    S_runtime = _cal.S_use_mV_per_pH * (TnowK / TcalK);
  } else {
    // fallback: scale assuming 25°C reference if calTempK unknown
    S_runtime = _cal.S_use_mV_per_pH * (TnowK / 298.15f);
  }

  // avoid tiny values
  if (fabs(S_runtime) < 1e-6f) return NAN;

  // pH = (E - E0) / S_runtime
  float pH = (mv - _cal.E0_mV) / S_runtime;
  return pH;
}
