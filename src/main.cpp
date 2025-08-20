#include <Arduino.h>
#include <EEPROM.h>
#include <Wire.h>
#include <U8g2lib.h>

// ESP8266-specific settings
const int ADC_MAX_READING = 1023;   // ESP8266 has 10-bit ADC (0-1023)
const float ADC_REF_VOLTAGE = 1.0f; // ESP8266 ADC reference voltage (typically 1.0V)

// For ESP8266, we need to account for the voltage divider on most boards
// Most NodeMCU/ESP8266 boards have a voltage divider (typically 220k+100k)
// that scales 0-3.3V input to 0-1.0V for the ADC
const float VOLTAGE_DIVIDER_RATIO = 3.3f; // 3.3V input / 1.0V ADC

const int SAMPLE_COUNT = 40;
const int SAMPLE_DELAY_MS = 2;
const int DROP_EXTREME = 5;
const int STABLE_ROUNDS = 8;
const uint32_t STABLE_DELAY_MS = 500;
const float STABLE_THRESHOLD_MV = 3.0f;

const int EEPROM_SIZE = 128;
const uint16_t EEPROM_SIGNATURE = 0x5048;

// ESP8266 I2C pins (D1=GPIO5, D2=GPIO4)
#define I2C_SDA D1
#define I2C_SCL D2
#define PH_SENSOR_PIN A0  // Use A0 for analog input

// OLED Configuration
U8G2_SH1106_128X64_NONAME_F_HW_I2C u8g2(U8G2_R0, /* reset=*/ U8X8_PIN_NONE);

// Calibration struct
struct Cal {
  uint16_t sig = 0;
  bool valid = false;
  float V7 = 0.0f;
  float V3 = 0.0f;
  float slope = 0.0f;
  float intercept = 0.0f;
};
Cal cal;
float displayTempC = 27.0f;

// EEPROM helpers
void saveCal() { 
  cal.sig = EEPROM_SIGNATURE; 
  EEPROM.put(0, cal); 
  EEPROM.commit(); 
}

void loadCal() { 
  Cal tmp; 
  EEPROM.get(0, tmp); 
  if (tmp.sig == EEPROM_SIGNATURE) cal = tmp; 
  else cal = Cal(); 
}

void resetCal() { 
  cal = Cal(); 
  saveCal(); 
}

// ADC reading for ESP8266
uint32_t readADCmV_avg() {
  static uint16_t samples[SAMPLE_COUNT];
  
  for (int i = 0; i < SAMPLE_COUNT; ++i) {
    samples[i] = analogRead(PH_SENSOR_PIN);
    delay(SAMPLE_DELAY_MS);
  }
  
  // Sort samples to remove outliers
  for (int i = 0; i < SAMPLE_COUNT-1; ++i) {
    for (int j = i+1; j < SAMPLE_COUNT; ++j) {
      if (samples[j] < samples[i]) {
        uint16_t t = samples[i];
        samples[i] = samples[j];
        samples[j] = t;
      }
    }
  }
  
  // Average middle values, dropping extremes
  uint32_t sum = 0;
  int validCount = SAMPLE_COUNT - 2 * DROP_EXTREME;
  
  for (int i = DROP_EXTREME; i < SAMPLE_COUNT - DROP_EXTREME; ++i) {
    sum += samples[i];
  }
  
  float avg_raw = (float)sum / validCount;
  
  // Convert to voltage (mV) with voltage divider compensation
  // Step 1: Convert ADC reading to voltage at ADC pin
  float adcVoltage = (avg_raw / ADC_MAX_READING) * ADC_REF_VOLTAGE;
  
  // Step 2: Calculate actual probe voltage (before voltage divider)
  float probeVoltage = adcVoltage * VOLTAGE_DIVIDER_RATIO;
  
  // Step 3: Convert to mV
  return (uint32_t)(probeVoltage * 1000.0f);
}

// Stability check (unchanged)
float waitForStableMeasurement(const char *label) {
  Serial.print("Checking stability for ");
  Serial.println(label);
  float readings[STABLE_ROUNDS];
  
  for (int r = 0; r < STABLE_ROUNDS; ++r) {
    readings[r] = (float)readADCmV_avg();
    Serial.print(".");
    delay(STABLE_DELAY_MS);
  }
  
  Serial.println();
  float mn = readings[0], mx = readings[0], sum = 0;
  
  for (int r = 0; r < STABLE_ROUNDS; ++r) {
    if (readings[r] < mn) mn = readings[r];
    if (readings[r] > mx) mx = readings[r];
    sum += readings[r];
  }
  
  float p2p = mx - mn;
  float avg = sum / STABLE_ROUNDS;
  Serial.print("p2p="); Serial.print(p2p, 2); 
  Serial.print(" mV  avg="); Serial.println(avg, 2);
  
  if (p2p <= STABLE_THRESHOLD_MV) {
    Serial.println("Stable OK — accepting.");
    return avg;
  } else {
    Serial.println("Not stable enough — try again.");
    return 0.0f;
  }
}

void computeCalibrationFromV7V3(Cal &c) {
  if (fabsf(c.V7 - c.V3) < 1e-6f) { 
    c.valid = false; 
    return; 
  }
  
  float dpH = 7.0f - 3.0f;
  c.slope = dpH / (c.V7 - c.V3);
  c.intercept = 7.0f - c.slope * c.V7;
  c.valid = true;
}

void showCalibration() {
  Serial.println("Calibration:");
  Serial.print("Temperature (for theory): "); 
  Serial.print(displayTempC, 2); 
  Serial.println(" C");
  
  if (!cal.valid) {
    Serial.println("  NOT CALIBRATED");
  } else {
    Serial.print("  V7 (mV) = "); Serial.println(cal.V7, 3);
    Serial.print("  V3.0 (mV) = "); Serial.println(cal.V3, 3);
    Serial.print("  slope (pH per mV) = "); Serial.println(cal.slope, 8);
    Serial.print("  intercept = "); Serial.println(cal.intercept, 6);
  }
  
  float nernst_mV_per_pH = 59.16f * (displayTempC + 273.15f) / 298.15f;
  Serial.print("Theoretical Nernst ≈ "); 
  Serial.print(nernst_mV_per_pH, 3);
  Serial.print(" mV/pH => ΔV for 4 pH = "); 
  Serial.print(nernst_mV_per_pH * 4.0f, 2); 
  Serial.println(" mV");
}

// OLED update function
void updateOLED(uint32_t mv, float pHval) {
  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_ncenB14_tr);
  
  // Display mV value
  char mvStr[20];
  snprintf(mvStr, sizeof(mvStr), "mV: %u", mv);
  u8g2.drawStr(5, 20, mvStr);
  
  // Display pH value
  char pHStr[20];
  if (cal.valid) {
    snprintf(pHStr, sizeof(pHStr), "pH: %.2f", pHval);
  } else {
    snprintf(pHStr, sizeof(pHStr), "pH: UNCAL");
  }
  u8g2.drawStr(5, 45, pHStr);
  
  u8g2.sendBuffer();
}

void setup() {
  delay(500);

  Serial.begin(115200);   // initialize Serial so prints are readable
  delay(50);
  Serial.println("\nESP8266 pH reader starting...");

  // ESP8266 I2C initialization
  Wire.begin(I2C_SDA, I2C_SCL);
  
  EEPROM.begin(EEPROM_SIZE);
  loadCal();

  // Initialize OLED
  u8g2.begin();
  u8g2.setI2CAddress(0x3C * 2);
  
  // Display startup message
  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_ncenB10_tr);
  u8g2.drawStr(5, 20, "pH Meter Ready");
  u8g2.drawStr(5, 40, "Initializing...");
  u8g2.sendBuffer();
  delay(1000);
  
  Serial.println("OLED initialized with SH1106 128x64");
  Serial.println("Type 'help' for commands");
  showCalibration();
}

void loop() {
  static unsigned long lastPrint = 0;
  uint32_t mv = readADCmV_avg();
  float pH = NAN;
  
  if (cal.valid) {
    pH = cal.slope * (float)mv + cal.intercept;
  }

  // Update every second
  if (millis() - lastPrint >= 1000) {
    lastPrint = millis();
    
    Serial.print("mV: "); Serial.print(mv);
    Serial.print("  pH: ");
    if (cal.valid) Serial.println(pH, 3);
    else Serial.println("UNCAL");

    updateOLED(mv, pH);
  }

  // Serial command handling
  if (Serial.available()) {
    String s = Serial.readStringUntil('\n');
    s.trim(); 
    s.toLowerCase();
    
    if (s.length() == 0) return;

    if (s == "help") {
      Serial.println("Commands:");
      Serial.println(" cal <pH>    -> e.g. cal 7   or cal 3.0");
      Serial.println(" show        -> show calibration & theory");
      Serial.println(" reset       -> clear calibration");
      Serial.println(" dump        -> immediate raw mV print");
      Serial.println(" settemp X   -> set temperature (C)");
    } 
    else if (s == "dump") {
      Serial.print("RAW mV: "); Serial.println(mv);
    } 
    else if (s == "show") {
      showCalibration();
    } 
    else if (s == "reset") {
      resetCal();
      Serial.println("Calibration reset.");
    } 
    else if (s.startsWith("settemp")) {
      int pos = s.indexOf(' ');
      if (pos > 0) {
        String val = s.substring(pos+1);
        displayTempC = val.toFloat();
        Serial.print("Temperature set to "); 
        Serial.print(displayTempC, 2); 
        Serial.println(" C");
      } else {
        Serial.println("Usage: settemp <degC>");
      }
    } 
    else if (s.startsWith("cal ")) {
      int pos = s.indexOf(' ');
      String val = s.substring(pos+1);
      float refpH = val.toFloat();
      
      if (refpH <= 0.0f || refpH > 14.0f) {
        Serial.println("Invalid pH. Use e.g. cal 7  or cal 3.0");
      } else {
        char bufLabel[32];
        snprintf(bufLabel, sizeof(bufLabel), "pH %.3g", refpH);
        float measured = waitForStableMeasurement(bufLabel);
        
        if (measured <= 0.0f) {
          Serial.println("Stability check failed — try again.");
        } else {
          if (fabsf(refpH - 7.0f) < 0.05f) {
            cal.V7 = measured;
            saveCal();
            Serial.print("Recorded V7 = ");
            Serial.print(cal.V7, 3);
            Serial.println(" mV");

            if (cal.V3 != 0.0f) {
              computeCalibrationFromV7V3(cal);
              saveCal();
              Serial.println("Two-point calibration computed and saved.");
            }
          }
          else if (fabsf(refpH - 3.0f) < 0.05f) {
            cal.V3 = measured;
            saveCal();
            Serial.print("Recorded V3.0 = ");
            Serial.print(cal.V3, 3);
            Serial.println(" mV");

            if (cal.V7 != 0.0f) {
              computeCalibrationFromV7V3(cal);
              saveCal();
              Serial.println("Two-point calibration computed and saved.");
            } else {
              Serial.println("V3.0 saved — now record cal 7 to complete calibration.");
            }
          } 
          else {
            Serial.print("Recorded calibration for reference pH ");
            Serial.print(refpH, 3);
            Serial.print(" = "); 
            Serial.print(measured, 3); 
            Serial.println(" mV");
            saveCal();
          }
        }
      }
    } 
    else {
      Serial.print("Unknown command: '"); 
      Serial.print(s); 
      Serial.println("'. Type 'help'.");
    }
  }
}