/* ESP8266 HW-630 pH tester + web calibration UI (temperature fixed to 25°C)
   - SoftAP: SSID "PHTester", pass "12345678"
   - Web UI: http://192.168.4.1/
   - Uses U8g2 SH1106 128x64 (I2C on D1/D2)
   - Now supports full pH range calibration (1-14)
*/

#include <Arduino.h>
#include <EEPROM.h>
#include <Wire.h>
#include <U8g2lib.h>
#include <ESP8266WiFi.h>
#include <ESP8266WebServer.h>

// ------------------ Config/constants ------------------
#define EEPROM_SIZE 512
const uint16_t EEPROM_SIGNATURE = 0x5048;
const char *AP_SSID = "PHTester";
const char *AP_PASS = "12345678";
float smoothedMV = 0.0f;
const float SMOOTH_ALPHA = 0.25f; // 0.0 = no update, 1.0 = immediate (tune 0.1..0.4)

// ADC / sampling settings (ESP8266)
const int ADC_MAX_READING = 1023;   // 10-bit ADC
const float ADC_REF_VOLTAGE = 1.0f; // ADC ref ~1.0V for many boards
const float VOLTAGE_DIVIDER_RATIO = 3.3f; // if board divides 0-3.3V -> 0-1.0V
const int PH_SENSOR_PIN = A0;

// Increase the samples per reading to reduce per-sample noise.
// If calibration is too slow, reduce SAMPLE_COUNT or SAMPLE_DELAY_MS.
const int SAMPLE_COUNT = 60;
const int SAMPLE_DELAY_MS = 4;
const int DROP_EXTREME = 6;

// Stability window: how many round-averages we take to decide stability
const int STABLE_ROUNDS = 8;
const uint32_t STABLE_DELAY_MS = 500; // delay between rounds (ms)

// Stability criteria: both peak-to-peak and stddev must be low
const float STABLE_THRESHOLD_MV = 6.0f;        // p2p threshold (mV) — relax/tighten as needed
const float STABLE_STDDEV_THRESHOLD_MV = 1.5f; // standard deviation threshold (mV)
const int STABLE_CONSISTENT_REQUIRED = 4;      // consecutive stable readings needed inside the window
const int STABLE_MAX_ATTEMPTS = 5;             // perform several windows before failing

// OLED (SH1106 128x64) on I2C (D1=D2 pins)
U8G2_SH1106_128X64_NONAME_F_HW_I2C u8g2(U8G2_R0, /* reset=*/ U8X8_PIN_NONE);

// Web server
ESP8266WebServer server(80);

// ------------------ Calibration struct ------------------
struct CalPoint {
  float pH;
  float mV;
};

struct Cal {
  uint16_t sig = 0;
  bool valid = false;
  uint8_t numPoints = 0;
  CalPoint points[5]; // Store up to 5 calibration points
  float slope = 0.0f;
  float intercept = 0.0f;
};
Cal cal;

// runtime values
// FIXED TEMPERATURE
const float FIXED_TEMPERATURE_C = 25.0f;

uint32_t lastMV = 0;
float lastPH = NAN;

// ------------------ EEPROM helpers ------------------
void saveCal() {
  cal.sig = EEPROM_SIGNATURE;
  EEPROM.put(0, cal);
  EEPROM.commit();
}

void loadCal() {
  Cal tmp;
  EEPROM.get(0, tmp);
  if (tmp.sig == EEPROM_SIGNATURE) {
    cal = tmp;
  } else {
    cal = Cal();
  }
}

void resetCal() {
  cal = Cal();
  saveCal();
}

// ------------------ ADC read & stability ------------------
uint32_t readADCmV_avg() {
  static uint16_t samples[SAMPLE_COUNT];
  for (int i = 0; i < SAMPLE_COUNT; ++i) {
    samples[i] = analogRead(PH_SENSOR_PIN);
    delay(SAMPLE_DELAY_MS);
  }

  // sort (simple O(n^2) ok for small N)
  for (int i = 0; i < SAMPLE_COUNT - 1; ++i) {
    for (int j = i + 1; j < SAMPLE_COUNT; ++j) {
      if (samples[j] < samples[i]) {
        uint16_t t = samples[i];
        samples[i] = samples[j];
        samples[j] = t;
      }
    }
  }

  // average middle values, drop extremes
  uint32_t sum = 0;
  int validCount = SAMPLE_COUNT - 2 * DROP_EXTREME;
  for (int i = DROP_EXTREME; i < SAMPLE_COUNT - DROP_EXTREME; ++i) {
    sum += samples[i];
  }
  float avg_raw = (float)sum / validCount;

  // ADC -> voltage at ADC pin
  float adcVoltage = (avg_raw / ADC_MAX_READING) * ADC_REF_VOLTAGE;

  // compensate voltage divider to get probe voltage
  float probeVoltage = adcVoltage * VOLTAGE_DIVIDER_RATIO;

  // return mV
  return (uint32_t)(probeVoltage * 1000.0f + 0.5f);
}

// blocking stability measurement used by /cal endpoint
// returns avg mV if stable, or 0 on failure
float waitForStableMeasurement() {
  // Attempt several windows (each window = STABLE_ROUNDS samples)
  for (int attempt = 0; attempt < STABLE_MAX_ATTEMPTS; ++attempt) {
    float readings[STABLE_ROUNDS];

    // gather STABLE_ROUNDS averaged readings
    for (int r = 0; r < STABLE_ROUNDS; ++r) {
      readings[r] = (float)readADCmV_avg();
      delay(STABLE_DELAY_MS);
    }

    // compute min, max, mean
    float mn = readings[0], mx = readings[0], sum = 0.0f;
    for (int r = 0; r < STABLE_ROUNDS; ++r) {
      if (readings[r] < mn) mn = readings[r];
      if (readings[r] > mx) mx = readings[r];
      sum += readings[r];
    }
    float p2p = mx - mn;
    float mean = sum / STABLE_ROUNDS;

    // compute sample standard deviation
    float ssum = 0.0f;
    for (int r = 0; r < STABLE_ROUNDS; ++r) {
      float d = readings[r] - mean;
      ssum += d * d;
    }
    float stddev = sqrtf(ssum / (float)STABLE_ROUNDS); // population stddev is fine here

    // If both p2p and stddev are within thresholds -> accept the mean
    if (p2p <= STABLE_THRESHOLD_MV && stddev <= STABLE_STDDEV_THRESHOLD_MV) {
      return mean;
    }

    // Otherwise try to find a consecutive stable sub-run inside readings:
    int bestLen = 0;
    int curLen = 0;
    int bestStart = -1;
    for (int r = 0; r < STABLE_ROUNDS; ++r) {
      if (fabsf(readings[r] - mean) <= STABLE_STDDEV_THRESHOLD_MV) {
        curLen++;
      // possible start is implied by r - curLen + 1 if you need it later
      }
      else {
        if (curLen > bestLen) {
          bestLen = curLen;
          bestStart = r - curLen;
        }
        curLen = 0;
      }
    }
    // final tail check
    if (curLen > bestLen) {
      bestLen = curLen;
      bestStart = STABLE_ROUNDS - curLen;
    }

    if (bestLen >= STABLE_CONSISTENT_REQUIRED && bestStart >= 0) {
      // compute average of that stable sub-run and accept it
      float subSum = 0.0f;
      for (int i = 0; i < bestLen; ++i) subSum += readings[bestStart + i];
      return subSum / (float)bestLen;
    }

    // not stable: small delay before next attempt to give probe time to settle
    delay(200);
  }

  // all attempts failed
  return 0.0f;
}

// Compute calibration using linear regression
void computeCalibration() {
  if (cal.numPoints < 2) {
    cal.valid = false;
    cal.slope = NAN;
    cal.intercept = NAN;
    return;
  }
  
  // Calculate linear regression (pH = slope * mV + intercept)
  float sumX = 0, sumY = 0, sumXY = 0, sumX2 = 0;
  for (int i = 0; i < cal.numPoints; i++) {
    sumX += cal.points[i].mV;
    sumY += cal.points[i].pH;
    sumXY += cal.points[i].mV * cal.points[i].pH;
    sumX2 += cal.points[i].mV * cal.points[i].mV;
  }
  
  float n = cal.numPoints;
  float denominator = (n * sumX2 - sumX * sumX);
  
  if (fabs(denominator) < 1e-10) {
    cal.valid = false;
    cal.slope = NAN;
    cal.intercept = NAN;
    return;
  }
  
  cal.slope = (n * sumXY - sumX * sumY) / denominator;
  cal.intercept = (sumY - cal.slope * sumX) / n;
  cal.valid = true;
}

// ------------------ OLED display ------------------
void updateOLED(uint32_t mv, float pHval) {
  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_ncenB12_tr);
  char buf[32];

  snprintf(buf, sizeof(buf), "mV: %u", (uint32_t)mv);
  u8g2.drawStr(2, 18, buf);

  if (isnan(pHval)) {
    u8g2.drawStr(2, 40, "pH: UNCAL");
  } else {
    snprintf(buf, sizeof(buf), "pH: %.2f", pHval);
    u8g2.drawStr(2, 40, buf);
  }

  // show fixed temperature
  char tbuf[32];
  snprintf(tbuf, sizeof(tbuf), "T: %.1f C", FIXED_TEMPERATURE_C);
  u8g2.setFont(u8g2_font_6x10_tr);
  u8g2.drawStr(2, 60, tbuf);

  // Show number of calibration points
  snprintf(buf, sizeof(buf), "Cal: %d/5", cal.numPoints);
  u8g2.drawStr(80, 60, buf);

  u8g2.sendBuffer();
}

// ------------------ Web UI ------------------
String getPage() {
  String page;
  page.reserve(9000);
  page += R"HTML(<!doctype html><html lang="en"><head><meta name='viewport' content='width=device-width,initial-scale=1'><title>pH Tester</title>)HTML";

  // CSS (compact)
  page += R"CSS(<style>
  :root{--primary:#2A5C8A;--light:#F8F9FA;--dark:#2D3748;--success:#4CAF50;--danger:#F44336;--warning:#FF9800}
  body{font-family:Segoe UI,Arial,Helvetica,sans-serif;margin:0;background:linear-gradient(135deg,#eaf6fb 0%,#f7f9fb 100%);color:var(--dark);min-height:100vh;display:flex;align-items:center;justify-content:center;padding:16px}
  .container{max-width:980px;width:100%;background:#fff;padding:24px;border-radius:16px;box-shadow:0 10px 30px rgba(0,0,0,0.08)}
  h1{text-align:center;color:var(--primary);margin-top:0;margin-bottom:24px;font-weight:600;font-size:1.8rem}
  .grid-3{display:grid;grid-template-columns:repeat(3,1fr);gap:16px}
  .card{background:var(--light);padding:16px;border-radius:12px;box-shadow:0 4px 6px rgba(0,0,0,0.03)}
  .label{font-weight:600;color:#556b7a;margin:0 0 8px 0;font-size:0.9rem;text-transform:uppercase;letter-spacing:0.5px}
  .value{font-weight:700;font-size:1.8rem;color:var(--dark);margin:0}
  button{background:var(--primary);color:#fff;border:0;padding:12px 16px;border-radius:8px;cursor:pointer;font-weight:600;transition:all 0.2s;box-shadow:0 2px 4px rgba(0,0,0,0.1)}
  button:hover{transform:translateY(-2px);box-shadow:0 4px 8px rgba(0,0,0,0.15)}
  button:active{transform:translateY(0)}
  .btn-danger{background:var(--danger)}
  .btn-warning{background:var(--warning)}
  input[type=range]{width:100%}
  input[type=number], input[type=text]{padding:10px;border-radius:8px;border:1px solid #ddd;width:100%;box-sizing:border-box;font-size:1rem}
  .small{font-size:0.9rem;color:#556b7a;margin-top:8px}
  .cal-points {margin-top: 16px; border-top: 1px solid #eee; padding-top: 16px;}
  .point {display: flex; justify-content: space-between; margin-bottom: 8px; padding: 8px; background: rgba(0,0,0,0.02); border-radius: 6px;}
  .cal-grid {display: grid; grid-template-columns: repeat(auto-fill, minmax(200px, 1fr)); gap: 12px; margin-bottom: 16px;}
  .custom-cal {display: flex; gap: 8px; grid-column: 1 / -1;}
  .custom-cal input {flex: 1;}
  .action-buttons {display: grid; grid-template-columns: 1fr 1fr; gap: 12px;}
  @media(max-width:900px){.grid-3{grid-template-columns:1fr}}
  @media(max-width:768px){.container{padding:16px} .cal-grid{grid-template-columns:1fr} .action-buttons{grid-template-columns:1fr}}
  </style>)CSS";

  page += R"HTML(</head><body><div class="container"><h1>pH Tester & Calibration</h1>)HTML";

  // Status row
  page += R"HTML(<div class="grid-3" style="margin-bottom:20px">)HTML";
  page += R"HTML(<div class="card"><p class="label">Voltage</p><p id="mvVal" class="value">--</p><p class="small">millivolts</p></div>)HTML";
  page += R"HTML(<div class="card"><p class="label">pH Value</p><p id="phVal" class="value">--</p><p class="small">pH units</p></div>)HTML";
  page += R"HTML(<div class="card"><p class="label">Calibration</p><p id="calStatus" class="value">--</p><p class="small" id="calPointsCount">0 points</p></div>)HTML";
  page += R"HTML(</div>)HTML";

  // Fixed temperature display (no input)
  page += R"HTML(<div class="card" style="margin-bottom:20px"><p class="label">Temperature</p><p class="value">25.0 &deg;C</p><p class="small">Fixed reference temperature</p></div>)HTML";

  // Calibration panel
  page += R"HTML(<div class="card" style="margin-bottom:20px"><p class="label">Calibration Points</p>)HTML";
  page += R"HTML(<div class="cal-grid">)HTML";
  page += R"HTML(<button onclick="startCal(7.0)">Calibrate pH 7.00</button>)HTML";
  page += R"HTML(<button onclick="startCal(4.0)">Calibrate pH 4.00</button>)HTML";
  page += R"HTML(<button onclick="startCal(10.0)">Calibrate pH 10.00</button>)HTML";
  page += R"HTML(<div class="custom-cal"><input id="customPH" type="number" step="0.01" min="1" max="14" placeholder="Enter custom pH value"><button onclick="startCalCustom()">Calibrate</button></div>)HTML";
  page += R"HTML(</div>)HTML"; // Close cal-grid
  
  page += R"HTML(<div class="action-buttons">)HTML";
  page += R"HTML(<button onclick="resetCalibration()" class="btn-danger">Reset Calibration</button>)HTML";
  page += R"HTML(<button onclick="dumpNow()" class="btn-warning">Read Raw Voltage</button>)HTML";
  page += R"HTML(</div>)HTML"; // Close action-buttons
  
  page += R"HTML(<div id="calLog" class="small" style="margin-top:12px;min-height:20px;"></div>)HTML";
  
  // Calibration points display
  page += R"HTML(<div class="cal-points"><p class="label">Current Calibration Points</p><div id="calPoints"><p style="text-align:center;color:#999;">No calibration points yet</p></div></div>)HTML";
  
  page += R"HTML(</div>)HTML"; // Close card

  // Footer / script
  page += R"HTML(<script>
  async function fetchStatus(){
    try {
      const r = await fetch('/status');
      if (!r.ok) throw new Error('Network error');
      const j = await r.json();
      document.getElementById('mvVal').innerText = Math.round(j.mv);
      document.getElementById('phVal').innerText = j.ph === null ? '--' : j.ph.toFixed(2);
      document.getElementById('calStatus').innerText = j.calValid ? 'Calibrated' : 'Not Calibrated';
      document.getElementById('calPointsCount').innerText = j.numPoints + ' point' + (j.numPoints !== 1 ? 's' : '');
      
      // Update calibration points
      let pointsHtml = '';
      if (j.points && j.points.length > 0) {
        j.points.forEach(point => {
          pointsHtml += '<div class="point"><span>pH ' + point.pH.toFixed(2) + '</span><span>' + point.mV.toFixed(1) + ' mV</span></div>';
        });
      } else {
        pointsHtml = '<p style="text-align:center;color:#999;">No calibration points yet</p>';
      }
      document.getElementById('calPoints').innerHTML = pointsHtml;
    } catch(e){
      console.error('Fetch error:', e);
      document.getElementById('phVal').innerText = 'Error';
    }
  }
  function appendLog(txt){ 
    const el = document.getElementById('calLog'); 
    el.innerHTML = txt; 
  }
  async function startCal(phRef){
    appendLog('<span style="color:#2A5C8A;">Measuring pH ' + phRef + '... Keep probe steady in buffer</span>');
    try {
      const resp = await fetch('/cal?ph='+encodeURIComponent(phRef));
      const j = await resp.json();
      if (j.ok){
        appendLog('<span style="color:#4CAF50;">Recorded: pH '+phRef+' => '+j.mv.toFixed(2)+' mV. '+(j.completed ? 'Calibration complete!' : 'Need at least 2 points.')+'</span>');
      } else {
        if (j.error) {
          appendLog('<span style="color:#F44336;">Error: ' + j.error + '</span>');
        } else {
          appendLog('<span style="color:#F44336;">Measurement unstable - try again</span>');
        }
      }
      fetchStatus();
    } catch(e){
      appendLog('<span style="color:#F44336;">Error: '+e+'</span>');
    }
  }
  function startCalCustom(){
    const v = parseFloat(document.getElementById('customPH').value);
    if (isNaN(v) || v < 1 || v > 14) { 
      appendLog('<span style="color:#F44336;">Please enter a valid pH between 1 and 14</span>'); 
      return; 
    }
    startCal(v);
  }
  function resetCalibration(){
    if (!confirm('Are you sure you want to reset all calibration data?')) return;
    fetch('/resetCal').then(()=>{ 
      appendLog('<span style="color:#4CAF50;">Calibration data reset</span>'); 
      fetchStatus(); 
    }).catch(e => {
      appendLog('<span style="color:#F44336;">Reset error: ' + e + '</span>');
    });
  }
  function dumpNow(){
    appendLog('<span style="color:#2A5C8A;">Reading raw voltage...</span>');
    fetch('/dump').then(r=>r.json()).then(j=>{ 
      appendLog('<span style="color:#4CAF50;">Raw measurement: '+Math.round(j.mv)+' mV</span>'); 
      fetchStatus(); 
    }).catch(e => {
      appendLog('<span style="color:#F44336;">Read error: ' + e + '</span>');
    });
  }
  // start polling
  setInterval(fetchStatus, 1000);
  window.onload = fetchStatus;
  </script>)HTML";

  page += R"HTML(</div></body></html>)HTML";
  return page;
}

// ------------------ HTTP handlers ------------------
void handleRoot() { server.send(200, "text/html", getPage()); }

void handleStatus() {
  String j = "{";
  j += "\"mv\":" + String(lastMV) + ",";
  j += "\"ph\":" + (isnan(lastPH) ? "null" : String(lastPH, 2)) + ",";
  j += "\"calValid\":" + String(cal.valid ? "true" : "false") + ",";
  j += "\"numPoints\":" + String(cal.numPoints) + ",";
  
  // Add calibration points array
  j += "\"points\":[";
  for (int i = 0; i < cal.numPoints; i++) {
    if (i > 0) j += ",";
    j += "{\"pH\":" + String(cal.points[i].pH, 2) + ",\"mV\":" + String(cal.points[i].mV, 1) + "}";
  }
  j += "],";
  
  // Handle NaN values for slope and intercept
  if (isnan(cal.slope)) {
    j += "\"slope\":null,";
  } else {
    j += "\"slope\":" + String(cal.slope, 6) + ",";
  }
  
  if (isnan(cal.intercept)) {
    j += "\"intercept\":null,";
  } else {
    j += "\"intercept\":" + String(cal.intercept, 6) + ",";
  }
  
  j += "\"temp\":" + String(FIXED_TEMPERATURE_C, 1);
  j += "}";
  server.send(200, "application/json", j);
}

void handleDump() {
  uint32_t mv = readADCmV_avg();
  String j = "{ \"mv\":" + String(mv) + " }";
  server.send(200, "application/json", j);
}

// /cal?ph=7.0  : perform stability check and record a calibration point
void handleCal() {
  if (!server.hasArg("ph")) {
    server.send(400, "text/plain", "Missing ph param");
    return;
  }
  float refpH = server.arg("ph").toFloat();
  if (!(refpH >= 1.0f && refpH <= 14.0f)) {
    server.send(400, "text/plain", "Invalid ph value. Must be between 1 and 14");
    return;
  }

  // Check if we already have this pH point
  for (int i = 0; i < cal.numPoints; i++) {
    if (fabs(cal.points[i].pH - refpH) < 0.1f) {
      String j = "{ \"ok\": false, \"error\": \"pH value too close to existing calibration point\" }";
      server.send(200, "application/json", j);
      return;
    }
  }

  // Check if we have space for more points
  if (cal.numPoints >= 5) {
    String j = "{ \"ok\": false, \"error\": \"Maximum of 5 calibration points reached\" }";
    server.send(200, "application/json", j);
    return;
  }

  // Perform blocking stable measurement (this will take STABLE_ROUNDS * STABLE_DELAY_MS + sampling)
  float measured = waitForStableMeasurement();
  if (measured <= 0.0f) {
    // failed stability
    String j = "{ \"ok\": false, \"error\": \"Measurement not stable\" }";
    server.send(200, "application/json", j);
    return;
  }

  // Add the new calibration point
  cal.points[cal.numPoints].pH = refpH;
  cal.points[cal.numPoints].mV = measured;
  cal.numPoints++;
  
  // If we have at least 2 points, compute the calibration
  if (cal.numPoints >= 2) {
    computeCalibration();
  } else {
    cal.valid = false;
    cal.slope = NAN;
    cal.intercept = NAN;
  }

  saveCal();

  // respond with result
  String j = "{";
  j += "\"ok\": true,";
  j += "\"mv\": " + String(measured, 2) + ",";
  j += "\"completed\": " + String(cal.valid ? "true" : "false");
  j += "}";
  server.send(200, "application/json", j);
}

void handleResetCal() {
  resetCal();
  server.send(200, "text/plain", "OK");
}

// ------------------ setup & loop ------------------
void setup() {
  Serial.begin(115200);

  // init EEPROM and calibration
  EEPROM.begin(EEPROM_SIZE);
  loadCal();

  // i2c and OLED
  Wire.begin(D1, D2);
  u8g2.begin();

  // startup oled message
  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_ncenB10_tr);
  u8g2.drawStr(2, 20, "pH Tester");
  u8g2.drawStr(2, 40, "Starting...");
  u8g2.sendBuffer();

  // SoftAP
  WiFi.softAP(AP_SSID, AP_PASS);
  delay(200);

  // start server
  server.on("/", handleRoot);
  server.on("/status", handleStatus);
  server.on("/dump", handleDump);
  server.on("/cal", handleCal);
  server.on("/resetCal", handleResetCal);
  server.begin();
}

unsigned long lastStatusMillis = 0;
void loop() {
  server.handleClient();

  // update measured values twice per second
  if (millis() - lastStatusMillis > 500) {
    lastStatusMillis = millis();
    uint32_t mv = readADCmV_avg();
    float mv_f = (float)mv;
    if (smoothedMV <= 0.0f) smoothedMV = mv_f; // init on first sample
    smoothedMV = smoothedMV * (1.0f - SMOOTH_ALPHA) + mv_f * SMOOTH_ALPHA;
    lastMV = (uint32_t)(smoothedMV + 0.5f);
    if (cal.valid) lastPH = cal.slope * (float)lastMV + cal.intercept;
    else lastPH = NAN;
    updateOLED(lastMV, lastPH);
  }
}