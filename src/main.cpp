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

// ADC / sampling settings (ESP8266)
const int ADC_MAX_READING = 1023;   // 10-bit ADC
const float ADC_REF_VOLTAGE = 1.0f; // ADC ref ~1.0V for many boards
const float VOLTAGE_DIVIDER_RATIO = 3.3f; // if board divides 0-3.3V -> 0-1.0V
const int PH_SENSOR_PIN = A0;
const int SAMPLE_COUNT = 40;
const int SAMPLE_DELAY_MS = 2;
const int DROP_EXTREME = 5;
const int STABLE_ROUNDS = 8;
const uint32_t STABLE_DELAY_MS = 500;
const float STABLE_THRESHOLD_MV = 3.0f; // p2p threshold for stability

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
  float readings[STABLE_ROUNDS];
  for (int r = 0; r < STABLE_ROUNDS; ++r) {
    readings[r] = (float)readADCmV_avg();
    delay(STABLE_DELAY_MS);
  }
  float mn = readings[0], mx = readings[0], sum = 0;
  for (int r = 0; r < STABLE_ROUNDS; ++r) {
    if (readings[r] < mn) mn = readings[r];
    if (readings[r] > mx) mx = readings[r];
    sum += readings[r];
  }
  float p2p = mx - mn;
  float avg = sum / STABLE_ROUNDS;
  if (p2p <= STABLE_THRESHOLD_MV) return avg;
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
  :root{--primary:#2A5C8A;--light:#F8F9FA;--dark:#2D3748}
  body{font-family:Segoe UI,Arial,Helvetica,sans-serif;margin:18px;background:linear-gradient(135deg,#eaf6fb 0%,#f7f9fb 100%);color:var(--dark)}
  .container{max-width:980px;margin:0 auto;background:#fff;padding:18px;border-radius:12px;box-shadow:0 10px 30px rgba(0,0,0,0.06)}
  h1{text-align:center;color:var(--primary);margin-top:0}
  .grid-3{display:grid;grid-template-columns:repeat(3,1fr);gap:12px}
  .card{background:var(--light);padding:12px;border-radius:10px}
  .label{font-weight:700;color:#556b7a;margin:0 0 6px 0}
  .value{font-weight:800;font-size:1.6rem;color:var(--dark)}
  button{background:var(--primary);color:#fff;border:0;padding:10px 12px;border-radius:8px;cursor:pointer;font-weight:700}
  input[type=range]{width:100%}
  input[type=number], input[type=text]{padding:8px;border-radius:8px;border:1px solid #ddd;width:100%}
  .small{font-size:0.9rem;color:#556b7a}
  .cal-points {margin-top: 12px; border-top: 1px solid #ddd; padding-top: 12px;}
  .point {display: flex; justify-content: space-between; margin-bottom: 6px;}
  @media(max-width:900px){.grid-3{grid-template-columns:1fr}}
  </style>)CSS";

  page += R"HTML(</head><body><div class="container"><h1>pH Tester & Calibrator</h1>)HTML";

  // Status row
  page += R"HTML(<div class="grid-3" style="margin-bottom:12px">)HTML";
  page += R"HTML(<div class="card"><p class="label">mV</p><p id="mvVal" class="value">--</p></div>)HTML";
  page += R"HTML(<div class="card"><p class="label">pH</p><p id="phVal" class="value">--</p></div>)HTML";
  page += R"HTML(<div class="card"><p class="label">Calibration</p><p id="calStatus" class="value">--</p></div>)HTML";
  page += R"HTML(</div>)HTML";

  // Fixed temperature display (no input)
  page += R"HTML(<div class="card" style="margin-bottom:12px"><p class="label">Temperature (fixed)</p><p class="value">25.0 &deg;C</p></div>)HTML";

  // Calibration panel
  page += R"HTML(<div class="card" style="margin-bottom:12px"><p class="label">Calibration</p>)HTML";
  page += R"HTML(<div style="display:flex;gap:8px;flex-wrap:wrap">)HTML";
  page += R"HTML(<div style="flex:1;min-width:140px"><button onclick="startCal(7.0)">Calibrate pH 7.00</button></div>)HTML";
  page += R"HTML(<div style="flex:1;min-width:140px"><button onclick="startCal(4.0)">Calibrate pH 4.00</button></div>)HTML";
  page += R"HTML(<div style="flex:1;min-width:140px"><button onclick="startCal(10.0)">Calibrate pH 10.00</button></div>)HTML";
  page += R"HTML(<div style="min-width:220px"><input id="customPH" type="number" step="0.01" min="1" max="14" placeholder="Custom pH (1-14)"><button onclick="startCalCustom()">Calibrate Custom</button></div>)HTML";
  page += R"HTML(<div style="flex-basis:100%;height:6px"></div>)HTML";
  page += R"HTML(<div style="flex:1"><button onclick="resetCalibration()" style="background:#F44336">Reset Calibration</button></div>)HTML";
  page += R"HTML(<div style="flex:1"><button onclick="dumpNow()">Dump mV</button></div>)HTML";
  page += R"HTML(</div><div id="calLog" class="small" style="margin-top:8px"></div>)HTML";
  
  // Calibration points display
  page += R"HTML(<div class="cal-points"><p class="label">Current Calibration Points</p><div id="calPoints"></div></div>)HTML";
  
  page += R"HTML(</div>)HTML"; // Close card

  // Footer / script
  page += R"HTML(<script>
  async function fetchStatus(){
    try {
      const r = await fetch('/status');
      if (!r.ok) throw new Error('Network error');
      const j = await r.json();
      document.getElementById('mvVal').innerText = Math.round(j.mv);
      document.getElementById('phVal').innerText = j.ph === null ? 'UNCAL' : j.ph.toFixed(2);
      document.getElementById('calStatus').innerText = j.calValid ? 
        'OK (' + j.numPoints + ' points)' : 
        'NOT CAL (' + j.numPoints + ' points)';
        
      // Update calibration points
      let pointsHtml = '';
      if (j.points && j.points.length > 0) {
        j.points.forEach(point => {
          pointsHtml += '<div class="point"><span>pH ' + point.pH.toFixed(2) + '</span><span>' + point.mV.toFixed(1) + ' mV</span></div>';
        });
      } else {
        pointsHtml = '<p>No calibration points yet</p>';
      }
      document.getElementById('calPoints').innerHTML = pointsHtml;
    } catch(e){
      console.error('Fetch error:', e);
      document.getElementById('phVal').innerText = 'Error';
    }
  }
  function appendLog(txt){ 
    const el = document.getElementById('calLog'); 
    el.innerText = txt; 
  }
  async function startCal(phRef){
    appendLog('Stability check for pH '+phRef+' — please keep probe steady in buffer...');
    try {
      const resp = await fetch('/cal?ph='+encodeURIComponent(phRef));
      const j = await resp.json();
      if (j.ok){
        appendLog('Recorded: pH '+phRef+' => '+j.mv.toFixed(2)+' mV. '+(j.completed ? 'Calibration complete.' : 'Need at least 2 points.'));
      } else {
        if (j.error) {
          appendLog('Error: ' + j.error);
        } else {
          appendLog('Stability failed — try again.');
        }
      }
      fetchStatus();
    } catch(e){
      appendLog('Error: '+e);
    }
  }
  function startCalCustom(){
    const v = parseFloat(document.getElementById('customPH').value);
    if (isNaN(v) || v < 1 || v > 14) { alert('Enter a valid pH between 1 and 14'); return; }
    startCal(v);
  }
  function resetCalibration(){
    if (!confirm('Reset all calibration data?')) return;
    fetch('/resetCal').then(()=>{ appendLog('Calibration reset'); fetchStatus(); });
  }
  function dumpNow(){
    fetch('/dump').then(r=>r.json()).then(j=>{ appendLog('RAW mV: '+Math.round(j.mv)); fetchStatus(); });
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
    lastMV = mv;
    if (cal.valid) lastPH = cal.slope * (float)mv + cal.intercept;
    else lastPH = NAN;
    updateOLED(mv, lastPH);
  }
}