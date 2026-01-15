#include <Arduino.h>
#include <EEPROM.h>
#include <Wire.h>
#include <U8g2lib.h>
#include <ESP8266WiFi.h>
#include <ESP8266WebServer.h>

#include "TempSensor.h"
#include "PHProbe.h"

// ---------- config ----------
#define EEPROM_SIZE 512
const char* AP_SSID = "PHTester";
const char* AP_PASS = "12345678";

// Optional compile-time STA fallback
const char* STA_SSID = "SOGTech";
const char* STA_PASS = "D5hWk9Nc$QaLp";

TempSensor tempSensor(D5);
PHProbe phProbe(A0);

U8G2_SH1106_128X64_NONAME_F_HW_I2C u8g2(U8G2_R0, /* reset=*/ U8X8_PIN_NONE);

ESP8266WebServer server(80);

unsigned long lastStatusMillis = 0;
uint32_t lastMV = 0;
float lastPH = NAN;
float smoothedMV = 0.0f;
const float SMOOTH_ALPHA = 0.25f;
float temp = 0;

// Forward declarations
String getPage();
void updateOLED(uint32_t mv, float ph, float tempC);

// ---------- web handlers ----------
void handleRoot() { server.send(200, "text/html", getPage()); }

void handleStatus() {
  String j = "{";
  j += "\"mv\":" + String(lastMV) + ",";
  j += "\"ph\":" + (isnan(lastPH) ? "null" : String(lastPH, 2)) + ",";
  auto cal = phProbe.getCalibration();
  j += "\"calValid\":" + String(cal.valid ? "true" : "false") + ",";
  int numPoints = (cal.refPH1 != 0.0f) + (cal.refPH2 != 0.0f);
  j += "\"numPoints\":" + String(numPoints) + ",";
  j += "\"points\":[";
  bool first = true;
  if (cal.refPH1 != 0.0f) {
    j += "{\"pH\":" + String(cal.refPH1, 2) + ",\"mV\":" + String(cal.refMV1, 1) + "}";
    first = false;
  }
  if (cal.refPH2 != 0.0f) {
    if (!first) j += ",";
    j += "{\"pH\":" + String(cal.refPH2, 2) + ",\"mV\":" + String(cal.refMV2, 1) + "}";
  }
  j += "],";
  if (isnan(cal.slope)) j += "\"slope\":null,";
  else j += "\"slope\":" + String(cal.slope, 6) + ",";
  if (isnan(cal.intercept)) j += "\"intercept\":null,";
  else j += "\"intercept\":" + String(cal.intercept, 6) + ",";
  j += "\"temp\":" + String(temp, 1);
  j += "}";
  server.send(200, "application/json", j);
}

void handleDump() {
  float mv = phProbe.readFilteredMV();
  String j = "{ \"mv\":" + String(mv, 2) + " }";
  server.send(200, "application/json", j);
}

void handleCal() {
  if (!server.hasArg("ph")) {
    server.send(400, "application/json", "{\"ok\":false, \"error\":\"Missing ph param\"}");
    return;
  }
  float refpH = server.arg("ph").toFloat();
  if (!(refpH >= 1.0f && refpH <= 14.0f)) {
    server.send(400, "application/json", "{\"ok\":false, \"error\":\"Invalid ph value\"}");
    return;
  }

  auto cal = phProbe.getCalibration();
  if ((cal.refPH1 != 0.0f && fabs(cal.refPH1 - refpH) < 0.05f) ||
      (cal.refPH2 != 0.0f && fabs(cal.refPH2 - refpH) < 0.05f)) {
    server.send(200, "application/json", "{\"ok\":false,\"error\":\"pH value too close to existing calibration point\"}");
    return;
  }

  float measured = phProbe.waitForStableMeasurement();
  if (measured <= 0.0f) {
    server.send(200, "application/json", "{\"ok\":false,\"error\":\"Measurement not stable\"}");
    return;
  }

  float calTemp = tempSensor.readTemperature(); // °C
  phProbe.addCalibrationPoint(refpH, measured, calTemp);
  auto newcal = phProbe.getCalibration();
  String resp = "{";
  resp += "\"ok\": true,";
  resp += "\"mv\": " + String(measured, 2) + ",";
  resp += "\"completed\": " + String(newcal.valid ? "true" : "false");
  resp += "}";
  server.send(200, "application/json", resp);
}

void handleResetCal() {
  phProbe.resetCalibration();
  server.send(200, "text/plain", "OK");
}

// WiFi pages
void handleWifiPage() {
  String page = "<!doctype html><html><head><meta name='viewport' content='width=device-width,initial-scale=1'>";
  page += "<title>WiFi Config</title></head><body style='font-family:Arial;padding:16px;'>";
  page += "<h2>Configure WiFi (Station)</h2>";
  page += "<form method='POST' action='/savewifi'>";
  page += "SSID:<br><input name='ssid' maxlength='31' value=''><br>";
  page += "Password:<br><input name='pass' type='password' maxlength='63' value=''><br><br>";
  page += "<button type='submit'>Save & Connect</button>";
  page += "</form><p><a href='/'>Back</a></p></body></html>";
  server.send(200, "text/html", page);
}

void handleSaveWifi() {
  if (!server.hasArg("ssid")) { server.send(400, "text/plain", "Missing ssid"); return; }
  String s = server.arg("ssid");
  String p = server.arg("pass");

  struct WifiBlock { uint16_t sig; char ssid[32]; char pass[64]; };
  WifiBlock wb;
  memset(&wb, 0, sizeof(wb));
  wb.sig = 0x5749;
  s.toCharArray(wb.ssid, sizeof(wb.ssid));
  p.toCharArray(wb.pass, sizeof(wb.pass));
  EEPROM.put(128, wb);
  EEPROM.commit();

  WiFi.mode(WIFI_AP_STA);
  WiFi.begin(wb.ssid, wb.pass);
  uint32_t start = millis();
  bool ok = false;
  while (millis() - start < 8000) {
    if (WiFi.status() == WL_CONNECTED) { ok = true; break; }
    delay(200);
    yield();
  }
  String resp = "{\"ok\":" + String(ok ? "true" : "false") + ",\"ip\":\"";
  resp += (ok ? WiFi.localIP().toString() : String("")) + "\"}";
  server.send(200, "application/json", resp);
}

// ---------- full UI page (your HTML/JS preserved) ----------
String getPage() {
  // I placed your full UI HTML here unchanged from earlier message for identical UI.
  // For readability I collapse the long string; paste your full UI if you want to edit it.
  String page;
  page.reserve(9000);
  page += R"HTML(<!doctype html><html lang="en"><head><meta name='viewport' content='width=device-width,initial-scale=1'><title>pH Tester</title>)HTML";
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
  a.link {color:var(--primary); font-weight:600;}
  @media(max-width:900px){.grid-3{grid-template-columns:1fr}}
  @media(max-width:768px){.container{padding:16px} .cal-grid{grid-template-columns:1fr} .action-buttons{grid-template-columns:1fr}}
  </style>)CSS";
  page += R"HTML(</head><body><div class="container"><h1>Temperature & pH Tester</h1>)HTML";
  page += R"HTML(<div class="grid-3" style="margin-bottom:20px">)HTML";
  page += R"HTML(<div class="card"><p class="label">Voltage</p><p id="mvVal" class="value">--</p><p class="small">millivolts</p></div>)HTML";
  page += R"HTML(<div class="card"><p class="label">pH Value</p><p id="phVal" class="value">--</p><p class="small">pH units</p></div>)HTML";
  page += R"HTML(<div class="card"><p class="label">Calibration</p><p id="calStatus" class="value">--</p><p class="small" id="calPointsCount">0 points</p></div>)HTML";
  page += R"HTML(</div>)HTML";
  page += R"HTML(
  <div class="card" style="margin-bottom:20px">
    <p class="label">Temperature</p>
    <p id="tempVal" class="value">--</p>
  </div>
  )HTML";
  page += R"HTML(<div class="card" style="margin-bottom:20px"><p class="label">Calibration Points</p>)HTML";
  page += R"HTML(<div class="cal-grid">)HTML";
  page += R"HTML(<button onclick="startCal(7.0)">Calibrate pH 7.00</button>)HTML";
  page += R"HTML(<button onclick="startCal(4.0)">Calibrate pH 4.00</button>)HTML";
  page += R"HTML(<button onclick="startCal(10.0)">Calibrate pH 10.00</button>)HTML";
  page += R"HTML(<div class="custom-cal"><input id="customPH" type="number" step="0.01" min="1" max="14" placeholder="Enter custom pH value"><button onclick="startCalCustom()">Calibrate</button></div>)HTML";
  page += R"HTML(</div>)HTML";
  page += R"HTML(<div class="action-buttons">)HTML";
  page += R"HTML(<button onclick="resetCalibration()" class="btn-danger">Reset Calibration</button>)HTML";
  page += R"HTML(<button onclick="dumpNow()" class="btn-warning">Read Raw Voltage</button>)HTML";
  page += R"HTML(</div>)HTML";
  page += R"HTML(<div id="calLog" class="small" style="margin-top:12px;min-height:20px;"></div>)HTML";
  page += R"HTML(<div class="cal-points"><p class="label">Current Calibration Points</p><div id="calPoints"><p style="text-align:center;color:#999;">No calibration points yet</p></div></div>)HTML";
  page += R"HTML(</div>)HTML";
  page += R"HTML(<div style="margin-bottom:12px"><a class="link" href="/wifi">Configure WiFi (Station)</a></div>)HTML";
  page += R"HTML(<script>
  async function fetchStatus(){
    try {
      const r = await fetch('/status');
      if (!r.ok) throw new Error('Network error');
      const j = await r.json();
      document.getElementById('mvVal').innerText = Math.round(j.mv);
      document.getElementById('phVal').innerText = j.ph === null ? '--' : j.ph.toFixed(2);
      document.getElementById('tempVal').innerHTML = j.temp.toFixed(1) + ' &deg;C';
      document.getElementById('calStatus').innerText = j.calValid ? 'Calibrated' : 'Not Calibrated';
      document.getElementById('calPointsCount').innerText = j.numPoints + ' point' + (j.numPoints !== 1 ? 's' : '');
      let pointsHtml = '';
      if (j.points && j.points.length > 0) {
        j.points.forEach(point => {
          pointsHtml += '<div class=\"point\"><span>pH ' + point.pH.toFixed(2) + '</span><span>' + point.mV.toFixed(1) + ' mV</span></div>';
        });
      } else {
        pointsHtml = '<p style=\"text-align:center;color:#999;\">No calibration points yet</p>';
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
    appendLog('<span style=\"color:#2A5C8A;\">Measuring pH ' + phRef + '... Keep probe steady in buffer</span>');
    try {
      const resp = await fetch('/cal?ph='+encodeURIComponent(phRef));
      const j = await resp.json();
      if (j.ok){
        appendLog('<span style=\"color:#4CAF50;\">Recorded: pH '+phRef+' => '+j.mv.toFixed(2)+' mV. '+(j.completed ? 'Calibration complete!' : 'Need at least 2 points.')+'</span>');
      } else {
        if (j.error) {
          appendLog('<span style=\"color:#F44336;\">Error: ' + j.error + '</span>');
        } else {
          appendLog('<span style=\"color:#F44336;\">Measurement unstable - try again</span>');
        }
      }
      fetchStatus();
    } catch(e){
      appendLog('<span style=\"color:#F44336;\">Error: '+e+'</span>');
    }
  }
  function startCalCustom(){
    const v = parseFloat(document.getElementById('customPH').value);
    if (isNaN(v) || v < 1 || v > 14) { 
      appendLog('<span style=\"color:#F44336;\">Please enter a valid pH between 1 and 14</span>'); 
      return; 
    }
    startCal(v);
  }
  function resetCalibration(){
    if (!confirm('Are you sure you want to reset all calibration data?')) return;
    fetch('/resetCal').then(()=>{ 
      appendLog('<span style=\"color:#4CAF50;\">Calibration data reset</span>'); 
      fetchStatus(); 
    }).catch(e => {
      appendLog('<span style=\"color:#F44336;\">Reset error: ' + e + '</span>');
    });
  }
  function dumpNow(){
    appendLog('<span style=\"color:#2A5C8A;\">Reading raw voltage...</span>');
    fetch('/dump').then(r=>r.json()).then(j=>{ 
      appendLog('<span style=\"color:#4CAF50;\">Raw measurement: '+Math.round(j.mv)+' mV</span>'); 
      fetchStatus(); 
    }).catch(e => {
      appendLog('<span style=\"color:#F44336;\">Read error: ' + e + '</span>');
    });
  }
  setInterval(fetchStatus, 1000);
  window.onload = fetchStatus;
  </script>)HTML";
  page += R"HTML(</div></body></html>)HTML";
  return page;
}

// ---------- OLED ----------
void updateOLED(uint32_t mv, float ph, float tempC) {
  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_ncenB08_tr);
  char buf[64];
  if (isnan(ph)) snprintf(buf, sizeof(buf), "pH: --"); else snprintf(buf, sizeof(buf), "pH: %.2f", ph);
  u8g2.drawStr(2, 14, buf);
  snprintf(buf, sizeof(buf), "mV: %u mV", mv);
  u8g2.drawStr(2, 30, buf);
  snprintf(buf, sizeof(buf), "T: %.1f C", tempC);
  u8g2.drawStr(2, 46, buf);
  auto cal = phProbe.getCalibration();
  if (cal.valid) {
    snprintf(buf, sizeof(buf), "Cal: 2 pts");
  } else {
    snprintf(buf, sizeof(buf), "Cal: %d pt(s)", (cal.refPH1 != 0.0f) + (cal.refPH2 != 0.0f));
  }
  u8g2.drawStr(2, 60, buf);
  u8g2.sendBuffer();
}

// ---------- setup & loop ----------
void setup() {
  Serial.begin(115200);
  delay(50);
  EEPROM.begin(EEPROM_SIZE);
  phProbe.begin();
  tempSensor.begin();

  Wire.begin(D1, D2);
  u8g2.begin();
  u8g2.setFont(u8g2_font_ncenB10_tr);
  u8g2.clearBuffer();
  u8g2.drawStr(2, 20, "Starting...");
  u8g2.sendBuffer();

  WiFi.mode(WIFI_AP_STA);
  WiFi.softAP(AP_SSID, AP_PASS);
  Serial.printf("AP '%s' started. AP IP=%s\n", AP_SSID, WiFi.softAPIP().toString().c_str());

  // Try connecting STA using compile-time creds (fallback) - optional
  WiFi.begin(STA_SSID, STA_PASS);
  unsigned long start = millis();
  const unsigned long timeout = 15000UL;
  while (WiFi.status() != WL_CONNECTED && (millis() - start) < timeout) {
    delay(500);
    Serial.print(".");
    yield();
  }
  Serial.println();
  if (WiFi.status() == WL_CONNECTED) {
    Serial.printf("STA connected. IP=%s\n", WiFi.localIP().toString().c_str());
  } else {
    Serial.println("STA not connected (still running AP).");
  }

  server.on("/", HTTP_GET, handleRoot);
  server.on("/status", HTTP_GET, handleStatus);
  server.on("/dump", HTTP_GET, handleDump);
  server.on("/cal", HTTP_GET, handleCal);
  server.on("/resetCal", HTTP_GET, handleResetCal);
  server.on("/wifi", HTTP_GET, handleWifiPage);
  server.on("/savewifi", HTTP_POST, handleSaveWifi);
  server.begin();
  Serial.println("HTTP server started");
}

void loop() {
  server.handleClient();
  if (millis() - lastStatusMillis > 500) {
    lastStatusMillis = millis();
    float mv = phProbe.readFilteredMV();
    if (smoothedMV <= 0.0f) smoothedMV = mv;
    smoothedMV = smoothedMV*(1.0f-SMOOTH_ALPHA) + mv*SMOOTH_ALPHA;
    lastMV = (uint32_t)(smoothedMV + 0.5f);
    lastPH = phProbe.mVtoPH((float)lastMV, temp);
    temp = tempSensor.readTemperature();
    updateOLED(lastMV, lastPH, temp);
  }
  yield();
}
