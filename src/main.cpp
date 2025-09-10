/*
  Lux-only ESP32 controller
  - BH1750 lux sensor on I2C (default address 0x23)
  - LED PWM on GPIO2
  - Web UI via SoftAP (http://192.168.4.1/)
  - Endpoints:
     GET /            -> UI
     GET /ledStatus   -> JSON status
     GET /ledBrightness?value=<0-255>  -> set manual brightness (disables lux control)
     GET /ledToggle    -> toggle LED on/off
     GET /setLuxTarget?value=<lux>&enabled=<0|1>  -> set target & enable/disable lux control
*/

#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <WebServer.h>

// BH1750
#define BH1750_ADDR 0x23

// PWM settings
#define LED_PIN       2       // GPIO2
static const int PWM_CHANNEL = 0;
static const int PWM_FREQ    = 5000; // Hz
static const int PWM_RES     = 8;    // bits (0-255)

// SoftAP credentials
const char *AP_SSID = "LuxController";
const char *AP_PASS = "12345678";

WebServer server(80);

// Conversion for PPFD estimate (user had 0.0187)
const float CONVERSION_FACTOR = 0.0187;
static const float margin = 1000.0; // keep from original code

// Globals
volatile int duty = 20; // 0-255
bool ledState = true;   // true = ON
bool luxEnabled = false;
float luxTarget = 1000.0; // default target lux
float latestLux = 0.0;
float latestPPFD = 0.0;
bool bh1750Initialized = false;

// timers
unsigned long lastLuxRead = 0;
const unsigned long LUX_READ_INTERVAL = 800; // ms

// Forward
bool setupBH1750();
bool readBH1750(float &outLux);
void startPWM();
void applyDuty(int d);
String buildPage();
String jsonStatus();

void setup() {
  Serial.begin(115200);
  delay(100);

  Serial.println("\n=== Lux-only ESP32 Controller ===");

  // I2C
  Wire.begin(21, 22);
  Wire.setClock(100000);

  // PWM init
  startPWM();
  applyDuty(duty);
  Serial.printf("Starting PWM, duty=%d\n", duty);

  // Try initialize BH1750
  if (!setupBH1750()) {
    Serial.println("BH1750 init failed (will retry during operation).");
  } else {
    Serial.println("BH1750 initialized.");
  }

  // Start SoftAP
  WiFi.softAP(AP_SSID, AP_PASS);
  IPAddress ip = WiFi.softAPIP();
  Serial.printf("AP started. Connect to SSID '%s' (pass '%s') and open http://%s/\n", AP_SSID, AP_PASS, ip.toString().c_str());

  // Web routes
  server.on("/", HTTP_GET, [](){ server.send(200, "text/html", buildPage()); });
  server.on("/ledStatus", HTTP_GET, []() {
    server.send(200, "application/json", jsonStatus());
  });
  server.on("/ledBrightness", HTTP_GET, []() {
    if (server.hasArg("value")) {
      String v = server.arg("value");
      int val = constrain(v.toInt(), 0, 255);
      duty = val;
      // manual adjustment disables lux control
      luxEnabled = false;
      applyDuty(duty);
      Serial.printf("Manual brightness set: %d\n", duty);
    }
    server.send(200, "text/plain", "OK");
  });
  server.on("/ledToggle", HTTP_GET, []() {
    ledState = !ledState;
    applyDuty(ledState ? duty : 0);
    Serial.printf("LED toggled, now %s\n", ledState ? "ON" : "OFF");
    server.send(200, "text/plain", "OK");
  });
  server.on("/setLuxTarget", HTTP_GET, []() {
    if (server.hasArg("value")) {
      luxTarget = server.arg("value").toFloat();
    }
    if (server.hasArg("enabled")) {
      luxEnabled = (server.arg("enabled").toInt() != 0);
    }
    Serial.printf("Set lux target %.1f, enabled=%d\n", luxTarget, luxEnabled ? 1 : 0);
    server.send(200, "text/plain", "OK");
  });

  server.begin();
  Serial.println("HTTP server started.");
}

void loop() {
  server.handleClient();

  // Attempt BH1750 reinit if not initialized
  if (!bh1750Initialized) {
    if (millis() - lastLuxRead > 5000) { // try occasionally
      if (setupBH1750()) {
        bh1750Initialized = true;
      }
      lastLuxRead = millis();
    }
  }

  // periodic lux read
  if (millis() - lastLuxRead >= LUX_READ_INTERVAL) {
    lastLuxRead = millis();
    float luxVal = 0;
    if (bh1750Initialized && readBH1750(luxVal)) {
      latestLux = luxVal;
      latestPPFD = luxTarget * CONVERSION_FACTOR; // keep same style as original
      // Auto-tune PWM if lux control enabled and LED is ON
      if (luxEnabled && ledState) {
        static unsigned long lastAdjust = 0;
        const unsigned long fastInterval = 20;  // ms
        const unsigned long slowInterval = 50;  // ms

        unsigned long now = millis();
        float target = luxTarget;
        int delta = 0;
        unsigned long interval;

        if (luxVal < target - margin) {
          delta = +1;
          interval = fastInterval;
        } else if (luxVal > target + margin) {
          delta = -1;
          interval = fastInterval;
        } else if (luxVal < target) {
          delta = +1;
          interval = slowInterval;
        } else {
          delta = -1;
          interval = slowInterval;
        }

        if (now - lastAdjust >= interval) {
          int newDuty = constrain(duty + delta, 0, 255);
          if (newDuty != duty) {
            duty = newDuty;
            applyDuty(duty);
            Serial.printf("Auto duty adjust -> %d (Lux %.1f, target %.1f)\n", duty, luxVal, target);
          }
          lastAdjust = now;
        }
      }
    } else {
      // read failed: mark not initialized and will retry init in background
      bh1750Initialized = false;
      Serial.println("BH1750 read failed; will retry init.");
    }
  }

  // small yield
  delay(10);
}


// ---------- Functions ----------

void startPWM() {
  ledcSetup(PWM_CHANNEL, PWM_FREQ, PWM_RES);
  ledcAttachPin(LED_PIN, PWM_CHANNEL);
}

void applyDuty(int d) {
  if (!ledState) {
    ledcWrite(PWM_CHANNEL, 0);
  } else {
    ledcWrite(PWM_CHANNEL, d);
  }
}

// BH1750 init: power on + reset
bool setupBH1750() {
  Wire.beginTransmission(BH1750_ADDR);
  Wire.write(0x01); // POWER ON
  uint8_t err = Wire.endTransmission();
  if (err != 0) {
    Serial.printf("BH1750 init I2C ack error: %u\n", err);
    return false;
  }
  // optional reset
  Wire.beginTransmission(BH1750_ADDR);
  Wire.write(0x07);
  Wire.endTransmission();
  bh1750Initialized = true;
  return true;
}

// one-shot high-res read (0x10) -> returns lux in outLux
bool readBH1750(float &outLux) {
  Wire.beginTransmission(BH1750_ADDR);
  Wire.write(0x10); // High-resolution one-shot
  uint8_t err = Wire.endTransmission();
  if (err != 0) {
    Serial.printf("BH1750 cmd write err: %u\n", err);
    return false;
  }
  delay(180); // datasheet ~120ms; add margin
  int available = Wire.requestFrom(BH1750_ADDR, (uint8_t)2);
  if (available != 2) {
    Serial.printf("BH1750 read bytes mismatch: %d\n", available);
    return false;
  }
  uint16_t raw = (uint16_t(Wire.read()) << 8) | uint16_t(Wire.read());
  outLux = raw / 1.2F;
  return true;
}

// Build minimal page with slider, checkbox, live lux + ppfd
String buildPage() {
  String html;
  html.reserve(6000);
  html += "<!doctype html><html><head><meta name='viewport' content='width=device-width,initial-scale=1'/><title>Lux Controller</title>";
  html += "<style>"
          "body{font-family:Arial,Helvetica,sans-serif;margin:18px;background:#f4fbff;color:#16324a}"
          ".card{background:#fff;padding:16px;border-radius:10px;box-shadow:0 8px 20px rgba(0,0,0,0.06);max-width:900px;margin:10px auto}"
          "h1{color:#2A5C8A;text-align:center}"
          ".row{display:flex;gap:12px;flex-wrap:wrap}"
          ".col{flex:1;min-width:220px}"
          ".status{font-size:1.2rem;font-weight:700;color:#243b52}"
          "label{display:flex;align-items:center;gap:8px;font-weight:600}"
          "input[type=range]{width:100%}"
          "button{padding:10px;border-radius:8px;border:0;background:#2A5C8A;color:#fff;font-weight:700;cursor:pointer}"
          ".small{font-size:0.9rem;color:#556b7a}"
          "</style></head><body>";
  html += "<div class='card'><h1>Lux Controller</h1>";
  html += "<div class='row'>";
  html += "<div class='col'><p class='small'>LED State</p><p id='ledState' class='status'>--</p></div>";
  html += "<div class='col'><p class='small'>Brightness</p><p id='ledBrightness' class='status'>--%</p></div>";
  html += "<div class='col'><p class='small'>Current Lux</p><p id='luxValue' class='status'>--</p></div>";
  html += "</div><hr/>";
  html += "<div class='card' style='box-shadow:none;margin:8px 0;padding:12px'>";
  html += "<label><input type='checkbox' id='luxCheckbox' onchange='toggleLuxControl()'/> Enable Lux Control</label>";
  html += "<div style='margin-top:8px;display:flex;gap:8px;align-items:center'>";
  html += "<input id='luxTargetInput' type='number' placeholder='Target Lux' style='flex:1;padding:8px;border-radius:6px;border:1px solid #ddd' />";
  html += "<button onclick='setLuxTarget()'>Set Target</button></div>";
  html += "</div>";
  html += "<div class='card' style='box-shadow:none;margin:8px 0;padding:12px'>";
  html += "<p class='small'>Manual Brightness</p>";
  html += "<input id='brightnessSlider' type='range' min='0' max='100' value='0' oninput='setBrightness()' />";
  html += "<div style='display:flex;justify-content:space-between;margin-top:8px'><span>0%</span><span>50%</span><span>100%</span></div>";
  html += "<div style='margin-top:10px'><button onclick='toggleLED()'>Toggle LED</button></div>";
  html += "</div>";
  html += "</div>";
  html += "<script>"
          "let ignorePollUntil=0; let isAdjusting=false;"
          "document.getElementById('brightnessSlider').addEventListener('mousedown',()=>isAdjusting=true);"
          "document.getElementById('brightnessSlider').addEventListener('mouseup',()=>isAdjusting=false);"
          "function fetchLEDStatus(){fetch('/ledStatus').then(r=>r.json()).then(data=>{"
          "document.getElementById('ledState').innerText = data.ledState ? 'ON' : 'OFF';"
          "const p = Math.round((data.ledBrightness/2.55));"
          "document.getElementById('ledBrightness').innerText = p + '%';"
          "if(!isAdjusting) document.getElementById('brightnessSlider').value = p;"
          "document.getElementById('luxValue').innerText = Math.round(data.lux||0);"
          "document.getElementById('luxCheckbox').checked = !!data.luxEnabled;"
          "document.getElementById('luxTargetInput').value = data.luxTarget||0;"
          "}).catch(e=>{});}"
          "function setBrightness(){const s=document.getElementById('brightnessSlider');const pct=s.value;document.getElementById('ledBrightness').innerText = pct+'%';ignorePollUntil=Date.now()+600;"
          "clearTimeout(window._brTimer);window._brTimer=setTimeout(()=>{const val=Math.round((pct/100)*255);fetch('/ledBrightness?value='+val);},250)}"
          "function toggleLED(){fetch('/ledToggle').then(()=>fetchLEDStatus());}"
          "function toggleLuxControl(){const checked=document.getElementById('luxCheckbox').checked;const val=document.getElementById('luxTargetInput').value||0;fetch('/setLuxTarget?value='+encodeURIComponent(val)+'&enabled='+(checked?1:0)).then(()=>fetchLEDStatus());}"
          "function setLuxTarget(){const v=document.getElementById('luxTargetInput').value||0;fetch('/setLuxTarget?value='+encodeURIComponent(v)+'&enabled=1').then(()=>{document.getElementById('luxCheckbox').checked=true;fetchLEDStatus();});}"
          "setInterval(()=>{if(Date.now()>ignorePollUntil) fetchLEDStatus();},1000);window.onload=fetchLEDStatus;"
          "</script>";
  html += "</body></html>";
  return html;
}

String jsonStatus() {
  // Build a small JSON string
  String s = "{";
  s += "\"ledState\":";
  s += (ledState ? "true" : "false");
  s += ",\"ledBrightness\":";
  s += String(duty);
  s += ",\"lux\":";
  s += String(latestLux, 1);
  s += ",\"luxTarget\":";
  s += String(luxTarget, 1);
  s += ",\"luxEnabled\":";
  s += (luxEnabled ? "true" : "false");
  s += ",\"ppfd\":";
  s += String(latestPPFD, 2);
  s += "}";
  return s;
}
