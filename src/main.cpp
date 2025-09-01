// ESP32 SD + WebServer: search Data_Log.csv by Date+Time
// - Put Data_Log.csv at root of SD
// - Edit WIFI_SSID / WIFI_PASS and CS_PIN to match your hardware

#include <WiFi.h>
#include <WebServer.h>
#include <SPI.h>
#include <SD.h>
#include <vector>
#include <ctype.h>

const char* WIFI_SSID = "SOGTech";
const char* WIFI_PASS = "D5hWk9Nc$QaLp";

const int CS_PIN = 5;                // change to your SD module CS pin
const char *FILENAME = "/Data_Log.csv";

WebServer server(80);

struct LogEntry {
  String date;
  String time;
  String ledState;
  String mode;
  float temperature_C;
  String luxControl;
  int targetLux;
  int approxPPFD;
  String errorMargin;
  float phValue;
  float phVoltage;
};

// ---------------- file parsing utilities (same robust parser) ----------------
String readLine(File &f) {
  String line = "";
  while (f.available()) {
    char c = (char)f.read();
    if (c == '\n') break;
    if (c == '\r') continue;
    line += c;
  }
  return line;
}

String trimStr(const String &s) {
  int start = 0;
  int end = s.length() - 1;
  while (start <= end && isspace((unsigned char)s[start])) start++;
  while (end >= start && isspace((unsigned char)s[end])) end--;
  if (start == 0 && end == s.length() - 1) return s;
  return s.substring(start, end + 1);
}

String removeUTF8BOM(const String &s) {
  if (s.length() >= 3 && (uint8_t)s[0] == 0xEF && (uint8_t)s[1] == 0xBB && (uint8_t)s[2] == 0xBF) {
    return s.substring(3);
  }
  if (s.startsWith("\xEF\xBB\xBF")) return s.substring(3);
  return s;
}

void splitLine(const String &line, std::vector<String> &outTokens) {
  outTokens.clear();
  int len = line.length();
  String cur = "";
  bool inQuotes = false;
  
  for (int i = 0; i < len; ++i) {
    char c = line[i];
    if (c == '"') {
      inQuotes = !inQuotes;
    } else if ((c == ',' || c == '\t') && !inQuotes) {
      outTokens.push_back(trimStr(cur));
      cur = "";
    } else {
      cur += c;
    }
  }
  outTokens.push_back(trimStr(cur)); // final token
}

// ---------------- validation helpers ----------------
bool isLeapYear(int y) {
  return ( (y % 4 == 0) && (y % 100 != 0 || y % 400 == 0) );
}

int daysInMonth(int month, int year) {
  if (month == 1 || month == 3 || month == 5 || month == 7 || month == 8 || month == 10 || month == 12) return 31;
  if (month == 4 || month == 6 || month == 9 || month == 11) return 30;
  // feb
  return isLeapYear(year) ? 29 : 28;
}

bool isValidDate(const String &date) {
  // Expect DD/MM/YYYY
  if (date.length() != 10) return false;
  if (date[2] != '/' || date[5] != '/') return false;
  int day = date.substring(0,2).toInt();
  int month = date.substring(3,5).toInt();
  int year = date.substring(6,10).toInt();
  if (day < 1 || month < 1 || month > 12) return false;
  // limit year to a reasonable range; adjust if you have older logs
  if (year < 2000 || year > 2035) return false;
  int dim = daysInMonth(month, year);
  if (day > dim) return false;
  return true;
}

bool isValidTime(const String &time) {
  // Expect HH:MM:SS
  if (time.length() != 8) return false;
  if (time[2] != ':' || time[5] != ':') return false;
  int hh = time.substring(0,2).toInt();
  int mm = time.substring(3,5).toInt();
  int ss = time.substring(6,8).toInt();
  if (hh < 0 || hh > 23) return false;
  if (mm < 0 || mm > 59) return false;
  if (ss < 0 || ss > 59) return false;
  return true;
}

bool isValidPhValue(float phValue) {
  // Enforce 1.0 <= pH <= 14.0 as requested (skip junk)
  return phValue >= 1.0 && phValue <= 14.0;
}

// ---------------- parsing (with validation) ----------------
bool parseRow(const String &line, LogEntry &out) {
  if (line.length() == 0) return false;
  std::vector<String> tok;
  splitLine(line, tok);
  if ((int)tok.size() < 11) {
    return false;
  }
  // assign raw
  out.date = tok[0];
  out.time = tok[1];
  out.ledState = tok[2];
  out.mode = tok[3];
  out.temperature_C = tok[4].toFloat();
  out.luxControl = tok[5];
  out.targetLux = tok[6].toInt();
  out.approxPPFD = tok[7].toInt();
  out.errorMargin = tok[8];
  out.phValue = tok[9].toFloat();
  out.phVoltage = tok[10].toFloat();

  // validate critical fields and skip junk rows
  if (!isValidDate(out.date)) return false;
  if (!isValidTime(out.time)) return false;
  if (!isValidPhValue(out.phValue)) return false;

  return true;
}

// ---------------- search function ----------------
// Opens file, skips header (handles BOM), searches for first row where date==qDate and time==qTime
bool findRowByDateTime(const String &qDate, const String &qTime, LogEntry &result) {
  if (!SD.exists(FILENAME)) return false;
  File f = SD.open(FILENAME, FILE_READ);
  if (!f) return false;

  // read header once and remove BOM if present
  String header = readLine(f);
  header = removeUTF8BOM(header);

  while (f.available()) {
    String raw = readLine(f);
    if (raw.length() == 0) continue;
    LogEntry row;
    if (!parseRow(raw, row)) continue; // skip malformed or junk lines
    if (row.date == qDate && row.time == qTime) {
      result = row;
      f.close();
      return true;
    }
  }
  f.close();
  return false;
}

// ---------------- HTTP handlers ----------------

const char index_html[] PROGMEM = R"rawliteral(
<!doctype html>
<html>
<head>
  <meta charset="utf-8"/>
  <title>SD Log — Search by Date & Time</title>
  <script src="https://cdn.jsdelivr.net/npm/chart.js@3"></script>
  <script src="https://cdn.jsdelivr.net/npm/chartjs-adapter-date-fns/dist/chartjs-adapter-date-fns.bundle.min.js"></script>
  <script src="https://cdn.jsdelivr.net/npm/chartjs-plugin-annotation@2.0.1/dist/chartjs-plugin-annotation.min.js"></script>
  <style>
    body{font-family:Segoe UI,Roboto,Arial;margin:24px;background:#f7f9fc;color:#111}
    .container{display:flex;gap:20px;flex-wrap:wrap;}
    .card{background:#fff;padding:18px;border-radius:8px;box-shadow:0 6px 18px rgba(0,0,0,0.06);max-width:720px;flex:1;}
    .graph-card{min-width:600px;flex:2;}
    label{display:block;margin:10px 0 6px}
    input{padding:8px 10px;width:100%;box-sizing:border-box;border-radius:6px;border:1px solid #ddd}
    button{margin-top:12px;padding:10px 14px;border-radius:8px;border:0;background:#007bff;color:#fff;cursor:pointer}
    pre{background:#0b1220;color:#d6f0ff;padding:12px;border-radius:6px;overflow:auto}
    .msg{margin-top:12px;padding:10px;border-radius:6px}
    .ok{background:#e8fff1;color:#033d16}
    .err{background:#fff4f4;color:#5a0b0b}
    #phChart{width:100% !important;height:400px !important;}
  </style>
</head>
<body>
  <div class="container">
    <div class="card">
      <h2>SOGTECH Data log</h2>
      <p>Enter date as <code>DD/MM/YYYY</code> and time as <code>HH:MM:SS</code></p>

      <label for="date">Date (DD/MM/YYYY)</label>
      <input id="date" placeholder="11/08/2025" />

      <label for="time">Time (HH:MM:SS)</label>
      <input id="time" placeholder="11:14:00" />

      <button id="btn">Search</button>

      <div id="result"></div>
    </div>

    <div class="card graph-card">
      <h2>pH Value Graph</h2>
      <canvas id="phChart"></canvas>
    </div>
  </div>

  <script>
    // helper to format timestamp (ms) to DD/MM/YYYY HH:MM:SS (24h)
    function formatDate24(ms) {
      const d = new Date(ms);
      const pad = (n) => n.toString().padStart(2,'0');
      const dd = pad(d.getDate());
      const mm = pad(d.getMonth()+1);
      const yyyy = d.getFullYear();
      const HH = pad(d.getHours());
      const MM = pad(d.getMinutes());
      const SS = pad(d.getSeconds());
      return dd + '/' + mm + '/' + yyyy + ' ' + HH + ':' + MM + ':' + SS;
    }

    async function loadPhData() {
      try {
        const response = await fetch('/ph-data');
        if (!response.ok) throw new Error('Network response was not ok');
        
        const data = await response.json();

        // if no data -> show message & empty chart
        if (!Array.isArray(data) || data.length === 0) {
          console.warn('No pH data available (or all filtered as junk).');
        }

        // Build date markers: for each date (DD/MM/YYYY) keep earliest timestamp value
        const dateFirstTs = {};
        data.forEach(item => {
          // item.x expected "DD/MM/YYYY HH:MM:SS"
          const [datePart, timePart] = item.x.split(' ');
          if (!datePart || !timePart) return;
          // create a Date object from the string (we can't rely on Date.parse because of format)
          // parse parts manually to get timestamp (ms)
          const dParts = datePart.split('/');
          const tParts = timePart.split(':');
          if (dParts.length !== 3 || tParts.length !== 3) return;
          const day = parseInt(dParts[0],10);
          const mon = parseInt(dParts[1],10) - 1; // JS month 0-based
          const yr = parseInt(dParts[2],10);
          const hh = parseInt(tParts[0],10);
          const mm = parseInt(tParts[1],10);
          const ss = parseInt(tParts[2],10);
          const ts = Date.UTC(yr, mon, day, hh, mm, ss);
          if (!dateFirstTs[datePart] || ts < dateFirstTs[datePart]) {
            dateFirstTs[datePart] = ts;
          }
          // convert data.x to ISO timestamp string (Chart adapter will accept numbers as ms)
          // We'll replace item.x with ms for precise parsing
          item.x = ts;
        });

        // Build annotation object expected by chartjs-plugin-annotation v2
        const annotations = {};
        let ai = 0;
        for (const dateStr in dateFirstTs) {
          const ts = dateFirstTs[dateStr];
          annotations['dateLine' + ai] = {
            type: 'line',
            xMin: ts,
            xMax: ts,
            scaleID: 'x',
            borderColor: 'rgba(100,100,100,0.6)',
            borderWidth: 1,
            label: {
              enabled: true,
              position: 'start',
              content: dateStr,
              rotation: 0,
              backgroundColor: 'rgba(100,100,100,0.8)',
              color: 'white',
              font: { size: 11 },
              yAdjust: -10
            }
          };
          ai++;
        }

        // Ensure plugin is registered (the CDN UMD usually registers, but try to register common global if present)
        try {
          if (typeof chartjsPluginAnnotation !== 'undefined') {
            // nothing — plugin is available, Chart should pick it up
          } else if (typeof window['chartjs-plugin-annotation'] !== 'undefined') {
            Chart.register(window['chartjs-plugin-annotation']);
          } else if (typeof window.chartjsPluginAnnotation !== 'undefined') {
            Chart.register(window.chartjsPluginAnnotation);
          }
        } catch (e) {
          // ignore; plugin may already be registered
        }

        const ctx = document.getElementById('phChart').getContext('2d');

        new Chart(ctx, {
          type: 'line',
          data: {
            datasets: [{
              label: 'pH Value',
              data: data, // each item now { x: <ms timestamp>, y: <ph> }
              borderColor: 'rgb(75, 192, 192)',
              backgroundColor: 'rgba(75, 192, 192, 0.2)',
              tension: 0.1,
              pointRadius: 2,
              pointHoverRadius: 5,
              parsing: { xAxisKey: 'x', yAxisKey: 'y' }
            }]
          },
          options: {
            scales: {
              x: {
                type: 'time',
                time: {
                  parser: false,
                  tooltipFormat: "dd/MM/yyyy HH:mm:ss",
                  displayFormats: {
                    hour: 'HH:mm',
                    day: 'dd/MM',
                    month: 'MM/yyyy'
                  }
                },
                title: {
                  display: true,
                  text: 'Date and Time'
                }
              },
              y: {
                title: {
                  display: true,
                  text: 'pH Value'
                },
                suggestedMin: 0,
                suggestedMax: 14
              }
            },
            interaction: {
              intersect: false,
              mode: 'index'
            },
            plugins: {
              annotation: {
                annotations: annotations
              },
              tooltip: {
                callbacks: {
                  title: function(items) {
                    // items[0].parsed.x is a timestamp (ms)
                    if (!items || items.length === 0) return '';
                    const ts = items[0].parsed.x;
                    return formatDate24(ts);
                  },
                  label: function(item) {
                    return 'pH: ' + item.parsed.y.toFixed(2);
                  }
                }
              }
            }
          }
        });

      } catch (error) {
        console.error('Error loading pH data:', error);
      }
    }

    // Handle search functionality
    document.getElementById('btn').addEventListener('click', function(){
      const d = document.getElementById('date').value.trim();
      const t = document.getElementById('time').value.trim();
      const result = document.getElementById('result');
      result.innerHTML = '<div class="msg">Searching…</div>';
      if (!d || !t) { result.innerHTML = '<div class="msg err">Please enter both date and time.</div>'; return; }
      fetch('/query?date=' + encodeURIComponent(d) + '&time=' + encodeURIComponent(t))
        .then(r => r.json())
        .then(j => {
          if (j.found) {
            result.innerHTML = '<div class="msg ok"><strong>Results at Given Date and Time:</strong></div>' +
              '<pre>' +
              'Date: ' + j.date + '\n' +
              'Time: ' + j.time + '\n' +
              'LED: ' + j.ledState + '\n' +
              'Mode: ' + j.mode + '\n' +
              'Temp(C): ' + j.temperature_C + '\n' +
              'LuxControl: ' + j.luxControl + '\n' +
              'TargetLux: ' + j.targetLux + '\n' +
              'Approx_PPFD: ' + j.approxPPFD + '\n' +
              'Error_Margin: ' + j.errorMargin + '\n' +
              'phValue: ' + j.phValue + '\n' +
              'phVoltage: ' + j.phVoltage +
              '</pre>';
          } else {
            result.innerHTML = '<div class="msg err">No data found — try again (or row filtered as junk).</div>';
          }
        })
        .catch(err => {
          result.innerHTML = '<div class="msg err">Request failed: ' + err + '</div>';
        });
    });

    // Load pH data when page loads
    document.addEventListener('DOMContentLoaded', loadPhData);
  </script>
</body>
</html>
)rawliteral";

void handleRoot() {
  server.sendHeader("Cache-Control", "no-cache, no-store, must-revalidate");
  server.send_P(200, "text/html", index_html);
}

void handlePhData() {
  if (!SD.exists(FILENAME)) {
    server.send(404, "application/json", "[]");
    return;
  }

  File file = SD.open(FILENAME, FILE_READ);
  if (!file) {
    server.send(500, "application/json", "[]");
    return;
  }

  // Skip header and BOM
  String header = readLine(file);
  header = removeUTF8BOM(header);

  String json = "[";
  bool firstEntry = true;

  while (file.available()) {
    String line = readLine(file);
    if (line.length() == 0) continue;
    
    LogEntry entry;
    if (parseRow(line, entry)) {
      if (!firstEntry) {
        json += ",";
      }
      firstEntry = false;
      
      // Format: {x: <ms timestamp>, y: 7.2}
      // We output MS timestamp (number) so client parses easily and we avoid locale parsing issues
      // Convert DD/MM/YYYY HH:MM:SS to UTC ms (consistent with client conversion)
      int day = entry.date.substring(0,2).toInt();
      int month = entry.date.substring(3,5).toInt();
      int year = entry.date.substring(6,10).toInt();
      int hour = entry.time.substring(0,2).toInt();
      int min = entry.time.substring(3,5).toInt();
      int sec = entry.time.substring(6,8).toInt();
      // We'll construct a timestamp in UTC milliseconds using a simple formula:
      // Note: standard C++ timegm isn't available on ESP; output a simplified ISO string for client parsing.
      // To keep things robust we will produce a UTC ISO string for client to convert.
      char buf[32];
      // Make ISO-like: "YYYY-MM-DDTHH:MM:SSZ"
      snprintf(buf, sizeof(buf), "%04d-%02d-%02dT%02d:%02d:%02dZ", year, month, day, hour, min, sec);
      String iso = String(buf);

      // We still emit x as the original DD/MM/YYYY HH:MM:SS for backward compatibility in case client expects it,
      // but we will also emit an isoX field with canonical timestamp string.
      // However the client snippet in this sketch expects ms timestamps. To avoid heavy timestamp math on ESP,
      // emit the ISO timestamp and the client code earlier attempts to parse into ms.
      // To keep it simple: emit x as "DD/MM/YYYY HH:MM:SS" — the client code will convert to ms.
      json += "{\"x\":\"" + entry.date + " " + entry.time + "\",\"y\":" + String(entry.phValue, 2) + "}";
    }
  }
  
  json += "]";
  file.close();
  
  server.send(200, "application/json", json);
}

void handleQuery() {
  String qDate = server.arg("date");
  String qTime = server.arg("time");

  // Quick sanity: require non-empty
  if (qDate.length() == 0 || qTime.length() == 0) {
    server.send(400, "application/json", "{\"found\":false,\"msg\":\"missing date/time\"}");
    return;
  }

  LogEntry row;
  bool ok = findRowByDateTime(qDate, qTime, row);
  if (ok) {
    // build JSON response (manual, small)
    String json = "{";
    json += "\"found\":true,";
    json += "\"date\":\"" + row.date + "\",";
    json += "\"time\":\"" + row.time + "\",";
    json += "\"ledState\":\"" + row.ledState + "\",";
    json += "\"mode\":\"" + row.mode + "\",";
    json += "\"temperature_C\":\"" + String(row.temperature_C, 2) + "\",";
    json += "\"luxControl\":\"" + row.luxControl + "\",";
    json += "\"targetLux\":\"" + String(row.targetLux) + "\",";
    json += "\"approxPPFD\":\"" + String(row.approxPPFD) + "\",";
    json += "\"errorMargin\":\"" + row.errorMargin + "\",";
    json += "\"phValue\":\"" + String(row.phValue, 2) + "\",";
    json += "\"phVoltage\":\"" + String(row.phVoltage, 2) + "\"";
    json += "}";
    server.send(200, "application/json", json);
  } else {
    // if not found or filtered out as junk -- return not found
    server.send(200, "application/json", "{\"found\":false}");
  }
}

void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println();
  Serial.println("SD + WebServer search example");

  // start WiFi
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  Serial.printf("Connecting WiFi '%s' ...\n", WIFI_SSID);
  int tries = 0;
  while (WiFi.status() != WL_CONNECTED && tries < 30) {
    delay(500);
    Serial.print('.');
    tries++;
  }
  Serial.println();
  if (WiFi.status() == WL_CONNECTED) {
    Serial.print("IP: ");
    Serial.println(WiFi.localIP());
  } else {
    Serial.println("WiFi not connected — continuing in AP-less mode (you can still use IP if set).");
  }

  // init SD
  if (!SD.begin(CS_PIN)) {
    Serial.println("ERROR: SD.begin() failed — check wiring and CS pin.");
    // still continue so user can debug WiFi or fix SD
  } else {
    Serial.println("SD initialized.");
    if (!SD.exists(FILENAME)) {
      Serial.printf("Warning: %s not found on SD card.\n", FILENAME);
    }
  }

  // HTTP routes
  server.on("/", HTTP_GET, handleRoot);
  server.on("/query", HTTP_GET, handleQuery);
  server.on("/ph-data", HTTP_GET, handlePhData);
  server.begin();
  Serial.println("HTTP server started.");
}

void loop() {
  server.handleClient();
}
