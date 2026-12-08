// KXR94-2050 read by ESP32, data sent to InfluxDB (v1)
// Debug mode: error/connection events are kept as a text log on the ESP32
// flash (LittleFS), can be read via HTTP (http://<ip>/log) or serial, and are
// also sent to InfluxDB (measurement "bevel_log") when the server is reachable.
#include <Wire.h>
#include <WiFi.h>
#include <ESPmDNS.h>
#include <WiFiUdp.h>
#include <WebServer.h>
#include <HTTPClient.h>
#include <sys/time.h>
#include <LittleFS.h>
#include <Preferences.h>
#include <time.h>
#include <esp_system.h>

// Import the InfluxDB libraries
#include <InfluxDbClient.h>

// ---------------------------------------------------------------------------
// Debug mode
//   1: write error/connection events to /error_log.txt on LittleFS,
//      serve them at http://<ip>/log and send them to InfluxDB
//   0: serial output only
// ---------------------------------------------------------------------------
#define DEBUG_MODE 1
#define LOG_TO_INFLUX 1  // effective only when DEBUG_MODE is 1
#define LOG_FILE "/error_log.txt"
#define LOG_FILE_OLD "/error_log.old.txt"
#define PENDING_FILE "/log_pending.txt"  // queue of entries not yet in InfluxDB
#define PENDING_TMP "/log_pending.tmp"
#define LOG_MEASUREMENT "bevel_log"
const size_t LOG_MAX_BYTES = 64 * 1024;      // rotate when exceeded (1 old file kept)
const size_t PENDING_MAX_BYTES = 64 * 1024;  // new entries dropped when exceeded
const int LOG_UPLOAD_BATCH = 20;             // entries per HTTP request
// while a failure continues, log only the first one and then every N-th one
const unsigned long LOG_REPEAT_EVERY = 300;

// KXR94-2050 and ESP32 settings
const int PIN_ADC_0 = 32;
const int PIN_ADC_1 = 33;
const int PIN_ADC_2 = 34;
const float ADC_Drange = 4096.0;
const float ADC_Arange = 3600.0;  // mV

// cal factors
const float cal_a = -1.16237;
const float cal_b = 109.723;
const float cal_c = -1.14131;
const float cal_d = 108.227;
const float corr_x = 3.0;   // deg
const float corr_y = 2.25;  // deg

// measurement period (the previous version: 1 s in loop + 1 s in post)
const unsigned long MEASURE_PERIOD_MS = 2000;

// Influxdb setting
#define INFLUXDB_IPWITHPORT "http://10.37.0.216:8086"
#define INFLUXDB_DATABASE "cn1"  // specify dbtag
const char* INFLUXDB_USER = "root";
const char* INFLUXDB_PASSWORD = "root";
#define MEASUREMENT "bevel"
#define SENSOR_ID "Bevel-01"

// wifi setting
const char* ssid = "pproomg";
const char* password = "kobeppphysics";

// NTP (for log time stamps; uptime is always recorded as well)
const char* NTP_SERVER_1 = "ntp.nict.jp";
const char* NTP_SERVER_2 = "pool.ntp.org";
const long GMT_OFFSET_SEC = 9 * 3600;  // JST
const time_t VALID_EPOCH_MIN = 1600000000;  // clock regarded as synced above this

// WiFi watchdog: the core's auto reconnect sometimes stops after
// reason=2 (AUTH_EXPIRE) / 209 (SA_QUERY_TIMEOUT), so reconnect from loop()
const unsigned long WIFI_RETRY_MS = 30000;          // reconnect interval
const unsigned long WIFI_REBOOT_MS = 10UL * 60000;  // reboot if down this long

InfluxDBClient client;
WebServer server(80);
Preferences prefs;

bool fsReady = false;
unsigned long bootCount = 0;
unsigned long lastMeasureMs = 0;

// failure counters (consecutive)
unsigned long wifiDownCount = 0;
unsigned long writeFailCount = 0;

// WiFi watchdog state
unsigned long wifiDownSinceMs = 0;  // 0: connected
unsigned long wifiLastRetryMs = 0;
unsigned long wifiRetryCount = 0;

// pending queue state
unsigned long pendingLines = 0;
unsigned long pendingDropped = 0;

// ---------------------------------------------------------------------------
// WiFi events are raised in the WiFi task; they are queued here and logged
// from loop() so that file access happens in one task only.
// ---------------------------------------------------------------------------
enum WifiEvType : uint8_t { WEV_DISCONNECTED, WEV_GOT_IP, WEV_LOST_IP };
struct WifiEv {
  WifiEvType type;
  uint8_t reason;
  uint32_t ip;
  unsigned long ms;
};
const int WIFI_EV_N = 16;
WifiEv wifiEvBuf[WIFI_EV_N];
int wifiEvHead = 0;
int wifiEvTail = 0;
unsigned long wifiEvDropped = 0;
portMUX_TYPE wifiEvMux = portMUX_INITIALIZER_UNLOCKED;

// ---------------------------------------------------------------------------
// logging
// ---------------------------------------------------------------------------
bool clockSynced() { return time(nullptr) > VALID_EPOCH_MIN; }

void sanitize(char* s) {
  for (; *s; s++) {
    if (*s == '\t' || *s == '\n' || *s == '\r') *s = ' ';
  }
}

// append one entry to the InfluxDB upload queue
// format: epoch \t boot \t uptime_ms \t level \t rssi \t heap \t msg
void enqueuePending(time_t epoch, unsigned long evMs, const char* level,
                    int rssi, unsigned heap, const char* msg) {
#if DEBUG_MODE && LOG_TO_INFLUX
  if (!fsReady) return;
  File f = LittleFS.open(PENDING_FILE, "a");
  if (!f) return;
  if (f.size() >= PENDING_MAX_BYTES) {
    pendingDropped++;
    f.close();
    return;
  }
  f.printf("%lu\t%lu\t%lu\t%s\t%d\t%u\t%s\n", (unsigned long)epoch, bootCount,
           evMs, level, rssi, heap, msg);
  f.close();
  pendingLines++;
#endif
}

void vlogEventAt(unsigned long evMs, const char* level, const char* fmt,
                 va_list ap) {
  char msg[256];
  vsnprintf(msg, sizeof(msg), fmt, ap);
  sanitize(msg);

  time_t epoch = 0;
  char tstr[24];
  struct tm t;
  if (clockSynced() && getLocalTime(&t, 0)) {
    epoch = time(nullptr) - (millis() - evMs) / 1000;
    localtime_r(&epoch, &t);
    strftime(tstr, sizeof(tstr), "%Y-%m-%d %H:%M:%S", &t);
  } else {
    snprintf(tstr, sizeof(tstr), "----------- --:--:--");
  }
  int rssi = WiFi.isConnected() ? WiFi.RSSI() : 0;
  unsigned heap = ESP.getFreeHeap();

  char line[400];
  snprintf(line, sizeof(line), "%s up=%lus boot=%lu [%s] %s rssi=%d heap=%u",
           tstr, evMs / 1000, bootCount, level, msg, rssi, heap);
  Serial.println(line);

#if DEBUG_MODE
  if (!fsReady) return;
  File fc = LittleFS.open(LOG_FILE, "r");
  if (fc) {
    size_t sz = fc.size();
    fc.close();
    if (sz >= LOG_MAX_BYTES) {
      LittleFS.remove(LOG_FILE_OLD);
      LittleFS.rename(LOG_FILE, LOG_FILE_OLD);
    }
  }
  File f = LittleFS.open(LOG_FILE, "a");
  if (f) {
    f.println(line);
    f.close();
  } else {
    Serial.println("[ERROR] cannot open log file");
  }
  enqueuePending(epoch, evMs, level, rssi, heap, msg);
#endif
}

void logEventAt(unsigned long evMs, const char* level, const char* fmt, ...) {
  va_list ap;
  va_start(ap, fmt);
  vlogEventAt(evMs, level, fmt, ap);
  va_end(ap);
}

void logEvent(const char* level, const char* fmt, ...) {
  va_list ap;
  va_start(ap, fmt);
  vlogEventAt(millis(), level, fmt, ap);
  va_end(ap);
}

const char* resetReasonStr(esp_reset_reason_t r) {
  switch (r) {
    case ESP_RST_POWERON: return "POWERON";
    case ESP_RST_EXT: return "EXT";
    case ESP_RST_SW: return "SW";
    case ESP_RST_PANIC: return "PANIC";
    case ESP_RST_INT_WDT: return "INT_WDT";
    case ESP_RST_TASK_WDT: return "TASK_WDT";
    case ESP_RST_WDT: return "WDT";
    case ESP_RST_DEEPSLEEP: return "DEEPSLEEP";
    case ESP_RST_BROWNOUT: return "BROWNOUT";
    case ESP_RST_SDIO: return "SDIO";
    default: return "UNKNOWN";
  }
}

// ---------------------------------------------------------------------------
// upload of queued log entries to InfluxDB
// ---------------------------------------------------------------------------
void appendEscaped(String& out, const String& s) {
  for (size_t i = 0; i < s.length(); i++) {
    char c = s[i];
    if (c == '"' || c == '\\') out += '\\';
    out += c;
  }
}

// convert one queue line to InfluxDB line protocol ("" if malformed)
// current time in ms since epoch (valid only when clockSynced())
uint64_t nowEpochMs() {
  struct timeval tv;
  gettimeofday(&tv, nullptr);
  return (uint64_t)tv.tv_sec * 1000 + tv.tv_usec / 1000;
}

// idx: position in the upload batch, added in ns so that entries with the same
// tags and the same ms never overwrite each other in InfluxDB
String toLineProtocol(const String& l, int idx) {
  String f[7];
  int start = 0;
  for (int i = 0; i < 6; i++) {
    int p = l.indexOf('\t', start);
    if (p < 0) return "";
    f[i] = l.substring(start, p);
    start = p + 1;
  }
  f[6] = l.substring(start);

  unsigned long epoch = strtoul(f[0].c_str(), nullptr, 10);
  unsigned long boot = strtoul(f[1].c_str(), nullptr, 10);
  unsigned long evMs = strtoul(f[2].c_str(), nullptr, 10);
  // time stamp [ms]
  //  - recorded after NTP sync: epoch (s) + sub-second part of uptime
  //  - same boot, before NTP sync: recovered from the current clock
  //  - earlier boot without NTP: unknown, upload time is used
  //    (the order is kept by idx; see the boot/uptime fields)
  uint64_t tsMs;
  if (epoch > 0) {
    tsMs = (uint64_t)epoch * 1000 + evMs % 1000;
  } else if (boot == bootCount) {
    tsMs = nowEpochMs() - (millis() - evMs);
  } else {
    tsMs = nowEpochMs();
  }

  String r = LOG_MEASUREMENT ",device=" SENSOR_ID ",level=";
  r += f[3];
  r += " msg=\"";
  appendEscaped(r, f[6]);
  r += "\",boot=" + f[1] + "i,uptime=" + String(evMs / 1000) +
       "i,rssi=" + f[4] + "i,heap=" + f[5] + "i";
  char ts[24];
  snprintf(ts, sizeof(ts), " %llu", tsMs * 1000000ULL + (uint64_t)idx);  // ns
  r += ts;
  return r;
}

// send up to LOG_UPLOAD_BATCH entries; called after a successful data write
void flushPendingLogs() {
#if DEBUG_MODE && LOG_TO_INFLUX
  if (!fsReady) return;
  if (pendingLines == 0 && pendingDropped == 0) return;
  if (!clockSynced()) return;  // wait for NTP so that time stamps are valid
  if (pendingDropped > 0) {
    unsigned long d = pendingDropped;
    pendingDropped = 0;
    logEvent("WARN", "%lu log entries were not queued for InfluxDB (queue full)",
             d);
  }

  File f = LittleFS.open(PENDING_FILE, "r");
  if (!f) {
    pendingLines = 0;
    return;
  }
  String body;
  int n = 0;
  while (f.available() && n < LOG_UPLOAD_BATCH) {
    String l = f.readStringUntil('\n');
    n++;
    String rec = toLineProtocol(l, n);
    if (rec.length() == 0) continue;  // malformed entry is discarded
    if (body.length() > 0) body += '\n';
    body += rec;
  }
  if (body.length() > 0 && !client.writeRecord(body)) {
    f.close();
    return;  // keep the queue; retried at the next successful data write
  }

  // remove the sent entries from the queue
  if (!f.available()) {
    f.close();
    LittleFS.remove(PENDING_FILE);
    pendingLines = 0;
    return;
  }
  File tmp = LittleFS.open(PENDING_TMP, "w");
  if (!tmp) {
    f.close();
    return;
  }
  uint8_t buf[256];
  while (f.available()) {
    size_t k = f.read(buf, sizeof(buf));
    tmp.write(buf, k);
  }
  f.close();
  tmp.close();
  LittleFS.remove(PENDING_FILE);
  LittleFS.rename(PENDING_TMP, PENDING_FILE);
  pendingLines = pendingLines > (unsigned long)n ? pendingLines - n : 0;
#endif
}

unsigned long countPendingLines() {
  File f = LittleFS.open(PENDING_FILE, "r");
  if (!f) return 0;
  unsigned long n = 0;
  while (f.available()) {
    if (f.read() == '\n') n++;
  }
  f.close();
  return n;
}

// ---------------------------------------------------------------------------
// log access (HTTP and serial)
// ---------------------------------------------------------------------------
void sendFile(const char* path) {
  File f = LittleFS.open(path, "r");
  if (!f) {
    server.send(404, "text/plain", "no log\n");
    return;
  }
  server.streamFile(f, "text/plain");
  f.close();
}

void setupWebServer() {
  server.on("/", []() {
    server.send(200, "text/plain",
                SENSOR_ID "\n/log : current log\n/log/old : previous log\n"
                          "/log/pending : entries not yet sent to InfluxDB\n"
                          "/log/clear : delete local logs\n");
  });
  server.on("/log", []() { sendFile(LOG_FILE); });
  server.on("/log/old", []() { sendFile(LOG_FILE_OLD); });
  server.on("/log/pending", []() { sendFile(PENDING_FILE); });
  server.on("/log/clear", []() {
    LittleFS.remove(LOG_FILE);
    LittleFS.remove(LOG_FILE_OLD);
    server.send(200, "text/plain", "cleared\n");
    logEvent("INFO", "log cleared via HTTP");
  });
  server.begin();
}

void dumpFileToSerial(const char* path) {
  File f = LittleFS.open(path, "r");
  if (!f) {
    Serial.printf("(no %s)\n", path);
    return;
  }
  Serial.printf("----- %s (%u bytes) -----\n", path, (unsigned)f.size());
  while (f.available()) Serial.write(f.read());
  Serial.println("----- end -----");
  f.close();
}

// serial commands: "dump", "dumpold", "dumppending", "clear"
void handleSerialCommand() {
  if (!Serial.available()) return;
  String cmd = Serial.readStringUntil('\n');
  cmd.trim();
  if (cmd == "dump") {
    dumpFileToSerial(LOG_FILE);
  } else if (cmd == "dumpold") {
    dumpFileToSerial(LOG_FILE_OLD);
  } else if (cmd == "dumppending") {
    dumpFileToSerial(PENDING_FILE);
  } else if (cmd == "clear") {
    LittleFS.remove(LOG_FILE);
    LittleFS.remove(LOG_FILE_OLD);
    Serial.println("log cleared");
  } else if (cmd.length() > 0) {
    Serial.println("commands: dump, dumpold, dumppending, clear");
  }
}

// ---------------------------------------------------------------------------
// WiFi
// ---------------------------------------------------------------------------
void pushWifiEv(WifiEvType type, uint8_t reason, uint32_t ip = 0) {
  portENTER_CRITICAL(&wifiEvMux);
  int next = (wifiEvHead + 1) % WIFI_EV_N;
  if (next == wifiEvTail) {
    wifiEvDropped++;
  } else {
    wifiEvBuf[wifiEvHead] = {type, reason, ip, millis()};
    wifiEvHead = next;
  }
  portEXIT_CRITICAL(&wifiEvMux);
}

void onWiFiEvent(WiFiEvent_t event, WiFiEventInfo_t info) {
  switch (event) {
    case ARDUINO_EVENT_WIFI_STA_DISCONNECTED:
      pushWifiEv(WEV_DISCONNECTED, info.wifi_sta_disconnected.reason);
      break;
    case ARDUINO_EVENT_WIFI_STA_GOT_IP:
      // IP taken from the event: WiFi.localIP() may already be 0.0.0.0
      // when the queue is processed
      pushWifiEv(WEV_GOT_IP, 0, info.got_ip.ip_info.ip.addr);
      break;
    case ARDUINO_EVENT_WIFI_STA_LOST_IP:
      pushWifiEv(WEV_LOST_IP, 0);
      break;
    default:
      break;
  }
}

// log queued WiFi events (called from loop)
void processWifiEvents() {
  while (true) {
    WifiEv ev;
    unsigned long dropped;
    portENTER_CRITICAL(&wifiEvMux);
    bool empty = (wifiEvHead == wifiEvTail);
    if (!empty) {
      ev = wifiEvBuf[wifiEvTail];
      wifiEvTail = (wifiEvTail + 1) % WIFI_EV_N;
    }
    dropped = wifiEvDropped;
    wifiEvDropped = 0;
    portEXIT_CRITICAL(&wifiEvMux);

    if (dropped > 0) {
      logEvent("WARN", "%lu WiFi events dropped (event queue full)", dropped);
    }
    if (empty) return;
    switch (ev.type) {
      case WEV_DISCONNECTED:
        logEventAt(ev.ms, "WARN", "WiFi disconnected reason=%u", ev.reason);
        break;
      case WEV_GOT_IP:
        logEventAt(ev.ms, "INFO", "WiFi got IP %s",
                   IPAddress(ev.ip).toString().c_str());
        break;
      case WEV_LOST_IP:
        logEventAt(ev.ms, "WARN", "WiFi lost IP");
        break;
    }
  }
}

void WiFiSetup() {
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.onEvent(onWiFiEvent);
  WiFi.begin(ssid, password);
  while (WiFi.waitForConnectResult() != WL_CONNECTED) {
    processWifiEvents();
    logEvent("ERROR", "WiFi connection failed at boot, rebooting");
    delay(5000);
    ESP.restart();
  }
  Serial.println("WiFi connection is ready.");
  Serial.print("IP address: ");
  Serial.println(WiFi.localIP());
}

// reconnect when the connection does not come back by itself (called from loop)
void wifiWatchdog() {
  unsigned long now = millis();
  if (WiFi.isConnected()) {
    if (wifiDownSinceMs != 0 && wifiRetryCount > 0) {
      logEvent("INFO", "WiFi reconnected by watchdog (down %lus, %lu retries)",
               (now - wifiDownSinceMs) / 1000, wifiRetryCount);
    }
    wifiDownSinceMs = 0;
    wifiRetryCount = 0;
    return;
  }
  if (wifiDownSinceMs == 0) {
    wifiDownSinceMs = now;
    wifiLastRetryMs = now;
    return;
  }
  if (now - wifiDownSinceMs >= WIFI_REBOOT_MS) {
    logEvent("ERROR", "WiFi down for %lus, rebooting",
             (now - wifiDownSinceMs) / 1000);
    delay(100);
    ESP.restart();
  }
  if (now - wifiLastRetryMs >= WIFI_RETRY_MS) {
    wifiLastRetryMs = now;
    wifiRetryCount++;
    if (wifiRetryCount == 1 || wifiRetryCount % 10 == 0) {
      logEvent("WARN", "WiFi watchdog: reconnect #%lu (status=%d)",
               wifiRetryCount, WiFi.status());
    }
    WiFi.disconnect();
    WiFi.begin(ssid, password);
  }
}

// InfluxDB 1.6 answers /ping?verbose=true with 204, which
// client.validateConnection() treats as a failure, so ping directly
void checkInfluxServer() {
  HTTPClient http;
  http.setTimeout(5000);
  http.begin(String(INFLUXDB_IPWITHPORT) + "/ping");
  int code = http.GET();
  http.end();
  if (code == 204 || code == 200) {
    logEvent("INFO", "InfluxDB %s reachable (HTTP %d)", INFLUXDB_IPWITHPORT,
             code);
  } else {
    logEvent("ERROR", "InfluxDB ping failed: %d %s", code,
             code < 0 ? HTTPClient::errorToString(code).c_str() : "");
  }
}

// ---------------------------------------------------------------------------
// InfluxDB
// ---------------------------------------------------------------------------
bool postToInfluxdb(float xg, float yg, float zg, float xdeg, float ydeg) {
  if (!WiFi.isConnected()) {
    wifiDownCount++;
    if (wifiDownCount == 1 || wifiDownCount % LOG_REPEAT_EVERY == 0) {
      logEvent("ERROR", "skip write: WiFi not connected (status=%d, count=%lu)",
               WiFi.status(), wifiDownCount);
    }
    return false;
  }
  if (wifiDownCount > 0) {
    logEvent("INFO", "WiFi recovered after %lu skipped points", wifiDownCount);
    wifiDownCount = 0;
  }

  Point pointDevice(MEASUREMENT);
  pointDevice.addTag("device", SENSOR_ID);
  pointDevice.addField("xg", xg);  // m/s^2
  pointDevice.addField("yg", yg);  // m/s^2
  pointDevice.addField("zg", zg);  // m/s^2
  pointDevice.addField("xdeg", xdeg);  // deg
  pointDevice.addField("ydeg", ydeg);  // deg

  bool ok = client.writePoint(pointDevice);
  if (!ok) {
    writeFailCount++;
    if (writeFailCount == 1 || writeFailCount % LOG_REPEAT_EVERY == 0) {
      logEvent("ERROR", "InfluxDB write failed: status=%d msg=\"%s\" count=%lu",
               client.getLastStatusCode(),
               client.getLastErrorMessage().c_str(), writeFailCount);
    }
  } else if (writeFailCount > 0) {
    logEvent("INFO", "InfluxDB write recovered after %lu failures",
             writeFailCount);
    writeFailCount = 0;
  }
  return ok;
}

// ---------------------------------------------------------------------------
void setup() {
  Serial.begin(115200);

  prefs.begin("bevel", false);
  bootCount = prefs.getULong("boot", 0) + 1;
  prefs.putULong("boot", bootCount);
  prefs.end();

#if DEBUG_MODE
  fsReady = LittleFS.begin(true);  // format on first use
  if (!fsReady) Serial.println("[ERROR] LittleFS mount failed");
  if (fsReady) pendingLines = countPendingLines();
#endif
  logEvent("INFO", "boot: reset reason=%s",
           resetReasonStr(esp_reset_reason()));

  WiFiSetup();
  configTime(GMT_OFFSET_SEC, 0, NTP_SERVER_1, NTP_SERVER_2);

  client.setConnectionParamsV1(INFLUXDB_IPWITHPORT, INFLUXDB_DATABASE,
                               INFLUXDB_USER, INFLUXDB_PASSWORD);
  checkInfluxServer();

#if DEBUG_MODE
  setupWebServer();
#endif
}

void loop() {
  processWifiEvents();
  wifiWatchdog();
#if DEBUG_MODE
  server.handleClient();
  handleSerialCommand();
#endif

  if (millis() - lastMeasureMs < MEASURE_PERIOD_MS) {
    delay(10);
    return;
  }
  lastMeasureMs = millis();

  // gravity (m/s^2)
  float ms2 = 9.80665;

  // ofset voltage(0G = 2.5V = 2500mV)
  float offset_voltage = 2500.0;  // mV

  // get XYZ voltages(mV)
  // original keep this for calibration
  float x = (analogRead(PIN_ADC_0) / 1024.0) * 5.0 * 1000;
  float y = (analogRead(PIN_ADC_1) / 1024.0) * 5.0 * 1000;
  float z = (analogRead(PIN_ADC_2) / 1024.0) * 5.0 * 1000;

  // voltage correction
  float Vx = (analogRead(PIN_ADC_0) / ADC_Drange) * ADC_Arange - offset_voltage;
  float Vy = (analogRead(PIN_ADC_1) / ADC_Drange) * ADC_Arange - offset_voltage;
  float Vz = (analogRead(PIN_ADC_2) / ADC_Drange) * ADC_Arange - offset_voltage;

  // offset adjustment
  x = x - offset_voltage;
  y = y - offset_voltage;
  z = z - offset_voltage;

  // get gravities XYZ
  float xg = x / 1000.0;
  float yg = y / 1000.0;
  float zg = z / 1000.0;

  float Vxg = Vx / 1000.0 * ms2;
  float Vyg = Vy / 1000.0 * ms2;
  float Vzg = Vz / 1000.0 * ms2;

  Serial.print(Vxg);
  Serial.print("\t");
  Serial.print(Vyg);
  Serial.print("\t");
  Serial.print(Vzg);
  Serial.print("\n");
  bool ok = postToInfluxdb(Vxg, Vyg, Vzg, (xg * ms2 - cal_b) / cal_a + corr_x,
                           (yg * ms2 - cal_d) / cal_c + corr_y);
  if (ok) flushPendingLogs();
}
