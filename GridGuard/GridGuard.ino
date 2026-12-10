/*
 * ============================================================================
 *  GridGuard - ESP32 Power Distribution Control System (SCADA-style)
 * ============================================================================
 *  Features
 *   - 4 feeders, each switched by a relay/contactor driving a breaker coil
 *   - True-RMS current per feeder + bus voltage (2 mains cycles @ 50 Hz)
 *   - Protection: IEC standard-inverse IDMT overcurrent + instantaneous trip
 *   - Auto-reclose (configurable shots & dead times) -> lockout
 *   - Over/under-voltage supervision, dead-bus detection
 *   - Priority load shedding against transformer capacity, with
 *     hysteresis-based staggered restoration
 *   - Cold-load pickup: feeders close one at a time after boot / OV event
 *   - Live web dashboard + JSON API, token-protected remote control
 *   - Event log: RAM ring buffer + LittleFS file with rotation, NTP timestamps
 *
 *  Board: any ESP32 dev board (Arduino-ESP32 core 2.x or 3.x)
 *
 *  Wiring (ADC1 pins only - ADC2 is unusable while WiFi is on)
 *   Feeder   Relay GPIO   CT input GPIO
 *     1         25            34
 *     2         26            35
 *     3         27            32
 *     4         14            33
 *   Bus voltage sensor (ZMPT101B or isolated VT)  -> GPIO 36 (VP)
 *   Status LED -> GPIO 2      Alarm buzzer -> GPIO 13
 *
 *   CT/voltage sensor outputs must be biased to ~1.65 V and swing within
 *   0-3.3 V. Never connect mains directly to the ESP32.
 *
 *  Calibration
 *   Apply a known load, read "raw RMS counts" from Serial (CAL mode below),
 *   then set CT_CAL[i] = known_amps / raw_counts. Same for VT_CAL with volts.
 * ============================================================================
 */

#include <WiFi.h>
#include <WebServer.h>
#include <LittleFS.h>
#include <time.h>
#include <math.h>
#include <stdarg.h>

// ============================== CONFIGURATION ===============================

// ---- Network ----
const char* WIFI_SSID = "YOUR_SSID";
const char* WIFI_PASS = "YOUR_PASSWORD";
const char* AP_SSID   = "GridGuard-Setup";     // fallback access point
const char* AP_PASS   = "gridguard123";
const char* API_TOKEN = "change-me-token";     // required for control commands
const long  TZ_OFFSET_SEC = 3 * 3600;          // East Africa Time (UTC+3)

// ---- Hardware ----
#define NUM_FEEDERS 4
const uint8_t RELAY_PINS[NUM_FEEDERS] = {25, 26, 27, 14};
const uint8_t CT_PINS[NUM_FEEDERS]    = {34, 35, 32, 33};
const uint8_t VT_PIN      = 36;
const uint8_t STATUS_LED  = 2;
const uint8_t BUZZER_PIN  = 13;
const bool RELAY_ACTIVE_HIGH = true;   // true: HIGH energises relay = breaker closed
const bool VT_INSTALLED      = true;   // false: assume nominal voltage (bench testing)
const bool CAL_MODE          = false;  // true: print raw RMS counts for calibration

// Calibration factors: RMS ADC counts -> amps / volts
float CT_CAL[NUM_FEEDERS] = {0.0293f, 0.0293f, 0.0293f, 0.0293f};
float VT_CAL = 0.3200f;
const float CURRENT_NOISE_FLOOR_A = 0.15f;
const float NOMINAL_VOLTAGE = 230.0f;

// ---- Measurement ----
const uint32_t SAMPLE_WINDOW_US    = 40000;  // 2 cycles at 50 Hz
const uint32_t MEASURE_INTERVAL_MS = 100;

// ---- System ratings ----
const float    TRANSFORMER_CAPACITY_A = 60.0f;
const float    SHED_THRESHOLD    = 1.00f;    // shed above 100% of capacity
const float    RESTORE_THRESHOLD = 0.80f;    // restore only if result stays below 80%
const uint32_t SHED_DELAY_MS     = 3000;
const uint32_t RESTORE_DELAY_MS  = 30000;

// ---- Voltage supervision ----
const float    DEAD_BUS_V   = 50.0f;
const float    UV_LIMIT     = 190.0f;
const float    OV_LIMIT     = 260.0f;
const float    V_HYSTERESIS = 8.0f;
const uint32_t UV_DELAY_MS  = 2000;
const uint32_t OV_DELAY_MS  = 1000;
const uint32_t V_HEALTHY_BEFORE_RESTORE_MS = 10000;
const uint32_t STAGGER_CLOSE_MS = 2000;      // cold-load pickup spacing

// ---- Auto-reclose ----
const bool     AUTO_RECLOSE = true;
const uint8_t  MAX_RECLOSE  = 2;
const uint32_t RECLOSE_DEAD_MS[MAX_RECLOSE] = {5000, 15000};
const uint32_t RECLAIM_MS   = 60000;         // reset shot counter after stable run
const float    IDMT_RESET_TIME_S = 2.0f;     // integrator decay when below pickup

// ---- Feeder settings ----
struct FeederConfig {
  const char* name;
  uint8_t priority;      // 1 = most critical (shed last)
  bool    sheddable;     // false = never shed automatically
  float   pickupA;       // IDMT pickup current
  float   tms;           // time multiplier setting
  float   instMultiple;  // instantaneous trip at pickup x this
};

const FeederConfig CFG[NUM_FEEDERS] = {
  {"Hospital",    1, false, 20.0f, 0.10f, 6.0f},
  {"Water Pumps", 2, true,  20.0f, 0.10f, 6.0f},
  {"Residential", 3, true,  15.0f, 0.15f, 8.0f},
  {"Industrial",  4, true,  25.0f, 0.20f, 6.0f},
};

// ================================ STATE =====================================

enum FeederState : uint8_t {
  F_CLOSED,        // energised
  F_OPEN_MANUAL,   // opened by operator
  F_RECLOSE_WAIT,  // tripped, waiting for auto-reclose
  F_LOCKOUT,       // tripped, needs operator reset
  F_SHED,          // opened by load management
  F_OPEN_SYSTEM    // opened by system (boot / overvoltage), auto-restores
};
const char* STATE_NAMES[] = {"CLOSED", "OPEN", "RECLOSE_WAIT", "LOCKOUT", "SHED", "STANDBY"};

struct FeederRuntime {
  FeederState state;
  float    amps;
  float    idmtAcc;       // 0..1, trips at 1
  uint8_t  recloseCount;
  uint32_t stateSince;
  uint32_t tripCount;
  float    lastFaultA;
  float    preShedA;      // load just before shedding (restore estimate)
  double   kvah;
};

FeederRuntime F[NUM_FEEDERS];

float busVoltage = 0;
float totalAmps  = 0;
bool  busDead    = false;
bool  ovTripped  = false;
bool  alarmAcked = false;
uint32_t uvSince = 0, ovSince = 0, healthySince = 0;
uint32_t overloadSince = 0, restoreOkSince = 0;
uint32_t lastRestoreStep = 0, lastMeasure = 0, lastWifiCheck = 0;
float rawCounts[NUM_FEEDERS + 1];

WebServer server(80);

// ================================ LOGGING ===================================

#define LOG_SIZE 40
struct LogEntry { char ts[24]; char msg[96]; };
LogEntry logBuf[LOG_SIZE];
int logHead = 0, logCount = 0;
const char*  LOG_FILE = "/events.log";
const size_t LOG_FILE_MAX = 64 * 1024;
bool fsOk = false;

void timestamp(char* out, size_t len) {
  time_t now = time(nullptr);
  if (now > 1700000000) {
    struct tm t; localtime_r(&now, &t);
    strftime(out, len, "%Y-%m-%d %H:%M:%S", &t);
  } else {
    snprintf(out, len, "up+%lus", (unsigned long)(millis() / 1000));
  }
}

void logEvent(const char* fmt, ...) {
  LogEntry& e = logBuf[logHead];
  timestamp(e.ts, sizeof(e.ts));
  va_list args; va_start(args, fmt);
  vsnprintf(e.msg, sizeof(e.msg), fmt, args);
  va_end(args);
  logHead = (logHead + 1) % LOG_SIZE;
  if (logCount < LOG_SIZE) logCount++;

  Serial.printf("[%s] %s\n", e.ts, e.msg);

  if (fsOk) {
    File f = LittleFS.open(LOG_FILE, FILE_APPEND);
    if (f) {
      f.printf("%s,%s\n", e.ts, e.msg);
      size_t sz = f.size();
      f.close();
      if (sz > LOG_FILE_MAX) {               // rotate
        LittleFS.remove("/events.old");
        LittleFS.rename(LOG_FILE, "/events.old");
      }
    }
  }
}

// ============================ RELAY CONTROL =================================

void setRelay(int i, bool closed) {
  digitalWrite(RELAY_PINS[i], (closed == RELAY_ACTIVE_HIGH) ? HIGH : LOW);
}

void setState(int i, FeederState s) {
  F[i].state = s;
  F[i].stateSince = millis();
  setRelay(i, s == F_CLOSED);
  if (s != F_CLOSED) F[i].idmtAcc = 0;
}

// ============================== MEASUREMENT =================================

// Interleaved sampling of all channels over the window, DC offset removed.
void measure() {
  const int CH = NUM_FEEDERS + 1;
  double sum[CH] = {0}, sumSq[CH] = {0};
  uint32_t n = 0;
  uint32_t start = micros();

  while (micros() - start < SAMPLE_WINDOW_US) {
    for (int c = 0; c < CH; c++) {
      int v = analogRead(c < NUM_FEEDERS ? CT_PINS[c] : VT_PIN);
      sum[c] += v; sumSq[c] += (double)v * v;
    }
    n++;
  }

  totalAmps = 0;
  for (int c = 0; c < CH; c++) {
    double mean = sum[c] / n;
    double var  = sumSq[c] / n - mean * mean;
    rawCounts[c] = var > 0 ? sqrt(var) : 0;
  }
  for (int i = 0; i < NUM_FEEDERS; i++) {
    float a = rawCounts[i] * CT_CAL[i];
    if (a < CURRENT_NOISE_FLOOR_A || F[i].state != F_CLOSED) a = 0;
    F[i].amps = a;
    totalAmps += a;
  }
  busVoltage = VT_INSTALLED ? rawCounts[NUM_FEEDERS] * VT_CAL : NOMINAL_VOLTAGE;

  if (CAL_MODE) {
    Serial.print("RAW RMS counts:");
    for (int c = 0; c < CH; c++) Serial.printf(" %.1f", rawCounts[c]);
    Serial.println();
  }
}

// =============================== PROTECTION =================================

void tripFeeder(int i, bool instantaneous, float amps) {
  F[i].tripCount++;
  F[i].lastFaultA = amps;
  alarmAcked = false;

  bool canReclose = AUTO_RECLOSE && !instantaneous && F[i].recloseCount < MAX_RECLOSE;
  if (canReclose) {
    setState(i, F_RECLOSE_WAIT);
    logEvent("TRIP %s: %s overcurrent %.1f A, reclose %d/%d in %lus",
             CFG[i].name, "IDMT", amps, F[i].recloseCount + 1, MAX_RECLOSE,
             (unsigned long)(RECLOSE_DEAD_MS[F[i].recloseCount] / 1000));
  } else {
    setState(i, F_LOCKOUT);
    logEvent("LOCKOUT %s: %s overcurrent %.1f A - operator reset required",
             CFG[i].name, instantaneous ? "instantaneous" : "IDMT", amps);
  }
}

// IEC 60255 standard inverse: t = 0.14 * TMS / ((I/Is)^0.02 - 1)
void runProtection(float dt, uint32_t now) {
  for (int i = 0; i < NUM_FEEDERS; i++) {
    FeederRuntime& f = F[i];
    const FeederConfig& c = CFG[i];

    if (f.state == F_CLOSED) {
      float I = f.amps;
      if (I >= c.pickupA * c.instMultiple) { tripFeeder(i, true, I); continue; }

      if (I > c.pickupA) {
        float tTrip = 0.14f * c.tms / (powf(I / c.pickupA, 0.02f) - 1.0f);
        f.idmtAcc += dt / tTrip;
        if (f.idmtAcc >= 1.0f) { tripFeeder(i, false, I); continue; }
      } else {
        f.idmtAcc = fmaxf(0.0f, f.idmtAcc - dt / IDMT_RESET_TIME_S);
      }

      if (f.recloseCount && now - f.stateSince >= RECLAIM_MS) {
        f.recloseCount = 0;
        logEvent("%s reclaimed - reclose counter reset", c.name);
      }
      if (VT_INSTALLED) f.kvah += busVoltage * f.amps * dt / 3.6e6;
      else              f.kvah += NOMINAL_VOLTAGE * f.amps * dt / 3.6e6;
    }

    else if (f.state == F_RECLOSE_WAIT) {
      bool supplyOk = !busDead && !ovTripped;
      if (supplyOk && now - f.stateSince >= RECLOSE_DEAD_MS[f.recloseCount]) {
        f.recloseCount++;
        setState(i, F_CLOSED);
        logEvent("RECLOSE %s (shot %d/%d)", c.name, f.recloseCount, MAX_RECLOSE);
      }
    }
  }
}

// ============================ LOAD MANAGEMENT ===============================

// Opens the least critical sheddable closed feeder. Returns true if one was shed.
bool shedOne(const char* reason) {
  int pick = -1;
  for (int i = 0; i < NUM_FEEDERS; i++) {
    if (F[i].state != F_CLOSED || !CFG[i].sheddable) continue;
    if (pick < 0 || CFG[i].priority > CFG[pick].priority) pick = i;
  }
  if (pick < 0) {
    logEvent("WARNING: %s but no sheddable feeder left", reason);
    return false;
  }
  F[pick].preShedA = F[pick].amps;
  setState(pick, F_SHED);
  logEvent("SHED %s (priority %d, %.1f A) - %s",
           CFG[pick].name, CFG[pick].priority, F[pick].preShedA, reason);
  return true;
}

void runLoadManagement(uint32_t now) {
  float cap = TRANSFORMER_CAPACITY_A;

  // --- overload -> shed ---
  if (totalAmps > cap * SHED_THRESHOLD) {
    if (!overloadSince) overloadSince = now;
    if (now - overloadSince >= SHED_DELAY_MS) {
      char why[48];
      snprintf(why, sizeof(why), "overload %.1f/%.0f A", totalAmps, cap);
      shedOne(why);
      overloadSince = now;                 // wait again before shedding more
    }
  } else {
    overloadSince = 0;
  }

  // --- restore shed feeders, most critical first ---
  int pick = -1;
  for (int i = 0; i < NUM_FEEDERS; i++) {
    if (F[i].state != F_SHED) continue;
    if (pick < 0 || CFG[i].priority < CFG[pick].priority) pick = i;
  }
  bool voltageOk = !busDead && !ovTripped && busVoltage >= UV_LIMIT + V_HYSTERESIS;
  if (pick >= 0 && voltageOk && totalAmps + F[pick].preShedA < cap * RESTORE_THRESHOLD) {
    if (!restoreOkSince) restoreOkSince = now;
    if (now - restoreOkSince >= RESTORE_DELAY_MS) {
      setState(pick, F_CLOSED);
      logEvent("RESTORE %s (expected load %.1f A)", CFG[pick].name, totalAmps + F[pick].preShedA);
      restoreOkSince = 0;
    }
  } else {
    restoreOkSince = 0;
  }
}

// ========================== VOLTAGE SUPERVISION =============================

void runVoltageSupervision(uint32_t now) {
  float v = busVoltage;

  if (v < DEAD_BUS_V) {
    if (!busDead) { busDead = true; logEvent("BUS DEAD (%.0f V) - supply lost", v); }
    uvSince = ovSince = healthySince = 0;
    return;
  }
  if (busDead) { busDead = false; logEvent("Bus re-energised (%.0f V)", v); }

  // Overvoltage: open everything to protect equipment
  if (v > OV_LIMIT) {
    if (!ovSince) ovSince = now;
    if (!ovTripped && now - ovSince >= OV_DELAY_MS) {
      ovTripped = true; alarmAcked = false;
      for (int i = 0; i < NUM_FEEDERS; i++)
        if (F[i].state == F_CLOSED || F[i].state == F_SHED) setState(i, F_OPEN_SYSTEM);
      logEvent("OVERVOLTAGE %.0f V - all feeders opened", v);
    }
  } else ovSince = 0;

  // Undervoltage: shed load progressively to support the bus
  if (v < UV_LIMIT) {
    if (!uvSince) uvSince = now;
    if (now - uvSince >= UV_DELAY_MS) {
      char why[40]; snprintf(why, sizeof(why), "undervoltage %.0f V", v);
      shedOne(why);
      uvSince = now;
    }
  } else uvSince = 0;

  bool healthy = v >= UV_LIMIT && v <= OV_LIMIT - V_HYSTERESIS;
  if (healthy) { if (!healthySince) healthySince = now; }
  else healthySince = 0;

  if (ovTripped && healthySince && now - healthySince >= V_HEALTHY_BEFORE_RESTORE_MS) {
    ovTripped = false;
    logEvent("Voltage normal (%.0f V) - starting staggered restoration", v);
  }
}

// Cold-load pickup: close STANDBY feeders one by one, most critical first.
void runRestoration(uint32_t now) {
  if (busDead || ovTripped || !healthySince) return;
  if (now - healthySince < 3000 || now - lastRestoreStep < STAGGER_CLOSE_MS) return;

  int pick = -1;
  for (int i = 0; i < NUM_FEEDERS; i++) {
    if (F[i].state != F_OPEN_SYSTEM) continue;
    if (pick < 0 || CFG[i].priority < CFG[pick].priority) pick = i;
  }
  if (pick >= 0) {
    setState(pick, F_CLOSED);
    lastRestoreStep = now;
    logEvent("Energised %s (cold-load pickup)", CFG[pick].name);
  }
}

// =============================== INDICATORS =================================

bool anyLockout() {
  for (int i = 0; i < NUM_FEEDERS; i++) if (F[i].state == F_LOCKOUT) return true;
  return false;
}
bool anyShed() {
  for (int i = 0; i < NUM_FEEDERS; i++) if (F[i].state == F_SHED) return true;
  return false;
}

void updateIndicators(uint32_t now) {
  bool alarm = anyLockout() || ovTripped || busDead || anyShed();
  digitalWrite(STATUS_LED, alarm ? ((now / 250) % 2) : HIGH);
  bool beep = (anyLockout() || ovTripped) && !alarmAcked && ((now / 500) % 2);
  digitalWrite(BUZZER_PIN, beep ? HIGH : LOW);
}

// ================================ WEB / API =================================

bool authorized() {
  String t = server.hasHeader("X-Token") ? server.header("X-Token") : server.arg("token");
  return t == API_TOKEN;
}

void sendJson(int code, const String& body) {
  server.sendHeader("Cache-Control", "no-store");
  server.send(code, "application/json", body);
}

void handleStatus() {
  char tbuf[24]; timestamp(tbuf, sizeof(tbuf));
  String j; j.reserve(1400);
  j += "{\"time\":\""; j += tbuf;
  j += "\",\"uptime\":"; j += millis() / 1000;
  j += ",\"busV\":"; j += String(busVoltage, 1);
  j += ",\"totalA\":"; j += String(totalAmps, 2);
  j += ",\"capacityA\":"; j += String(TRANSFORMER_CAPACITY_A, 1);
  j += ",\"loadPct\":"; j += String(100.0f * totalAmps / TRANSFORMER_CAPACITY_A, 1);
  j += ",\"alarms\":[";
  bool first = true;
  auto addAlarm = [&](const char* a) { if (!first) j += ","; j += "\""; j += a; j += "\""; first = false; };
  if (busDead)   addAlarm("Bus dead / supply lost");
  if (ovTripped) addAlarm("Overvoltage - feeders opened");
  if (!busDead && busVoltage < UV_LIMIT) addAlarm("Undervoltage");
  if (totalAmps > TRANSFORMER_CAPACITY_A) addAlarm("Transformer overload");
  if (anyShed())    addAlarm("Load shedding active");
  if (anyLockout()) addAlarm("Feeder lockout");
  j += "],\"acked\":"; j += alarmAcked ? "true" : "false";
  j += ",\"feeders\":[";
  for (int i = 0; i < NUM_FEEDERS; i++) {
    if (i) j += ",";
    j += "{\"id\":"; j += i;
    j += ",\"name\":\""; j += CFG[i].name;
    j += "\",\"priority\":"; j += CFG[i].priority;
    j += ",\"sheddable\":"; j += CFG[i].sheddable ? "true" : "false";
    j += ",\"state\":\""; j += STATE_NAMES[F[i].state];
    j += "\",\"amps\":"; j += String(F[i].amps, 2);
    j += ",\"pickup\":"; j += String(CFG[i].pickupA, 1);
    j += ",\"idmt\":"; j += String(F[i].idmtAcc * 100.0f, 0);
    j += ",\"trips\":"; j += F[i].tripCount;
    j += ",\"recloses\":"; j += F[i].recloseCount;
    j += ",\"lastFault\":"; j += String(F[i].lastFaultA, 1);
    j += ",\"kvah\":"; j += String(F[i].kvah, 3);
    j += "}";
  }
  j += "]}";
  sendJson(200, j);
}

void handleLog() {
  String j = "[";
  for (int k = 0; k < logCount; k++) {
    int idx = (logHead - 1 - k + LOG_SIZE) % LOG_SIZE;   // newest first
    if (k) j += ",";
    j += "{\"t\":\""; j += logBuf[idx].ts; j += "\",\"m\":\"";
    for (const char* p = logBuf[idx].msg; *p; p++) { if (*p == '"' || *p == '\\') j += '\\'; j += *p; }
    j += "\"}";
  }
  j += "]";
  sendJson(200, j);
}

void handleLogDownload() {
  if (!fsOk || !LittleFS.exists(LOG_FILE)) { server.send(404, "text/plain", "No log file"); return; }
  File f = LittleFS.open(LOG_FILE, FILE_READ);
  server.streamFile(f, "text/csv");
  f.close();
}

void handleCmd() {
  if (!authorized()) { sendJson(401, "{\"ok\":false,\"msg\":\"Unauthorized\"}"); return; }
  String action = server.arg("action");
  int id = server.hasArg("feeder") ? server.arg("feeder").toInt() : -1;

  if (action == "ack") {
    alarmAcked = true; logEvent("Alarms acknowledged by operator");
    sendJson(200, "{\"ok\":true,\"msg\":\"Alarms acknowledged\"}"); return;
  }
  if (action == "emergency_off") {
    for (int i = 0; i < NUM_FEEDERS; i++) if (F[i].state != F_LOCKOUT) setState(i, F_OPEN_MANUAL);
    logEvent("EMERGENCY OFF - all feeders opened by operator");
    sendJson(200, "{\"ok\":true,\"msg\":\"All feeders opened\"}"); return;
  }
  if (id < 0 || id >= NUM_FEEDERS) { sendJson(400, "{\"ok\":false,\"msg\":\"Invalid feeder\"}"); return; }

  const char* nm = CFG[id].name;
  if (action == "open") {
    if (F[id].state == F_LOCKOUT) { sendJson(409, "{\"ok\":false,\"msg\":\"Feeder is locked out\"}"); return; }
    setState(id, F_OPEN_MANUAL);
    logEvent("Operator OPENED %s", nm);
  } else if (action == "close") {
    if (F[id].state == F_LOCKOUT) { sendJson(409, "{\"ok\":false,\"msg\":\"Reset lockout first\"}"); return; }
    if (busDead || ovTripped)     { sendJson(409, "{\"ok\":false,\"msg\":\"Bus not healthy\"}"); return; }
    if (F[id].state == F_CLOSED)  { sendJson(200, "{\"ok\":true,\"msg\":\"Already closed\"}"); return; }
    setState(id, F_CLOSED);
    logEvent("Operator CLOSED %s", nm);
  } else if (action == "reset") {
    if (F[id].state != F_LOCKOUT) { sendJson(409, "{\"ok\":false,\"msg\":\"Not in lockout\"}"); return; }
    F[id].recloseCount = 0;
    setState(id, F_OPEN_MANUAL);
    logEvent("Operator RESET lockout on %s (left open)", nm);
  } else {
    sendJson(400, "{\"ok\":false,\"msg\":\"Unknown action\"}"); return;
  }
  sendJson(200, "{\"ok\":true,\"msg\":\"Done\"}");
}

const char DASHBOARD[] PROGMEM = R"rawliteral(
<!doctype html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>GridGuard SCADA</title>
<style>
:root{--bg:#0d1117;--card:#161b22;--line:#30363d;--txt:#e6edf3;--mut:#8b949e;
--ok:#2ea043;--warn:#d29922;--bad:#f85149;--info:#388bfd}
*{box-sizing:border-box}body{margin:0;background:var(--bg);color:var(--txt);
font:14px/1.4 system-ui,sans-serif;padding:16px}h1{font-size:20px;margin:0 0 4px}
.mut{color:var(--mut)}.row{display:flex;flex-wrap:wrap;gap:12px;margin:12px 0}
.kpi{background:var(--card);border:1px solid var(--line);border-radius:8px;padding:12px;flex:1;min-width:140px}
.kpi b{display:block;font-size:24px}.bar{height:8px;background:var(--line);border-radius:4px;overflow:hidden;margin-top:6px}
.bar i{display:block;height:100%;background:var(--ok)}
.grid{display:grid;grid-template-columns:repeat(auto-fill,minmax(250px,1fr));gap:12px}
.fd{background:var(--card);border:1px solid var(--line);border-left:5px solid var(--mut);border-radius:8px;padding:12px}
.fd.CLOSED{border-left-color:var(--ok)}.fd.LOCKOUT{border-left-color:var(--bad)}
.fd.SHED,.fd.RECLOSE_WAIT{border-left-color:var(--warn)}.fd.STANDBY{border-left-color:var(--info)}
.st{font-weight:700;font-size:12px;padding:2px 8px;border-radius:10px;background:var(--line)}
.amps{font-size:28px;font-weight:700;margin:6px 0}
button{background:var(--line);color:var(--txt);border:0;border-radius:6px;padding:7px 12px;margin:6px 4px 0 0;cursor:pointer}
button.g{background:var(--ok)}button.r{background:var(--bad)}button.y{background:var(--warn);color:#000}
.alarm{background:#3d1214;border:1px solid var(--bad);color:#ffb3ad;padding:8px 12px;border-radius:6px;margin:4px 0}
input{background:var(--card);color:var(--txt);border:1px solid var(--line);border-radius:6px;padding:7px}
#log{background:var(--card);border:1px solid var(--line);border-radius:8px;padding:8px;max-height:280px;overflow:auto;font:12px monospace}
#log div{padding:2px 0;border-bottom:1px solid var(--line)}
</style></head><body>
<h1>&#9889; GridGuard Distribution Control</h1>
<div class="mut" id="clock">connecting...</div>
<div class="row">
 <div class="kpi"><span class="mut">Bus voltage</span><b id="v">-</b></div>
 <div class="kpi"><span class="mut">Total load</span><b id="a">-</b><div class="bar"><i id="lb"></i></div></div>
 <div class="kpi"><span class="mut">Transformer loading</span><b id="p">-</b></div>
</div>
<div id="alarms"></div>
<div class="row">
 <input id="tok" type="password" placeholder="API token" size="18">
 <button class="y" onclick="cmd(-1,'ack')">Acknowledge alarms</button>
 <button class="r" onclick="if(confirm('Open ALL feeders?'))cmd(-1,'emergency_off')">Emergency OFF</button>
 <a href="/api/log.csv"><button>Download log</button></a>
</div>
<div class="grid" id="fd"></div>
<h3>Event log</h3><div id="log"></div>
<script>
const $=id=>document.getElementById(id);
try{$('tok').value=localStorage.getItem('gg_tok')||''}catch(e){}
$('tok').onchange=()=>{try{localStorage.setItem('gg_tok',$('tok').value)}catch(e){}};
async function cmd(f,a){
 const b=new URLSearchParams({action:a});if(f>=0)b.append('feeder',f);
 const r=await fetch('/api/cmd',{method:'POST',headers:{'X-Token':$('tok').value},body:b});
 const j=await r.json();if(!j.ok)alert(j.msg);refresh();
}
function card(f){
 const btn=f.state=='LOCKOUT'?`<button class="y" onclick="cmd(${f.id},'reset')">Reset lockout</button>`:
  (f.state=='CLOSED'?`<button class="r" onclick="cmd(${f.id},'open')">Open</button>`:
  `<button class="g" onclick="cmd(${f.id},'close')">Close</button>`);
 return `<div class="fd ${f.state}"><div style="display:flex;justify-content:space-between">
 <b>${f.name}</b><span class="st">${f.state.replace('_',' ')}</span></div>
 <div class="mut">Priority ${f.priority}${f.sheddable?'':' &middot; critical'}</div>
 <div class="amps">${f.amps.toFixed(1)} A</div>
 <div class="mut">Pickup ${f.pickup} A &middot; IDMT ${f.idmt}%</div>
 <div class="bar"><i style="width:${Math.min(100,f.amps/f.pickup*100)}%;background:${f.amps>f.pickup?'var(--bad)':'var(--ok)'}"></i></div>
 <div class="mut" style="margin-top:6px">Trips ${f.trips} &middot; Last fault ${f.lastFault} A &middot; ${f.kvah} kVAh</div>
 ${btn}</div>`;
}
async function refresh(){
 try{
  const s=await (await fetch('/api/status')).json();
  $('clock').textContent=s.time+' \u00b7 uptime '+Math.floor(s.uptime/60)+' min';
  $('v').textContent=s.busV.toFixed(0)+' V';
  $('a').textContent=s.totalA.toFixed(1)+' / '+s.capacityA+' A';
  $('p').textContent=s.loadPct.toFixed(0)+' %';
  $('lb').style.width=Math.min(100,s.loadPct)+'%';
  $('lb').style.background=s.loadPct>100?'var(--bad)':s.loadPct>80?'var(--warn)':'var(--ok)';
  $('alarms').innerHTML=s.alarms.map(a=>`<div class="alarm">&#9888; ${a}</div>`).join('');
  $('fd').innerHTML=s.feeders.map(card).join('');
  const l=await (await fetch('/api/log')).json();
  $('log').innerHTML=l.map(e=>`<div><span class="mut">${e.t}</span> ${e.m}</div>`).join('');
 }catch(e){$('clock').textContent='Connection lost - retrying...'}
}
refresh();setInterval(refresh,1000);
</script></body></html>
)rawliteral";

void handleRoot() { server.send_P(200, "text/html", DASHBOARD); }

// ================================ NETWORK ===================================

void startNetwork() {
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  Serial.print("Connecting to WiFi");
  uint32_t t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 15000) { delay(250); Serial.print("."); }
  Serial.println();

  if (WiFi.status() == WL_CONNECTED) {
    logEvent("WiFi connected, dashboard at http://%s", WiFi.localIP().toString().c_str());
    configTime(TZ_OFFSET_SEC, 0, "pool.ntp.org", "time.google.com");
  } else {
    WiFi.mode(WIFI_AP);
    WiFi.softAP(AP_SSID, AP_PASS);
    logEvent("WiFi failed - AP '%s' at http://%s", AP_SSID, WiFi.softAPIP().toString().c_str());
  }

  const char* headers[] = {"X-Token"};
  server.collectHeaders(headers, 1);
  server.on("/", handleRoot);
  server.on("/api/status", HTTP_GET, handleStatus);
  server.on("/api/log", HTTP_GET, handleLog);
  server.on("/api/log.csv", HTTP_GET, handleLogDownload);
  server.on("/api/cmd", HTTP_POST, handleCmd);
  server.onNotFound([]() { server.send(404, "text/plain", "Not found"); });
  server.begin();
}

void wifiWatchdog(uint32_t now) {
  if (WiFi.getMode() != WIFI_STA || now - lastWifiCheck < 30000) return;
  lastWifiCheck = now;
  if (WiFi.status() != WL_CONNECTED) { logEvent("WiFi lost - reconnecting"); WiFi.reconnect(); }
}

// ================================= MAIN =====================================

void setup() {
  // Fail-safe first: every breaker open before anything else runs
  for (int i = 0; i < NUM_FEEDERS; i++) {
    pinMode(RELAY_PINS[i], OUTPUT);
    setRelay(i, false);
  }
  pinMode(STATUS_LED, OUTPUT);
  pinMode(BUZZER_PIN, OUTPUT);
  Serial.begin(115200);
  delay(200);

  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);          // ~0-3.3 V input range

  fsOk = LittleFS.begin(true);
  memset(F, 0, sizeof(F));
  for (int i = 0; i < NUM_FEEDERS; i++) setState(i, F_OPEN_SYSTEM);  // await cold-load pickup

  logEvent("GridGuard starting - %d feeders, capacity %.0f A", NUM_FEEDERS, TRANSFORMER_CAPACITY_A);
  if (!fsOk) logEvent("WARNING: LittleFS mount failed - file logging disabled");

  startNetwork();
  lastMeasure = millis();
}

void loop() {
  server.handleClient();

  uint32_t now = millis();
  if (now - lastMeasure >= MEASURE_INTERVAL_MS) {
    float dt = (now - lastMeasure) / 1000.0f;
    lastMeasure = now;

    measure();
    now = millis();
    runProtection(dt, now);
    runVoltageSupervision(now);
    runLoadManagement(now);
    runRestoration(now);
    updateIndicators(now);
  }
  wifiWatchdog(now);
}
