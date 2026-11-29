#include "fs_storage.h"

#include <ArduinoJson.h>
#include <LittleFS.h>
#include <esp_heap_caps.h>
#include <math.h>
#include <stdio.h>

#include "config.h"
#include "motor_hw.h"
#include "pid_a.h"
#include "pid_b.h"
#include "pid_common.h"

namespace {

constexpr const char *kConfigPath = "/config.json";
constexpr const char *kConfigTmpPath = "/config.tmp";
constexpr const char *kLastRunCsvPath = "/last_run.csv";

// 24,000 samples @ 20 Hz = 20 minutes (~1.5 MB inside 8 MB Octal PSRAM)
constexpr size_t kPsramRingCapacity = 24000;
// Small SRAM fallback if PSRAM is ever unavailable
constexpr size_t kSramFallbackCapacity = 512;

bool fsMounted = false;
TelemetrySample *ringBuf = nullptr;
size_t ringCap = 0;
size_t ringHead = 0;
size_t ringCount = 0;
bool ringInPsram = false;
uint32_t runCounter = 1;
portMUX_TYPE ringMux = portMUX_INITIALIZER_UNLOCKED;

bool isValidRange(double v, double lo, double hi) {
  return isfinite(v) && v >= lo && v <= hi;
}

}  // namespace

void formatCsvHeader(char *buf, size_t cap) {
  snprintf(buf, cap,
           "run_id,seq,t_ms,mode,sp_a,sp_b,rpm_a,rpm_b,pwm_a,pwm_b,i_a,i_b,cnt_a,cnt_b,cnt_diff,ksync_out\n");
}

size_t formatCsvRow(const TelemetrySample &s, char *buf, size_t cap) {
  const int n = snprintf(
      buf, cap,
      "%lu,%lu,%lu,%u,%.2f,%.2f,%.2f,%.2f,%.0f,%.0f,%.2f,%.2f,%ld,%ld,%.1f,%.3f\n",
      static_cast<unsigned long>(s.runId),
      static_cast<unsigned long>(s.seq),
      static_cast<unsigned long>(s.tMs),
      static_cast<unsigned int>(s.mode),
      s.spA, s.spB, s.rpmA, s.rpmB, s.pwmA, s.pwmB, s.iA, s.iB,
      static_cast<long>(s.cntA), static_cast<long>(s.cntB),
      s.cntDiff, s.ksyncOut);
  if (n <= 0) {
    return 0;
  }
  return (static_cast<size_t>(n) < cap) ? static_cast<size_t>(n) : (cap - 1);
}

bool initFsStorage() {
  // Allocate PSRAM ring buffer first
  if (psramFound()) {
    ringBuf = static_cast<TelemetrySample *>(
        heap_caps_malloc(kPsramRingCapacity * sizeof(TelemetrySample), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    if (ringBuf != nullptr) {
      ringCap = kPsramRingCapacity;
      ringInPsram = true;
    }
  }
  if (ringBuf == nullptr) {
    ringBuf = static_cast<TelemetrySample *>(malloc(kSramFallbackCapacity * sizeof(TelemetrySample)));
    if (ringBuf != nullptr) {
      ringCap = kSramFallbackCapacity;
      ringInPsram = false;
    }
  }
  clearFlightRing();

  fsMounted = LittleFS.begin(true);
  if (!fsMounted) {
    dualPrintln("# [FS ERR] LittleFS mount failed!");
    return false;
  }

  dualPrintf("# [FS] LittleFS mounted (%lu/%lu KB used) | FlightRing=%u samples (%s)\n",
             static_cast<unsigned long>(LittleFS.usedBytes() / 1024UL),
             static_cast<unsigned long>(LittleFS.totalBytes() / 1024UL),
             static_cast<unsigned int>(ringCap),
             ringInPsram ? "PSRAM" : "SRAM");

  if (LittleFS.exists(kConfigPath)) {
    if (!loadConfigFromFs()) {
      dualPrintln("# [FS WARN] /config.json invalid -> keeping src/config.h defaults.");
    }
  } else {
    dualPrintln("# [FS] No /config.json yet -> using src/config.h defaults (send 'save' in STOP mode to persist).");
  }
  return true;
}

bool isFsReady() {
  return fsMounted;
}

void serializeConfigJson(String &out) {
  JsonDocument doc;
  doc["version"] = 1;
  doc["ts_ms"] = sampleTimeMs;
  doc["alpha"] = lpfAlpha;
  doc["sync_en"] = syncEnabled;
  doc["ksync"] = syncKp;
  doc["trim_b"] = wheelTrimB;
  doc["failsafe_en"] = wsFailsafeEnabled;
  doc["failsafe_ms"] = wsFailsafeTimeoutMs;

  JsonObject a = doc["motor_a"].to<JsonObject>();
  a["sp"] = motorA.setpointRpm;
  a["kp"] = motorA.kp;
  a["ki"] = motorA.ki;
  a["kd"] = motorA.kd;
  a["kff"] = motorA.kff;
  a["cpr"] = motorA.countsPerRev;
  a["dir"] = motorA.encoderDirectionSign;

  JsonObject b = doc["motor_b"].to<JsonObject>();
  b["sp"] = motorB.setpointRpm;
  b["kp"] = motorB.kp;
  b["ki"] = motorB.ki;
  b["kd"] = motorB.kd;
  b["kff"] = motorB.kff;
  b["cpr"] = motorB.countsPerRev;
  b["dir"] = motorB.encoderDirectionSign;

  out = "";
  serializeJsonPretty(doc, out);
}

bool applyConfigJson(const String &jsonStr, bool persistToFs, String *errOut) {
  JsonDocument doc;
  const DeserializationError err = deserializeJson(doc, jsonStr);
  if (err) {
    if (errOut) {
      *errOut = String("JSON parse error: ") + err.c_str();
    }
    return false;
  }

  // Validate before mutating live state
  if (doc["ts_ms"].is<double>()) {
    const double v = doc["ts_ms"].as<double>();
    if (!isValidRange(v, MIN_SAMPLE_TIME_MS, MAX_SAMPLE_TIME_MS)) {
      if (errOut) { *errOut = "ts_ms out of range [20..200]"; }
      return false;
    }
  }
  if (doc["alpha"].is<double>() && !isValidRange(doc["alpha"].as<double>(), 0.05, 1.0)) {
    if (errOut) { *errOut = "alpha out of range [0.05..1.0]"; }
    return false;
  }
  if (doc["ksync"].is<double>() && !isValidRange(doc["ksync"].as<double>(), 0.0, 0.2)) {
    if (errOut) { *errOut = "ksync out of range [0..0.2]"; }
    return false;
  }
  if (doc["trim_b"].is<double>() && !isValidRange(doc["trim_b"].as<double>(), 0.90, 1.10)) {
    if (errOut) { *errOut = "trim_b out of range [0.90..1.10]"; }
    return false;
  }

  auto validateMotor = [&](JsonObjectConst obj, const char *name) -> bool {
    if (obj.isNull()) {
      return true;
    }
    if (obj["sp"].is<double>() && !isValidRange(obj["sp"].as<double>(), -250.0, 250.0)) {
      if (errOut) { *errOut = String(name) + ".sp out of range"; }
      return false;
    }
    if (obj["kp"].is<double>() && !isValidRange(obj["kp"].as<double>(), 0.0, 50.0)) {
      if (errOut) { *errOut = String(name) + ".kp out of range"; }
      return false;
    }
    if (obj["ki"].is<double>() && !isValidRange(obj["ki"].as<double>(), 0.0, 100.0)) {
      if (errOut) { *errOut = String(name) + ".ki out of range"; }
      return false;
    }
    if (obj["kd"].is<double>() && !isValidRange(obj["kd"].as<double>(), 0.0, 20.0)) {
      if (errOut) { *errOut = String(name) + ".kd out of range"; }
      return false;
    }
    if (obj["kff"].is<double>() && !isValidRange(obj["kff"].as<double>(), 0.0, 20.0)) {
      if (errOut) { *errOut = String(name) + ".kff out of range"; }
      return false;
    }
    if (obj["cpr"].is<double>() && !isValidRange(obj["cpr"].as<double>(), 100.0, 10000.0)) {
      if (errOut) { *errOut = String(name) + ".cpr out of range"; }
      return false;
    }
    return true;
  };

  if (!validateMotor(doc["motor_a"].as<JsonObjectConst>(), "motor_a") ||
      !validateMotor(doc["motor_b"].as<JsonObjectConst>(), "motor_b")) {
    return false;
  }

  // Apply validated parameters
  if (doc["ts_ms"].is<uint32_t>()) {
    sampleTimeMs = doc["ts_ms"].as<uint32_t>();
    sampleTimeUs = sampleTimeMs * 1000UL;
    telemetryIntervalUs = (sampleTimeUs >= 40000UL) ? sampleTimeUs : 40000UL;
  }
  if (doc["alpha"].is<double>()) {
    lpfAlpha = doc["alpha"].as<double>();
  }
  if (doc["sync_en"].is<bool>()) {
    syncEnabled = doc["sync_en"].as<bool>();
  }
  if (doc["ksync"].is<double>()) {
    syncKp = doc["ksync"].as<double>();
  }
  if (doc["trim_b"].is<double>()) {
    wheelTrimB = doc["trim_b"].as<double>();
  }
  if (doc["failsafe_en"].is<bool>()) {
    wsFailsafeEnabled = doc["failsafe_en"].as<bool>();
  }
  if (doc["failsafe_ms"].is<uint32_t>()) {
    const uint32_t v = doc["failsafe_ms"].as<uint32_t>();
    wsFailsafeTimeoutMs = (v < 500U) ? 500U : ((v > 30000U) ? 30000U : v);
  }

  auto applyMotor = [&](JsonObjectConst obj, MotorChannel &m) {
    if (obj.isNull()) {
      return;
    }
    if (obj["sp"].is<double>()) {
      m.setpointRpm = constrain(obj["sp"].as<double>(), -m.maxRpm, m.maxRpm);
    }
    if (obj["kp"].is<double>()) { m.kp = obj["kp"].as<double>(); }
    if (obj["ki"].is<double>()) { m.ki = obj["ki"].as<double>(); }
    if (obj["kd"].is<double>()) { m.kd = obj["kd"].as<double>(); }
    if (obj["kff"].is<double>()) { m.kff = obj["kff"].as<double>(); }
    if (obj["cpr"].is<double>()) { m.countsPerRev = obj["cpr"].as<double>(); }
    if (obj["dir"].is<int>()) { m.encoderDirectionSign = (obj["dir"].as<int>() >= 0) ? 1 : -1; }
  };

  applyMotor(doc["motor_a"].as<JsonObjectConst>(), motorA);
  applyMotor(doc["motor_b"].as<JsonObjectConst>(), motorB);
  resetSyncReference();

  if (persistToFs) {
    return saveConfigToFs(errOut);
  }
  return true;
}

bool loadConfigFromFs() {
  if (!fsMounted || !LittleFS.exists(kConfigPath)) {
    return false;
  }
  File f = LittleFS.open(kConfigPath, "r");
  if (!f) {
    return false;
  }
  const String content = f.readString();
  f.close();

  String err;
  if (!applyConfigJson(content, false, &err)) {
    dualPrintf("# [FS ERR] Failed to load %s: %s\n", kConfigPath, err.c_str());
    return false;
  }
  dualPrintf("# [FS] Loaded %s (SP=%.1f/%.1f Kp=%.2f Ki=%.2f Kff=%.2f/%.2f ksync=%.4f trim=%.4f)\n",
             kConfigPath, motorA.setpointRpm, motorB.setpointRpm,
             motorA.kp, motorA.ki, motorA.kff, motorB.kff, syncKp, wheelTrimB);
  return true;
}

bool saveConfigToFs(String *errOut) {
  if (!fsMounted) {
    if (errOut) { *errOut = "LittleFS not mounted"; }
    return false;
  }
  if (controlMode != MODE_STOP) {
    if (errOut) { *errOut = "Refused Flash write while motors are active (send 'stop' first)"; }
    dualPrintln("# [FS WARN] Stop motors (MODE_STOP) before writing /config.json to LittleFS!");
    return false;
  }

  String jsonStr;
  serializeConfigJson(jsonStr);

  File f = LittleFS.open(kConfigTmpPath, "w");
  if (!f) {
    if (errOut) { *errOut = "Cannot open /config.tmp for writing"; }
    return false;
  }
  const size_t written = f.print(jsonStr);
  f.close();
  if (written != jsonStr.length()) {
    LittleFS.remove(kConfigTmpPath);
    if (errOut) { *errOut = "Short write to /config.tmp"; }
    return false;
  }

  LittleFS.remove(kConfigPath);
  if (!LittleFS.rename(kConfigTmpPath, kConfigPath)) {
    if (errOut) { *errOut = "Failed to rename /config.tmp -> /config.json"; }
    return false;
  }
  dualPrintf("# [FS OK] Saved %s (%u bytes).\n", kConfigPath, static_cast<unsigned int>(written));
  return true;
}

bool resetConfigOnFs() {
  if (controlMode != MODE_STOP) {
    dualPrintln("# [FS WARN] Stop motors (MODE_STOP) before resetting LittleFS config!");
    return false;
  }
  if (fsMounted && LittleFS.exists(kConfigPath)) {
    LittleFS.remove(kConfigPath);
  }
  initMotorChannelDefaults();
  syncEnabled = SYNC_ENABLED_DEFAULT;
  syncKp = SYNC_KP_RPM_PER_COUNT;
  wheelTrimB = WHEEL_TRIM_B_DEFAULT;
  lpfAlpha = RPM_LPF_ALPHA;
  sampleTimeMs = DEFAULT_SAMPLE_TIME_MS;
  sampleTimeUs = RPM_SAMPLE_TIME_US;
  wsFailsafeEnabled = WS_FAILSAFE_ENABLED_DEFAULT;
  wsFailsafeTimeoutMs = WS_FAILSAFE_TIMEOUT_MS_DEFAULT;
  resetSyncReference();
  dualPrintln("# [FS OK] Removed /config.json and restored src/config.h defaults.");
  return true;
}

void startNewFlightRun() {
  portENTER_CRITICAL(&ringMux);
  runCounter++;
  ringHead = 0;
  ringCount = 0;
  portEXIT_CRITICAL(&ringMux);
}

uint32_t currentFlightRunId() {
  portENTER_CRITICAL(&ringMux);
  const uint32_t id = runCounter;
  portEXIT_CRITICAL(&ringMux);
  return id;
}

void clearFlightRing() {
  portENTER_CRITICAL(&ringMux);
  ringHead = 0;
  ringCount = 0;
  portEXIT_CRITICAL(&ringMux);
}

void pushFlightSample(const TelemetrySample &s) {
  if (ringBuf == nullptr || ringCap == 0) {
    return;
  }
  portENTER_CRITICAL(&ringMux);
  ringBuf[ringHead] = s;
  ringHead = (ringHead + 1) % ringCap;
  if (ringCount < ringCap) {
    ringCount++;
  }
  portEXIT_CRITICAL(&ringMux);
}

size_t getFlightRingCount() {
  portENTER_CRITICAL(&ringMux);
  const size_t n = ringCount;
  portEXIT_CRITICAL(&ringMux);
  return n;
}

size_t getFlightRingCapacity() {
  return ringCap;
}

bool isFlightRingInPsram() {
  return ringInPsram;
}

bool getFlightSampleAt(size_t indexFromOldest, TelemetrySample &out) {
  if (ringBuf == nullptr || ringCap == 0) {
    return false;
  }
  portENTER_CRITICAL(&ringMux);
  if (indexFromOldest >= ringCount) {
    portEXIT_CRITICAL(&ringMux);
    return false;
  }
  const size_t oldest = (ringHead + ringCap - ringCount) % ringCap;
  const size_t idx = (oldest + indexFromOldest) % ringCap;
  out = ringBuf[idx];
  portEXIT_CRITICAL(&ringMux);
  return true;
}

bool flushFlightRingToFs(String *errOut) {
  if (!fsMounted) {
    if (errOut) { *errOut = "LittleFS not mounted"; }
    return false;
  }
  if (controlMode != MODE_STOP) {
    if (errOut) { *errOut = "Refused CSV flush while motors are active (MODE_STOP required)"; }
    dualPrintln("# [FS WARN] Stop motors (MODE_STOP) before flushing /last_run.csv to LittleFS!");
    return false;
  }
  const size_t n = getFlightRingCount();
  if (n == 0) {
    if (errOut) { *errOut = "PSRAM flight ring is empty"; }
    return false;
  }

  File f = LittleFS.open(kLastRunCsvPath, "w");
  if (!f) {
    if (errOut) { *errOut = "Cannot open /last_run.csv for writing"; }
    return false;
  }

  char line[192];
  formatCsvHeader(line, sizeof(line));
  f.print(line);

  TelemetrySample s;
  for (size_t i = 0; i < n; ++i) {
    if (getFlightSampleAt(i, s)) {
      const size_t len = formatCsvRow(s, line, sizeof(line));
      if (len > 0) {
        f.write(reinterpret_cast<const uint8_t *>(line), len);
      }
    }
  }
  const size_t totalBytes = f.size();
  f.close();
  dualPrintf("# [FS OK] Flushed %u samples (%u bytes) to %s.\n",
             static_cast<unsigned int>(n), static_cast<unsigned int>(totalBytes), kLastRunCsvPath);
  return true;
}

void printFsStatus() {
  if (!fsMounted) {
    dualPrintln("# [FS] LittleFS: NOT MOUNTED");
    return;
  }
  dualPrintf("# [FS] LittleFS: %lu/%lu KB used | /config.json=%s | /last_run.csv=%s | Ring=%u/%u (%s, run=%lu)\n",
             static_cast<unsigned long>(LittleFS.usedBytes() / 1024UL),
             static_cast<unsigned long>(LittleFS.totalBytes() / 1024UL),
             LittleFS.exists(kConfigPath) ? "YES" : "NO",
             LittleFS.exists(kLastRunCsvPath) ? "YES" : "NO",
             static_cast<unsigned int>(getFlightRingCount()),
             static_cast<unsigned int>(ringCap),
             ringInPsram ? "PSRAM" : "SRAM",
             static_cast<unsigned long>(currentFlightRunId()));
}
