#pragma once

#include <Arduino.h>
#include <stddef.h>
#include <stdint.h>

// ============================================================================
// Telemetry sample stored in PSRAM Ring Buffer & streamed over WebSocket/CSV
// ============================================================================
struct TelemetrySample {
  uint32_t runId;
  uint32_t seq;
  uint32_t tMs;
  uint8_t mode;
  float spA;
  float spB;
  float rpmA;
  float rpmB;
  float pwmA;
  float pwmB;
  float iA;
  float iB;
  int32_t cntA;
  int32_t cntB;
  float cntDiff;
  float ksyncOut;
};

// Initialize LittleFS (mount/format-on-fail) and allocate 8 MB PSRAM Ring Buffer.
// Loads /config.json if valid; otherwise keeps src/config.h defaults.
bool initFsStorage();
bool isFsReady();

// Config JSON persistence (LittleFS write is ONLY allowed in MODE_STOP)
bool loadConfigFromFs();
bool saveConfigToFs(String *errOut = nullptr);
bool resetConfigOnFs();
void serializeConfigJson(String &out);
bool applyConfigJson(const String &jsonStr, bool persistToFs, String *errOut = nullptr);

// PSRAM Flight Recorder (lock-safe, zero Flash writes while motors run)
void startNewFlightRun();
uint32_t currentFlightRunId();
void clearFlightRing();
void pushFlightSample(const TelemetrySample &s);
size_t getFlightRingCount();
size_t getFlightRingCapacity();
bool isFlightRingInPsram();
bool getFlightSampleAt(size_t indexFromOldest, TelemetrySample &out);

// Flush PSRAM ring buffer to /last_run.csv on LittleFS (ONLY allowed in MODE_STOP)
bool flushFlightRingToFs(String *errOut = nullptr);
void formatCsvHeader(char *buf, size_t cap);
size_t formatCsvRow(const TelemetrySample &s, char *buf, size_t cap);
void printFsStatus();
