#pragma once

#include <stdint.h>

#include "config.h"
#include "pid_common.h"

// Shared test-mode state accessed by NVS / CLI / telemetry
extern int m2Phase;
extern uint32_t m4PeriodMs;
extern uint32_t lastDiagLogMs;
extern bool autoTestSelSaved;
extern bool autoTestPrevActiveA;
extern bool autoTestPrevActiveB;

const char *currentSelfTestStepName();

// Mode 1: Open-Loop & Deadzone Sweep
void startMode1Sweep(uint32_t holdMs = M1_STEP_HOLD_MS);
void updateMode1Sweep();

// SYSID: Open-Loop FOPDT Identification + SIMC auto-tune
void startSysId();
void updateSysId();

// Mode 2: No-Load Step Response
void startMode2Step(double startRatio = 0.0);
void updateMode2Step();

// Mode 3: Load Disturbance Rejection
void startMode3Load();

// Mode 4: Ramp / Sine Tracking
void startMode4Tracking(WaveProfile profile, uint32_t periodMs = M4_DEFAULT_PERIOD_MS);
void updateMode4Tracking(uint32_t nowMs);

// Self-Test (10-step wiring verification)
void startSelfTest();
void updateSelfTest();

// Open-Loop Diagnostic & CSV telemetry
void startOpenLoopDiag(double pwmA, double pwmB);
void printDiagReport(uint32_t nowMs, double dt);
void printCsvRow(uint32_t nowMs, double dt, const MotorChannel &m);

// Legacy 5-stage Autotest
void startAutoTest(bool testA, bool testB, double customStepRpm = -1.0);
void updateAutoTest();
void restoreAutoTestSelection();

// Manual CPR Calibration (zero -> caldone=N)
bool calibrateMotorFromCounts(MotorChannel &m, long totalCounts, double turns);
