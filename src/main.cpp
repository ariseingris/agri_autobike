#include <Arduino.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include "cli_telemetry.h"
#include "config.h"
#include "motor_hw.h"
#include "nvs_storage.h"
#include "pid_a.h"
#include "pid_b.h"
#include "pid_common.h"
#include "test_modes.h"

// ============================================================================
// GLOBAL RUNTIME STATE
// ============================================================================
const double kInitialOpenLoopPwm =
    static_cast<double>(MOTOR_RUN_DIRECTION >= 0 ? MOTOR_RUN_PWM : -MOTOR_RUN_PWM);

ControlMode controlMode = MODE_M3_LOAD;
bool csvLogEnabled = false;
double encoderPpr = ENCODER_PPR;
double encoderGearRatio = ENCODER_GEAR_RATIO;
double lpfAlpha = RPM_LPF_ALPHA;
bool kalmanEnabled = ENABLE_KALMAN_FILTER;
double kalmanQ = KALMAN_PROCESS_NOISE_Q;
double kalmanR = KALMAN_MEASUREMENT_NOISE_R;
bool dynamicPidEnabled = ENABLE_DYNAMIC_PID;
bool desatEnabled = ENABLE_DESAT_GOVERNOR;
double simcLambdaRatio = IMC_LAMBDA_RATIO;

uint32_t sampleTimeMs = DEFAULT_SAMPLE_TIME_MS;
uint32_t sampleTimeUs = RPM_SAMPLE_TIME_US;
uint32_t telemetryIntervalUs = TELEMETRY_INTERVAL_US;
double lastPidDt = 0.0;
bool teleplotEnabled = (DEBUG_PLOT != 0);
bool heartbeatEnabled = true;

static uint32_t lastRpmTimeUs = 0;
static uint32_t lastTelemetryTimeUs = 0;
static uint32_t lastHeartbeatMs = 0;

// ============================================================================
// SETUP
// ============================================================================
void setup() {
  initMotorChannelDefaults();
  const bool loadedNvs = loadConfigFromNvs();

  Serial.begin(115200);
#if DUAL_USB_UART_SERIAL
  Serial.setTxTimeoutMs(0);
  Serial0.setTxBufferSize(2048);
  Serial0.begin(115200);
#endif

  initEncoderHardware();
  if (pinScannerEnabled) {
    initCandidatePinScanner();
  }
  initMotorPwm(motorA);
  initMotorPwm(motorB);

  for (int i = 1; i <= 4; ++i) {
    delay(500);
    dualPrintf("# [BOOT %d/4] ESP32-S3 (N16R8) Industrial PID Test Suite Ready @ 115200 baud...\n", i);
  }

  dualPrintln("# =======================================================================");
  dualPrintln("# ESP32-S3 + L298N + 2x JGB37-545 — 4-Mode Industrial PID Testing Suite");
  dualPrintf("# SIDE A (OUT1/2): IN1=GPIO%d, IN2=GPIO%d | EncA=GPIO%d/%d | Max=%.0f RPM -> 65%% SP=%.1f RPM\n",
             motorA.pinIn1, motorA.pinIn2, motorA.pinEncA, motorA.pinEncB,
             motorA.maxRpm, motorA.setpointRpm);
  dualPrintf("# SIDE B (OUT3/4): IN3=GPIO%d, IN4=GPIO%d | EncB=GPIO%d/%d | Max=%.0f RPM -> 65%% SP=%.1f RPM\n",
             motorB.pinIn1, motorB.pinIn2, motorB.pinEncA, motorB.pinEncB,
             motorB.maxRpm, motorB.setpointRpm);
  dualPrintf("# NO-LOAD OPERATING ZONE: PWM ~%d/255 (%.1f%%) -> ~%.0f%% Headroom for Load!\n",
             MOTOR_RUN_PWM, MOTOR_DEFAULT_POWER_PCT, 100.0 - MOTOR_DEFAULT_POWER_PCT);
  dualPrintf("# CONTROLLER: PI (Kd=0.0) | Ts=%lu ms | EMA LPF alpha=%.2f | NVS=%s | ACTIVE=%s\n",
             static_cast<unsigned long>(sampleTimeMs), lpfAlpha,
             loadedNvs ? "RESTORED" : "DEFAULTS", activeMotorsLabel());
  dualPrintln("# =======================================================================");

  printHelp();

  const uint32_t now = micros();
  lastRpmTimeUs = now;
  lastTelemetryTimeUs = now;
  lastDiagLogMs = millis();
  lastHeartbeatMs = millis();

  const EncoderSnapshot initA = takeEncoderSnapshotA();
  const EncoderSnapshot initB = takeEncoderSnapshotB();
  motorA.lastEncoderCount = initA.count;
  motorA.lastRawEdges = initA.rawEdges;
  motorA.lastReportEncCount = initA.count;
  motorA.lastReportRawEdges = initA.rawEdges;
  motorB.lastEncoderCount = initB.count;
  motorB.lastRawEdges = initB.rawEdges;
  motorB.lastReportEncCount = initB.count;
  motorB.lastReportRawEdges = initB.rawEdges;

  if (AUTO_SELF_TEST_ON_BOOT) {
    startSelfTest();
  } else if (PID_CONTROL_ENABLED && motorA.countsPerRev > 0.0 &&
             motorB.countsPerRev > 0.0) {
    startMode3Load();
  } else {
    controlMode = MODE_OPEN_LOOP;
    setMotorOutput(motorA, motorA.openLoopPwm);
    setMotorOutput(motorB, motorB.openLoopPwm);
  }
}

// ============================================================================
// MAIN CONTROL LOOP (Deterministic Ts = 50 ms / 20 Hz)
// ============================================================================
static void runControlTick(double dt, uint32_t nowMs) {
  const EncoderSnapshot snapA = takeEncoderSnapshotA();
  const EncoderSnapshot snapB = takeEncoderSnapshotB();
  sampleRpmA(snapA, dt);
  sampleRpmB(snapB, dt);

  switch (controlMode) {
    case MODE_M1_SWEEP:
      updateMode1Sweep();
      break;
    case MODE_SYSID:
      updateSysId();
      break;
    case MODE_M2_STEP:
      updateMode2Step();
      runPidA(dt);
      runPidB(dt);
      break;
    case MODE_M3_LOAD:
      runPidA(dt);
      runPidB(dt);
      updateM3TrackerA(nowMs);
      updateM3TrackerB(nowMs);
      break;
    case MODE_M4_TRACK:
      updateMode4Tracking(nowMs);
      runPidA(dt);
      runPidB(dt);
      break;
    case MODE_AUTOTEST:
      updateAutoTest();
      if (controlMode == MODE_AUTOTEST) {
        runPidA(dt);
        runPidB(dt);
      }
      break;
    case MODE_SELF_TEST:
      updateSelfTest();
      break;
    case MODE_OPEN_LOOP:
    case MODE_DIAG:
      motorA.lastFF = motorA.activeInTest ? motorA.openLoopPwm : 0.0;
      motorA.lastP = motorA.lastI = motorA.lastD = 0.0;
      motorB.lastFF = motorB.activeInTest ? motorB.openLoopPwm : 0.0;
      motorB.lastP = motorB.lastI = motorB.lastD = 0.0;
      setMotorOutput(motorA, motorA.activeInTest ? motorA.openLoopPwm : 0.0);
      setMotorOutput(motorB, motorB.activeInTest ? motorB.openLoopPwm : 0.0);
      if (motorA.activeInTest) { checkOpenLoopPolarity(motorA); }
      if (motorB.activeInTest) { checkOpenLoopPolarity(motorB); }
      break;
    default:
      setMotorOutput(motorA, 0.0);
      setMotorOutput(motorB, 0.0);
      break;
  }

  if (controlMode == MODE_DIAG && (nowMs - lastDiagLogMs) >= DIAG_LOG_INTERVAL_MS) {
    lastDiagLogMs = nowMs;
    printDiagReport(nowMs, dt);
  }
  if (csvLogEnabled) {
    printCsvRow(nowMs, dt, motorA);
    printCsvRow(nowMs, dt, motorB);
  }
}

void loop() {
  pollSerialInput();
  pollBootButton();
  pollCandidatePinScanner();

  if (autoTestSelSaved && controlMode != MODE_AUTOTEST) {
    restoreAutoTestSelection();
  }

  const uint32_t now = micros();
  if (static_cast<uint32_t>(now - lastRpmTimeUs) >= sampleTimeUs) {
    const uint32_t elapsedUs = now - lastRpmTimeUs;
    const double dt = static_cast<double>(elapsedUs) / 1000000.0;
    lastRpmTimeUs = (elapsedUs >= sampleTimeUs * 2) ? now : (lastRpmTimeUs + sampleTimeUs);
    lastPidDt = dt;
    runControlTick(dt, millis());
  }

  const uint32_t nowMs = millis();
  if (heartbeatEnabled && (nowMs - lastHeartbeatMs) >= HEARTBEAT_INTERVAL_MS) {
    lastHeartbeatMs = nowMs;
    printHeartbeat(true);
  }

  if (teleplotEnabled &&
      static_cast<uint32_t>(now - lastTelemetryTimeUs) >= telemetryIntervalUs) {
    lastTelemetryTimeUs =
        (static_cast<uint32_t>(now - lastTelemetryTimeUs) >= telemetryIntervalUs * 2)
            ? now
            : (lastTelemetryTimeUs + telemetryIntervalUs);
    streamTeleplot();
  }

  if ((micros() - lastRpmTimeUs) + 2000 < sampleTimeUs) {
    vTaskDelay(pdMS_TO_TICKS(1));
  }
}
