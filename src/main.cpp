#include <Arduino.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include "cli_telemetry.h"
#include "config.h"
#include "fs_storage.h"
#include "motor_hw.h"
#include "net_ota_ws.h"
#include "nvs_storage.h"
#include "pid_a.h"
#include "pid_b.h"
#include "pid_common.h"
#include "test_modes.h"

// ============================================================================
// GLOBAL RUNTIME STATE (MINIMAL MOTOR + ENCODER BRING-UP)
// ============================================================================
extern const double kInitialOpenLoopPwm =
    static_cast<double>(MOTOR_RUN_DIRECTION >= 0 ? MOTOR_RUN_PWM : -MOTOR_RUN_PWM);

ControlMode controlMode = MODE_STOP;
double encoderPpr = ENCODER_PPR;
double encoderGearRatio = ENCODER_GEAR_RATIO;
double lpfAlpha = RPM_LPF_ALPHA;

uint32_t sampleTimeMs = DEFAULT_SAMPLE_TIME_MS;
uint32_t sampleTimeUs = RPM_SAMPLE_TIME_US;
uint32_t telemetryIntervalUs = TELEMETRY_INTERVAL_US;
double lastLoopDt = 0.0;
bool teleplotEnabled = (DEBUG_PLOT != 0);
bool heartbeatEnabled = true;

bool syncEnabled = SYNC_ENABLED_DEFAULT;
double syncKp = SYNC_KP_RPM_PER_COUNT;
double wheelTrimB = WHEEL_TRIM_B_DEFAULT;
double lastSyncErrCounts = 0.0;
double lastSyncCorrRpm = 0.0;
volatile bool otaInProgress = false;
bool wsFailsafeEnabled = WS_FAILSAFE_ENABLED_DEFAULT;
uint32_t wsFailsafeTimeoutMs = WS_FAILSAFE_TIMEOUT_MS_DEFAULT;
static long syncRefEncA = 0;
static long syncRefEncB = 0;

void resetSyncReference() {
  syncRefEncA = motorA.lastEncoderCount;
  syncRefEncB = motorB.lastEncoderCount;
  lastSyncErrCounts = 0.0;
  lastSyncCorrRpm = 0.0;
  motorA.syncOffsetRpm = 0.0;
  motorB.syncOffsetRpm = 0.0;
}

static void updateCrossCoupledSync() {
  const bool straightDriving =
      syncEnabled && (controlMode == MODE_PID) &&
      motorA.activeInTest && motorB.activeInTest &&
      (fabs(motorA.setpointRpm - motorB.setpointRpm) < 0.5) &&
      (fabs(motorA.setpointRpm) >= 5.0);

  if (!straightDriving) {
    resetSyncReference();
    return;
  }

  // Keep reference fresh while both wheels are stopped (waiting for 12V switch)
  if (fabs(motorA.rpmFilt) < 2.0 && fabs(motorB.rpmFilt) < 2.0) {
    resetSyncReference();
    return;
  }

  const double progA =
      static_cast<double>(motorA.lastEncoderCount - syncRefEncA) * motorA.encoderDirectionSign;
  const double progB =
      static_cast<double>(motorB.lastEncoderCount - syncRefEncB) * motorB.encoderDirectionSign * wheelTrimB;

  lastSyncErrCounts = progA - progB;
  lastSyncCorrRpm = constrain(syncKp * lastSyncErrCounts,
                              -SYNC_MAX_CORRECTION_RPM, SYNC_MAX_CORRECTION_RPM);
  motorA.syncOffsetRpm = -lastSyncCorrRpm;
  motorB.syncOffsetRpm = +lastSyncCorrRpm;
}

static uint32_t lastRpmTimeUs = 0;
static uint32_t lastTelemetryTimeUs = 0;
static uint32_t lastHeartbeatMs = 0;

// ============================================================================
// SETUP
// ============================================================================
void setup() {
  initMotorChannelDefaults();

  Serial.begin(115200);
#if DUAL_USB_UART_SERIAL
  Serial.setTxTimeoutMs(0);
  Serial0.setTxBufferSize(4096);
  Serial0.begin(115200);
#endif

  initEncoderHardware();
  if (pinScannerEnabled) {
    initCandidatePinScanner();
  }
  initMotorPwm(motorA);
  initMotorPwm(motorB);
  stopAllMotors(MODE_STOP);  // Safe boot default: always stay stopped until commanded

  for (int i = 1; i <= 4; ++i) {
    delay(500);
    dualPrintf("# [BOOT %d/4] ESP32-S3 PI+FF + SoftAP/OTA/LittleFS/WS @ 115200 baud...\n", i);
  }

  initFsStorage();

  dualPrintln("# =======================================================================");
  dualPrintln("# ESP32-S3 + L298N + 2x JGB37-545 — Clean PI + Feedforward Controller");
  dualPrintf("# SIDE A (OUT1/2): IN1=GPIO%d, IN2=GPIO%d | EncA=GPIO%d/%d | CPR=%.1f DIR=%+d | SP=%.1f Kff=%.2f\n",
             motorA.pinIn1, motorA.pinIn2, motorA.pinEncA, motorA.pinEncB,
             motorA.countsPerRev, motorA.encoderDirectionSign, motorA.setpointRpm, motorA.kff);
  dualPrintf("# SIDE B (OUT3/4): IN3=GPIO%d, IN4=GPIO%d | EncB=GPIO%d/%d | CPR=%.1f DIR=%+d | SP=%.1f Kff=%.2f\n",
             motorB.pinIn1, motorB.pinIn2, motorB.pinEncA, motorB.pinEncB,
             motorB.countsPerRev, motorB.encoderDirectionSign, motorB.setpointRpm, motorB.kff);
  dualPrintf("# BOOT MODE=STOP (Safe) | Kp=%.2f Ki=%.2f Kd=%.2f | Ts=%lu ms | Failsafe=%s (%lums)\n",
             motorA.kp, motorA.ki, motorA.kd, static_cast<unsigned long>(sampleTimeMs),
             wsFailsafeEnabled ? "ON" : "OFF", static_cast<unsigned long>(wsFailsafeTimeoutMs));
  dualPrintln("# Send 'pid' / 'sp=115' (WebSocket/WebUI/Serial) or press BOOT button to run.");
  dualPrintln("# =======================================================================");

  printHelp();

  const EncoderSnapshot initA = takeEncoderSnapshotA();
  const EncoderSnapshot initB = takeEncoderSnapshotB();
  motorA.lastEncoderCount = motorA.lastReportEncCount = initA.count;
  motorA.lastEdgesA = motorA.lastReportEdgesA = initA.edgesA;
  motorA.lastEdgesB = motorA.lastReportEdgesB = initA.edgesB;
  motorB.lastEncoderCount = motorB.lastReportEncCount = initB.count;
  motorB.lastEdgesA = motorB.lastReportEdgesA = initB.edgesA;
  motorB.lastEdgesB = motorB.lastReportEdgesB = initB.edgesB;

  const uint32_t now = micros();
  lastRpmTimeUs = now;
  lastTelemetryTimeUs = now;
  lastHeartbeatMs = millis();

  stopAllMotors(MODE_STOP);
  initNetOtaWs();
}

// ============================================================================
// MAIN LOOP (Deterministic Ts = 50 ms / 20 Hz, Clean PI + FF + Sync)
// ============================================================================
static void runControlTick(double dt) {
  if (otaInProgress || controlMode == MODE_OTA) {
    setMotorOutput(motorA, 0.0);
    setMotorOutput(motorB, 0.0);
    return;
  }

  const EncoderSnapshot snapA = takeEncoderSnapshotA();
  const EncoderSnapshot snapB = takeEncoderSnapshotB();
  sampleRpmA(snapA, dt);
  sampleRpmB(snapB, dt);

  switch (controlMode) {
    case MODE_PID:
      updateCrossCoupledSync();
      runPidA(dt);
      runPidB(dt);
      break;
    case MODE_OPEN_LOOP:
      setMotorOutput(motorA, motorA.activeInTest ? motorA.openLoopPwm : 0.0);
      setMotorOutput(motorB, motorB.activeInTest ? motorB.openLoopPwm : 0.0);
      break;
    case MODE_SELF_TEST:
      updateSelfTest();
      break;
    case MODE_STOP:
    case MODE_CALIBRATE:
    case MODE_OTA:
    default:
      setMotorOutput(motorA, 0.0);
      setMotorOutput(motorB, 0.0);
      break;
  }
}

void loop() {
  if (otaInProgress) {
    vTaskDelay(pdMS_TO_TICKS(10));
    return;
  }

  pollSerialInput();
  pollNetCommands();
  checkWsFailsafe();
  pollBootButton();
  pollCandidatePinScanner();

  const uint32_t now = micros();
  if (static_cast<uint32_t>(now - lastRpmTimeUs) >= sampleTimeUs) {
    const uint32_t elapsedUs = now - lastRpmTimeUs;
    const double dt = static_cast<double>(elapsedUs) / 1000000.0;
    lastRpmTimeUs = (elapsedUs >= sampleTimeUs * 2) ? now : (lastRpmTimeUs + sampleTimeUs);
    lastLoopDt = dt;
    runControlTick(dt);
    pushTelemetryFrameFromControlLoop();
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
