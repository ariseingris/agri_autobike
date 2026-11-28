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
// GLOBAL RUNTIME STATE (MINIMAL MOTOR + ENCODER BRING-UP)
// ============================================================================
extern const double kInitialOpenLoopPwm =
    static_cast<double>(MOTOR_RUN_DIRECTION >= 0 ? MOTOR_RUN_PWM : -MOTOR_RUN_PWM);

ControlMode controlMode = MODE_PID;
double encoderPpr = ENCODER_PPR;
double encoderGearRatio = ENCODER_GEAR_RATIO;
double lpfAlpha = RPM_LPF_ALPHA;

uint32_t sampleTimeMs = DEFAULT_SAMPLE_TIME_MS;
uint32_t sampleTimeUs = RPM_SAMPLE_TIME_US;
uint32_t telemetryIntervalUs = TELEMETRY_INTERVAL_US;
double lastLoopDt = 0.0;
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

  for (int i = 1; i <= 4; ++i) {
    delay(500);
    dualPrintf("# [BOOT %d/4] ESP32-S3 Lightweight PI + Feedforward @ 115200 baud...\n", i);
  }

  dualPrintln("# =======================================================================");
  dualPrintln("# ESP32-S3 + L298N + 2x JGB37-545 — Clean PI + Feedforward Controller");
  dualPrintf("# SIDE A (OUT1/2): IN1=GPIO%d, IN2=GPIO%d | EncA=GPIO%d/%d | CPR=%.1f DIR=%+d | SP=%.1f Kff=%.2f\n",
             motorA.pinIn1, motorA.pinIn2, motorA.pinEncA, motorA.pinEncB,
             motorA.countsPerRev, motorA.encoderDirectionSign, motorA.setpointRpm, motorA.kff);
  dualPrintf("# SIDE B (OUT3/4): IN3=GPIO%d, IN4=GPIO%d | EncB=GPIO%d/%d | CPR=%.1f DIR=%+d | SP=%.1f Kff=%.2f\n",
             motorB.pinIn1, motorB.pinIn2, motorB.pinEncA, motorB.pinEncB,
             motorB.countsPerRev, motorB.encoderDirectionSign, motorB.setpointRpm, motorB.kff);
  dualPrintf("# MODE=PID (PI+FF) | Kp=%.2f Ki=%.2f Kd=%.2f | Ts=%lu ms | Auto-Halt=OFF\n",
             motorA.kp, motorA.ki, motorA.kd, static_cast<unsigned long>(sampleTimeMs));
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

  controlMode = MODE_PID;
  resetPidA();
  resetPidB();
}

// ============================================================================
// MAIN LOOP (Deterministic Ts = 50 ms / 20 Hz, Clean PI + FF, 0% Auto-Cutoff)
// ============================================================================
static void runControlTick(double dt) {
  const EncoderSnapshot snapA = takeEncoderSnapshotA();
  const EncoderSnapshot snapB = takeEncoderSnapshotB();
  sampleRpmA(snapA, dt);
  sampleRpmB(snapB, dt);

  switch (controlMode) {
    case MODE_PID:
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
    default:
      setMotorOutput(motorA, 0.0);
      setMotorOutput(motorB, 0.0);
      break;
  }
}

void loop() {
  pollSerialInput();
  pollBootButton();
  pollCandidatePinScanner();

  const uint32_t now = micros();
  if (static_cast<uint32_t>(now - lastRpmTimeUs) >= sampleTimeUs) {
    const uint32_t elapsedUs = now - lastRpmTimeUs;
    const double dt = static_cast<double>(elapsedUs) / 1000000.0;
    lastRpmTimeUs = (elapsedUs >= sampleTimeUs * 2) ? now : (lastRpmTimeUs + sampleTimeUs);
    lastLoopDt = dt;
    runControlTick(dt);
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
