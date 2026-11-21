#include <Arduino.h>
#include <driver/gpio.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "config.h"

enum ControlMode : int {
  MODE_STOP = 0,
  MODE_CALIBRATE = 1,
  MODE_OPEN_LOOP = 2,
  MODE_PID = 3,
  MODE_AUTOTEST = 4
};

struct StepStage {
  double targetRpm;
  uint32_t durationMs;
};

constexpr int AUTOTEST_STAGE_COUNT = 5;
const StepStage kDefaultAutoTest[AUTOTEST_STAGE_COUNT] = {
    {0.0, 2000},
    {80.0, 4000},
    {140.0, 4000},
    {80.0, 4000},
    {0.0, 2000},
};

struct MotorChannel {
  const char *label;
  int pinIn1;
  int pinIn2;
  int pwmCh1;
  int pwmCh2;
  int pinEncA;
  int pinEncB;

  bool activeInTest;
  double countsPerRev;
  int encoderDirectionSign;

  double setpointRpm;
  double kp;
  double ki;
  double kd;
  double kff;
  int deadzonePwm;

  double rpm;
  double rpmFilt;
  double prevRpmFilt;
  double pwmCommand;
  double openLoopPwm;
  double integral;
  double prevError;
  long encoderDelta;
  long lastEncoderCount;
  bool rpmValid;
  int oppositePolarityTicks;

  // Step-test metrics per motor
  double stagePrevTargetRpm;
  double stagePeakRpm;
  double stageMinRpm;
  uint32_t stageSettledTimeMs;
  bool stageCurrentlySettled;
  double stageSteadySumRpm;
  double stageSteadyAbsErrSum;
  int stageSteadySamples;
};

// --- Shared ISR state for Encoder A & Encoder B ---
volatile long encoderCountA = 0;
volatile int64_t lastEdgeTimeUsA = 0;
portMUX_TYPE encoderMuxA = portMUX_INITIALIZER_UNLOCKED;

volatile long encoderCountB = 0;
volatile int64_t lastEdgeTimeUsB = 0;
portMUX_TYPE encoderMuxB = portMUX_INITIALIZER_UNLOCKED;

// --- Dual Motor Channels (Motor A = Left, Motor B = Right) ---
const double kInitialOpenLoopPwm =
    static_cast<double>(MOTOR_RUN_DIRECTION >= 0 ? MOTOR_RUN_PWM : -MOTOR_RUN_PWM);

MotorChannel motorA = {
    "A",
    L298N_IN1_PIN,
    L298N_IN2_PIN,
    PWM_CHANNEL_IN1,
    PWM_CHANNEL_IN2,
    ENCODER_A_CHA_PIN,
    ENCODER_A_CHB_PIN,
    true,
    ENCODER_A_COUNTS_PER_REV,
    (ENCODER_A_DIRECTION_SIGN >= 0) ? 1 : -1,
    PID_SETPOINT_RPM,
    PID_KP,
    PID_KI,
    PID_KD,
    PID_KFF,
    MOTOR_DEADZONE_PWM,
    0.0,
    0.0,
    0.0,
    0.0,
    kInitialOpenLoopPwm,
    0.0,
    0.0,
    0,
    0,
    false,
    0,
    0.0,
    0.0,
    0.0,
    0,
    false,
    0.0,
    0.0,
    0};

MotorChannel motorB = {
    "B",
    L298N_IN3_PIN,
    L298N_IN4_PIN,
    PWM_CHANNEL_IN3,
    PWM_CHANNEL_IN4,
    ENCODER_B_CHA_PIN,
    ENCODER_B_CHB_PIN,
    true,
    ENCODER_B_COUNTS_PER_REV,
    (ENCODER_B_DIRECTION_SIGN >= 0) ? 1 : -1,
    PID_SETPOINT_RPM,
    PID_KP,
    PID_KI,
    PID_KD,
    PID_KFF,
    MOTOR_DEADZONE_PWM,
    0.0,
    0.0,
    0.0,
    0.0,
    kInitialOpenLoopPwm,
    0.0,
    0.0,
    0,
    0,
    false,
    0,
    0.0,
    0.0,
    0.0,
    0,
    false,
    0.0,
    0.0,
    0};

// --- Global control & timing state ---
ControlMode controlMode = MODE_CALIBRATE;
double encoderPpr = ENCODER_PPR;
double encoderGearRatio = ENCODER_GEAR_RATIO;
double lpfAlpha = RPM_LPF_ALPHA;
double lastPidDt = 0.0;
uint32_t lastRpmTimeUs = 0;
uint32_t lastTelemetryTimeUs = 0;
bool teleplotEnabled = (DEBUG_PLOT != 0);

StepStage activeAutoTest[AUTOTEST_STAGE_COUNT];
int autoTestStageIdx = 0;
uint32_t stageStartMs = 0;

char serialBuf[96];
size_t serialBufLen = 0;

const char *modeToString(ControlMode m) {
  switch (m) {
    case MODE_STOP:
      return "STOP";
    case MODE_CALIBRATE:
      return "CALIBRATE";
    case MODE_OPEN_LOOP:
      return "OPEN_LOOP";
    case MODE_PID:
      return "PID";
    case MODE_AUTOTEST:
      return "AUTOTEST";
    default:
      return "UNKNOWN";
  }
}

// --- Encoder ISR & atomic accessors ---
long readEncoderCountA() {
  portENTER_CRITICAL(&encoderMuxA);
  const long c = encoderCountA;
  portEXIT_CRITICAL(&encoderMuxA);
  return c;
}

long readEncoderCountB() {
  portENTER_CRITICAL(&encoderMuxB);
  const long c = encoderCountB;
  portEXIT_CRITICAL(&encoderMuxB);
  return c;
}

long readMotorEncoderCount(const MotorChannel &m) {
  return (m.label[0] == 'A') ? readEncoderCountA() : readEncoderCountB();
}

void zeroEncoders(bool zeroA = true, bool zeroB = true) {
  if (zeroA) {
    portENTER_CRITICAL(&encoderMuxA);
    encoderCountA = 0;
    portEXIT_CRITICAL(&encoderMuxA);
    motorA.lastEncoderCount = 0;
    motorA.encoderDelta = 0;
  }
  if (zeroB) {
    portENTER_CRITICAL(&encoderMuxB);
    encoderCountB = 0;
    portEXIT_CRITICAL(&encoderMuxB);
    motorB.lastEncoderCount = 0;
    motorB.encoderDelta = 0;
  }
}

void IRAM_ATTR onEncoderAChange() {
  const int64_t nowUs = esp_timer_get_time();
  if (ENCODER_GLITCH_FILTER_US > 0 &&
      (nowUs - lastEdgeTimeUsA) < static_cast<int64_t>(ENCODER_GLITCH_FILTER_US)) {
    return;
  }
  lastEdgeTimeUsA = nowUs;

  const int chA = gpio_get_level(static_cast<gpio_num_t>(ENCODER_A_CHA_PIN));
  const int chB = gpio_get_level(static_cast<gpio_num_t>(ENCODER_A_CHB_PIN));
  portENTER_CRITICAL_ISR(&encoderMuxA);
  encoderCountA += (chA == chB) ? 1 : -1;
  portEXIT_CRITICAL_ISR(&encoderMuxA);
}

void IRAM_ATTR onEncoderBChange() {
  const int64_t nowUs = esp_timer_get_time();
  if (ENCODER_GLITCH_FILTER_US > 0 &&
      (nowUs - lastEdgeTimeUsB) < static_cast<int64_t>(ENCODER_GLITCH_FILTER_US)) {
    return;
  }
  lastEdgeTimeUsB = nowUs;

  const int chA = gpio_get_level(static_cast<gpio_num_t>(ENCODER_B_CHA_PIN));
  const int chB = gpio_get_level(static_cast<gpio_num_t>(ENCODER_B_CHB_PIN));
  portENTER_CRITICAL_ISR(&encoderMuxB);
  encoderCountB += (chA == chB) ? 1 : -1;
  portEXIT_CRITICAL_ISR(&encoderMuxB);
}

// --- PWM Output Helpers ---
void initMotorPwm(const MotorChannel &m) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(m.pinIn1, PWM_FREQUENCY_HZ, PWM_RESOLUTION_BITS);
  ledcAttach(m.pinIn2, PWM_FREQUENCY_HZ, PWM_RESOLUTION_BITS);
  ledcWrite(m.pinIn1, 0);
  ledcWrite(m.pinIn2, 0);
#else
  ledcSetup(m.pwmCh1, PWM_FREQUENCY_HZ, PWM_RESOLUTION_BITS);
  ledcSetup(m.pwmCh2, PWM_FREQUENCY_HZ, PWM_RESOLUTION_BITS);
  ledcAttachPin(m.pinIn1, m.pwmCh1);
  ledcAttachPin(m.pinIn2, m.pwmCh2);
  ledcWrite(m.pwmCh1, 0);
  ledcWrite(m.pwmCh2, 0);
#endif
}

void writeMotorPwm(const MotorChannel &m, int duty1, int duty2) {
  duty1 = constrain(duty1, 0, PID_PWM_MAX);
  duty2 = constrain(duty2, 0, PID_PWM_MAX);
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(m.pinIn1, duty1);
  ledcWrite(m.pinIn2, duty2);
#else
  ledcWrite(m.pwmCh1, duty1);
  ledcWrite(m.pwmCh2, duty2);
#endif
}

void setMotorOutput(MotorChannel &m, double command) {
  if (!isfinite(command)) {
    command = 0.0;
  }
  command = constrain(command, static_cast<double>(PID_PWM_MIN),
                      static_cast<double>(PID_PWM_MAX));
  m.pwmCommand = command;
  const int pwm = static_cast<int>(lround(fabs(command)));

  // Only zero the inactive channel so the active PWM pin never glitches to 0.
  if (pwm == 0) {
    writeMotorPwm(m, 0, 0);
  } else if (command > 0.0) {
    writeMotorPwm(m, pwm, 0);
  } else {
    writeMotorPwm(m, 0, pwm);
  }
}

void resetMotorPidState(MotorChannel &m) {
  m.integral = 0.0;
  m.prevError = 0.0;
  m.prevRpmFilt = m.rpmFilt;
  m.oppositePolarityTicks = 0;
}

void resetAllPidAndStop(ControlMode nextMode = MODE_STOP) {
  resetMotorPidState(motorA);
  resetMotorPidState(motorB);
  setMotorOutput(motorA, 0.0);
  setMotorOutput(motorB, 0.0);
  controlMode = nextMode;
}

double applyDeadzone(const MotorChannel &m, double rawPwm, double targetRpm) {
  if (fabs(targetRpm) < 1.0 && fabs(rawPwm) < static_cast<double>(m.deadzonePwm)) {
    return 0.0;
  }
  if (m.deadzonePwm <= 0 || fabs(rawPwm) < 1.0) {
    return rawPwm;
  }
  if (rawPwm > 0.0 && rawPwm < static_cast<double>(m.deadzonePwm)) {
    return static_cast<double>(m.deadzonePwm);
  }
  if (rawPwm < 0.0 && rawPwm > -static_cast<double>(m.deadzonePwm)) {
    return -static_cast<double>(m.deadzonePwm);
  }
  return rawPwm;
}

void sampleMotorRpm(MotorChannel &m, long currentCount, double dt) {
  m.encoderDelta = currentCount - m.lastEncoderCount;
  m.lastEncoderCount = currentCount;

  if (isfinite(dt) && dt > 0.0 && m.countsPerRev > 0.0) {
    m.rpm = (static_cast<double>(m.encoderDelta) * m.encoderDirectionSign * 60.0) /
            (m.countsPerRev * dt);
    if (isfinite(m.rpm)) {
      m.rpmFilt = (1.0 - lpfAlpha) * m.rpmFilt + lpfAlpha * m.rpm;
      m.rpmValid = true;
    } else {
      m.rpm = 0.0;
      m.rpmFilt = 0.0;
      m.rpmValid = false;
    }
  } else {
    m.rpm = 0.0;
    m.rpmFilt = 0.0;
    m.rpmValid = false;
  }
}

bool runMotorPid(MotorChannel &m, double dt) {
  if (!m.activeInTest) {
    setMotorOutput(m, 0.0);
    return true;
  }
  if (!isfinite(m.rpm) || !isfinite(m.rpmFilt) || !isfinite(m.setpointRpm) ||
      !isfinite(m.pwmCommand) || !isfinite(m.integral) || !isfinite(m.prevError) ||
      !isfinite(dt) || dt <= 0.0 || m.countsPerRev <= 0.0) {
    resetMotorPidState(m);
    setMotorOutput(m, 0.0);
    return false;
  }

  // Clean stop when setpoint is 0 RPM and wheel has nearly stopped
  if (fabs(m.setpointRpm) < 0.5) {
    m.integral *= 0.7;
    if (fabs(m.rpmFilt) < 8.0) {
      resetMotorPidState(m);
      setMotorOutput(m, 0.0);
      return true;
    }
  }

  const double error = m.setpointRpm - m.rpmFilt;
  const double dMeasurement = (m.rpmFilt - m.prevRpmFilt) / dt;
  const double pTerm = m.kp * error;
  const double dTerm = -m.kd * dMeasurement;
  const double ffTerm = m.kff * m.setpointRpm;

  const double candidateIntegral = constrain(
      m.integral + m.ki * error * dt, -PID_INTEGRAL_LIMIT, PID_INTEGRAL_LIMIT);
  const double candidateTotal = ffTerm + pTerm + candidateIntegral + dTerm;
  const double candidateLimited =
      constrain(candidateTotal, static_cast<double>(PID_PWM_MIN),
                static_cast<double>(PID_PWM_MAX));

  if (candidateTotal == candidateLimited ||
      (candidateTotal > PID_PWM_MAX && error < 0.0) ||
      (candidateTotal < PID_PWM_MIN && error > 0.0)) {
    m.integral = candidateIntegral;
  }

  const double rawOutput = ffTerm + pTerm + m.integral + dTerm;
  const double withDeadzone = applyDeadzone(m, rawOutput, m.setpointRpm);
  const double limited =
      constrain(withDeadzone, static_cast<double>(PID_PWM_MIN),
                static_cast<double>(PID_PWM_MAX));

  if (!isfinite(error) || !isfinite(limited)) {
    resetMotorPidState(m);
    setMotorOutput(m, 0.0);
    return false;
  }

  m.prevError = error;
  m.prevRpmFilt = m.rpmFilt;
  setMotorOutput(m, limited);

  // Automatic feedback polarity fault guard per motor
  if ((limited >= 90.0 && m.rpmFilt < -20.0) ||
      (limited <= -90.0 && m.rpmFilt > 20.0)) {
    m.oppositePolarityTicks++;
    if (m.oppositePolarityTicks >= 10) {
      resetAllPidAndStop(MODE_STOP);
      Serial.printf(
          "# [FAULT Motor %s] Positive feedback detected (RPM sign opposite to PWM)!\n",
          m.label);
      Serial.printf(
          "# [FIX Motor %s]   Send 'dirflip%c' over Serial, then retry.\n",
          m.label, (m.label[0] == 'A') ? 'a' : 'b');
      return false;
    }
  } else {
    m.oppositePolarityTicks = 0;
  }

  return true;
}

void printStatus() {
  Serial.println("# ===================================================================");
  Serial.printf("# MODE: %s | LPF_ALPHA: %.2f | DT: %.4f s\n",
                modeToString(controlMode), lpfAlpha, lastPidDt);
  Serial.printf(
      "# MOTOR A [IN1=%d IN2=%d EncA=%d EncB=%d]: CPR=%.2f DIR=%+d VALID=%d\n"
      "#   Count=%ld Delta=%ld | RPM=%.2f Filt=%.2f | SP=%.1f PWM=%.0f OpenPWM=%.0f\n"
      "#   PID_A: kp=%.3f ki=%.3f kd=%.3f ff=%.3f dz=%d int=%.1f\n",
      motorA.pinIn1, motorA.pinIn2, motorA.pinEncA, motorA.pinEncB,
      motorA.countsPerRev, motorA.encoderDirectionSign, motorA.rpmValid ? 1 : 0,
      readEncoderCountA(), motorA.encoderDelta, motorA.rpm, motorA.rpmFilt,
      motorA.setpointRpm, motorA.pwmCommand, motorA.openLoopPwm, motorA.kp,
      motorA.ki, motorA.kd, motorA.kff, motorA.deadzonePwm, motorA.integral);
  Serial.printf(
      "# MOTOR B [IN3=%d IN4=%d EncA=%d EncB=%d]: CPR=%.2f DIR=%+d VALID=%d\n"
      "#   Count=%ld Delta=%ld | RPM=%.2f Filt=%.2f | SP=%.1f PWM=%.0f OpenPWM=%.0f\n"
      "#   PID_B: kp=%.3f ki=%.3f kd=%.3f ff=%.3f dz=%d int=%.1f\n",
      motorB.pinIn1, motorB.pinIn2, motorB.pinEncA, motorB.pinEncB,
      motorB.countsPerRev, motorB.encoderDirectionSign, motorB.rpmValid ? 1 : 0,
      readEncoderCountB(), motorB.encoderDelta, motorB.rpm, motorB.rpmFilt,
      motorB.setpointRpm, motorB.pwmCommand, motorB.openLoopPwm, motorB.kp,
      motorB.ki, motorB.kd, motorB.kff, motorB.deadzonePwm, motorB.integral);
  Serial.println("# ===================================================================");
}

void printHelp() {
  Serial.println("# ---------------- DUAL JGB37-545 SERIAL COMMANDS ----------------");
  Serial.println("# status / help / stop : Show status, command list, or stop both");
  Serial.println("# zero                 : Zero BOTH encoders & stop motors for cal");
  Serial.println("# caldone=N            : Calibrate CPR & sign after N hand turns");
  Serial.println("# caldonea=N / caldoneb=N : Calibrate only Motor A or Motor B");
  Serial.println("# cpr=X / cpra=X / cprb=X : Set CPR for both, Motor A, or Motor B");
  Serial.println("# dirflip / dirflipa / dirflipb : Flip encoder direction sign");
  Serial.println("# pwm=X / pwma=X / pwmb=X : Open-loop PWM (-255..255) both/A/B");
  Serial.println("# pid / sp=X / spa=X / spb=X : Closed-loop PID RPM both/A/B");
  Serial.println("# kp=X ki=X kd=X ff=X dz=X alpha=X : Tune PID for both motors");
  Serial.println("# (or suffix a/b: kpa=X kpb=X kia=X kib=X ffa=X ffb=X dza=X dzb=X)");
  Serial.println("# autotest / autotesta / autotestb : 5-stage PID step test");
  Serial.println("# step=X               : Custom step test around X RPM on both");
  Serial.println("# plot=1 / plot=0      : Enable/disable 20 Hz Teleplot stream");
  Serial.println("# ----------------------------------------------------------------");
}

void initMotorStageMetrics(MotorChannel &m, double target) {
  m.stagePrevTargetRpm = m.rpmFilt;
  if (m.activeInTest) {
    m.setpointRpm = target;
  } else {
    m.setpointRpm = 0.0;
  }
  m.stagePeakRpm = m.rpmFilt;
  m.stageMinRpm = m.rpmFilt;
  m.stageSettledTimeMs = 0;
  m.stageCurrentlySettled = false;
  m.stageSteadySumRpm = 0.0;
  m.stageSteadyAbsErrSum = 0.0;
  m.stageSteadySamples = 0;
}

void beginAutoTestStage(int idx) {
  autoTestStageIdx = idx;
  stageStartMs = millis();
  const double target = activeAutoTest[idx].targetRpm;
  initMotorStageMetrics(motorA, target);
  initMotorStageMetrics(motorB, target);

  Serial.printf("# [AUTOTEST] Stage %d/%d -> target=%.1f RPM for %lu ms (A=%d, B=%d)\n",
                idx + 1, AUTOTEST_STAGE_COUNT, target,
                static_cast<unsigned long>(activeAutoTest[idx].durationMs),
                motorA.activeInTest ? 1 : 0, motorB.activeInTest ? 1 : 0);
}

void reportMotorStage(const MotorChannel &m, uint32_t durationMs) {
  if (!m.activeInTest) {
    return;
  }
  const double target = m.setpointRpm;
  const double stepSize = target - m.stagePrevTargetRpm;
  const double steadyMeanRpm =
      (m.stageSteadySamples > 0) ? (m.stageSteadySumRpm / m.stageSteadySamples)
                                 : m.rpmFilt;
  const double steadyAbsErr =
      (m.stageSteadySamples > 0)
          ? (m.stageSteadyAbsErrSum / m.stageSteadySamples)
          : fabs(target - m.rpmFilt);

  double overshootPct = 0.0;
  if (stepSize > 5.0 && m.stagePeakRpm > target) {
    overshootPct = ((m.stagePeakRpm - target) / stepSize) * 100.0;
  } else if (stepSize < -5.0 && m.stageMinRpm < target) {
    overshootPct = ((target - m.stageMinRpm) / fabs(stepSize)) * 100.0;
  }

  const bool passOvershoot = overshootPct <= 15.0;
  const bool passSteady = (fabs(target) < 1.0) ? (fabs(steadyMeanRpm) < 3.0)
                                               : (steadyAbsErr <= 6.0);
  const bool passSettling =
      m.stageCurrentlySettled && (m.stageSettledTimeMs <= 1500);

  Serial.printf(
      "# [STEP REPORT %s] Stage %d (%.0f -> %.0f RPM): mean=%.1f RPM | "
      "ss_err=%.2f RPM | overshoot=%.1f%% | settle=%lu ms | %s\n",
      m.label, autoTestStageIdx + 1, m.stagePrevTargetRpm, target,
      steadyMeanRpm, steadyAbsErr, overshootPct,
      static_cast<unsigned long>(m.stageCurrentlySettled ? m.stageSettledTimeMs
                                                         : durationMs),
      (passOvershoot && passSteady && passSettling) ? "PASS" : "CHECK_TUNING");
}

void updateMotorStageMetrics(MotorChannel &m, uint32_t elapsedMs,
                             uint32_t durationMs) {
  if (!m.activeInTest) {
    return;
  }
  const double target = m.setpointRpm;
  if (m.rpmFilt > m.stagePeakRpm) {
    m.stagePeakRpm = m.rpmFilt;
  }
  if (m.rpmFilt < m.stageMinRpm) {
    m.stageMinRpm = m.rpmFilt;
  }

  const double band = fmax(5.0, fabs(target) * 0.05);
  if (fabs(target - m.rpmFilt) <= band) {
    if (!m.stageCurrentlySettled) {
      m.stageCurrentlySettled = true;
      m.stageSettledTimeMs = elapsedMs;
    }
  } else {
    m.stageCurrentlySettled = false;
  }

  if (elapsedMs >= (durationMs * 65) / 100) {
    m.stageSteadySumRpm += m.rpmFilt;
    m.stageSteadyAbsErrSum += fabs(target - m.rpmFilt);
    m.stageSteadySamples++;
  }
}

void startAutoTest(bool testA, bool testB, double customStepRpm = -1.0) {
  if ((testA && motorA.countsPerRev <= 0.0) ||
      (testB && motorB.countsPerRev <= 0.0)) {
    Serial.println("# [ERR] Cannot run autotest while CPR <= 0. Calibrate CPR first!");
    return;
  }
  for (int i = 0; i < AUTOTEST_STAGE_COUNT; ++i) {
    activeAutoTest[i] = kDefaultAutoTest[i];
  }
  if (customStepRpm > 0.0) {
    activeAutoTest[0] = {0.0, 1500};
    activeAutoTest[1] = {customStepRpm, 4000};
    activeAutoTest[2] = {customStepRpm * 0.6, 3500};
    activeAutoTest[3] = {customStepRpm, 3500};
    activeAutoTest[4] = {0.0, 2000};
  }
  motorA.activeInTest = testA;
  motorB.activeInTest = testB;
  resetMotorPidState(motorA);
  resetMotorPidState(motorB);
  controlMode = MODE_AUTOTEST;
  Serial.printf("# [AUTOTEST] Starting 5-stage step test (MotorA=%s, MotorB=%s)...\n",
                testA ? "ON" : "OFF", testB ? "ON" : "OFF");
  beginAutoTestStage(0);
}

void updateAutoTest() {
  if (controlMode != MODE_AUTOTEST) {
    return;
  }
  const uint32_t elapsedMs = millis() - stageStartMs;
  const uint32_t durationMs = activeAutoTest[autoTestStageIdx].durationMs;

  updateMotorStageMetrics(motorA, elapsedMs, durationMs);
  updateMotorStageMetrics(motorB, elapsedMs, durationMs);

  if (elapsedMs >= durationMs) {
    reportMotorStage(motorA, durationMs);
    reportMotorStage(motorB, durationMs);
    if (autoTestStageIdx + 1 < AUTOTEST_STAGE_COUNT) {
      beginAutoTestStage(autoTestStageIdx + 1);
    } else {
      Serial.println("# [AUTOTEST] Completed all stages. Both motors stopped.");
      motorA.activeInTest = true;
      motorB.activeInTest = true;
      resetAllPidAndStop(MODE_STOP);
    }
  }
}

void calibrateMotorFromCounts(MotorChannel &m, long totalCounts, double turns) {
  if (labs(totalCounts) < 4) {
    Serial.printf(
        "# [CAL WARN Motor %s] Count change < 4 (%ld). Skipped (check Enc%s GPIO%d/GPIO%d if turned).\n",
        m.label, totalCounts, m.label, m.pinEncA, m.pinEncB);
    return;
  }
  m.countsPerRev = static_cast<double>(labs(totalCounts)) / turns;
  m.encoderDirectionSign = (totalCounts >= 0) ? 1 : -1;
  Serial.printf(
      "# [CAL DONE Motor %s] Turns=%.2f | RawCounts=%ld -> CPR_%s = %.2f | DIR_%s = %+d\n"
      "#   Save in src/config.h: constexpr double ENCODER_%s_CPR_OVERRIDE = %.2f; "
      "constexpr int ENCODER_%s_DIRECTION_SIGN = %d;\n",
      m.label, turns, totalCounts, m.label, m.countsPerRev, m.label,
      m.encoderDirectionSign, m.label, m.countsPerRev, m.label,
      m.encoderDirectionSign);
}

void handleCommandLine(String line) {
  line.trim();
  if (line.length() == 0) {
    return;
  }

  const int sep = line.indexOf('=');
  String name = (sep > 0) ? line.substring(0, sep) : line;
  String valStr = (sep > 0) ? line.substring(sep + 1) : "";
  name.trim();
  name.toLowerCase();
  valStr.trim();

  if (sep < 0) {
    if (name == "help" || name == "?") {
      printHelp();
    } else if (name == "status") {
      printStatus();
    } else if (name == "stop") {
      motorA.activeInTest = true;
      motorB.activeInTest = true;
      resetAllPidAndStop(MODE_STOP);
      Serial.println("# [OK] Both motors stopped (MODE_STOP).");
    } else if (name == "zero" || name == "cal" || name == "calstart") {
      resetAllPidAndStop(MODE_CALIBRATE);
      zeroEncoders(true, true);
      Serial.println(
          "# [CAL] Both encoders zeroed & motors stopped. Turn wheel A and/or B "
          "forward N full turns, then send 'caldone=N' (or caldonea=N / caldoneb=N).");
    } else if (name == "dirflip") {
      motorA.encoderDirectionSign = -motorA.encoderDirectionSign;
      motorB.encoderDirectionSign = -motorB.encoderDirectionSign;
      Serial.printf("# [OK] Flipped DIR_A=%+d, DIR_B=%+d\n",
                    motorA.encoderDirectionSign, motorB.encoderDirectionSign);
    } else if (name == "dirflipa") {
      motorA.encoderDirectionSign = -motorA.encoderDirectionSign;
      Serial.printf("# [OK] Flipped DIR_A -> %+d\n", motorA.encoderDirectionSign);
    } else if (name == "dirflipb") {
      motorB.encoderDirectionSign = -motorB.encoderDirectionSign;
      Serial.printf("# [OK] Flipped DIR_B -> %+d\n", motorB.encoderDirectionSign);
    } else if (name == "pid") {
      if (motorA.countsPerRev <= 0.0 || motorB.countsPerRev <= 0.0) {
        Serial.println("# [ERR] Set CPR > 0 on both motors before enabling PID.");
      } else {
        motorA.activeInTest = true;
        motorB.activeInTest = true;
        resetMotorPidState(motorA);
        resetMotorPidState(motorB);
        controlMode = MODE_PID;
        Serial.printf("# [OK] MODE_PID enabled (spA=%.1f, spB=%.1f RPM)\n",
                      motorA.setpointRpm, motorB.setpointRpm);
      }
    } else if (name == "autotest") {
      startAutoTest(true, true);
    } else if (name == "autotesta") {
      startAutoTest(true, false);
    } else if (name == "autotestb") {
      startAutoTest(false, true);
    } else {
      Serial.printf("# [WARN] Unknown command '%s'. Type 'help' for list.\n",
                    line.c_str());
    }
    return;
  }

  if (name == "mode") {
    valStr.toLowerCase();
    if (valStr == "stop") {
      resetAllPidAndStop(MODE_STOP);
      Serial.println("# [OK] MODE_STOP");
    } else if (valStr == "cal") {
      resetAllPidAndStop(MODE_CALIBRATE);
      Serial.println("# [OK] MODE_CALIBRATE");
    } else if (valStr == "pwm" || valStr == "open") {
      resetMotorPidState(motorA);
      resetMotorPidState(motorB);
      controlMode = MODE_OPEN_LOOP;
      setMotorOutput(motorA, motorA.openLoopPwm);
      setMotorOutput(motorB, motorB.openLoopPwm);
      Serial.printf("# [OK] MODE_OPEN_LOOP (pwmA=%.0f, pwmB=%.0f)\n",
                    motorA.openLoopPwm, motorB.openLoopPwm);
    } else if (valStr == "pid") {
      motorA.activeInTest = true;
      motorB.activeInTest = true;
      resetMotorPidState(motorA);
      resetMotorPidState(motorB);
      controlMode = MODE_PID;
      Serial.printf("# [OK] MODE_PID (spA=%.1f, spB=%.1f RPM)\n",
                    motorA.setpointRpm, motorB.setpointRpm);
    }
    return;
  }

  char *end = nullptr;
  const double value = strtod(valStr.c_str(), &end);
  if (end == valStr.c_str() || *end != '\0' || !isfinite(value)) {
    Serial.printf("# [ERR] Invalid numeric value in '%s'\n", line.c_str());
    return;
  }

  // PID Gains (both or per-motor suffix a/b)
  if (name == "kp" && value >= 0.0) {
    motorA.kp = motorB.kp = value;
    Serial.printf("# [OK] kp (A&B) = %.4f\n", value);
  } else if (name == "kpa" && value >= 0.0) {
    motorA.kp = value;
    Serial.printf("# [OK] kpA = %.4f\n", value);
  } else if (name == "kpb" && value >= 0.0) {
    motorB.kp = value;
    Serial.printf("# [OK] kpB = %.4f\n", value);
  } else if (name == "ki" && value >= 0.0) {
    motorA.ki = motorB.ki = value;
    Serial.printf("# [OK] ki (A&B) = %.4f\n", value);
  } else if (name == "kia" && value >= 0.0) {
    motorA.ki = value;
    Serial.printf("# [OK] kiA = %.4f\n", value);
  } else if (name == "kib" && value >= 0.0) {
    motorB.ki = value;
    Serial.printf("# [OK] kiB = %.4f\n", value);
  } else if (name == "kd" && value >= 0.0) {
    motorA.kd = motorB.kd = value;
    Serial.printf("# [OK] kd (A&B) = %.4f\n", value);
  } else if (name == "kda" && value >= 0.0) {
    motorA.kd = value;
    Serial.printf("# [OK] kdA = %.4f\n", value);
  } else if (name == "kdb" && value >= 0.0) {
    motorB.kd = value;
    Serial.printf("# [OK] kdB = %.4f\n", value);
  } else if (name == "ff" || name == "kff") {
    motorA.kff = motorB.kff = fmax(0.0, value);
    Serial.printf("# [OK] kff (A&B) = %.4f\n", motorA.kff);
  } else if (name == "ffa") {
    motorA.kff = fmax(0.0, value);
    Serial.printf("# [OK] kffA = %.4f\n", motorA.kff);
  } else if (name == "ffb") {
    motorB.kff = fmax(0.0, value);
    Serial.printf("# [OK] kffB = %.4f\n", motorB.kff);
  } else if (name == "dz") {
    motorA.deadzonePwm = motorB.deadzonePwm =
        constrain(static_cast<int>(lround(value)), 0, 120);
    Serial.printf("# [OK] deadzonePwm (A&B) = %d\n", motorA.deadzonePwm);
  } else if (name == "dza") {
    motorA.deadzonePwm = constrain(static_cast<int>(lround(value)), 0, 120);
    Serial.printf("# [OK] deadzonePwmA = %d\n", motorA.deadzonePwm);
  } else if (name == "dzb") {
    motorB.deadzonePwm = constrain(static_cast<int>(lround(value)), 0, 120);
    Serial.printf("# [OK] deadzonePwmB = %d\n", motorB.deadzonePwm);
  } else if (name == "alpha") {
    lpfAlpha = constrain(value, 0.05, 1.0);
    Serial.printf("# [OK] lpfAlpha = %.2f\n", lpfAlpha);
  } else if (name == "sp") {
    motorA.setpointRpm = motorB.setpointRpm = value;
    motorA.activeInTest = motorB.activeInTest = true;
    if (controlMode != MODE_PID) {
      resetMotorPidState(motorA);
      resetMotorPidState(motorB);
      controlMode = MODE_PID;
    }
    Serial.printf("# [OK] setpointRpm (A&B) = %.2f RPM (MODE=PID)\n", value);
  } else if (name == "spa") {
    motorA.setpointRpm = value;
    motorA.activeInTest = true;
    if (controlMode != MODE_PID) {
      resetMotorPidState(motorA);
      controlMode = MODE_PID;
    }
    Serial.printf("# [OK] setpointRpmA = %.2f RPM (spB=%.2f)\n",
                  motorA.setpointRpm, motorB.setpointRpm);
  } else if (name == "spb") {
    motorB.setpointRpm = value;
    motorB.activeInTest = true;
    if (controlMode != MODE_PID) {
      resetMotorPidState(motorB);
      controlMode = MODE_PID;
    }
    Serial.printf("# [OK] setpointRpmB = %.2f RPM (spA=%.2f)\n",
                  motorB.setpointRpm, motorA.setpointRpm);
  } else if (name == "pwm") {
    const double p = constrain(value, static_cast<double>(PID_PWM_MIN),
                               static_cast<double>(PID_PWM_MAX));
    motorA.openLoopPwm = motorB.openLoopPwm = p;
    resetMotorPidState(motorA);
    resetMotorPidState(motorB);
    controlMode = MODE_OPEN_LOOP;
    setMotorOutput(motorA, p);
    setMotorOutput(motorB, p);
    Serial.printf("# [OK] MODE_OPEN_LOOP pwm (A&B) = %.0f\n", p);
  } else if (name == "pwma") {
    motorA.openLoopPwm = constrain(value, static_cast<double>(PID_PWM_MIN),
                                   static_cast<double>(PID_PWM_MAX));
    if (controlMode != MODE_OPEN_LOOP) {
      motorB.openLoopPwm = 0.0;
      setMotorOutput(motorB, 0.0);
      controlMode = MODE_OPEN_LOOP;
    }
    setMotorOutput(motorA, motorA.openLoopPwm);
    Serial.printf("# [OK] MODE_OPEN_LOOP pwmA = %.0f (pwmB = %.0f)\n",
                  motorA.openLoopPwm, motorB.openLoopPwm);
  } else if (name == "pwmb") {
    motorB.openLoopPwm = constrain(value, static_cast<double>(PID_PWM_MIN),
                                   static_cast<double>(PID_PWM_MAX));
    if (controlMode != MODE_OPEN_LOOP) {
      motorA.openLoopPwm = 0.0;
      setMotorOutput(motorA, 0.0);
      controlMode = MODE_OPEN_LOOP;
    }
    setMotorOutput(motorB, motorB.openLoopPwm);
    Serial.printf("# [OK] MODE_OPEN_LOOP pwmB = %.0f (pwmA = %.0f)\n",
                  motorB.openLoopPwm, motorA.openLoopPwm);
  } else if (name == "cpr" && value > 0.0) {
    motorA.countsPerRev = motorB.countsPerRev = value;
    Serial.printf("# [OK] CPR (A&B) = %.2f\n", value);
  } else if (name == "cpra" && value > 0.0) {
    motorA.countsPerRev = value;
    Serial.printf("# [OK] CPR_A = %.2f\n", value);
  } else if (name == "cprb" && value > 0.0) {
    motorB.countsPerRev = value;
    Serial.printf("# [OK] CPR_B = %.2f\n", value);
  } else if (name == "ppr" && value > 0.0) {
    encoderPpr = value;
    if (encoderGearRatio > 0.0) {
      motorA.countsPerRev = motorB.countsPerRev =
          encoderPpr * ENCODER_DECODE_FACTOR * encoderGearRatio;
    }
    Serial.printf("# [OK] encoderPpr = %.2f (CPR A&B = %.2f)\n", encoderPpr,
                  motorA.countsPerRev);
  } else if (name == "gear" && value > 0.0) {
    encoderGearRatio = value;
    if (encoderPpr > 0.0) {
      motorA.countsPerRev = motorB.countsPerRev =
          encoderPpr * ENCODER_DECODE_FACTOR * encoderGearRatio;
    }
    Serial.printf("# [OK] encoderGearRatio = %.2f (CPR A&B = %.2f)\n",
                  encoderGearRatio, motorA.countsPerRev);
  } else if (name == "dir") {
    motorA.encoderDirectionSign = motorB.encoderDirectionSign =
        (value >= 0.0) ? 1 : -1;
    Serial.printf("# [OK] DIR (A&B) = %+d\n", motorA.encoderDirectionSign);
  } else if (name == "dira") {
    motorA.encoderDirectionSign = (value >= 0.0) ? 1 : -1;
    Serial.printf("# [OK] DIR_A = %+d\n", motorA.encoderDirectionSign);
  } else if (name == "dirb") {
    motorB.encoderDirectionSign = (value >= 0.0) ? 1 : -1;
    Serial.printf("# [OK] DIR_B = %+d\n", motorB.encoderDirectionSign);
  } else if (name == "caldone" && value > 0.0) {
    calibrateMotorFromCounts(motorA, readEncoderCountA(), value);
    calibrateMotorFromCounts(motorB, readEncoderCountB(), value);
  } else if (name == "caldonea" && value > 0.0) {
    calibrateMotorFromCounts(motorA, readEncoderCountA(), value);
  } else if (name == "caldoneb" && value > 0.0) {
    calibrateMotorFromCounts(motorB, readEncoderCountB(), value);
  } else if (name == "step" && value > 0.0) {
    startAutoTest(true, true, value);
  } else if (name == "plot") {
    teleplotEnabled = (value != 0.0);
    Serial.printf("# [OK] Teleplot streaming = %s\n",
                  teleplotEnabled ? "ON" : "OFF");
  } else {
    Serial.printf("# [WARN] Unhandled parameter '%s'\n", line.c_str());
  }
}

void pollSerialInput() {
  while (Serial.available() > 0) {
    const char c = static_cast<char>(Serial.read());
    if (c == '\n' || c == '\r') {
      if (serialBufLen > 0) {
        serialBuf[serialBufLen] = '\0';
        handleCommandLine(String(serialBuf));
        serialBufLen = 0;
      }
    } else if (serialBufLen + 1 < sizeof(serialBuf)) {
      serialBuf[serialBufLen++] = c;
    }
  }
}

void checkOpenLoopPolarity(MotorChannel &m) {
  if (m.rpmValid && ((m.openLoopPwm >= 80.0 && m.rpmFilt < -15.0) ||
                     (m.openLoopPwm <= -80.0 && m.rpmFilt > 15.0))) {
    m.oppositePolarityTicks++;
    if (m.oppositePolarityTicks == 15) {
      Serial.printf(
          "# [WARN Motor %s] Open-loop RPM is opposite to PWM! Send 'dirflip%c' "
          "before enabling PID.\n",
          m.label, (m.label[0] == 'A') ? 'a' : 'b');
    }
  } else {
    m.oppositePolarityTicks = 0;
  }
}

void setup() {
  Serial.begin(115200);

  pinMode(ENCODER_A_CHA_PIN, INPUT_PULLUP);
  pinMode(ENCODER_A_CHB_PIN, INPUT_PULLUP);
  pinMode(ENCODER_B_CHA_PIN, INPUT_PULLUP);
  pinMode(ENCODER_B_CHB_PIN, INPUT_PULLUP);

  initMotorPwm(motorA);
  initMotorPwm(motorB);

  attachInterrupt(digitalPinToInterrupt(ENCODER_A_CHA_PIN), onEncoderAChange, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENCODER_B_CHA_PIN), onEncoderBChange, CHANGE);

  const uint32_t now = micros();
  lastRpmTimeUs = now;
  lastTelemetryTimeUs = now;
  motorA.lastEncoderCount = readEncoderCountA();
  motorB.lastEncoderCount = readEncoderCountB();

  if (motorA.countsPerRev <= 0.0 || motorB.countsPerRev <= 0.0) {
    controlMode = MODE_CALIBRATE;
    setMotorOutput(motorA, 0.0);
    setMotorOutput(motorB, 0.0);
  } else if (PID_CONTROL_ENABLED) {
    controlMode = MODE_PID;
    setMotorOutput(motorA, 0.0);
    setMotorOutput(motorB, 0.0);
  } else {
    // Boot safely stopped in CALIBRATE mode so user can test Motor A / B on command
    controlMode = MODE_CALIBRATE;
    setMotorOutput(motorA, 0.0);
    setMotorOutput(motorB, 0.0);
  }

  delay(200);
  printHelp();
  printStatus();
}

void loop() {
  static TickType_t lastWakeTime = xTaskGetTickCount();
  pollSerialInput();
  const uint32_t now = micros();

  if (static_cast<uint32_t>(now - lastRpmTimeUs) >= RPM_SAMPLE_TIME_US) {
    const uint32_t elapsedUs = now - lastRpmTimeUs;
    const double dt = static_cast<double>(elapsedUs) / 1000000.0;

    sampleMotorRpm(motorA, readEncoderCountA(), dt);
    sampleMotorRpm(motorB, readEncoderCountB(), dt);

    lastRpmTimeUs = now;
    lastPidDt = dt;

    if (controlMode == MODE_PID || controlMode == MODE_AUTOTEST) {
      updateAutoTest();
      if (controlMode == MODE_PID || controlMode == MODE_AUTOTEST) {
        runMotorPid(motorA, dt);
        runMotorPid(motorB, dt);
      }
    } else if (controlMode == MODE_OPEN_LOOP) {
      setMotorOutput(motorA, motorA.openLoopPwm);
      setMotorOutput(motorB, motorB.openLoopPwm);
      checkOpenLoopPolarity(motorA);
      checkOpenLoopPolarity(motorB);
    } else {
      setMotorOutput(motorA, 0.0);
      setMotorOutput(motorB, 0.0);
    }
  }

  if (teleplotEnabled &&
      static_cast<uint32_t>(now - lastTelemetryTimeUs) >= TELEMETRY_INTERVAL_US) {
    lastTelemetryTimeUs = now;
    const bool pidActive =
        (controlMode == MODE_PID || controlMode == MODE_AUTOTEST);
    const double spA = (pidActive && motorA.activeInTest) ? motorA.setpointRpm : 0.0;
    const double spB = (pidActive && motorB.activeInTest) ? motorB.setpointRpm : 0.0;

    Serial.printf(
        ">sp_a:%.2f\n>rpm_a:%.2f\n>rpm_filt_a:%.2f\n>pwm_a:%.0f\n>enc_a:%ld\n"
        ">sp_b:%.2f\n>rpm_b:%.2f\n>rpm_filt_b:%.2f\n>pwm_b:%.0f\n>enc_b:%ld\n"
        ">mode:%d\n",
        spA, motorA.rpm, motorA.rpmFilt, motorA.pwmCommand, readEncoderCountA(),
        spB, motorB.rpm, motorB.rpmFilt, motorB.pwmCommand, readEncoderCountB(),
        static_cast<int>(controlMode));
  }

  vTaskDelayUntil(&lastWakeTime, pdMS_TO_TICKS(1));
}
