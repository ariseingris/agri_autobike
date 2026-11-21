#include <Arduino.h>
#include <driver/gpio.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "config.h"

// Mirror output & input on BOTH ESP32-S3 USB-C ports (Native USB CDC + UART0)
#if defined(ARDUINO_USB_MODE) && ARDUINO_USB_MODE && \
    defined(ARDUINO_USB_CDC_ON_BOOT) && ARDUINO_USB_CDC_ON_BOOT
#define DUAL_USB_UART_SERIAL 1
#else
#define DUAL_USB_UART_SERIAL 0
#endif

void dualPrintln(const char *msg) {
  Serial.println(msg);
#if DUAL_USB_UART_SERIAL
  Serial0.println(msg);
#endif
}

void dualPrintf(const char *fmt, ...) {
  char buf[320];
  va_list args;
  va_start(args, fmt);
  vsnprintf(buf, sizeof(buf), fmt, args);
  va_end(args);
  Serial.print(buf);
#if DUAL_USB_UART_SERIAL
  Serial0.print(buf);
#endif
}

enum ControlMode : int {
  MODE_STOP = 0,
  MODE_CALIBRATE = 1,
  MODE_OPEN_LOOP = 2,
  MODE_PID = 3,
  MODE_AUTOTEST = 4,
  MODE_SELF_TEST = 5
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

struct SelfTestStep {
  const char *name;
  int pwmCh1;
  int pwmCh2;
  uint32_t durationMs;
};

constexpr int SELFTEST_STEP_COUNT = 10;
const SelfTestStep kSelfTestSeq[SELFTEST_STEP_COUNT] = {
    {"1/10 CH1_FWD (OUT1/2: GPIO1=PWM, GPIO2=0)", SELF_TEST_PWM, 0, 2500},
    {"2/10 STOP", 0, 0, 1200},
    {"3/10 CH1_REV (OUT1/2: GPIO1=0, GPIO2=PWM)", -SELF_TEST_PWM, 0, 2500},
    {"4/10 STOP", 0, 0, 1200},
    {"5/10 CH2_FWD (OUT3/4: GPIO42=PWM, GPIO41=0)", 0, SELF_TEST_PWM, 2500},
    {"6/10 STOP", 0, 0, 1200},
    {"7/10 CH2_REV (OUT3/4: GPIO42=0, GPIO41=PWM)", 0, -SELF_TEST_PWM, 2500},
    {"8/10 STOP", 0, 0, 1200},
    {"9/10 BOTH_FWD (CH1 & CH2 Forward)", SELF_TEST_PWM, SELF_TEST_PWM, 3000},
    {"10/10 SUMMARY & PAUSE", 0, 0, 2000},
};

struct MotorChannel {
  const char *label;
  int pinIn1;
  int pinIn2;
  int pinEn;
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
  int lastDutyIn1;
  int lastDutyIn2;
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

// --- Shared ISR state for Encoder A (GPIO 4/5) & Encoder B (GPIO 6/7) ---
volatile long encoderCountA = 0;
volatile unsigned long edgesA_ChA = 0;
volatile unsigned long edgesA_ChB = 0;
volatile int64_t lastEdgeTimeUsA = 0;
portMUX_TYPE encoderMuxA = portMUX_INITIALIZER_UNLOCKED;

volatile long encoderCountB = 0;
volatile unsigned long edgesB_ChA = 0;
volatile unsigned long edgesB_ChB = 0;
volatile int64_t lastEdgeTimeUsB = 0;
portMUX_TYPE encoderMuxB = portMUX_INITIALIZER_UNLOCKED;

const double kInitialOpenLoopPwm =
    static_cast<double>(MOTOR_RUN_DIRECTION >= 0 ? MOTOR_RUN_PWM : -MOTOR_RUN_PWM);

MotorChannel motorA = {
    "A",
    L298N_IN1_PIN,
    L298N_IN2_PIN,
    L298N_ENA_PIN,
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
    0,
    0,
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
    L298N_ENB_PIN,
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
    0,
    0,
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
ControlMode controlMode = MODE_SELF_TEST;
double encoderPpr = ENCODER_PPR;
double encoderGearRatio = ENCODER_GEAR_RATIO;
double lpfAlpha = RPM_LPF_ALPHA;
double lastPidDt = 0.0;
uint32_t lastRpmTimeUs = 0;
uint32_t lastTelemetryTimeUs = 0;
uint32_t lastHeartbeatMs = 0;
bool teleplotEnabled = (DEBUG_PLOT != 0);
bool heartbeatEnabled = true;

// --- Self-test state & diagnostics ---
int selfTestStepIdx = 0;
uint32_t selfTestStepStartMs = 0;
long selfTestStepStartEncA = 0;
long selfTestStepStartEncB = 0;
long ch1FwdDeltaEncA = 0, ch1FwdDeltaEncB = 0;
long ch1RevDeltaEncA = 0, ch1RevDeltaEncB = 0;
long ch2FwdDeltaEncA = 0, ch2FwdDeltaEncB = 0;
long ch2RevDeltaEncA = 0, ch2RevDeltaEncB = 0;

// --- Automated PID step-test state ---
StepStage activeAutoTest[AUTOTEST_STAGE_COUNT];
int autoTestStageIdx = 0;
uint32_t stageStartMs = 0;

char serialBufUsb[96];
size_t serialBufUsbLen = 0;
char serialBufUart[96];
size_t serialBufUartLen = 0;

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
    case MODE_SELF_TEST:
      return "SELF_TEST";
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

void zeroEncoders(bool zeroA = true, bool zeroB = true) {
  if (zeroA) {
    portENTER_CRITICAL(&encoderMuxA);
    encoderCountA = 0;
    edgesA_ChA = 0;
    edgesA_ChB = 0;
    portEXIT_CRITICAL(&encoderMuxA);
    motorA.lastEncoderCount = 0;
    motorA.encoderDelta = 0;
  }
  if (zeroB) {
    portENTER_CRITICAL(&encoderMuxB);
    encoderCountB = 0;
    edgesB_ChA = 0;
    edgesB_ChB = 0;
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
  edgesA_ChA++;
  portEXIT_CRITICAL_ISR(&encoderMuxA);
}

void IRAM_ATTR onEncoderAChBEdge() {
  portENTER_CRITICAL_ISR(&encoderMuxA);
  edgesA_ChB++;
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
  edgesB_ChA++;
  portEXIT_CRITICAL_ISR(&encoderMuxB);
}

void IRAM_ATTR onEncoderBChBEdge() {
  portENTER_CRITICAL_ISR(&encoderMuxB);
  edgesB_ChB++;
  portEXIT_CRITICAL_ISR(&encoderMuxB);
}

// --- PWM Output Helpers ---
void initMotorPwm(MotorChannel &m) {
  if (m.pinEn >= 0) {
    pinMode(m.pinEn, OUTPUT);
    digitalWrite(m.pinEn, HIGH);
  }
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
  m.lastDutyIn1 = 0;
  m.lastDutyIn2 = 0;
}

void writeMotorPwm(MotorChannel &m, int duty1, int duty2) {
  duty1 = constrain(duty1, 0, PID_PWM_MAX);
  duty2 = constrain(duty2, 0, PID_PWM_MAX);
  if (m.pinEn >= 0) {
    digitalWrite(m.pinEn, HIGH);
  }
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(m.pinIn1, duty1);
  ledcWrite(m.pinIn2, duty2);
#else
  ledcWrite(m.pwmCh1, duty1);
  ledcWrite(m.pwmCh2, duty2);
#endif
  m.lastDutyIn1 = duty1;
  m.lastDutyIn2 = duty2;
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

  if ((limited >= 90.0 && m.rpmFilt < -20.0) ||
      (limited <= -90.0 && m.rpmFilt > 20.0)) {
    m.oppositePolarityTicks++;
    if (m.oppositePolarityTicks >= 10) {
      resetAllPidAndStop(MODE_STOP);
      dualPrintf(
          "# [FAULT Motor %s] Positive feedback detected (RPM sign opposite to PWM)!\n"
          "# [FIX Motor %s]   Send 'dirflip%c' over Serial, then retry.\n",
          m.label, m.label, (m.label[0] == 'A') ? 'a' : 'b');
      return false;
    }
  } else {
    m.oppositePolarityTicks = 0;
  }

  return true;
}

// --- Self-Test Routine (Forward -> Stop -> Reverse per Channel + Summary) ---
void beginSelfTestStep(int idx) {
  selfTestStepIdx = idx;
  selfTestStepStartMs = millis();
  selfTestStepStartEncA = readEncoderCountA();
  selfTestStepStartEncB = readEncoderCountB();

  const SelfTestStep &st = kSelfTestSeq[idx];
  setMotorOutput(motorA, st.pwmCh1);
  setMotorOutput(motorB, st.pwmCh2);

  dualPrintf(
      "# [SELF-TEST] >>> Step %s | IN1(GPIO%d)=%d IN2(GPIO%d)=%d | "
      "IN3(GPIO%d)=%d IN4(GPIO%d)=%d\n",
      st.name, motorA.pinIn1, motorA.lastDutyIn1, motorA.pinIn2,
      motorA.lastDutyIn2, motorB.pinIn1, motorB.lastDutyIn1, motorB.pinIn2,
      motorB.lastDutyIn2);
}

void printSelfTestSummary() {
  dualPrintln("# ==================== SELF-TEST DIAGNOSTIC SUMMARY ====================");
  dualPrintf(
      "# 1) When CH1 (OUT1/2, GPIO%d/%d) ran:\n"
      "#    - CH1_FWD: EncA(GPIO%d/%d) delta = %+ld | EncB(GPIO%d/%d) delta = %+ld\n"
      "#    - CH1_REV: EncA(GPIO%d/%d) delta = %+ld | EncB(GPIO%d/%d) delta = %+ld\n",
      motorA.pinIn1, motorA.pinIn2, motorA.pinEncA, motorA.pinEncB,
      ch1FwdDeltaEncA, motorB.pinEncA, motorB.pinEncB, ch1FwdDeltaEncB,
      motorA.pinEncA, motorA.pinEncB, ch1RevDeltaEncA, motorB.pinEncA,
      motorB.pinEncB, ch1RevDeltaEncB);
  dualPrintf(
      "# 2) When CH2 (OUT3/4, GPIO%d/%d) ran:\n"
      "#    - CH2_FWD: EncA(GPIO%d/%d) delta = %+ld | EncB(GPIO%d/%d) delta = %+ld\n"
      "#    - CH2_REV: EncA(GPIO%d/%d) delta = %+ld | EncB(GPIO%d/%d) delta = %+ld\n",
      motorB.pinIn1, motorB.pinIn2, motorA.pinEncA, motorA.pinEncB,
      ch2FwdDeltaEncA, motorB.pinEncA, motorB.pinEncB, ch2FwdDeltaEncB,
      motorA.pinEncA, motorA.pinEncB, ch2RevDeltaEncA, motorB.pinEncA,
      motorB.pinEncB, ch2RevDeltaEncB);

  const long ch1TotalA = labs(ch1FwdDeltaEncA) + labs(ch1RevDeltaEncA);
  const long ch1TotalB = labs(ch1FwdDeltaEncB) + labs(ch1RevDeltaEncB);
  const long ch2TotalA = labs(ch2FwdDeltaEncA) + labs(ch2RevDeltaEncA);
  const long ch2TotalB = labs(ch2FwdDeltaEncB) + labs(ch2RevDeltaEncB);

  if (ch1TotalA < 5 && ch1TotalB > 20 && ch2TotalB < 5 && ch2TotalA > 20) {
    dualPrintln(
        "# [DIAGNOSIS] EncA(GPIO4/5) and EncB(GPIO6/7) appear SWAPPED relative to "
        "CH1(OUT1/2) and CH2(OUT3/4)! Swap ENCODER_A and ENCODER_B pins in config.h.");
  } else {
    if (ch1TotalA < 5 && ch1TotalB < 5) {
      dualPrintln(
          "# [WARN CH1] No encoder pulses detected during CH1 run! Check ENA jumper "
          "on L298N, OUT1/OUT2 motor wires, and encoder 3.3V/GND.");
    }
    if (ch2TotalA < 5 && ch2TotalB < 5) {
      dualPrintln(
          "# [WARN CH2] No encoder pulses detected during CH2 run! Check ENB jumper "
          "on L298N, OUT3/OUT4 motor wires, and encoder 3.3V/GND.");
    }
  }
  dualPrintln("# -> Type 'stop', 'zero', 'pwm=150', 'sp=120', or 'autotest' anytime.");
  dualPrintln("# ======================================================================");
}

void startSelfTest() {
  resetMotorPidState(motorA);
  resetMotorPidState(motorB);
  controlMode = MODE_SELF_TEST;
  ch1FwdDeltaEncA = ch1FwdDeltaEncB = 0;
  ch1RevDeltaEncA = ch1RevDeltaEncB = 0;
  ch2FwdDeltaEncA = ch2FwdDeltaEncB = 0;
  ch2RevDeltaEncA = ch2RevDeltaEncB = 0;
  dualPrintln("# [SELF-TEST] Starting hardware verification loop (CH1 -> CH2 -> BOTH)...");
  beginSelfTestStep(0);
}

void updateSelfTest() {
  if (controlMode != MODE_SELF_TEST) {
    return;
  }
  const uint32_t elapsedMs = millis() - selfTestStepStartMs;
  const SelfTestStep &st = kSelfTestSeq[selfTestStepIdx];
  setMotorOutput(motorA, st.pwmCh1);
  setMotorOutput(motorB, st.pwmCh2);

  if (elapsedMs >= st.durationMs) {
    const long dA = readEncoderCountA() - selfTestStepStartEncA;
    const long dB = readEncoderCountB() - selfTestStepStartEncB;
    if (selfTestStepIdx == 0) {
      ch1FwdDeltaEncA = dA;
      ch1FwdDeltaEncB = dB;
    } else if (selfTestStepIdx == 2) {
      ch1RevDeltaEncA = dA;
      ch1RevDeltaEncB = dB;
    } else if (selfTestStepIdx == 4) {
      ch2FwdDeltaEncA = dA;
      ch2FwdDeltaEncB = dB;
    } else if (selfTestStepIdx == 6) {
      ch2RevDeltaEncA = dA;
      ch2RevDeltaEncB = dB;
    } else if (selfTestStepIdx == 8) {
      printSelfTestSummary();
    }

    const int nextIdx = (selfTestStepIdx + 1) % SELFTEST_STEP_COUNT;
    beginSelfTestStep(nextIdx);
  }
}

void printHeartbeat() {
  const int lvl4 = gpio_get_level(static_cast<gpio_num_t>(ENCODER_A_CHA_PIN));
  const int lvl5 = gpio_get_level(static_cast<gpio_num_t>(ENCODER_A_CHB_PIN));
  const int lvl6 = gpio_get_level(static_cast<gpio_num_t>(ENCODER_B_CHA_PIN));
  const int lvl7 = gpio_get_level(static_cast<gpio_num_t>(ENCODER_B_CHB_PIN));

  unsigned long e4, e5, e6, e7;
  portENTER_CRITICAL(&encoderMuxA);
  e4 = edgesA_ChA;
  e5 = edgesA_ChB;
  portEXIT_CRITICAL(&encoderMuxA);
  portENTER_CRITICAL(&encoderMuxB);
  e6 = edgesB_ChA;
  e7 = edgesB_ChB;
  portEXIT_CRITICAL(&encoderMuxB);

  const char *subState =
      (controlMode == MODE_SELF_TEST) ? kSelfTestSeq[selfTestStepIdx].name : "";

  dualPrintf(
      "# [HB t=%.1fs] %s %s | IN[%d,%d,%d,%d]=[%d,%d,%d,%d] | "
      "EncA(%d,%d): cnt=%ld d=%ld rpm=%.1f lvl=%d/%d edg=%lu/%lu | "
      "EncB(%d,%d): cnt=%ld d=%ld rpm=%.1f lvl=%d/%d edg=%lu/%lu\n",
      millis() / 1000.0, modeToString(controlMode), subState, motorA.pinIn1,
      motorA.pinIn2, motorB.pinIn1, motorB.pinIn2, motorA.lastDutyIn1,
      motorA.lastDutyIn2, motorB.lastDutyIn1, motorB.lastDutyIn2,
      motorA.pinEncA, motorA.pinEncB, readEncoderCountA(), motorA.encoderDelta,
      motorA.rpmFilt, lvl4, lvl5, e4, e5, motorB.pinEncA, motorB.pinEncB,
      readEncoderCountB(), motorB.encoderDelta, motorB.rpmFilt, lvl6, lvl7, e6,
      e7);
}

void printStatus() {
  dualPrintln("# ===================================================================");
  dualPrintf("# MODE: %s | LPF_ALPHA: %.2f | DT: %.4f s | HB=%d PLOT=%d\n",
             modeToString(controlMode), lpfAlpha, lastPidDt,
             heartbeatEnabled ? 1 : 0, teleplotEnabled ? 1 : 0);
  dualPrintf(
      "# CH1 / MOTOR A [IN1=GPIO%d IN2=GPIO%d ENA=%d | EncA=GPIO%d EncB=GPIO%d]:\n"
      "#   CPR=%.2f DIR=%+d | Count=%ld Delta=%ld | RPM=%.2f Filt=%.2f | SP=%.1f PWM=%.0f (IN1=%d,IN2=%d)\n"
      "#   PID_A: kp=%.3f ki=%.3f kd=%.3f ff=%.3f dz=%d int=%.1f\n",
      motorA.pinIn1, motorA.pinIn2, motorA.pinEn, motorA.pinEncA,
      motorA.pinEncB, motorA.countsPerRev, motorA.encoderDirectionSign,
      readEncoderCountA(), motorA.encoderDelta, motorA.rpm, motorA.rpmFilt,
      motorA.setpointRpm, motorA.pwmCommand, motorA.lastDutyIn1,
      motorA.lastDutyIn2, motorA.kp, motorA.ki, motorA.kd, motorA.kff,
      motorA.deadzonePwm, motorA.integral);
  dualPrintf(
      "# CH2 / MOTOR B [IN3=GPIO%d IN4=GPIO%d ENB=%d | EncA=GPIO%d EncB=GPIO%d]:\n"
      "#   CPR=%.2f DIR=%+d | Count=%ld Delta=%ld | RPM=%.2f Filt=%.2f | SP=%.1f PWM=%.0f (IN3=%d,IN4=%d)\n"
      "#   PID_B: kp=%.3f ki=%.3f kd=%.3f ff=%.3f dz=%d int=%.1f\n",
      motorB.pinIn1, motorB.pinIn2, motorB.pinEn, motorB.pinEncA,
      motorB.pinEncB, motorB.countsPerRev, motorB.encoderDirectionSign,
      readEncoderCountB(), motorB.encoderDelta, motorB.rpm, motorB.rpmFilt,
      motorB.setpointRpm, motorB.pwmCommand, motorB.lastDutyIn1,
      motorB.lastDutyIn2, motorB.kp, motorB.ki, motorB.kd, motorB.kff,
      motorB.deadzonePwm, motorB.integral);
  dualPrintln("# ===================================================================");
}

void printHelp() {
  dualPrintln("# ---------------- ESP32-S3 DUAL JGB37-545 COMMANDS ----------------");
  dualPrintln("# selftest             : Run CH1 Fwd/Rev -> CH2 Fwd/Rev -> Both test");
  dualPrintln("# stop / status / help : Stop motors, print status, or print help");
  dualPrintln("# zero                 : Zero BOTH encoders & stop motors for cal");
  dualPrintln("# caldone=N            : Calibrate CPR & sign after N hand turns");
  dualPrintln("# caldonea=N / caldoneb=N : Calibrate only Motor A or Motor B");
  dualPrintln("# cpr=X / cpra=X / cprb=X : Set CPR for both, Motor A, or Motor B");
  dualPrintln("# dirflip / dirflipa / dirflipb : Flip encoder direction sign");
  dualPrintln("# pwm=X / pwma=X / pwmb=X : Open-loop PWM (-255..255) both/A/B");
  dualPrintln("# pid / sp=X / spa=X / spb=X : Closed-loop PID RPM both/A/B");
  dualPrintln("# kp=X ki=X kd=X ff=X dz=X alpha=X : Tune PID for both motors");
  dualPrintln("# autotest / autotesta / autotestb : 5-stage PID step test");
  dualPrintln("# hb=1 / hb=0          : Enable/disable 500ms Heartbeat text log");
  dualPrintln("# plot=1 / plot=0      : Enable/disable 20Hz Teleplot stream");
  dualPrintln("# ------------------------------------------------------------------");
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

  dualPrintf("# [AUTOTEST] Stage %d/%d -> target=%.1f RPM for %lu ms (A=%d, B=%d)\n",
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

  dualPrintf(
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
    dualPrintln("# [ERR] Cannot run autotest while CPR <= 0. Calibrate CPR first!");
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
  dualPrintf("# [AUTOTEST] Starting 5-stage step test (MotorA=%s, MotorB=%s)...\n",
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
      dualPrintln("# [AUTOTEST] Completed all stages. Both motors stopped.");
      motorA.activeInTest = true;
      motorB.activeInTest = true;
      resetAllPidAndStop(MODE_STOP);
    }
  }
}

void calibrateMotorFromCounts(MotorChannel &m, long totalCounts, double turns) {
  if (labs(totalCounts) < 4) {
    dualPrintf(
        "# [CAL WARN Motor %s] Count change < 4 (%ld). Skipped (check Enc%s GPIO%d/GPIO%d).\n",
        m.label, totalCounts, m.label, m.pinEncA, m.pinEncB);
    return;
  }
  m.countsPerRev = static_cast<double>(labs(totalCounts)) / turns;
  m.encoderDirectionSign = (totalCounts >= 0) ? 1 : -1;
  dualPrintf(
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
    } else if (name == "selftest" || name == "test") {
      startSelfTest();
    } else if (name == "stop") {
      motorA.activeInTest = true;
      motorB.activeInTest = true;
      resetAllPidAndStop(MODE_STOP);
      dualPrintln("# [OK] Both motors stopped (MODE_STOP).");
    } else if (name == "zero" || name == "cal" || name == "calstart") {
      resetAllPidAndStop(MODE_CALIBRATE);
      zeroEncoders(true, true);
      dualPrintln(
          "# [CAL] Both encoders zeroed & motors stopped. Turn wheel A and/or B "
          "forward N full turns, then send 'caldone=N' (or caldonea=N / caldoneb=N).");
    } else if (name == "dirflip") {
      motorA.encoderDirectionSign = -motorA.encoderDirectionSign;
      motorB.encoderDirectionSign = -motorB.encoderDirectionSign;
      dualPrintf("# [OK] Flipped DIR_A=%+d, DIR_B=%+d\n",
                 motorA.encoderDirectionSign, motorB.encoderDirectionSign);
    } else if (name == "dirflipa") {
      motorA.encoderDirectionSign = -motorA.encoderDirectionSign;
      dualPrintf("# [OK] Flipped DIR_A -> %+d\n", motorA.encoderDirectionSign);
    } else if (name == "dirflipb") {
      motorB.encoderDirectionSign = -motorB.encoderDirectionSign;
      dualPrintf("# [OK] Flipped DIR_B -> %+d\n", motorB.encoderDirectionSign);
    } else if (name == "pid") {
      if (motorA.countsPerRev <= 0.0 || motorB.countsPerRev <= 0.0) {
        dualPrintln("# [ERR] Set CPR > 0 on both motors before enabling PID.");
      } else {
        motorA.activeInTest = true;
        motorB.activeInTest = true;
        resetMotorPidState(motorA);
        resetMotorPidState(motorB);
        controlMode = MODE_PID;
        dualPrintf("# [OK] MODE_PID enabled (spA=%.1f, spB=%.1f RPM)\n",
                   motorA.setpointRpm, motorB.setpointRpm);
      }
    } else if (name == "autotest") {
      startAutoTest(true, true);
    } else if (name == "autotesta") {
      startAutoTest(true, false);
    } else if (name == "autotestb") {
      startAutoTest(false, true);
    } else {
      dualPrintf("# [WARN] Unknown command '%s'. Type 'help' for list.\n",
                 line.c_str());
    }
    return;
  }

  if (name == "mode") {
    valStr.toLowerCase();
    if (valStr == "stop") {
      resetAllPidAndStop(MODE_STOP);
      dualPrintln("# [OK] MODE_STOP");
    } else if (valStr == "cal") {
      resetAllPidAndStop(MODE_CALIBRATE);
      dualPrintln("# [OK] MODE_CALIBRATE");
    } else if (valStr == "selftest" || valStr == "test") {
      startSelfTest();
    } else if (valStr == "pwm" || valStr == "open") {
      resetMotorPidState(motorA);
      resetMotorPidState(motorB);
      controlMode = MODE_OPEN_LOOP;
      setMotorOutput(motorA, motorA.openLoopPwm);
      setMotorOutput(motorB, motorB.openLoopPwm);
      dualPrintf("# [OK] MODE_OPEN_LOOP (pwmA=%.0f, pwmB=%.0f)\n",
                 motorA.openLoopPwm, motorB.openLoopPwm);
    } else if (valStr == "pid") {
      motorA.activeInTest = true;
      motorB.activeInTest = true;
      resetMotorPidState(motorA);
      resetMotorPidState(motorB);
      controlMode = MODE_PID;
      dualPrintf("# [OK] MODE_PID (spA=%.1f, spB=%.1f RPM)\n",
                 motorA.setpointRpm, motorB.setpointRpm);
    }
    return;
  }

  char *end = nullptr;
  const double value = strtod(valStr.c_str(), &end);
  if (end == valStr.c_str() || *end != '\0' || !isfinite(value)) {
    dualPrintf("# [ERR] Invalid numeric value in '%s'\n", line.c_str());
    return;
  }

  if (name == "kp" && value >= 0.0) {
    motorA.kp = motorB.kp = value;
    dualPrintf("# [OK] kp (A&B) = %.4f\n", value);
  } else if (name == "kpa" && value >= 0.0) {
    motorA.kp = value;
    dualPrintf("# [OK] kpA = %.4f\n", value);
  } else if (name == "kpb" && value >= 0.0) {
    motorB.kp = value;
    dualPrintf("# [OK] kpB = %.4f\n", value);
  } else if (name == "ki" && value >= 0.0) {
    motorA.ki = motorB.ki = value;
    dualPrintf("# [OK] ki (A&B) = %.4f\n", value);
  } else if (name == "kia" && value >= 0.0) {
    motorA.ki = value;
    dualPrintf("# [OK] kiA = %.4f\n", value);
  } else if (name == "kib" && value >= 0.0) {
    motorB.ki = value;
    dualPrintf("# [OK] kiB = %.4f\n", value);
  } else if (name == "kd" && value >= 0.0) {
    motorA.kd = motorB.kd = value;
    dualPrintf("# [OK] kd (A&B) = %.4f\n", value);
  } else if (name == "kda" && value >= 0.0) {
    motorA.kd = value;
    dualPrintf("# [OK] kdA = %.4f\n", value);
  } else if (name == "kdb" && value >= 0.0) {
    motorB.kd = value;
    dualPrintf("# [OK] kdB = %.4f\n", value);
  } else if (name == "ff" || name == "kff") {
    motorA.kff = motorB.kff = fmax(0.0, value);
    dualPrintf("# [OK] kff (A&B) = %.4f\n", motorA.kff);
  } else if (name == "ffa") {
    motorA.kff = fmax(0.0, value);
    dualPrintf("# [OK] kffA = %.4f\n", motorA.kff);
  } else if (name == "ffb") {
    motorB.kff = fmax(0.0, value);
    dualPrintf("# [OK] kffB = %.4f\n", motorB.kff);
  } else if (name == "dz") {
    motorA.deadzonePwm = motorB.deadzonePwm =
        constrain(static_cast<int>(lround(value)), 0, 120);
    dualPrintf("# [OK] deadzonePwm (A&B) = %d\n", motorA.deadzonePwm);
  } else if (name == "dza") {
    motorA.deadzonePwm = constrain(static_cast<int>(lround(value)), 0, 120);
    dualPrintf("# [OK] deadzonePwmA = %d\n", motorA.deadzonePwm);
  } else if (name == "dzb") {
    motorB.deadzonePwm = constrain(static_cast<int>(lround(value)), 0, 120);
    dualPrintf("# [OK] deadzonePwmB = %d\n", motorB.deadzonePwm);
  } else if (name == "alpha") {
    lpfAlpha = constrain(value, 0.05, 1.0);
    dualPrintf("# [OK] lpfAlpha = %.2f\n", lpfAlpha);
  } else if (name == "sp") {
    motorA.setpointRpm = motorB.setpointRpm = value;
    motorA.activeInTest = motorB.activeInTest = true;
    if (controlMode != MODE_PID) {
      resetMotorPidState(motorA);
      resetMotorPidState(motorB);
      controlMode = MODE_PID;
    }
    dualPrintf("# [OK] setpointRpm (A&B) = %.2f RPM (MODE=PID)\n", value);
  } else if (name == "spa") {
    motorA.setpointRpm = value;
    motorA.activeInTest = true;
    if (controlMode != MODE_PID) {
      resetMotorPidState(motorA);
      controlMode = MODE_PID;
    }
    dualPrintf("# [OK] setpointRpmA = %.2f RPM (spB=%.2f)\n",
               motorA.setpointRpm, motorB.setpointRpm);
  } else if (name == "spb") {
    motorB.setpointRpm = value;
    motorB.activeInTest = true;
    if (controlMode != MODE_PID) {
      resetMotorPidState(motorB);
      controlMode = MODE_PID;
    }
    dualPrintf("# [OK] setpointRpmB = %.2f RPM (spA=%.2f)\n",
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
    dualPrintf("# [OK] MODE_OPEN_LOOP pwm (A&B) = %.0f\n", p);
  } else if (name == "pwma") {
    motorA.openLoopPwm = constrain(value, static_cast<double>(PID_PWM_MIN),
                                   static_cast<double>(PID_PWM_MAX));
    if (controlMode != MODE_OPEN_LOOP) {
      motorB.openLoopPwm = 0.0;
      setMotorOutput(motorB, 0.0);
      controlMode = MODE_OPEN_LOOP;
    }
    setMotorOutput(motorA, motorA.openLoopPwm);
    dualPrintf("# [OK] MODE_OPEN_LOOP pwmA = %.0f (pwmB = %.0f)\n",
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
    dualPrintf("# [OK] MODE_OPEN_LOOP pwmB = %.0f (pwmA = %.0f)\n",
               motorB.openLoopPwm, motorA.openLoopPwm);
  } else if (name == "cpr" && value > 0.0) {
    motorA.countsPerRev = motorB.countsPerRev = value;
    dualPrintf("# [OK] CPR (A&B) = %.2f\n", value);
  } else if (name == "cpra" && value > 0.0) {
    motorA.countsPerRev = value;
    dualPrintf("# [OK] CPR_A = %.2f\n", value);
  } else if (name == "cprb" && value > 0.0) {
    motorB.countsPerRev = value;
    dualPrintf("# [OK] CPR_B = %.2f\n", value);
  } else if (name == "ppr" && value > 0.0) {
    encoderPpr = value;
    if (encoderGearRatio > 0.0) {
      motorA.countsPerRev = motorB.countsPerRev =
          encoderPpr * ENCODER_DECODE_FACTOR * encoderGearRatio;
    }
    dualPrintf("# [OK] encoderPpr = %.2f (CPR A&B = %.2f)\n", encoderPpr,
               motorA.countsPerRev);
  } else if (name == "gear" && value > 0.0) {
    encoderGearRatio = value;
    if (encoderPpr > 0.0) {
      motorA.countsPerRev = motorB.countsPerRev =
          encoderPpr * ENCODER_DECODE_FACTOR * encoderGearRatio;
    }
    dualPrintf("# [OK] encoderGearRatio = %.2f (CPR A&B = %.2f)\n",
               encoderGearRatio, motorA.countsPerRev);
  } else if (name == "dir") {
    motorA.encoderDirectionSign = motorB.encoderDirectionSign =
        (value >= 0.0) ? 1 : -1;
    dualPrintf("# [OK] DIR (A&B) = %+d\n", motorA.encoderDirectionSign);
  } else if (name == "dira") {
    motorA.encoderDirectionSign = (value >= 0.0) ? 1 : -1;
    dualPrintf("# [OK] DIR_A = %+d\n", motorA.encoderDirectionSign);
  } else if (name == "dirb") {
    motorB.encoderDirectionSign = (value >= 0.0) ? 1 : -1;
    dualPrintf("# [OK] DIR_B = %+d\n", motorB.encoderDirectionSign);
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
    dualPrintf("# [OK] Teleplot streaming = %s\n",
               teleplotEnabled ? "ON" : "OFF");
  } else if (name == "hb") {
    heartbeatEnabled = (value != 0.0);
    dualPrintf("# [OK] 500ms Heartbeat log = %s\n",
               heartbeatEnabled ? "ON" : "OFF");
  } else {
    dualPrintf("# [WARN] Unhandled parameter '%s'\n", line.c_str());
  }
}

void pollStreamInput(Stream &s, char *buf, size_t bufCap, size_t &bufLen) {
  while (s.available() > 0) {
    const char c = static_cast<char>(s.read());
    if (c == '\n' || c == '\r') {
      if (bufLen > 0) {
        buf[bufLen] = '\0';
        handleCommandLine(String(buf));
        bufLen = 0;
      }
    } else if (bufLen + 1 < bufCap) {
      buf[bufLen++] = c;
    }
  }
}

void pollSerialInput() {
  pollStreamInput(Serial, serialBufUsb, sizeof(serialBufUsb), serialBufUsbLen);
#if DUAL_USB_UART_SERIAL
  pollStreamInput(Serial0, serialBufUart, sizeof(serialBufUart), serialBufUartLen);
#endif
}

void checkOpenLoopPolarity(MotorChannel &m) {
  if (m.rpmValid && ((m.openLoopPwm >= 80.0 && m.rpmFilt < -15.0) ||
                     (m.openLoopPwm <= -80.0 && m.rpmFilt > 15.0))) {
    m.oppositePolarityTicks++;
    if (m.oppositePolarityTicks == 15) {
      dualPrintf(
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
#if DUAL_USB_UART_SERIAL
  // Non-blocking timeout on native USB CDC so loop() never stalls if unplugged
  Serial.setTxTimeoutMs(0);
  Serial0.begin(115200);
#endif

  pinMode(ENCODER_A_CHA_PIN, INPUT_PULLUP);
  pinMode(ENCODER_A_CHB_PIN, INPUT_PULLUP);
  pinMode(ENCODER_B_CHA_PIN, INPUT_PULLUP);
  pinMode(ENCODER_B_CHB_PIN, INPUT_PULLUP);

  initMotorPwm(motorA);
  initMotorPwm(motorB);

  attachInterrupt(digitalPinToInterrupt(ENCODER_A_CHA_PIN), onEncoderAChange, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENCODER_A_CHB_PIN), onEncoderAChBEdge, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENCODER_B_CHA_PIN), onEncoderBChange, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENCODER_B_CHB_PIN), onEncoderBChBEdge, CHANGE);

  // Wait 2.0 seconds after reset with periodic boot pings on BOTH USB-C ports
  for (int i = 1; i <= 4; ++i) {
    delay(500);
    dualPrintf("# [BOOT %d/4] ESP32-S3 (N16R8) Dual-USB Serial Ready @ 115200 baud...\n", i);
  }

  dualPrintln("# ===================================================================");
  dualPrintln("# ESP32-S3 + L298N + 2x JGB37-545 (12V 200RPM) Bring-Up & PID Firmware");
  dualPrintf("# PIN MAP: CH1(OUT1/2)=[IN1:GPIO%d, IN2:GPIO%d] | CH2(OUT3/4)=[IN3:GPIO%d, IN4:GPIO%d]\n",
             motorA.pinIn1, motorA.pinIn2, motorB.pinIn1, motorB.pinIn2);
  dualPrintf("# ENCODERS: EncA=[GPIO%d, GPIO%d] | EncB=[GPIO%d, GPIO%d]\n",
             motorA.pinEncA, motorA.pinEncB, motorB.pinEncA, motorB.pinEncB);
  dualPrintln("# IMPORTANT: Ensure BOTH black jumpers on L298N ENA & ENB are installed!");
  dualPrintln("# ===================================================================");

  printHelp();

  const uint32_t now = micros();
  lastRpmTimeUs = now;
  lastTelemetryTimeUs = now;
  lastHeartbeatMs = millis();
  motorA.lastEncoderCount = readEncoderCountA();
  motorB.lastEncoderCount = readEncoderCountB();

  if (AUTO_SELF_TEST_ON_BOOT) {
    startSelfTest();
  } else if (PID_CONTROL_ENABLED && motorA.countsPerRev > 0.0 &&
             motorB.countsPerRev > 0.0) {
    controlMode = MODE_PID;
    setMotorOutput(motorA, 0.0);
    setMotorOutput(motorB, 0.0);
  } else {
    controlMode = MODE_CALIBRATE;
    setMotorOutput(motorA, 0.0);
    setMotorOutput(motorB, 0.0);
  }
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

    if (controlMode == MODE_SELF_TEST) {
      updateSelfTest();
    } else if (controlMode == MODE_PID || controlMode == MODE_AUTOTEST) {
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

  const uint32_t nowMs = millis();
  if (heartbeatEnabled && (nowMs - lastHeartbeatMs) >= HEARTBEAT_INTERVAL_MS) {
    lastHeartbeatMs = nowMs;
    printHeartbeat();
  }

  if (teleplotEnabled &&
      static_cast<uint32_t>(now - lastTelemetryTimeUs) >= TELEMETRY_INTERVAL_US) {
    lastTelemetryTimeUs = now;
    const bool pidActive =
        (controlMode == MODE_PID || controlMode == MODE_AUTOTEST);
    const double spA = (pidActive && motorA.activeInTest) ? motorA.setpointRpm : 0.0;
    const double spB = (pidActive && motorB.activeInTest) ? motorB.setpointRpm : 0.0;

    dualPrintf(
        ">sp_a:%.2f\n>rpm_a:%.2f\n>rpm_filt_a:%.2f\n>pwm_a:%.0f\n>enc_a:%ld\n"
        ">sp_b:%.2f\n>rpm_b:%.2f\n>rpm_filt_b:%.2f\n>pwm_b:%.0f\n>enc_b:%ld\n"
        ">mode:%d\n",
        spA, motorA.rpm, motorA.rpmFilt, motorA.pwmCommand, readEncoderCountA(),
        spB, motorB.rpm, motorB.rpmFilt, motorB.pwmCommand, readEncoderCountB(),
        static_cast<int>(controlMode));
  }

  vTaskDelayUntil(&lastWakeTime, pdMS_TO_TICKS(1));
}
