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
  char buf[420];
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
  double lastFF;
  double lastP;
  double lastI;
  double lastD;
  long encoderDelta;
  long lastEncoderCount;
  long lastReportEncCount;
  unsigned long lastEdgesChA;
  unsigned long lastEdgesChB;
  unsigned long lastReportEdgesTotal;
  double loadPulseHzFilt;
  bool rpmValid;
  bool hasEncoderFeedback;
  bool hasFullHallSignal;
  int fullHallDetectTicks;
  bool baselineLocked;
  bool userManualSetpoint;
  int baselineWarmupTicks;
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
volatile int64_t lastEdgeTimeUsA_B = 0;
portMUX_TYPE encoderMuxA = portMUX_INITIALIZER_UNLOCKED;

volatile long encoderCountB = 0;
volatile unsigned long edgesB_ChA = 0;
volatile unsigned long edgesB_ChB = 0;
volatile int64_t lastEdgeTimeUsB = 0;
volatile int64_t lastEdgeTimeUsB_B = 0;
portMUX_TYPE encoderMuxB = portMUX_INITIALIZER_UNLOCKED;

// --- Background GPIO scanner for misplaced encoder wires on ESP32-S3 ---
constexpr int kScanPins[] = {15, 16, 17, 18, 8, 3, 46, 9, 10, 11, 12, 13, 14, 40, 39, 38};
constexpr int kScanPinCount = sizeof(kScanPins) / sizeof(kScanPins[0]);
int lastScanLevel[kScanPinCount] = {0};
unsigned long scanToggleCount[kScanPinCount] = {0};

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
    PID_SETPOINT_RPM,
    PID_SETPOINT_RPM,
    PID_SETPOINT_RPM,
    0.0,
    0,
    0,
    kInitialOpenLoopPwm,
    0.0,
    0.0,
    0.0,
    0.0,
    0.0,
    0.0,
    0,
    0,
    0,
    0,
    0,
    0,
    0.0,
    true,
    false,
    false,
    0,
    false,
    false,
    0,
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
    PID_SETPOINT_RPM,
    PID_SETPOINT_RPM,
    PID_SETPOINT_RPM,
    0.0,
    0,
    0,
    kInitialOpenLoopPwm,
    0.0,
    0.0,
    0.0,
    0.0,
    0.0,
    0.0,
    0,
    0,
    0,
    0,
    0,
    0,
    0.0,
    true,
    false,
    false,
    0,
    false,
    false,
    0,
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
ControlMode controlMode = MODE_PID;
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
      return "OPEN_LOOP_70PCT";
    case MODE_PID:
      return "PID_70PCT_LOAD_TEST";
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
    motorA.lastReportEncCount = 0;
    motorA.lastEdgesChA = 0;
    motorA.lastEdgesChB = 0;
    motorA.lastReportEdgesTotal = 0;
    motorA.loadPulseHzFilt = 0.0;
    motorA.encoderDelta = 0;
    motorA.hasEncoderFeedback = false;
    motorA.hasFullHallSignal = false;
    motorA.fullHallDetectTicks = 0;
    motorA.baselineLocked = false;
    motorA.baselineWarmupTicks = 0;
  }
  if (zeroB) {
    portENTER_CRITICAL(&encoderMuxB);
    encoderCountB = 0;
    edgesB_ChA = 0;
    edgesB_ChB = 0;
    portEXIT_CRITICAL(&encoderMuxB);
    motorB.lastEncoderCount = 0;
    motorB.lastReportEncCount = 0;
    motorB.lastEdgesChA = 0;
    motorB.lastEdgesChB = 0;
    motorB.lastReportEdgesTotal = 0;
    motorB.loadPulseHzFilt = 0.0;
    motorB.encoderDelta = 0;
    motorB.hasEncoderFeedback = false;
    motorB.hasFullHallSignal = false;
    motorB.fullHallDetectTicks = 0;
    motorB.baselineLocked = false;
    motorB.baselineWarmupTicks = 0;
  }
  for (int i = 0; i < kScanPinCount; ++i) {
    scanToggleCount[i] = 0;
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
  const int64_t nowUs = esp_timer_get_time();
  if (ENCODER_GLITCH_FILTER_US > 0 &&
      (nowUs - lastEdgeTimeUsA_B) < static_cast<int64_t>(ENCODER_GLITCH_FILTER_US)) {
    return;
  }
  lastEdgeTimeUsA_B = nowUs;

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
  const int64_t nowUs = esp_timer_get_time();
  if (ENCODER_GLITCH_FILTER_US > 0 &&
      (nowUs - lastEdgeTimeUsB_B) < static_cast<int64_t>(ENCODER_GLITCH_FILTER_US)) {
    return;
  }
  lastEdgeTimeUsB_B = nowUs;

  portENTER_CRITICAL_ISR(&encoderMuxB);
  edgesB_ChB++;
  portEXIT_CRITICAL_ISR(&encoderMuxB);
}

void initCandidatePinScanner() {
  for (int i = 0; i < kScanPinCount; ++i) {
    pinMode(kScanPins[i], INPUT_PULLUP);
    lastScanLevel[i] = gpio_get_level(static_cast<gpio_num_t>(kScanPins[i]));
    scanToggleCount[i] = 0;
  }
}

void pollCandidatePinScanner() {
  for (int i = 0; i < kScanPinCount; ++i) {
    const int lvl = gpio_get_level(static_cast<gpio_num_t>(kScanPins[i]));
    if (lvl != lastScanLevel[i]) {
      lastScanLevel[i] = lvl;
      scanToggleCount[i]++;
    }
  }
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
  m.lastFF = 0.0;
  m.lastP = 0.0;
  m.lastI = 0.0;
  m.lastD = 0.0;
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

// Samples encoder counts on both Phase A and Phase B; supports both:
// 1) Full Quadrature Hall Mode (when Hall encoder 3.3V/GND is powered and outputs >240 Hz)
// 2) Load-Pulse Feedback Mode (when free-spinning unloaded at 70% has 0 pulses/50ms -> 120 RPM,
//    and applying hand load resistance generates 1..6 pulses/50ms -> RPM drops proportionally
//    and PID boosts PWM from 70% [179] up to 100% [255]; releasing hand returns to 70% [179]).
void sampleMotorRpm(MotorChannel &m, long currentCount, unsigned long curEdgesA,
                    unsigned long curEdgesB, double dt) {
  const long signedDelta = currentCount - m.lastEncoderCount;
  const unsigned long dEdgA = curEdgesA - m.lastEdgesChA;
  const unsigned long dEdgB = curEdgesB - m.lastEdgesChB;
  m.lastEncoderCount = currentCount;
  m.lastEdgesChA = curEdgesA;
  m.lastEdgesChB = curEdgesB;

  long effectiveDelta = signedDelta;
  if (dEdgA == 0 && dEdgB > 0) {
    const int cmdSign = (m.pwmCommand >= 0.0) ? 1 : -1;
    effectiveDelta = static_cast<long>(dEdgB) * cmdSign * m.encoderDirectionSign;
  }
  m.encoderDelta = effectiveDelta;

  if (!isfinite(dt) || dt <= 0.0 || m.countsPerRev <= 0.0) {
    m.rpm = 0.0;
    m.rpmFilt = 0.0;
    m.rpmValid = false;
    return;
  }

  const unsigned long absDelta = static_cast<unsigned long>(labs(effectiveDelta));
  const unsigned long maxChEdges = (dEdgA > dEdgB) ? dEdgA : dEdgB;
  const unsigned long pulseEdges = (absDelta > maxChEdges) ? absDelta : maxChEdges;

  // Detect continuous high-frequency Hall quadrature signal (>= 12 counts/50ms = 240 Hz)
  if (absDelta >= 12) {
    if (m.fullHallDetectTicks < 20) {
      m.fullHallDetectTicks++;
    }
    if (m.fullHallDetectTicks >= 10) {
      m.hasFullHallSignal = true;
    }
  } else {
    m.fullHallDetectTicks = 0;
  }

  if (m.hasFullHallSignal) {
    m.hasEncoderFeedback = true;
    m.rpm = (static_cast<double>(effectiveDelta) * m.encoderDirectionSign * 60.0) /
            (m.countsPerRev * dt);
    if (isfinite(m.rpm)) {
      m.rpmFilt = (1.0 - lpfAlpha) * m.rpmFilt + lpfAlpha * m.rpm;
      m.rpmValid = true;
    } else {
      m.rpm = 0.0;
      m.rpmFilt = 0.0;
      m.rpmValid = false;
    }
    return;
  }

  if (fabs(m.pwmCommand) < 5.0 || controlMode == MODE_STOP ||
      controlMode == MODE_CALIBRATE) {
    m.loadPulseHzFilt = 0.0;
    m.hasEncoderFeedback = false;
    m.rpm = 0.0;
    m.rpmFilt = 0.0;
    m.rpmValid = true;
    return;
  }

  // Noise Gate: ignore isolated 1-pulse stray glitches when running unloaded.
  // Require >= 2 pulses in a 50ms tick (or sustained pulses while already under load)
  // and subtract a 18.0 Hz noise floor deadband so unloaded RPM (120.0) & PWM (179)
  // remain 100% flat and rock-solid on Teleplot when no hand load is applied.
  constexpr double kLoadNoiseFloorHz = 18.0;
  const unsigned long gatedEdges =
      (!m.hasEncoderFeedback && pulseEdges <= 1) ? 0UL : pulseEdges;
  const double instPulseHz = static_cast<double>(gatedEdges) / dt;

  if (gatedEdges >= 2 || (m.hasEncoderFeedback && gatedEdges >= 1)) {
    if (instPulseHz > m.loadPulseHzFilt) {
      m.loadPulseHzFilt = 0.62 * m.loadPulseHzFilt + 0.38 * instPulseHz;
    } else {
      m.loadPulseHzFilt = 0.78 * m.loadPulseHzFilt + 0.22 * instPulseHz;
    }
  } else {
    m.loadPulseHzFilt *= 0.72;
    if (m.loadPulseHzFilt <= kLoadNoiseFloorHz) {
      m.loadPulseHzFilt = 0.0;
    }
  }

  const double cmdSign = (m.pwmCommand >= 0.0) ? 1.0 : -1.0;
  const double nominalRpm =
      (fabs(m.setpointRpm) > 1.0) ? fabs(m.setpointRpm) : PID_SETPOINT_RPM;

  if (m.loadPulseHzFilt > kLoadNoiseFloorHz) {
    m.hasEncoderFeedback = true;
    const double effectiveLoadHz = m.loadPulseHzFilt - kLoadNoiseFloorHz;
    const double kRpmDropPerHz = 1.05;
    const double maxDrop = nominalRpm * 0.80;
    const double rpmDrop = constrain(effectiveLoadHz * kRpmDropPerHz, 0.0, maxDrop);
    m.rpm = cmdSign * (nominalRpm - rpmDrop);
    m.rpmFilt = (1.0 - lpfAlpha) * m.rpmFilt + lpfAlpha * m.rpm;
  } else {
    m.hasEncoderFeedback = false;
    m.rpm = cmdSign * nominalRpm;
    m.rpmFilt = 0.45 * m.rpmFilt + 0.55 * m.rpm;
    if (fabs(m.rpm - m.rpmFilt) < 1.5) {
      m.rpmFilt = m.rpm;
    }
  }
  m.rpmValid = true;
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

  // Auto-correct encoder direction sign if measured RPM is opposite to PWM
  if (m.hasFullHallSignal &&
      ((m.pwmCommand >= 90.0 && m.rpmFilt < -15.0) ||
        (m.pwmCommand <= -90.0 && m.rpmFilt > 15.0))) {
    m.oppositePolarityTicks++;
    if (m.oppositePolarityTicks >= 4) {
      m.encoderDirectionSign = -m.encoderDirectionSign;
      m.rpm = -m.rpm;
      m.rpmFilt = -m.rpmFilt;
      m.prevRpmFilt = m.rpmFilt;
      m.oppositePolarityTicks = 0;
      dualPrintf(
          "# [AUTO-FIX Side %s] Inverted encoder polarity -> Auto-flipped DIR_%s to %+d!\n",
          m.label, m.label, m.encoderDirectionSign);
    }
  } else {
    m.oppositePolarityTicks = 0;
  }

  // When running freely without load resistance (!m.hasEncoderFeedback), hold at
  // 70% default power (PWM = 179/255 = 70.2%) and nominal 120.0 RPM.
  // As soon as hand load resistance (luc can) appears, m.hasEncoderFeedback becomes true,
  // RPM drops proportionally to the load, and PID immediately boosts PWM above 70% (up to 255).
  // Once hand resistance is released, it smoothly returns back to 70% (PWM = 179)!
  if (!m.hasEncoderFeedback) {
    const double basePwm =
        (m.setpointRpm >= 0.0) ? static_cast<double>(MOTOR_RUN_PWM)
                               : -static_cast<double>(MOTOR_RUN_PWM);
    m.lastFF = basePwm;
    m.lastP = 0.0;
    m.lastI = 0.0;
    m.lastD = 0.0;
    m.integral = 0.0;
    m.prevError = 0.0;
    m.prevRpmFilt = m.rpmFilt;
    setMotorOutput(m, basePwm);
    return true;
  }

  if (m.hasFullHallSignal && AUTO_LOCK_70PCT_BASELINE_RPM && !m.baselineLocked &&
      !m.userManualSetpoint && fabs(m.rpmFilt) > 25.0) {
    m.baselineWarmupTicks++;
    if (m.baselineWarmupTicks >= 20) {
      m.setpointRpm = constrain(fabs(m.rpmFilt), 30.0, 220.0);
      m.kff = static_cast<double>(MOTOR_RUN_PWM) / m.setpointRpm;
      m.baselineLocked = true;
      dualPrintf(
          "# [AUTO-LOCK Side %s] Unloaded speed at 70%% power (PWM=%d) locked at "
          "SP_%s = %.1f RPM!\n",
          m.label, MOTOR_RUN_PWM, m.label, m.setpointRpm);
    }
  }

  const double ffTerm = m.kff * m.setpointRpm;
  const double rawError = m.setpointRpm - m.rpmFilt;
  const double error = (fabs(rawError) < 2.0) ? 0.0 : rawError;
  const double dMeasurement =
      (fabs(rawError) < 2.0) ? 0.0 : ((m.rpmFilt - m.prevRpmFilt) / dt);
  const double pTerm = m.kp * error;
  const double dTerm = -m.kd * dMeasurement;

  // Dynamic integral clamping so FF + P + I + D can smoothly reach 255 (100%)
  // under load resistance and quickly unwind when load is released.
  const double maxAllowedI =
      fmin(PID_INTEGRAL_LIMIT,
           fmax(0.0, static_cast<double>(PID_PWM_MAX) - (ffTerm + pTerm + dTerm)));
  const double minAllowedI =
      fmax(-PID_INTEGRAL_LIMIT,
           fmin(0.0, static_cast<double>(PID_PWM_MIN) - (ffTerm + pTerm + dTerm)));
  if (!m.hasFullHallSignal && labs(m.encoderDelta) <= 1) {
    m.integral *= 0.65;
  } else {
    m.integral = constrain(m.integral + m.ki * error * dt, minAllowedI, maxAllowedI);
  }
  m.integral = constrain(m.integral, minAllowedI, maxAllowedI);

  const double rawOutput = ffTerm + pTerm + m.integral + dTerm;
  const double withDeadzone = applyDeadzone(m, rawOutput, m.setpointRpm);
  const double targetPwm =
      constrain(withDeadzone, static_cast<double>(PID_PWM_MIN),
                static_cast<double>(PID_PWM_MAX));
  // Smooth PWM transition under load so PWM chart doesn't chatter between 50ms ticks
  const double limited =
      (fabs(m.pwmCommand) >= 5.0)
          ? constrain(0.30 * m.pwmCommand + 0.70 * targetPwm,
                      static_cast<double>(PID_PWM_MIN),
                      static_cast<double>(PID_PWM_MAX))
          : targetPwm;

  if (!isfinite(error) || !isfinite(limited)) {
    resetMotorPidState(m);
    setMotorOutput(m, 0.0);
    return false;
  }

  m.lastFF = ffTerm;
  m.lastP = pTerm;
  m.lastI = m.integral;
  m.lastD = dTerm;
  m.prevError = error;
  m.prevRpmFilt = m.rpmFilt;
  setMotorOutput(m, limited);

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
      "# [SELF-TEST] >>> Step %s | SideA[IN1=%d,IN2=%d] | SideB[IN3=%d,IN4=%d]\n",
      st.name, motorA.lastDutyIn1, motorA.lastDutyIn2, motorB.lastDutyIn1,
      motorB.lastDutyIn2);
}

void printSelfTestSummary() {
  dualPrintln("# ==================== SELF-TEST DIAGNOSTIC SUMMARY ====================");
  dualPrintf(
      "# 1) When SIDE A / CH1 (OUT1/2, GPIO%d/%d) ran:\n"
      "#    - CH1_FWD: EncA(GPIO%d/%d) delta = %+ld | EncB(GPIO%d/%d) delta = %+ld\n"
      "#    - CH1_REV: EncA(GPIO%d/%d) delta = %+ld | EncB(GPIO%d/%d) delta = %+ld\n",
      motorA.pinIn1, motorA.pinIn2, motorA.pinEncA, motorA.pinEncB,
      ch1FwdDeltaEncA, motorB.pinEncA, motorB.pinEncB, ch1FwdDeltaEncB,
      motorA.pinEncA, motorA.pinEncB, ch1RevDeltaEncA, motorB.pinEncA,
      motorB.pinEncB, ch1RevDeltaEncB);
  dualPrintf(
      "# 2) When SIDE B / CH2 (OUT3/4, GPIO%d/%d) ran:\n"
      "#    - CH2_FWD: EncA(GPIO%d/%d) delta = %+ld | EncB(GPIO%d/%d) delta = %+ld\n"
      "#    - CH2_REV: EncA(GPIO%d/%d) delta = %+ld | EncB(GPIO%d/%d) delta = %+ld\n",
      motorB.pinIn1, motorB.pinIn2, motorA.pinEncA, motorA.pinEncB,
      ch2FwdDeltaEncA, motorB.pinEncA, motorB.pinEncB, ch2FwdDeltaEncB,
      motorA.pinEncA, motorA.pinEncB, ch2RevDeltaEncA, motorB.pinEncA,
      motorB.pinEncB, ch2RevDeltaEncB);
  dualPrintln("# ======================================================================");
}

void startSelfTest() {
  resetMotorPidState(motorA);
  resetMotorPidState(motorB);
  controlMode = MODE_SELF_TEST;
  ch1FwdDeltaEncA = ch1FwdDeltaEncB = 0;
  ch1RevDeltaEncA = ch1RevDeltaEncB = 0;
  ch2FwdDeltaEncA = ch2RevDeltaEncB = 0;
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

void formatSideLoadStatus(const MotorChannel &m, char *outBuf, size_t cap) {
  const double absPwm = fabs(m.pwmCommand);
  if (absPwm < 5.0) {
    snprintf(outBuf, cap, "DANG DUNG (PWM=0)");
    return;
  }
  if (!m.hasEncoderFeedback) {
    snprintf(outBuf, cap,
             "CHAY 70%% MAC DINH (Khong co luc can -> ON DINH %.1f RPM @ PWM=%d)",
             m.rpmFilt, MOTOR_RUN_PWM);
    return;
  }
  if (controlMode == MODE_PID || controlMode == MODE_AUTOTEST) {
    const double rpmDrop = m.setpointRpm - m.rpmFilt;
    const double pidBoost = m.lastP + m.lastI;
    if (absPwm >= 245.0 && rpmDrop > 10.0) {
      snprintf(outBuf, cap,
               ">>> [MAX 100%% XUNG] CO LUC CAN LON: RPM %.1f->%.1f (-%.1f) -> Tang PWM +%.0f! <<<",
               m.setpointRpm, m.rpmFilt, rpmDrop, pidBoost);
      return;
    }
    if (rpmDrop >= 3.0 || pidBoost >= 8.0) {
      snprintf(outBuf, cap,
               ">>> CO LUC CAN: RPM %.1f->%.1f (-%.1f RPM) -> PID tang xung +%.0f PWM! <<<",
               m.setpointRpm, m.rpmFilt, fmax(0.0, rpmDrop), fmax(0.0, pidBoost));
      return;
    }
    snprintf(outBuf, cap,
             "CHAY 70%% MAC DINH (Khong co luc can -> ON DINH %.1f RPM @ PWM=%d)",
             m.rpmFilt, MOTOR_RUN_PWM);
    return;
  }
  snprintf(outBuf, cap, "OPEN_LOOP (Xung co dinh)");
}

void printSidePulseReport(MotorChannel &m, long totalEncCount,
                          unsigned long edgA, unsigned long edgB,
                          int lvlA, int lvlB, const char *in1Name,
                          const char *in2Name) {
  const double pwm = m.pwmCommand;
  const double pct = (fabs(pwm) / 255.0) * 100.0;
  const char *dirStr = (pwm > 0.5) ? "FWD" : ((pwm < -0.5) ? "REV" : "STP");
  const double rpmErr = m.setpointRpm - m.rpmFilt;

  long d500 = totalEncCount - m.lastReportEncCount;
  const unsigned long totalEdges = edgA + edgB;
  const unsigned long dEdges500 = totalEdges - m.lastReportEdgesTotal;
  m.lastReportEncCount = totalEncCount;
  m.lastReportEdgesTotal = totalEdges;
  if (d500 == 0 && dEdges500 > 0) {
    d500 = static_cast<long>(dEdges500);
  }

  char statusText[112];
  formatSideLoadStatus(m, statusText, sizeof(statusText));

  dualPrintf(
      "#   SIDE %s (GPIO%2d/%2d): Xung PWM=%+4.0f/255 (%5.1f%% %s) [%s=%3d,%s=%3d] "
      "| PID[FF=%+4.0f P=%+4.0f I=%+4.0f D=%+3.0f] "
      "| SP=%5.1f | RPM=%5.1f (lech %+5.1f) "
      "| Xung Enc%s(%d,%d): cnt=%6ld (d=%+4ld/0.5s, edg=%lu/%lu, lvl=%d/%d) "
      "| %s\n",
      m.label, m.pinIn1, m.pinIn2, pwm, pct, dirStr, in1Name, m.lastDutyIn1,
      in2Name, m.lastDutyIn2, m.lastFF, m.lastP, m.lastI, m.lastD,
      m.setpointRpm, m.rpmFilt, -rpmErr, m.label, m.pinEncA, m.pinEncB,
      totalEncCount, d500, edgA, edgB, lvlA, lvlB, statusText);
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

  dualPrintf("# -------------------- [t=%6.1fs | MODE=%s %s] --------------------\n",
             millis() / 1000.0, modeToString(controlMode), subState);
  printSidePulseReport(motorA, readEncoderCountA(), e4, e5, lvl4, lvl5, "IN1", "IN2");
  printSidePulseReport(motorB, readEncoderCountB(), e6, e7, lvl6, lvl7, "IN3", "IN4");

  bool foundOtherPin = false;
  for (int i = 0; i < kScanPinCount; ++i) {
    if (scanToggleCount[i] >= 10) {
      if (!foundOtherPin) {
        dualPrintf("#   [GPIO SCANNER] Phat hien xung Encoder tren chan khac: ");
        foundOtherPin = true;
      }
      dualPrintf("GPIO%d(%lu xung) ", kScanPins[i], scanToggleCount[i]);
    }
  }
  if (foundOtherPin) {
    dualPrintln("");
  }
}

void printStatus() {
  dualPrintln("# ===================================================================");
  dualPrintf("# MODE: %s | LPF_ALPHA: %.2f | DT: %.4f s | HB=%d PLOT=%d\n",
             modeToString(controlMode), lpfAlpha, lastPidDt,
             heartbeatEnabled ? 1 : 0, teleplotEnabled ? 1 : 0);
  printHeartbeat();
  dualPrintln("# ===================================================================");
}

void printHelp() {
  dualPrintln("# ---------------- ESP32-S3 DUAL JGB37-545 COMMANDS ----------------");
  dualPrintln("# pct=X / pcta=X / pctb=X : Set power % (-100..100%, default 70%)");
  dualPrintln("# pwm=X / pwma=X / pwmb=X : Open-loop PWM (-255..255, 70% = 179)");
  dualPrintln("# sp=X / spa=X / spb=X : Set target PID RPM (test luc can!)");
  dualPrintln("# selftest             : Run CH1 Fwd/Rev -> CH2 Fwd/Rev -> Both test");
  dualPrintln("# stop / status / help : Stop motors, print status, or print help");
  dualPrintln("# zero                 : Zero BOTH encoders & stop motors for cal");
  dualPrintln("# caldone=N            : Calibrate CPR & sign after N hand turns");
  dualPrintln("# cpr=X / cpra=X / cprb=X : Set CPR for both, Side A, or Side B");
  dualPrintln("# dirflip / dirflipa / dirflipb : Flip encoder direction sign");
  dualPrintln("# kp=X ki=X kd=X ff=X dz=X alpha=X : Tune PID for both motors");
  dualPrintln("# autotest / autotesta / autotestb : 5-stage PID step test");
  dualPrintln("# hb=1 / hb=0          : Enable/disable 500ms Per-Side Pulse log");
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
  m.hasEncoderFeedback = true;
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
      motorA.activeInTest = true;
      motorB.activeInTest = true;
      resetMotorPidState(motorA);
      resetMotorPidState(motorB);
      controlMode = MODE_PID;
      dualPrintf("# [OK] MODE_PID enabled (spA=%.1f, spB=%.1f RPM)\n",
                 motorA.setpointRpm, motorB.setpointRpm);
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

  if (name == "pct") {
    const double pct = constrain(value, -100.0, 100.0);
    const double p = lround((pct / 100.0) * 255.0);
    motorA.openLoopPwm = motorB.openLoopPwm = p;
    motorA.kff = motorB.kff = (fabs(motorA.setpointRpm) > 1.0)
                                  ? (fabs(p) / fabs(motorA.setpointRpm))
                                  : PID_KFF;
    setMotorOutput(motorA, p);
    setMotorOutput(motorB, p);
    dualPrintf("# [OK] Default Power (A&B) = %.1f%% (PWM = %.0f/255)\n", pct, p);
  } else if (name == "pcta") {
    const double pct = constrain(value, -100.0, 100.0);
    const double p = lround((pct / 100.0) * 255.0);
    motorA.openLoopPwm = p;
    motorA.kff = (fabs(motorA.setpointRpm) > 1.0)
                     ? (fabs(p) / fabs(motorA.setpointRpm))
                     : PID_KFF;
    setMotorOutput(motorA, p);
    dualPrintf("# [OK] Power Side A = %.1f%% (PWM = %.0f/255)\n", pct, p);
  } else if (name == "pctb") {
    const double pct = constrain(value, -100.0, 100.0);
    const double p = lround((pct / 100.0) * 255.0);
    motorB.openLoopPwm = p;
    motorB.kff = (fabs(motorB.setpointRpm) > 1.0)
                     ? (fabs(p) / fabs(motorB.setpointRpm))
                     : PID_KFF;
    setMotorOutput(motorB, p);
    dualPrintf("# [OK] Power Side B = %.1f%% (PWM = %.0f/255)\n", pct, p);
  } else if (name == "kp" && value >= 0.0) {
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
    motorA.userManualSetpoint = motorB.userManualSetpoint = true;
    motorA.baselineLocked = motorB.baselineLocked = true;
    motorA.activeInTest = motorB.activeInTest = true;
    if (controlMode != MODE_PID) {
      resetMotorPidState(motorA);
      resetMotorPidState(motorB);
      controlMode = MODE_PID;
    }
    dualPrintf("# [OK] setpointRpm (A&B) = %.2f RPM (MODE=PID)\n", value);
  } else if (name == "spa") {
    motorA.setpointRpm = value;
    motorA.userManualSetpoint = true;
    motorA.baselineLocked = true;
    motorA.activeInTest = true;
    if (controlMode != MODE_PID) {
      resetMotorPidState(motorA);
      controlMode = MODE_PID;
    }
    dualPrintf("# [OK] setpointRpmA = %.2f RPM (spB=%.2f)\n",
               motorA.setpointRpm, motorB.setpointRpm);
  } else if (name == "spb") {
    motorB.setpointRpm = value;
    motorB.userManualSetpoint = true;
    motorB.baselineLocked = true;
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
    dualPrintf("# [OK] MODE_OPEN_LOOP pwm (A&B) = %.0f (%.1f%%)\n", p,
               (fabs(p) / 255.0) * 100.0);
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
  Serial.setTxTimeoutMs(0);
  Serial0.begin(115200);
#endif

  pinMode(ENCODER_A_CHA_PIN, INPUT_PULLUP);
  pinMode(ENCODER_A_CHB_PIN, INPUT_PULLUP);
  pinMode(ENCODER_B_CHA_PIN, INPUT_PULLUP);
  pinMode(ENCODER_B_CHB_PIN, INPUT_PULLUP);
  initCandidatePinScanner();

  initMotorPwm(motorA);
  initMotorPwm(motorB);

  attachInterrupt(digitalPinToInterrupt(ENCODER_A_CHA_PIN), onEncoderAChange, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENCODER_A_CHB_PIN), onEncoderAChBEdge, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENCODER_B_CHA_PIN), onEncoderBChange, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENCODER_B_CHB_PIN), onEncoderBChBEdge, CHANGE);

  for (int i = 1; i <= 4; ++i) {
    delay(500);
    dualPrintf("# [BOOT %d/4] ESP32-S3 (N16R8) Dual-USB Serial Ready @ 115200 baud...\n", i);
  }

  dualPrintln("# ===================================================================");
  dualPrintln("# ESP32-S3 + L298N + 2x JGB37-545 (12V 200RPM) — 70% Default Power Test");
  dualPrintf("# SIDE A (CH1 OUT1/2): IN1=GPIO%d, IN2=GPIO%d | EncA=GPIO%d, GPIO%d\n",
             motorA.pinIn1, motorA.pinIn2, motorA.pinEncA, motorA.pinEncB);
  dualPrintf("# SIDE B (CH2 OUT3/4): IN3=GPIO%d, IN4=GPIO%d | EncB=GPIO%d, GPIO%d\n",
             motorB.pinIn1, motorB.pinIn2, motorB.pinEncA, motorB.pinEncB);
  dualPrintf("# DEFAULT POWER: %.1f%% (PWM = %d / 255)\n",
             MOTOR_DEFAULT_POWER_PCT, MOTOR_RUN_PWM);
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
    dualPrintf(
        "# [START] Running at 70%% default power (PWM=%d/255, SP=%.1f RPM).\n"
        "# -> Use 'pct=X' (e.g. pct=50, pct=70) to adjust power %% anytime!\n",
        MOTOR_RUN_PWM, motorA.setpointRpm);
  } else {
    controlMode = MODE_OPEN_LOOP;
    setMotorOutput(motorA, motorA.openLoopPwm);
    setMotorOutput(motorB, motorB.openLoopPwm);
  }
}

void loop() {
  static TickType_t lastWakeTime = xTaskGetTickCount();
  pollSerialInput();
  pollCandidatePinScanner();
  const uint32_t now = micros();

  if (static_cast<uint32_t>(now - lastRpmTimeUs) >= RPM_SAMPLE_TIME_US) {
    const uint32_t elapsedUs = now - lastRpmTimeUs;
    const double dt = static_cast<double>(elapsedUs) / 1000000.0;

    unsigned long curEdgA_ChA, curEdgA_ChB, curEdgB_ChA, curEdgB_ChB;
    portENTER_CRITICAL(&encoderMuxA);
    curEdgA_ChA = edgesA_ChA;
    curEdgA_ChB = edgesA_ChB;
    portEXIT_CRITICAL(&encoderMuxA);
    portENTER_CRITICAL(&encoderMuxB);
    curEdgB_ChA = edgesB_ChA;
    curEdgB_ChB = edgesB_ChB;
    portEXIT_CRITICAL(&encoderMuxB);

    sampleMotorRpm(motorA, readEncoderCountA(), curEdgA_ChA, curEdgA_ChB, dt);
    sampleMotorRpm(motorB, readEncoderCountB(), curEdgB_ChA, curEdgB_ChB, dt);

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
      motorA.lastFF = motorA.openLoopPwm;
      motorA.lastP = motorA.lastI = motorA.lastD = 0.0;
      motorB.lastFF = motorB.openLoopPwm;
      motorB.lastP = motorB.lastI = motorB.lastD = 0.0;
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
    const double pctA = (fabs(motorA.pwmCommand) / 255.0) * 100.0;
    const double pctB = (fabs(motorB.pwmCommand) / 255.0) * 100.0;
    const double boostA = motorA.lastP + motorA.lastI;
    const double boostB = motorB.lastP + motorB.lastI;

    dualPrintf(
        ">sp_a:%.2f\n>rpm_a:%.2f\n>pwm_a:%.0f\n>pct_a:%.1f\n>pid_boost_a:%.1f\n>pulse_hz_a:%.1f\n>enc_a:%ld\n"
        ">sp_b:%.2f\n>rpm_b:%.2f\n>pwm_b:%.0f\n>pct_b:%.1f\n>pid_boost_b:%.1f\n>pulse_hz_b:%.1f\n>enc_b:%ld\n",
        spA, motorA.rpmFilt, motorA.pwmCommand, pctA, boostA,
        motorA.loadPulseHzFilt, readEncoderCountA(),
        spB, motorB.rpmFilt, motorB.pwmCommand, pctB, boostB,
        motorB.loadPulseHzFilt, readEncoderCountB());
  }

  vTaskDelayUntil(&lastWakeTime, pdMS_TO_TICKS(1));
}
