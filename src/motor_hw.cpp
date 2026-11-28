#include "motor_hw.h"

#include <Arduino.h>
#include <driver/gpio.h>
#include <driver/pcnt.h>
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "config.h"
#include "pid_a.h"
#include "pid_b.h"

// ============================================================================
// 1. DUAL-USB SERIAL (Native USB CDC + UART0 CH343 Bridge)
// ============================================================================
void writeDualSerial(const char *buf, size_t len, bool mirrorToUart0) {
  if (len == 0) {
    return;
  }
  Serial.write(reinterpret_cast<const uint8_t *>(buf), len);
#if DUAL_USB_UART_SERIAL
  if (mirrorToUart0) {
    // Serial0 uses a 2048-byte async UART TX ringbuffer (configured in setup()),
    // so writing complete Teleplot & Heartbeat packets never truncates or stalls loop().
    Serial0.write(reinterpret_cast<const uint8_t *>(buf), len);
  }
#endif
}

void dualPrintln(const char *msg) {
  const size_t len = strlen(msg);
  writeDualSerial(msg, len, true);
  writeDualSerial("\n", 1, true);
}

void dualPrintf(const char *fmt, ...) {
  char buf[480];
  va_list args;
  va_start(args, fmt);
  const int n = vsnprintf(buf, sizeof(buf), fmt, args);
  va_end(args);
  if (n > 0) {
    const size_t len = (static_cast<size_t>(n) < sizeof(buf))
                           ? static_cast<size_t>(n)
                           : (sizeof(buf) - 1);
    writeDualSerial(buf, len, true);
  }
}

void teleplotPrintf(const char *fmt, ...) {
  char buf[512];
  va_list args;
  va_start(args, fmt);
  const int n = vsnprintf(buf, sizeof(buf), fmt, args);
  va_end(args);
  if (n > 0) {
    const size_t len = (static_cast<size_t>(n) < sizeof(buf))
                           ? static_cast<size_t>(n)
                           : (sizeof(buf) - 1);
    writeDualSerial(buf, len, MIRROR_TELEPLOT_TO_UART0);
  }
}

// ============================================================================
// 2. ESP32-S3 HARDWARE PCNT 4x QUADRATURE DECODER & ATOMIC SNAPSHOTS
// ============================================================================
static constexpr pcnt_unit_t kPcntUnitA = PCNT_UNIT_0;
static constexpr pcnt_unit_t kPcntUnitB = PCNT_UNIT_1;
static constexpr pcnt_unit_t kPcntRawUnitA = PCNT_UNIT_2;
static constexpr pcnt_unit_t kPcntRawUnitB = PCNT_UNIT_3;
static constexpr int16_t kPcntHighLimit = 30000;
static constexpr int16_t kPcntLowLimit = -30000;
static constexpr int16_t kPcntRecenterThreshold = 20000;

static long encoderCountA = 0;
static int16_t lastHwCountA = 0;
static int16_t lastRawHwCountA = 0;
static unsigned long rawEdgesA = 0;
static portMUX_TYPE encoderMuxA = portMUX_INITIALIZER_UNLOCKED;

static long encoderCountB = 0;
static int16_t lastHwCountB = 0;
static int16_t lastRawHwCountB = 0;
static unsigned long rawEdgesB = 0;
static portMUX_TYPE encoderMuxB = portMUX_INITIALIZER_UNLOCKED;

static void checkPcntErr(pcnt_unit_t unit, esp_err_t err) {
  if (err != ESP_OK) {
    dualPrintf("# [ERR] PCNT unit %d init failed (err=%d)\n",
               static_cast<int>(unit), static_cast<int>(err));
  }
}

static void configurePcntQuadUnit(pcnt_unit_t unit, int pinA, int pinB) {
  // Channel 0: pulse = ChA, ctrl = ChB
  // Preserves exact sign convention: ChA rising while ChB=HIGH -> +1, ChB=LOW -> -1
  pcnt_config_t ch0 = {};
  ch0.pulse_gpio_num = pinA;
  ch0.ctrl_gpio_num = pinB;
  ch0.unit = unit;
  ch0.channel = PCNT_CHANNEL_0;
  ch0.pos_mode = PCNT_COUNT_INC;
  ch0.neg_mode = PCNT_COUNT_DEC;
  ch0.lctrl_mode = PCNT_MODE_REVERSE;
  ch0.hctrl_mode = PCNT_MODE_KEEP;
  ch0.counter_h_lim = kPcntHighLimit;
  ch0.counter_l_lim = kPcntLowLimit;
  checkPcntErr(unit, pcnt_unit_config(&ch0));

  // Channel 1: pulse = ChB, ctrl = ChA (full 4x quadrature decoding in silicon)
  pcnt_config_t ch1 = {};
  ch1.pulse_gpio_num = pinB;
  ch1.ctrl_gpio_num = pinA;
  ch1.unit = unit;
  ch1.channel = PCNT_CHANNEL_1;
  ch1.pos_mode = PCNT_COUNT_DEC;
  ch1.neg_mode = PCNT_COUNT_INC;
  ch1.lctrl_mode = PCNT_MODE_REVERSE;
  ch1.hctrl_mode = PCNT_MODE_KEEP;
  ch1.counter_h_lim = kPcntHighLimit;
  ch1.counter_l_lim = kPcntLowLimit;
  checkPcntErr(unit, pcnt_unit_config(&ch1));

  // Hardware APB glitch filter rejects brush/PWM EMI spikes (< 12.5 us @ 1000 APB cycles)
  const uint16_t filterVal =
      (ENCODER_PCNT_FILTER_APB_CYCLES > 1023) ? 1023 : ENCODER_PCNT_FILTER_APB_CYCLES;
  checkPcntErr(unit, pcnt_set_filter_value(unit, filterVal));
  checkPcntErr(unit, pcnt_filter_enable(unit));

  pcnt_counter_pause(unit);
  pcnt_counter_clear(unit);
  pcnt_counter_resume(unit);
}

static void configurePcntRawEdgeUnit(pcnt_unit_t unit, int pinA, int pinB) {
  pcnt_config_t ch0 = {};
  ch0.pulse_gpio_num = pinA;
  ch0.ctrl_gpio_num = PCNT_PIN_NOT_USED;
  ch0.unit = unit;
  ch0.channel = PCNT_CHANNEL_0;
  ch0.pos_mode = PCNT_COUNT_INC;
  ch0.neg_mode = PCNT_COUNT_INC;
  ch0.lctrl_mode = PCNT_MODE_KEEP;
  ch0.hctrl_mode = PCNT_MODE_KEEP;
  ch0.counter_h_lim = kPcntHighLimit;
  ch0.counter_l_lim = kPcntLowLimit;
  checkPcntErr(unit, pcnt_unit_config(&ch0));

  pcnt_config_t ch1 = {};
  ch1.pulse_gpio_num = pinB;
  ch1.ctrl_gpio_num = PCNT_PIN_NOT_USED;
  ch1.unit = unit;
  ch1.channel = PCNT_CHANNEL_1;
  ch1.pos_mode = PCNT_COUNT_INC;
  ch1.neg_mode = PCNT_COUNT_INC;
  ch1.lctrl_mode = PCNT_MODE_KEEP;
  ch1.hctrl_mode = PCNT_MODE_KEEP;
  ch1.counter_h_lim = kPcntHighLimit;
  ch1.counter_l_lim = kPcntLowLimit;
  checkPcntErr(unit, pcnt_unit_config(&ch1));

  const uint16_t filterVal =
      (ENCODER_PCNT_FILTER_APB_CYCLES > 1023) ? 1023 : ENCODER_PCNT_FILTER_APB_CYCLES;
  checkPcntErr(unit, pcnt_set_filter_value(unit, filterVal));
  checkPcntErr(unit, pcnt_filter_enable(unit));

  pcnt_counter_pause(unit);
  pcnt_counter_clear(unit);
  pcnt_counter_resume(unit);
}

static void enableEncoderPullups(int pin) {
  gpio_pullup_en(static_cast<gpio_num_t>(pin));
  gpio_pulldown_dis(static_cast<gpio_num_t>(pin));
}

void initEncoderHardware() {
  configurePcntQuadUnit(kPcntUnitA, ENCODER_A_CHA_PIN, ENCODER_A_CHB_PIN);
  configurePcntRawEdgeUnit(kPcntRawUnitA, ENCODER_A_CHA_PIN, ENCODER_A_CHB_PIN);
  configurePcntQuadUnit(kPcntUnitB, ENCODER_B_CHA_PIN, ENCODER_B_CHB_PIN);
  configurePcntRawEdgeUnit(kPcntRawUnitB, ENCODER_B_CHA_PIN, ENCODER_B_CHB_PIN);

  // Keep internal pull-ups enabled after both PCNT quad & raw units attach to the GPIO matrix
  enableEncoderPullups(ENCODER_A_CHA_PIN);
  enableEncoderPullups(ENCODER_A_CHB_PIN);
  enableEncoderPullups(ENCODER_B_CHA_PIN);
  enableEncoderPullups(ENCODER_B_CHB_PIN);
}

static long readPcntDeltaWithRecenter(pcnt_unit_t unit, int16_t &lastHwCount) {
  int16_t hwCnt = 0;
  pcnt_get_counter_value(unit, &hwCnt);
  long delta = static_cast<long>(hwCnt - lastHwCount);
  if (hwCnt >= kPcntRecenterThreshold || hwCnt <= -kPcntRecenterThreshold) {
    pcnt_counter_pause(unit);
    pcnt_get_counter_value(unit, &hwCnt);
    delta = static_cast<long>(hwCnt - lastHwCount);
    pcnt_counter_clear(unit);
    pcnt_counter_resume(unit);
    lastHwCount = 0;
  } else {
    lastHwCount = hwCnt;
  }
  return delta;
}

EncoderSnapshot takeEncoderSnapshotA() {
  EncoderSnapshot snap;
  portENTER_CRITICAL(&encoderMuxA);
  const long delta = readPcntDeltaWithRecenter(kPcntUnitA, lastHwCountA);
  if (delta != 0) {
    encoderCountA += delta;
  }
  const long rawDelta = readPcntDeltaWithRecenter(kPcntRawUnitA, lastRawHwCountA);
  if (rawDelta > 0) {
    rawEdgesA += static_cast<unsigned long>(rawDelta);
  }
  snap.count = encoderCountA;
  snap.rawEdges = rawEdgesA;
  portEXIT_CRITICAL(&encoderMuxA);
  return snap;
}

EncoderSnapshot takeEncoderSnapshotB() {
  EncoderSnapshot snap;
  portENTER_CRITICAL(&encoderMuxB);
  const long delta = readPcntDeltaWithRecenter(kPcntUnitB, lastHwCountB);
  if (delta != 0) {
    encoderCountB += delta;
  }
  const long rawDelta = readPcntDeltaWithRecenter(kPcntRawUnitB, lastRawHwCountB);
  if (rawDelta > 0) {
    rawEdgesB += static_cast<unsigned long>(rawDelta);
  }
  snap.count = encoderCountB;
  snap.rawEdges = rawEdgesB;
  portEXIT_CRITICAL(&encoderMuxB);
  return snap;
}

long readEncoderCountA() {
  return takeEncoderSnapshotA().count;
}

long readEncoderCountB() {
  return takeEncoderSnapshotB().count;
}

static void resetMotorEncoderRuntime(MotorChannel &m) {
  m.lastEncoderCount = 0;
  m.lastReportEncCount = 0;
  m.lastRawEdges = 0;
  m.deltaRawEdges = 0;
  m.lastReportRawEdges = 0;
  m.rawPulseHz = 0.0;
  m.loadPulseHzFilt = 0.0;
  m.encoderDelta = 0;
  m.rpm = 0.0;
  m.rpmFilt = 0.0;
  m.prevRpmFilt = 0.0;
  m.kfRpm = 0.0;
  m.kfInitialized = false;
  m.hasEncoderFeedback = false;
  m.noPulseTimeSec = 0.0;
  m.encoderFault = false;
  m.encoderFaultHalted = false;
  m.polarityFault = false;
  m.startupRampTimerSec = 0.0;
}

static void resetPcntUnit(pcnt_unit_t unit) {
  pcnt_counter_pause(unit);
  pcnt_counter_clear(unit);
  pcnt_counter_resume(unit);
}

void zeroEncoders(bool zeroA, bool zeroB) {
  if (zeroA) {
    portENTER_CRITICAL(&encoderMuxA);
    resetPcntUnit(kPcntUnitA);
    resetPcntUnit(kPcntRawUnitA);
    lastHwCountA = 0;
    lastRawHwCountA = 0;
    encoderCountA = 0;
    rawEdgesA = 0;
    portEXIT_CRITICAL(&encoderMuxA);
    resetMotorEncoderRuntime(motorA);
  }
  if (zeroB) {
    portENTER_CRITICAL(&encoderMuxB);
    resetPcntUnit(kPcntUnitB);
    resetPcntUnit(kPcntRawUnitB);
    lastHwCountB = 0;
    lastRawHwCountB = 0;
    encoderCountB = 0;
    rawEdgesB = 0;
    portEXIT_CRITICAL(&encoderMuxB);
    resetMotorEncoderRuntime(motorB);
  }
  for (int i = 0; i < kScanPinCount; ++i) {
    scanToggleCount[i] = 0;
  }
}

// ============================================================================
// 3. OPTIONAL GPIO SCANNER (excludes ESP32-S3 strapping pins GPIO 0, 3, 45, 46)
// ============================================================================
const int kScanPins[] = {15, 16, 17, 18, 8, 9, 10, 11, 12, 13, 14, 40, 39, 38};
const int kScanPinCount = sizeof(kScanPins) / sizeof(kScanPins[0]);
static int lastScanLevel[14] = {0};
unsigned long scanToggleCount[14] = {0};
bool pinScannerEnabled = ENABLE_CANDIDATE_PIN_SCANNER;
bool pinScannerInitialized = false;

void initCandidatePinScanner() {
  for (int i = 0; i < kScanPinCount; ++i) {
    pinMode(kScanPins[i], INPUT_PULLUP);
    lastScanLevel[i] = gpio_get_level(static_cast<gpio_num_t>(kScanPins[i]));
    scanToggleCount[i] = 0;
  }
  pinScannerInitialized = true;
}

void pollCandidatePinScanner() {
  if (!pinScannerEnabled) {
    return;
  }
  if (!pinScannerInitialized) {
    initCandidatePinScanner();
  }
  for (int i = 0; i < kScanPinCount; ++i) {
    const int lvl = gpio_get_level(static_cast<gpio_num_t>(kScanPins[i]));
    if (lvl != lastScanLevel[i]) {
      lastScanLevel[i] = lvl;
      scanToggleCount[i]++;
    }
  }
}

// ============================================================================
// 4. PWM OUTPUT HELPERS
// ============================================================================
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
  const long signedPwm = lround(command);
  m.pwmCommand = static_cast<double>(signedPwm);
  const int pwm = static_cast<int>(labs(signedPwm));

  // Only zero the inactive channel so the active PWM pin never glitches to 0.
  if (pwm == 0) {
    writeMotorPwm(m, 0, 0);
  } else if (command > 0.0) {
    writeMotorPwm(m, pwm, 0);
  } else {
    writeMotorPwm(m, 0, pwm);
  }
}

// ============================================================================
// 5. MOTOR CHANNEL DEFAULTS, LABELS & PID DISPATCHERS
// ============================================================================
void initMotorChannelDefaults() {
  initPidADefaults();
  initPidBDefaults();
}

bool isClosedLoopPidMode(ControlMode m) {
  return (m == MODE_M2_STEP || m == MODE_M3_LOAD || m == MODE_M4_TRACK ||
          m == MODE_AUTOTEST);
}

const char *modeToString(ControlMode m) {
  switch (m) {
    case MODE_STOP:
      return "STOP";
    case MODE_M1_SWEEP:
      return "M1_OPENLOOP_DEADZONE_SWEEP";
    case MODE_M2_STEP:
      return "M2_NOLOAD_STEP_RESPONSE";
    case MODE_M3_LOAD:
      return "M3_LOAD_DISTURBANCE_PID";
    case MODE_M4_TRACK:
      return (m4WaveProfile == WAVE_SINE) ? "M4_SINE_TRACKING" : "M4_RAMP_TRACKING";
    case MODE_CALIBRATE:
      return "CALIBRATE";
    case MODE_OPEN_LOOP:
      return "OPEN_LOOP";
    case MODE_AUTOTEST:
      return "AUTOTEST";
    case MODE_SELF_TEST:
      return "SELF_TEST";
    case MODE_DIAG:
      return "OPEN_LOOP_DIAG";
    case MODE_SYSID:
      return "SYSID_FOPDT_OPENLOOP";
    default:
      return "UNKNOWN";
  }
}

const char *activeMotorsLabel() {
  if (motorA.activeInTest && motorB.activeInTest) {
    return "BOTH (A&B)";
  }
  if (motorA.activeInTest) {
    return "MOTOR A ONLY";
  }
  if (motorB.activeInTest) {
    return "MOTOR B ONLY";
  }
  return "NONE";
}

void checkOpenLoopPolarity(MotorChannel &m) {
  if (m.rpmValid && ((m.openLoopPwm >= 80.0 && m.rpmFilt < -5.0) ||
                     (m.openLoopPwm <= -80.0 && m.rpmFilt > 5.0))) {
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

void resetMotorPidState(MotorChannel &m) {
  if (&m == &motorA) {
    resetPidAState();
  } else {
    resetPidBState();
  }
}

void resetAllPidAndStop(ControlMode nextMode) {
  resetPidAState();
  resetPidBState();
  setMotorOutput(motorA, 0.0);
  setMotorOutput(motorB, 0.0);
  controlMode = nextMode;
}

void applySimcTuning(MotorChannel &m) {
  if (&m == &motorA) {
    applySimcTuningA();
  } else {
    applySimcTuningB();
  }
}
