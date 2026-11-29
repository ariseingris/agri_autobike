#include "motor_hw.h"

#include <Arduino.h>
#include <driver/gpio.h>
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "config.h"
#include "net_ota_ws.h"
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
    Serial0.write(reinterpret_cast<const uint8_t *>(buf), len);
  }
#endif
}

void dualPrintln(const char *msg) {
  const size_t len = strlen(msg);
  writeDualSerial(msg, len, true);
  writeDualSerial("\n", 1, true);
  wsEnqueueLogLine(msg);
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
    wsEnqueueLogLine(buf);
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
// 2. 4x GRAY-CODE QUADRATURE ENCODER ISR + PER-PIN EDGE DIAGNOSTICS
// ============================================================================
// State bits: (ChA << 1) | ChB. Index: (prevState << 2) | currState.
// Forward (+1): ChA rising while ChB=1 (01->11->10->00->01).
// Single-pin bounce (e.g. 00->10->00) produces -1 then +1 = 0 net count.
static const int8_t DRAM_ATTR kQuadTable[16] = {
    0,  1, -1,  0,
   -1,  0,  0,  1,
    1,  0,  0, -1,
    0, -1,  1,  0
};

static volatile long encoderCountA = 0;
static volatile unsigned long edgesA_ChA = 0;
static volatile unsigned long edgesA_ChB = 0;
static volatile uint8_t prevQuadStateA = 0;
static portMUX_TYPE encoderMuxA = portMUX_INITIALIZER_UNLOCKED;

static volatile long encoderCountB = 0;
static volatile unsigned long edgesB_ChA = 0;
static volatile unsigned long edgesB_ChB = 0;
static volatile uint8_t prevQuadStateB = 0;
static portMUX_TYPE encoderMuxB = portMUX_INITIALIZER_UNLOCKED;

static inline uint8_t IRAM_ATTR readPairStateA() {
  const uint8_t a = static_cast<uint8_t>(
      gpio_get_level(static_cast<gpio_num_t>(ENCODER_A_CHA_PIN)) & 1);
  const uint8_t b = static_cast<uint8_t>(
      gpio_get_level(static_cast<gpio_num_t>(ENCODER_A_CHB_PIN)) & 1);
  return static_cast<uint8_t>((a << 1) | b);
}

static inline uint8_t IRAM_ATTR readPairStateB() {
  const uint8_t a = static_cast<uint8_t>(
      gpio_get_level(static_cast<gpio_num_t>(ENCODER_B_CHA_PIN)) & 1);
  const uint8_t b = static_cast<uint8_t>(
      gpio_get_level(static_cast<gpio_num_t>(ENCODER_B_CHB_PIN)) & 1);
  return static_cast<uint8_t>((a << 1) | b);
}

static void IRAM_ATTR onEncoderAChA() {
  portENTER_CRITICAL_ISR(&encoderMuxA);
  edgesA_ChA++;
  const uint8_t curr = readPairStateA();
  encoderCountA += kQuadTable[(prevQuadStateA << 2) | curr];
  prevQuadStateA = curr;
  portEXIT_CRITICAL_ISR(&encoderMuxA);
}

static void IRAM_ATTR onEncoderAChB() {
  portENTER_CRITICAL_ISR(&encoderMuxA);
  edgesA_ChB++;
  const uint8_t curr = readPairStateA();
  encoderCountA += kQuadTable[(prevQuadStateA << 2) | curr];
  prevQuadStateA = curr;
  portEXIT_CRITICAL_ISR(&encoderMuxA);
}

static void IRAM_ATTR onEncoderBChA() {
  portENTER_CRITICAL_ISR(&encoderMuxB);
  edgesB_ChA++;
  const uint8_t curr = readPairStateB();
  encoderCountB += kQuadTable[(prevQuadStateB << 2) | curr];
  prevQuadStateB = curr;
  portEXIT_CRITICAL_ISR(&encoderMuxB);
}

static void IRAM_ATTR onEncoderBChB() {
  portENTER_CRITICAL_ISR(&encoderMuxB);
  edgesB_ChB++;
  const uint8_t curr = readPairStateB();
  encoderCountB += kQuadTable[(prevQuadStateB << 2) | curr];
  prevQuadStateB = curr;
  portEXIT_CRITICAL_ISR(&encoderMuxB);
}

void initEncoderHardware() {
  pinMode(ENCODER_A_CHA_PIN, INPUT_PULLUP);
  pinMode(ENCODER_A_CHB_PIN, INPUT_PULLUP);
  pinMode(ENCODER_B_CHA_PIN, INPUT_PULLUP);
  pinMode(ENCODER_B_CHB_PIN, INPUT_PULLUP);

  prevQuadStateA = readPairStateA();
  prevQuadStateB = readPairStateB();

  attachInterrupt(digitalPinToInterrupt(ENCODER_A_CHA_PIN), onEncoderAChA, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENCODER_A_CHB_PIN), onEncoderAChB, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENCODER_B_CHA_PIN), onEncoderBChA, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENCODER_B_CHB_PIN), onEncoderBChB, CHANGE);
}

void detachEncoderInterrupts() {
  detachInterrupt(digitalPinToInterrupt(ENCODER_A_CHA_PIN));
  detachInterrupt(digitalPinToInterrupt(ENCODER_A_CHB_PIN));
  detachInterrupt(digitalPinToInterrupt(ENCODER_B_CHA_PIN));
  detachInterrupt(digitalPinToInterrupt(ENCODER_B_CHB_PIN));
}

EncoderSnapshot takeEncoderSnapshotA() {
  EncoderSnapshot snap;
  portENTER_CRITICAL(&encoderMuxA);
  snap.count = encoderCountA;
  snap.edgesA = edgesA_ChA;
  snap.edgesB = edgesA_ChB;
  portEXIT_CRITICAL(&encoderMuxA);
  return snap;
}

EncoderSnapshot takeEncoderSnapshotB() {
  EncoderSnapshot snap;
  portENTER_CRITICAL(&encoderMuxB);
  snap.count = encoderCountB;
  snap.edgesA = edgesB_ChA;
  snap.edgesB = edgesB_ChB;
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
  m.lastEdgesA = 0;
  m.lastEdgesB = 0;
  m.deltaEdgesA = 0;
  m.deltaEdgesB = 0;
  m.lastReportEdgesA = 0;
  m.lastReportEdgesB = 0;
  m.encoderDelta = 0;
  m.rawPulseHz = 0.0;
  m.loadPulseHzFilt = 0.0;
  m.rpm = 0.0;
  m.rpmFilt = 0.0;
}

void zeroEncoders(bool zeroA, bool zeroB) {
  if (zeroA) {
    portENTER_CRITICAL(&encoderMuxA);
    encoderCountA = 0;
    edgesA_ChA = 0;
    edgesA_ChB = 0;
    prevQuadStateA = readPairStateA();
    portEXIT_CRITICAL(&encoderMuxA);
    resetMotorEncoderRuntime(motorA);
  }
  if (zeroB) {
    portENTER_CRITICAL(&encoderMuxB);
    encoderCountB = 0;
    edgesB_ChA = 0;
    edgesB_ChB = 0;
    prevQuadStateB = readPairStateB();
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
  const long hwSignedPwm = signedPwm * ((m.motorPwmSign >= 0) ? 1L : -1L);
  const int pwm = static_cast<int>(labs(hwSignedPwm));

  if (pwm == 0) {
    writeMotorPwm(m, 0, 0);
  } else if (hwSignedPwm > 0) {
    writeMotorPwm(m, pwm, 0);
  } else {
    writeMotorPwm(m, 0, pwm);
  }
}

// ============================================================================
// 5. MOTOR CHANNEL HELPERS
// ============================================================================
void initMotorChannelDefaults() {
  initPidADefaults();
  initPidBDefaults();
}

const char *modeToString(ControlMode m) {
  switch (m) {
    case MODE_STOP:
      return "STOP";
    case MODE_OPEN_LOOP:
      return "OPEN_LOOP";
    case MODE_CALIBRATE:
      return "CALIBRATE";
    case MODE_SELF_TEST:
      return "SELF_TEST";
    case MODE_PID:
      return "PID";
    case MODE_OTA:
      return "OTA";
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

void stopAllMotors(ControlMode nextMode) {
  resetPidA();
  resetPidB();
  resetSyncReference();
  setMotorOutput(motorA, 0.0);
  setMotorOutput(motorB, 0.0);
  controlMode = nextMode;
}
