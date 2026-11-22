#include <Arduino.h>
#include <Preferences.h>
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

void writeDualSerial(const char *buf, size_t len, bool mirrorToUart0 = true) {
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

enum ControlMode : int {
  MODE_STOP = 0,
  MODE_M1_SWEEP = 1,     // Mode 1: Open-Loop & Deadzone Sweep (0..255 step 10)
  MODE_M2_STEP = 2,      // Mode 2: No-Load Step Response (0 or 30% -> 65% RPM_max)
  MODE_M3_LOAD = 3,      // Mode 3: Load Disturbance Rejection (steady 65% RPM_max)
  MODE_M4_TRACK = 4,     // Mode 4: Ramp / Sine Tracking (35%..75% RPM_max)
  MODE_CALIBRATE = 5,    // Manual hand-turn CPR calibration (zero -> caldone=N)
  MODE_OPEN_LOOP = 6,    // Constant open-loop PWM (pwm=X)
  MODE_AUTOTEST = 7,     // Legacy 5-stage step test
  MODE_SELF_TEST = 8,    // 10-step hardware wiring verification
  MODE_DIAG = 9,         // Open-loop diagnostic raw counter logger (diag=255)
  MODE_SYSID = 10        // Open-loop FOPDT plant identification G(s) (sysid)
};

enum WaveProfile : int {
  WAVE_TRAPEZOID_RAMP = 0,
  WAVE_SINE = 1
};

struct EncoderSnapshot {
  long count;
  unsigned long edgesChA;
  unsigned long edgesChB;
  int64_t lastEdgeUs;
};

struct StepStage {
  double targetRpm;
  uint32_t durationMs;
};

constexpr int AUTOTEST_STAGE_COUNT = 5;
const StepStage kDefaultAutoTest[AUTOTEST_STAGE_COUNT] = {
    {0.0, 2000},
    {15.0, 4000},
    {24.0, 4000},
    {15.0, 4000},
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

  double maxRpm;
  double recommendedSpRpm;
  double setpointRpm;
  double kp;
  double ki;
  double kd;
  double kff;
  int deadzonePwm;

  double rpm;
  double rpmFilt;
  double prevRpmFilt;
  double kfRpm;
  double kfCovP;
  bool kfInitialized;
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
  unsigned long deltaEdgesChA;
  unsigned long deltaEdgesChB;
  unsigned long lastReportEdgesChA;
  unsigned long lastReportEdgesChB;
  int64_t prevSampleEdgeUs;
  double rawPulseHz;
  double loadPulseHzFilt;
  bool rpmValid;
  bool hasEncoderFeedback;
  bool hasFullHallSignal;
  int fullHallDetectTicks;
  bool baselineLocked;
  bool userManualSetpoint;
  int baselineWarmupTicks;
  int oppositePolarityTicks;

  // Identified FOPDT plant G(s) = plantKdc * e^(-L s) / (tau s + 1)  [RPM / PWM]
  bool plantValid;
  double plantKdc;
  double plantTauSec;
  double plantDeadTimeSec;
  double plantRpmRef;      // RPM at MOTOR_RUN_PWM (affine model operating point)
  double effKp;
  double effKi;
  double effKd;
  double satTimeSec;       // De-saturation governor timer
  double sidSs0Sum;
  int sidSs0N;
  double sidSs1Sum;
  int sidSs1N;
  int sidTraceN;

  // Mode 1 (Open-Loop & Deadzone Sweep) metrics
  bool m1DeadzoneFound;
  int detectedPwmMin;
  double detectedRpmMax;
  double detectedNominalRpm;
  double m1StepRpmSum;
  int m1StepSamples;
  double m1NominalRpmSum;
  int m1NominalSamples;

  // Mode 2 (No-Load Step Response) metrics
  double m2StartRpm;
  double m2TargetRpm;
  double m2PeakRpm;
  uint32_t m2SettledTimeMs;
  bool m2CurrentlySettled;
  int m2InBandTicks;
  int m2OutBandTicks;
  double m2SteadyRpmSum;
  double m2SteadyPwmSum;
  double m2SteadyRpmMin;
  double m2SteadyRpmMax;
  int m2SteadySamples;

  // Mode 3 (Load Disturbance Rejection) metrics
  bool m3InLoad;
  bool m3Recovering;
  int m3LoadDetectTicks;
  int m3SettleDetectTicks;
  uint32_t m3LoadStartMs;
  uint32_t m3RecoveryStartMs;
  double m3BaselinePwm;
  double m3MinLoadRpm;
  double m3PeakLoadPwm;
  double m3SteadyMinRpm;
  double m3SteadyMaxRpm;
  int m3CycleCount;

  // Mode 4 (Ramp / Sine Tracking) metrics
  double m4PeakPwm;
  double m4SqErrSum;
  double m4MaxAbsErr;
  int m4Samples;
  double m4CycleMaxSp;
  double m4CycleMaxRpm;
  uint32_t m4SpPeakMs;
  uint32_t m4RpmPeakMs;

  // Legacy Autotest metrics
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

// --- Optional GPIO scanner (excludes ESP32-S3 strapping pins GPIO 0, 3, 45, 46) ---
constexpr int kScanPins[] = {15, 16, 17, 18, 8, 9, 10, 11, 12, 13, 14, 40, 39, 38};
constexpr int kScanPinCount = sizeof(kScanPins) / sizeof(kScanPins[0]);
int lastScanLevel[kScanPinCount] = {0};
unsigned long scanToggleCount[kScanPinCount] = {0};
bool pinScannerEnabled = ENABLE_CANDIDATE_PIN_SCANNER;
bool pinScannerInitialized = false;

const double kInitialOpenLoopPwm =
    static_cast<double>(MOTOR_RUN_DIRECTION >= 0 ? MOTOR_RUN_PWM : -MOTOR_RUN_PWM);

MotorChannel motorA;
MotorChannel motorB;

// --- Global control & timing state ---
ControlMode controlMode = MODE_M3_LOAD;
bool loadPulseFallbackEnabled = ENABLE_LOAD_PULSE_FALLBACK;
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

// --- System ID (sysid) state ---
constexpr int kSysIdTraceMax = 64;
int sysIdPhase = 0;  // 0 = low step settle, 1 = high step record
uint32_t sysIdPhaseStartMs = 0;
float sysIdTraceA[kSysIdTraceMax];
float sysIdTraceB[kSysIdTraceMax];
float sysIdTraceT[kSysIdTraceMax];
uint32_t sampleTimeMs = DEFAULT_SAMPLE_TIME_MS;
uint32_t sampleTimeUs = RPM_SAMPLE_TIME_US;
uint32_t telemetryIntervalUs = TELEMETRY_INTERVAL_US;
double lastPidDt = 0.0;
uint32_t lastRpmTimeUs = 0;
uint32_t lastTelemetryTimeUs = 0;
uint32_t lastDiagLogMs = 0;
uint32_t lastHeartbeatMs = 0;
bool teleplotEnabled = (DEBUG_PLOT != 0);
bool heartbeatEnabled = true;

// --- Mode 1 (Open-Loop & Deadzone Sweep) state ---
int m1CurrentPwm = 0;
uint32_t m1StepStartMs = 0;
uint32_t m1StepHoldMs = M1_STEP_HOLD_MS;

// --- Mode 2 (No-Load Step Response) state ---
int m2Phase = 0;  // 0 = pre-step baseline, 1 = step evaluation, 2 = reported & holding
uint32_t m2PhaseStartMs = 0;
double m2StartRatio = 0.0;  // 0.0 (from 0 RPM) or 0.30 (from 30% RPM_max)

// --- Mode 4 (Ramp / Sine Tracking) state ---
WaveProfile m4WaveProfile = WAVE_TRAPEZOID_RAMP;
uint32_t m4WaveStartMs = 0;
uint32_t m4PeriodMs = M4_DEFAULT_PERIOD_MS;
int m4CycleIndex = 0;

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

void initMotorChannelDefaults() {
  memset(&motorA, 0, sizeof(motorA));
  motorA.label = "A";
  motorA.pinIn1 = L298N_IN1_PIN;
  motorA.pinIn2 = L298N_IN2_PIN;
  motorA.pinEn = L298N_ENA_PIN;
  motorA.pwmCh1 = PWM_CHANNEL_IN1;
  motorA.pwmCh2 = PWM_CHANNEL_IN2;
  motorA.pinEncA = ENCODER_A_CHA_PIN;
  motorA.pinEncB = ENCODER_A_CHB_PIN;
  motorA.activeInTest = true;
  motorA.countsPerRev = ENCODER_A_COUNTS_PER_REV;
  motorA.encoderDirectionSign = (ENCODER_A_DIRECTION_SIGN >= 0) ? 1 : -1;
  motorA.maxRpm = MOTOR_A_MAX_RPM;
  motorA.recommendedSpRpm = PID_SETPOINT_RPM_A;
  motorA.setpointRpm = PID_SETPOINT_RPM_A;
  motorA.kp = PID_KP_A;
  motorA.ki = PID_KI_A;
  motorA.kd = PID_KD_A;
  motorA.kff = PID_KFF_A;
  motorA.deadzonePwm = MOTOR_DEADZONE_PWM;
  motorA.openLoopPwm = kInitialOpenLoopPwm;
  motorA.rpmValid = true;
  motorA.hasFullHallSignal = !ENABLE_LOAD_PULSE_FALLBACK;
  motorA.detectedPwmMin = MOTOR_DEADZONE_PWM;
  motorA.detectedRpmMax = MOTOR_A_MAX_RPM;
  motorA.m3BaselinePwm = static_cast<double>(MOTOR_RUN_PWM);

  memset(&motorB, 0, sizeof(motorB));
  motorB.label = "B";
  motorB.pinIn1 = L298N_IN3_PIN;
  motorB.pinIn2 = L298N_IN4_PIN;
  motorB.pinEn = L298N_ENB_PIN;
  motorB.pwmCh1 = PWM_CHANNEL_IN3;
  motorB.pwmCh2 = PWM_CHANNEL_IN4;
  motorB.pinEncA = ENCODER_B_CHA_PIN;
  motorB.pinEncB = ENCODER_B_CHB_PIN;
  motorB.activeInTest = true;
  motorB.countsPerRev = ENCODER_B_COUNTS_PER_REV;
  motorB.encoderDirectionSign = (ENCODER_B_DIRECTION_SIGN >= 0) ? 1 : -1;
  motorB.maxRpm = MOTOR_B_MAX_RPM;
  motorB.recommendedSpRpm = PID_SETPOINT_RPM_B;
  motorB.setpointRpm = PID_SETPOINT_RPM_B;
  motorB.kp = PID_KP_B;
  motorB.ki = PID_KI_B;
  motorB.kd = PID_KD_B;
  motorB.kff = PID_KFF_B;
  motorB.deadzonePwm = MOTOR_DEADZONE_PWM;
  motorB.openLoopPwm = kInitialOpenLoopPwm;
  motorB.rpmValid = true;
  motorB.hasFullHallSignal = !ENABLE_LOAD_PULSE_FALLBACK;
  motorB.detectedPwmMin = MOTOR_DEADZONE_PWM;
  motorB.detectedRpmMax = MOTOR_B_MAX_RPM;
  motorB.m3BaselinePwm = static_cast<double>(MOTOR_RUN_PWM);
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

// --- NVS Flash Persistence (survives DTR/RTS auto-reset when opening Teleplot) ---
Preferences nvsPrefs;
constexpr const char *kNvsNamespace = "pid_cfg";
constexpr int kNvsSchemaVersion = 3;  // v3: + FOPDT plant G(s), dynamic PID, desat flags (v2 still readable)

void saveConfigToNvs() {
  if (!nvsPrefs.begin(kNvsNamespace, false)) {
    return;
  }
  nvsPrefs.putInt("ver", kNvsSchemaVersion);
  nvsPrefs.putBool("valid", true);
  nvsPrefs.putBool("dyn", dynamicPidEnabled);
  nvsPrefs.putBool("desat", desatEnabled);
  nvsPrefs.putDouble("lam", simcLambdaRatio);
  nvsPrefs.putBool("pvA", motorA.plantValid);
  nvsPrefs.putDouble("kdcA", motorA.plantKdc);
  nvsPrefs.putDouble("tauA", motorA.plantTauSec);
  nvsPrefs.putDouble("ltA", motorA.plantDeadTimeSec);
  nvsPrefs.putDouble("rfA", motorA.plantRpmRef);
  nvsPrefs.putBool("pvB", motorB.plantValid);
  nvsPrefs.putDouble("kdcB", motorB.plantKdc);
  nvsPrefs.putDouble("tauB", motorB.plantTauSec);
  nvsPrefs.putDouble("ltB", motorB.plantDeadTimeSec);
  nvsPrefs.putDouble("rfB", motorB.plantRpmRef);
  nvsPrefs.putBool("actA", motorA.activeInTest);
  nvsPrefs.putBool("actB", motorB.activeInTest);
  nvsPrefs.putBool("kfEn", kalmanEnabled);
  nvsPrefs.putDouble("kfQ", kalmanQ);
  nvsPrefs.putDouble("kfR", kalmanR);
  nvsPrefs.putDouble("alpha", lpfAlpha);
  nvsPrefs.putDouble("maxA", motorA.maxRpm);
  nvsPrefs.putDouble("recSpA", motorA.recommendedSpRpm);
  nvsPrefs.putDouble("spA", motorA.setpointRpm);
  nvsPrefs.putBool("manSpA", motorA.userManualSetpoint);
  nvsPrefs.putDouble("kpA", motorA.kp);
  nvsPrefs.putDouble("kiA", motorA.ki);
  nvsPrefs.putDouble("kdA", motorA.kd);
  nvsPrefs.putDouble("kffA", motorA.kff);
  nvsPrefs.putInt("dzA", motorA.deadzonePwm);
  nvsPrefs.putInt("stDzA", motorA.detectedPwmMin);
  nvsPrefs.putInt("dirA", motorA.encoderDirectionSign);

  nvsPrefs.putDouble("maxB", motorB.maxRpm);
  nvsPrefs.putDouble("recSpB", motorB.recommendedSpRpm);
  nvsPrefs.putDouble("spB", motorB.setpointRpm);
  nvsPrefs.putBool("manSpB", motorB.userManualSetpoint);
  nvsPrefs.putDouble("kpB", motorB.kp);
  nvsPrefs.putDouble("kiB", motorB.ki);
  nvsPrefs.putDouble("kdB", motorB.kd);
  nvsPrefs.putDouble("kffB", motorB.kff);
  nvsPrefs.putInt("dzB", motorB.deadzonePwm);
  nvsPrefs.putInt("stDzB", motorB.detectedPwmMin);
  nvsPrefs.putInt("dirB", motorB.encoderDirectionSign);
  nvsPrefs.end();
}

bool loadConfigFromNvs() {
  if (!nvsPrefs.begin(kNvsNamespace, true)) {
    return false;
  }
  const int ver = nvsPrefs.getInt("ver", 0);
  const bool valid = nvsPrefs.getBool("valid", false);
  if (!valid || ver < 2 || ver > kNvsSchemaVersion) {
    nvsPrefs.end();
    return false;
  }
  dynamicPidEnabled = nvsPrefs.getBool("dyn", ENABLE_DYNAMIC_PID);
  desatEnabled = nvsPrefs.getBool("desat", ENABLE_DESAT_GOVERNOR);
  simcLambdaRatio = nvsPrefs.getDouble("lam", IMC_LAMBDA_RATIO);
  motorA.plantValid = nvsPrefs.getBool("pvA", false);
  motorA.plantKdc = nvsPrefs.getDouble("kdcA", 0.0);
  motorA.plantTauSec = nvsPrefs.getDouble("tauA", 0.0);
  motorA.plantDeadTimeSec = nvsPrefs.getDouble("ltA", 0.0);
  motorA.plantRpmRef = nvsPrefs.getDouble("rfA", 0.0);
  motorB.plantValid = nvsPrefs.getBool("pvB", false);
  motorB.plantKdc = nvsPrefs.getDouble("kdcB", 0.0);
  motorB.plantTauSec = nvsPrefs.getDouble("tauB", 0.0);
  motorB.plantDeadTimeSec = nvsPrefs.getDouble("ltB", 0.0);
  motorB.plantRpmRef = nvsPrefs.getDouble("rfB", 0.0);
  motorA.activeInTest = nvsPrefs.getBool("actA", true);
  motorB.activeInTest = nvsPrefs.getBool("actB", true);
  kalmanEnabled = nvsPrefs.getBool("kfEn", ENABLE_KALMAN_FILTER);
  kalmanQ = nvsPrefs.getDouble("kfQ", KALMAN_PROCESS_NOISE_Q);
  kalmanR = nvsPrefs.getDouble("kfR", KALMAN_MEASUREMENT_NOISE_R);
  lpfAlpha = nvsPrefs.getDouble("alpha", RPM_LPF_ALPHA);
  motorA.maxRpm = nvsPrefs.getDouble("maxA", MOTOR_A_MAX_RPM);
  motorA.detectedRpmMax = motorA.maxRpm;
  motorA.recommendedSpRpm = nvsPrefs.getDouble("recSpA", PID_SETPOINT_RPM_A);
  motorA.setpointRpm = nvsPrefs.getDouble("spA", motorA.recommendedSpRpm);
  motorA.userManualSetpoint = nvsPrefs.getBool("manSpA", false);
  motorA.kp = nvsPrefs.getDouble("kpA", PID_KP_A);
  motorA.ki = nvsPrefs.getDouble("kiA", PID_KI_A);
  motorA.kd = nvsPrefs.getDouble("kdA", PID_KD_A);
  motorA.kff = nvsPrefs.getDouble("kffA", PID_KFF_A);
  motorA.deadzonePwm = nvsPrefs.getInt("dzA", MOTOR_DEADZONE_PWM);
  motorA.detectedPwmMin = nvsPrefs.getInt("stDzA", 70);
  motorA.encoderDirectionSign = (nvsPrefs.getInt("dirA", ENCODER_A_DIRECTION_SIGN) >= 0) ? 1 : -1;

  motorB.maxRpm = nvsPrefs.getDouble("maxB", MOTOR_B_MAX_RPM);
  motorB.detectedRpmMax = motorB.maxRpm;
  motorB.recommendedSpRpm = nvsPrefs.getDouble("recSpB", PID_SETPOINT_RPM_B);
  motorB.setpointRpm = nvsPrefs.getDouble("spB", motorB.recommendedSpRpm);
  motorB.userManualSetpoint = nvsPrefs.getBool("manSpB", false);
  motorB.kp = nvsPrefs.getDouble("kpB", PID_KP_B);
  motorB.ki = nvsPrefs.getDouble("kiB", PID_KI_B);
  motorB.kd = nvsPrefs.getDouble("kdB", PID_KD_B);
  motorB.kff = nvsPrefs.getDouble("kffB", PID_KFF_B);
  motorB.deadzonePwm = nvsPrefs.getInt("dzB", MOTOR_DEADZONE_PWM);
  motorB.detectedPwmMin = nvsPrefs.getInt("stDzB", 50);
  motorB.encoderDirectionSign = (nvsPrefs.getInt("dirB", ENCODER_B_DIRECTION_SIGN) >= 0) ? 1 : -1;
  nvsPrefs.end();
  return true;
}

void clearNvsConfig() {
  if (nvsPrefs.begin(kNvsNamespace, false)) {
    nvsPrefs.clear();
    nvsPrefs.end();
  }
  initMotorChannelDefaults();
  dynamicPidEnabled = ENABLE_DYNAMIC_PID;
  desatEnabled = ENABLE_DESAT_GOVERNOR;
  simcLambdaRatio = IMC_LAMBDA_RATIO;
  dualPrintln("# [OK] Cleared NVS Flash config & restored config.h defaults.");
}

// --- Encoder ISR & atomic accessors ---
EncoderSnapshot takeEncoderSnapshotA() {
  EncoderSnapshot snap;
  portENTER_CRITICAL(&encoderMuxA);
  snap.count = encoderCountA;
  snap.edgesChA = edgesA_ChA;
  snap.edgesChB = edgesA_ChB;
  snap.lastEdgeUs = (lastEdgeTimeUsA >= lastEdgeTimeUsA_B) ? lastEdgeTimeUsA : lastEdgeTimeUsA_B;
  portEXIT_CRITICAL(&encoderMuxA);
  return snap;
}

EncoderSnapshot takeEncoderSnapshotB() {
  EncoderSnapshot snap;
  portENTER_CRITICAL(&encoderMuxB);
  snap.count = encoderCountB;
  snap.edgesChA = edgesB_ChA;
  snap.edgesChB = edgesB_ChB;
  snap.lastEdgeUs = (lastEdgeTimeUsB >= lastEdgeTimeUsB_B) ? lastEdgeTimeUsB : lastEdgeTimeUsB_B;
  portEXIT_CRITICAL(&encoderMuxB);
  return snap;
}

long readEncoderCountA() {
  return takeEncoderSnapshotA().count;
}

long readEncoderCountB() {
  return takeEncoderSnapshotB().count;
}

void zeroEncoders(bool zeroA = true, bool zeroB = true) {
  if (zeroA) {
    portENTER_CRITICAL(&encoderMuxA);
    encoderCountA = 0;
    edgesA_ChA = 0;
    edgesA_ChB = 0;
    lastEdgeTimeUsA = 0;
    lastEdgeTimeUsA_B = 0;
    portEXIT_CRITICAL(&encoderMuxA);
    motorA.lastEncoderCount = 0;
    motorA.lastReportEncCount = 0;
    motorA.lastEdgesChA = 0;
    motorA.lastEdgesChB = 0;
    motorA.deltaEdgesChA = 0;
    motorA.deltaEdgesChB = 0;
    motorA.lastReportEdgesChA = 0;
    motorA.lastReportEdgesChB = 0;
    motorA.rawPulseHz = 0.0;
    motorA.loadPulseHzFilt = 0.0;
    motorA.encoderDelta = 0;
    motorA.rpm = 0.0;
    motorA.rpmFilt = 0.0;
    motorA.prevRpmFilt = 0.0;
    motorA.kfRpm = 0.0;
    motorA.kfInitialized = false;
    motorA.hasEncoderFeedback = false;
    motorA.hasFullHallSignal = !loadPulseFallbackEnabled;
    motorA.fullHallDetectTicks = 0;
  }
  if (zeroB) {
    portENTER_CRITICAL(&encoderMuxB);
    encoderCountB = 0;
    edgesB_ChA = 0;
    edgesB_ChB = 0;
    lastEdgeTimeUsB = 0;
    lastEdgeTimeUsB_B = 0;
    portEXIT_CRITICAL(&encoderMuxB);
    motorB.lastEncoderCount = 0;
    motorB.lastReportEncCount = 0;
    motorB.lastEdgesChA = 0;
    motorB.lastEdgesChB = 0;
    motorB.deltaEdgesChA = 0;
    motorB.deltaEdgesChB = 0;
    motorB.lastReportEdgesChA = 0;
    motorB.lastReportEdgesChB = 0;
    motorB.rawPulseHz = 0.0;
    motorB.loadPulseHzFilt = 0.0;
    motorB.encoderDelta = 0;
    motorB.rpm = 0.0;
    motorB.rpmFilt = 0.0;
    motorB.prevRpmFilt = 0.0;
    motorB.kfRpm = 0.0;
    motorB.kfInitialized = false;
    motorB.hasEncoderFeedback = false;
    motorB.hasFullHallSignal = !loadPulseFallbackEnabled;
    motorB.fullHallDetectTicks = 0;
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

// Two-State Stiction + Coulomb Deadzone Compensation:
// - When stationary (|rpmFilt| < 1.0 RPM) and starting (|targetRpm| >= 0.5), apply breakaway
//   stiction kick (detectedPwmMin) only if rawPwm is positive/negative below stiction.
// - Once already rotating (|rpmFilt| >= 1.0 RPM), use the low dynamic Coulomb floor
//   (m.deadzonePwm = 25) so the PI controller can freely reduce PWM below 70 to decelerate!
double applyDeadzone(const MotorChannel &m, double rawPwm, double targetRpm) {
  if (fabs(targetRpm) < 0.5 && fabs(rawPwm) < static_cast<double>(m.deadzonePwm)) {
    return 0.0;
  }
  const int activeFloor =
      (fabs(m.rpmFilt) < 1.0 && fabs(targetRpm) >= 0.5 && m.detectedPwmMin > m.deadzonePwm)
          ? m.detectedPwmMin
          : m.deadzonePwm;
  if (activeFloor <= 0 || fabs(rawPwm) < 1.0) {
    return rawPwm;
  }
  if (rawPwm > 0.0 && rawPwm < static_cast<double>(activeFloor)) {
    return static_cast<double>(activeFloor);
  }
  if (rawPwm < 0.0 && rawPwm > -static_cast<double>(activeFloor)) {
    return -static_cast<double>(activeFloor);
  }
  return rawPwm;
}

// 1D Adaptive Velocity Kalman Filter:
// - Predicts velocity state x_k = x_{k-1}, covariance P_{k|k-1} = P_{k-1} + Q_eff
// - Adaptively boosts Q_eff on large innovations (step changes or sudden load drops)
//   so step responses have zero lag while steady-state quantization ripple is smoothed.
double updateMotorKalmanFilter(MotorChannel &m, double rawRpm, double dt) {
  if (!isfinite(rawRpm)) {
    return 0.0;
  }
  if (!m.kfInitialized || m.kfCovP <= 0.0 || !isfinite(m.kfRpm) || !isfinite(m.kfCovP)) {
    m.kfRpm = rawRpm;
    m.kfCovP = 1.0;
    m.kfInitialized = true;
    return rawRpm;
  }
  // Instant zero snap when motor is stopped and no pulses arrive
  if (fabs(rawRpm) < 0.01 && fabs(m.pwmCommand) < 5.0) {
    m.kfRpm = 0.0;
    m.kfCovP = 0.5;
    return 0.0;
  }

  const double dtRatio = constrain(dt / 0.050, 0.25, 3.0);
  const double innovation = rawRpm - m.kfRpm;
  double qEff = fmax(0.001, kalmanQ) * dtRatio;
  // Adaptive innovation boost during step transitions or sudden hand load
  if (fabs(innovation) > 3.2) {
    qEff += 0.22 * (fabs(innovation) - 3.2) * (fabs(innovation) - 3.2);
  }

  const double pPred = m.kfCovP + qEff;
  const double rMeas = fmax(0.01, kalmanR);
  const double kalmanGain = pPred / (pPred + rMeas);

  m.kfRpm = m.kfRpm + kalmanGain * innovation;
  m.kfCovP = (1.0 - kalmanGain) * pPred;
  return m.kfRpm;
}

// Samples encoder counts atomically and updates live pulse_hz and Kalman/EMA-filtered RPM
// using the hybrid M/T Velocity Estimation method (eliminating 1-count window boundary
// quantization ripple at low RPM).
void sampleMotorRpm(MotorChannel &m, const EncoderSnapshot &snap, double dt) {
  const long signedDelta = snap.count - m.lastEncoderCount;
  const unsigned long dEdgA = snap.edgesChA - m.lastEdgesChA;
  const unsigned long dEdgB = snap.edgesChB - m.lastEdgesChB;
  const int64_t prevEdgeUs = m.prevSampleEdgeUs;
  m.lastEncoderCount = snap.count;
  m.lastEdgesChA = snap.edgesChA;
  m.lastEdgesChB = snap.edgesChB;
  m.deltaEdgesChA = dEdgA;
  m.deltaEdgesChB = dEdgB;
  if (dEdgA > 0 || dEdgB > 0 || signedDelta != 0) {
    m.prevSampleEdgeUs = snap.lastEdgeUs;
  }

  // Zero out inactive motor channel on Teleplot when disabled via 'a' or 'b'
  if (!m.activeInTest && controlMode != MODE_CALIBRATE &&
      controlMode != MODE_SELF_TEST && controlMode != MODE_DIAG) {
    m.encoderDelta = 0;
    m.rpm = 0.0;
    m.rpmFilt = 0.0;
    m.prevRpmFilt = 0.0;
    m.rawPulseHz = 0.0;
    m.loadPulseHzFilt = 0.0;
    m.hasEncoderFeedback = false;
    m.rpmValid = true;
    return;
  }

  long effectiveDelta = signedDelta;
  const unsigned long maxChEdges = (dEdgA > dEdgB) ? dEdgA : dEdgB;
  const unsigned long rawAbsDelta = static_cast<unsigned long>(labs(signedDelta));
  // Guard against +1/-1 edge self-cancellation if one phase lags or drops an edge
  if ((dEdgA == 0 && dEdgB > 0) ||
      (maxChEdges >= 4 && maxChEdges > rawAbsDelta * 2)) {
    const int cmdSign = (m.pwmCommand >= 0.0) ? 1 : -1;
    effectiveDelta = static_cast<long>(maxChEdges) * cmdSign * m.encoderDirectionSign;
  }
  m.encoderDelta = effectiveDelta;

  if (!isfinite(dt) || dt <= 0.0 || m.countsPerRev <= 0.0) {
    m.rpm = 0.0;
    m.rpmFilt = 0.0;
    m.rawPulseHz = 0.0;
    m.loadPulseHzFilt = 0.0;
    m.rpmValid = false;
    return;
  }

  const unsigned long absDelta = static_cast<unsigned long>(labs(effectiveDelta));
  const unsigned long pulseEdges = (absDelta > maxChEdges) ? absDelta : maxChEdges;

  // M/T Method time base: use exact microsecond delta between the last edge of the
  // previous window and the last edge of the current window when available.
  double effectiveDt = dt;
  if (pulseEdges > 0 && prevEdgeUs > 0 && snap.lastEdgeUs > prevEdgeUs) {
    const double edgeDt = static_cast<double>(snap.lastEdgeUs - prevEdgeUs) / 1000000.0;
    if (edgeDt >= 0.45 * dt && edgeDt <= 2.20 * dt) {
      effectiveDt = edgeDt;
    }
  } else if (pulseEdges == 0) {
    const int64_t nowUs = esp_timer_get_time();
    if (prevEdgeUs > 0 && (nowUs - prevEdgeUs) > 250000) {
      m.prevSampleEdgeUs = 0;
    }
  }

  // Always compute live pulse frequency on every tick so Teleplot never freezes!
  const double instPulseHz =
      static_cast<double>((absDelta > 0) ? absDelta : pulseEdges) / effectiveDt;
  m.rawPulseHz = instPulseHz;

  // 1) Pure Hall Quadrature Mode (default for 4-Mode Industrial PID Testing Suite)
  if (!loadPulseFallbackEnabled) {
    m.loadPulseHzFilt = (1.0 - lpfAlpha) * m.loadPulseHzFilt + lpfAlpha * instPulseHz;
    if (pulseEdges == 0 && m.loadPulseHzFilt < 0.5) {
      m.loadPulseHzFilt = 0.0;
    }
    m.hasFullHallSignal = true;
    m.hasEncoderFeedback = (pulseEdges > 0);
    m.rpm = (static_cast<double>(effectiveDelta) * m.encoderDirectionSign * 60.0) /
            (m.countsPerRev * effectiveDt);
    if (isfinite(m.rpm)) {
      if (kalmanEnabled) {
        const double kfEst = updateMotorKalmanFilter(m, m.rpm, effectiveDt);
        m.rpmFilt = (1.0 - lpfAlpha) * m.rpmFilt + lpfAlpha * kfEst;
      } else {
        m.rpmFilt = (1.0 - lpfAlpha) * m.rpmFilt + lpfAlpha * m.rpm;
      }
      if (effectiveDelta == 0 && fabs(m.rpmFilt) < 0.15) {
        m.rpmFilt = 0.0;
        m.kfRpm = 0.0;
      }
      m.rpmValid = true;
    } else {
      m.rpm = 0.0;
      m.rpmFilt = 0.0;
      m.kfRpm = 0.0;
      m.rpmValid = false;
    }
    return;
  }

  // 2) Optional Load-Pulse Fallback Mode (when fallback=1)
  m.hasFullHallSignal = false;
  if (fabs(m.pwmCommand) < 5.0 || controlMode == MODE_STOP ||
      controlMode == MODE_CALIBRATE || fabs(m.setpointRpm) < 0.5) {
    m.loadPulseHzFilt = 0.0;
    m.hasEncoderFeedback = false;
    m.rpm = 0.0;
    m.rpmFilt = 0.0;
    m.rpmValid = true;
    return;
  }

  if (pulseEdges > 0) {
    if (instPulseHz > m.loadPulseHzFilt) {
      m.loadPulseHzFilt = 0.45 * m.loadPulseHzFilt + 0.55 * instPulseHz;
    } else {
      m.loadPulseHzFilt = 0.75 * m.loadPulseHzFilt + 0.25 * instPulseHz;
    }
  } else {
    m.loadPulseHzFilt *= 0.78;
    if (m.loadPulseHzFilt < 1.5) {
      m.loadPulseHzFilt = 0.0;
    }
  }

  const double cmdSign = (m.pwmCommand >= 0.0) ? 1.0 : -1.0;
  const double nominalRpm =
      (fabs(m.setpointRpm) > 1.0) ? fabs(m.setpointRpm) : m.recommendedSpRpm;

  if (m.loadPulseHzFilt > 0.0) {
    m.hasEncoderFeedback = true;
    const double kRpmDropPerHz = 0.90;
    const double maxDrop = nominalRpm * 0.80;
    const double rpmDrop = constrain(m.loadPulseHzFilt * kRpmDropPerHz, 0.0, maxDrop);
    m.rpm = cmdSign * (nominalRpm - rpmDrop);
    m.rpmFilt = (1.0 - lpfAlpha) * m.rpmFilt + lpfAlpha * m.rpm;
  } else {
    m.hasEncoderFeedback = false;
    m.rpm = cmdSign * nominalRpm;
    m.rpmFilt = 0.50 * m.rpmFilt + 0.50 * m.rpm;
    if (fabs(m.rpm - m.rpmFilt) < 0.8) {
      m.rpmFilt = m.rpm;
    }
  }
  m.rpmValid = true;
}

// ============================================================================
// FOPDT plant G(s) = Kdc * e^(-L s) / (tau s + 1) helpers: inverse FF, dynamic gains, SIMC
// ============================================================================
double achievableRpm(const MotorChannel &m, double pwm) {
  if (m.plantValid && m.plantKdc > 0.0) {
    return fmax(0.0, m.plantRpmRef + m.plantKdc * (pwm - static_cast<double>(MOTOR_RUN_PWM)));
  }
  return m.maxRpm * pwm / 255.0;
}

// Piecewise-affine inverse model about the nominal point (MOTOR_RUN_PWM, plantRpmRef).
double computeInversePlantFF(const MotorChannel &m, double targetRpm) {
  if (!dynamicPidEnabled || !m.plantValid || m.plantKdc <= 0.0) {
    return m.kff * targetRpm;
  }
  const double mag = static_cast<double>(MOTOR_RUN_PWM) +
                     (fabs(targetRpm) - m.plantRpmRef) / m.plantKdc;
  const double clamped = constrain(mag, 0.0, static_cast<double>(PID_PWM_MAX));
  return (targetRpm >= 0.0) ? clamped : -clamped;
}

// Dynamic gain zones: steady-state / load-transient / anti-saturation taper.
// m.kp, m.ki, m.kd act as the base (SIMC) gains.
void computeDynamicPidGains(MotorChannel &m, double error, double rawEstPwm) {
  m.effKp = m.kp;
  m.effKi = m.ki;
  m.effKd = m.kd;
  if (!dynamicPidEnabled) {
    return;
  }
  const double absErr = fabs(error);
  if (absErr <= 1.0) {
    m.effKp = 0.80 * m.kp;
    m.effKd = 0.0;
  } else {
    m.effKp = m.kp * (1.0 + 0.45 * fmin(1.5, absErr / 4.0));
  }
  const double absRaw = fabs(rawEstPwm);
  if (absRaw > 235.0 || absRaw < static_cast<double>(m.deadzonePwm) + 10.0) {
    m.effKi = 0.30 * m.ki;
  }
}

// SIMC / lambda tuning from identified plant -> writes base kp/ki/kd/kff.
void applySimcTuning(MotorChannel &m) {
  if (!m.plantValid || m.plantKdc <= 0.0) {
    return;
  }
  const double tau = m.plantTauSec;
  const double L = m.plantDeadTimeSec;
  const double lambda = fmax(IMC_LAMBDA_MIN_S, simcLambdaRatio * tau);
  const double kpRaw = tau / (m.plantKdc * (lambda + L));
  const double kp0 = fmin(kpRaw, SIMC_KP_MAX);
  const double ti = fmin(tau, 4.0 * (lambda + L));
  const double ki0 = kp0 / ti;
  const double kd0 = fmin(SIMC_KD_MAX, kp0 * tau * L / (tau + L + lambda));
  m.kp = kp0;
  m.ki = ki0;
  m.kd = kd0;
  if (m.plantRpmRef > 0.5) {
    m.kff = static_cast<double>(MOTOR_RUN_PWM) / m.plantRpmRef;
  }
  m.integral = 0.0;
  dualPrintf("# [SIMC %s] lambda=%.3fs (ratio %.2f) -> Kp=%.3f%s Ki=%.3f Kd=%.3f Kff=%.3f\n",
             m.label, lambda, simcLambdaRatio, kp0, (kpRaw > SIMC_KP_MAX) ? "(capped)" : "",
             ki0, kd0, m.kff);
}

bool runMotorPid(MotorChannel &m, double dt) {
  if (!m.activeInTest) {
    resetMotorPidState(m);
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

  // Immediate guaranteed stop when setpoint is 0 RPM
  if (fabs(m.setpointRpm) < 0.3) {
    resetMotorPidState(m);
    setMotorOutput(m, 0.0);
    return true;
  }

  // Auto-correct encoder direction sign if measured RPM is opposite to PWM
  if (m.hasFullHallSignal &&
      ((m.pwmCommand >= 90.0 && m.rpmFilt < -5.0) ||
       (m.pwmCommand <= -90.0 && m.rpmFilt > 5.0))) {
    m.oppositePolarityTicks++;
    if (m.oppositePolarityTicks >= 4) {
      m.encoderDirectionSign = -m.encoderDirectionSign;
      m.rpm = -m.rpm;
      m.rpmFilt = -m.rpmFilt;
      m.prevRpmFilt = m.rpmFilt;
      m.integral = 0.0;
      m.prevError = 0.0;
      m.oppositePolarityTicks = 0;
      saveConfigToNvs();
      dualPrintf(
          "# [AUTO-FIX Side %s] Inverted encoder polarity -> Auto-flipped DIR_%s to %+d (integral reset & saved to NVS)!\n",
          m.label, m.label, m.encoderDirectionSign);
    }
  } else {
    m.oppositePolarityTicks = 0;
  }

  // Optional Load-Pulse Fallback mode
  if (loadPulseFallbackEnabled && !m.hasEncoderFeedback) {
    const double baseMag =
        (fabs(m.openLoopPwm) >= 1.0) ? fabs(m.openLoopPwm) : static_cast<double>(MOTOR_RUN_PWM);
    const double basePwm = (m.setpointRpm >= 0.0) ? baseMag : -baseMag;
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

  const double error = m.setpointRpm - m.rpmFilt;
  const double dMeasurement = (m.rpmFilt - m.prevRpmFilt) / dt;
  const double outUpper = (m.setpointRpm >= 0.0) ? static_cast<double>(PID_PWM_MAX) : 0.0;
  const double outLower = (m.setpointRpm >= 0.0) ? 0.0 : static_cast<double>(PID_PWM_MIN);

  // De-saturation governor: pulled out of the PWM ceiling when running with no load
  if (controlMode == MODE_M3_LOAD && desatEnabled && !m.m3InLoad && !m.m3Recovering &&
      fabs(m.pwmCommand) >= DESAT_PWM_THRESHOLD && error * m.setpointRpm > 0.0) {
    m.satTimeSec += dt;
    if (m.satTimeSec >= DESAT_HOLD_S) {
      const double reachable = achievableRpm(m, DESAT_PWM_THRESHOLD - 15.0);
      if (reachable > 1.0 && fabs(m.setpointRpm) > reachable) {
        const double oldSp = m.setpointRpm;
        m.setpointRpm = (m.setpointRpm >= 0.0) ? reachable : -reachable;
        m.integral = 0.0;
        dualPrintf("# [DESAT GOVERNOR %s] PWM>=%.0f for %.1fs without load -> SP %.1f -> %.1f RPM\n",
                   m.label, DESAT_PWM_THRESHOLD, DESAT_HOLD_S, oldSp, m.setpointRpm);
      }
      m.satTimeSec = 0.0;
    }
  } else {
    m.satTimeSec = 0.0;
  }

  const double ffTerm = computeInversePlantFF(m, m.setpointRpm);
  const double rawEstPwm = ffTerm + m.kp * error + m.integral;
  computeDynamicPidGains(m, error, rawEstPwm);
  const double pTerm = m.effKp * error;
  const double dTerm = -m.effKd * dMeasurement;

  // Integral Separation: reduce integral accumulation while accelerating from rest
  double iScale = 1.0;
  if (!m.m3InLoad && fabs(m.rpmFilt) < 0.55 * fabs(m.setpointRpm) &&
      (error * m.setpointRpm) > 0.0) {
    iScale = 0.25;
  }

  // Back-calculation anti-windup: integral is pulled toward the value that would keep the
  // unsaturated output on the saturation edge (Kb * (u_sat - u_unc)).
  const double uUnc = ffTerm + pTerm + m.integral + dTerm;
  const double uSatPrev = constrain(applyDeadzone(m, uUnc, m.setpointRpm), outLower, outUpper);
  const double dIntegral =
      (m.effKi * iScale * error + PID_BACKCALC_KB * (uSatPrev - uUnc)) * dt;
  m.integral = constrain(m.integral + dIntegral, -PID_INTEGRAL_LIMIT, PID_INTEGRAL_LIMIT);

  const double rawOutput = ffTerm + pTerm + m.integral + dTerm;
  const double withDeadzone = applyDeadzone(m, rawOutput, m.setpointRpm);
  const double limited = constrain(withDeadzone, outLower, outUpper);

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

// ============================================================================
// MODE 1 — OPEN-LOOP & DEADZONE SWEEP (m1)
// Steps PWM from 0 to 255 in increments of 10 (hold 1.5-2 s per step).
// Automatically detects PWM_min (stiction breakaway), nominal RPM @ PWM=150..170,
// and RPM_max (@ PWM=255), then updates recommended SP, Kff, and saves to NVS.
// ============================================================================
void resetMotorM1Stats(MotorChannel &m) {
  m.m1DeadzoneFound = false;
  m.detectedPwmMin = 0;
  m.detectedRpmMax = 0.0;
  m.detectedNominalRpm = 0.0;
  m.m1StepRpmSum = 0.0;
  m.m1StepSamples = 0;
  m.m1NominalRpmSum = 0.0;
  m.m1NominalSamples = 0;
}

void startMode1Sweep(uint32_t holdMs = M1_STEP_HOLD_MS) {
  m1StepHoldMs = constrain(holdMs, 500UL, 5000UL);
  m1CurrentPwm = 0;
  m1StepStartMs = millis();
  resetMotorPidState(motorA);
  resetMotorPidState(motorB);
  resetMotorM1Stats(motorA);
  resetMotorM1Stats(motorB);
  controlMode = MODE_M1_SWEEP;
  setMotorOutput(motorA, 0.0);
  setMotorOutput(motorB, 0.0);

  dualPrintln("# ======================================================================");
  dualPrintf(
      "# [MODE 1 START] Open-Loop & Deadzone Sweep (0 -> 255, step=%d, hold=%lu ms) | Active=%s\n",
      M1_PWM_STEP, static_cast<unsigned long>(m1StepHoldMs), activeMotorsLabel());
  dualPrintln("# ======================================================================");
}

void finishMode1MotorReport(MotorChannel &m) {
  if (!m.activeInTest) {
    return;
  }
  const double rpmMax = m.detectedRpmMax;
  const int pwmMin = m.m1DeadzoneFound ? m.detectedPwmMin : m.deadzonePwm;
  const double nomRpm =
      (m.m1NominalSamples > 0) ? (m.m1NominalRpmSum / m.m1NominalSamples) : 0.0;
  m.detectedNominalRpm = nomRpm;

  // Use the actual measured speed at PWM=150..170 (clamped between 65% and 80% of RPM_max)
  // so non-linear motors (like Motor A with high breakaway speed at PWM=70) always target
  // a setpoint that naturally maps into the 150-190 PWM no-load zone!
  double recSp = (rpmMax > 1.0) ? (TARGET_HEADROOM_RATIO * rpmMax) : m.recommendedSpRpm;
  if (nomRpm > 1.0 && rpmMax > 1.0) {
    recSp = constrain(nomRpm * 0.96, TARGET_HEADROOM_RATIO * rpmMax, 0.80 * rpmMax);
  }
  const double recKff = (recSp > 0.5) ? (static_cast<double>(MOTOR_RUN_PWM) / recSp) : m.kff;

  if (rpmMax > 1.0) {
    m.maxRpm = rpmMax;
    m.recommendedSpRpm = recSp;
    m.setpointRpm = recSp;
    m.userManualSetpoint = false;
    m.kff = recKff;
  }
  // Keep detectedPwmMin for static breakaway kick-start, while keeping running
  // Coulomb deadzone floor at MOTOR_DEADZONE_PWM (25) so PID can freely decelerate!
  if (m.m1DeadzoneFound && pwmMin > 0 && pwmMin <= 120) {
    m.detectedPwmMin = pwmMin;
  }
  m.deadzonePwm = MOTOR_DEADZONE_PWM;

  dualPrintf(
      "# [M1 RESULT Motor %s]\n"
      "#   - PWM_min (Stiction Break): %3d / 255 (%5.1f%%) [%s | Running floor=%d]\n"
      "#   - RPM @ PWM~%3d (%4.1f%%)   : %6.2f RPM\n"
      "#   - RPM_max (@ PWM=255)     : %6.2f RPM\n"
      "#   - Recommended Target SP   : %6.2f RPM (updated sp_%c=%.1f, kff_%c=%.3f for PWM=%d / %.1f%% -> saved to NVS)\n",
      m.label, pwmMin, (pwmMin / 255.0) * 100.0,
      m.m1DeadzoneFound ? "DETECTED" : "FALLBACK", m.deadzonePwm,
      MOTOR_RUN_PWM, MOTOR_DEFAULT_POWER_PCT, nomRpm, rpmMax, recSp,
      (m.label[0] == 'A') ? 'a' : 'b', m.setpointRpm,
      (m.label[0] == 'A') ? 'a' : 'b', m.kff,
      MOTOR_RUN_PWM, MOTOR_DEFAULT_POWER_PCT);
}

void updateMode1Sweep() {
  if (controlMode != MODE_M1_SWEEP) {
    return;
  }
  const uint32_t elapsedMs = millis() - m1StepStartMs;

  setMotorOutput(motorA, motorA.activeInTest ? static_cast<double>(m1CurrentPwm) : 0.0);
  setMotorOutput(motorB, motorB.activeInTest ? static_cast<double>(m1CurrentPwm) : 0.0);

  // Sample steady-state RPM during the final 40% of each hold step
  if (elapsedMs >= (m1StepHoldMs * 60) / 100) {
    if (motorA.activeInTest) {
      motorA.m1StepRpmSum += fabs(motorA.rpmFilt);
      motorA.m1StepSamples++;
    }
    if (motorB.activeInTest) {
      motorB.m1StepRpmSum += fabs(motorB.rpmFilt);
      motorB.m1StepSamples++;
    }
  }

  if (elapsedMs < m1StepHoldMs) {
    return;
  }

  const double meanRpmA = (motorA.m1StepSamples > 0)
                              ? (motorA.m1StepRpmSum / motorA.m1StepSamples)
                              : fabs(motorA.rpmFilt);
  const double meanRpmB = (motorB.m1StepSamples > 0)
                              ? (motorB.m1StepRpmSum / motorB.m1StepSamples)
                              : fabs(motorB.rpmFilt);

  if (motorA.activeInTest && !motorA.m1DeadzoneFound && m1CurrentPwm > 0 &&
      meanRpmA >= M1_DEADZONE_RPM_THRESHOLD) {
    motorA.m1DeadzoneFound = true;
    motorA.detectedPwmMin = m1CurrentPwm;
  }
  if (motorB.activeInTest && !motorB.m1DeadzoneFound && m1CurrentPwm > 0 &&
      meanRpmB >= M1_DEADZONE_RPM_THRESHOLD) {
    motorB.m1DeadzoneFound = true;
    motorB.detectedPwmMin = m1CurrentPwm;
  }

  // Record actual measured no-load RPM around MOTOR_RUN_PWM (166 / 65.1%)
  if (m1CurrentPwm >= (MOTOR_RUN_PWM - 10) && m1CurrentPwm <= (MOTOR_RUN_PWM + 10)) {
    if (motorA.activeInTest && meanRpmA > 1.0) {
      motorA.m1NominalRpmSum += meanRpmA;
      motorA.m1NominalSamples++;
    }
    if (motorB.activeInTest && meanRpmB > 1.0) {
      motorB.m1NominalRpmSum += meanRpmB;
      motorB.m1NominalSamples++;
    }
  }

  if (meanRpmA > motorA.detectedRpmMax) {
    motorA.detectedRpmMax = meanRpmA;
  }
  if (meanRpmB > motorB.detectedRpmMax) {
    motorB.detectedRpmMax = meanRpmB;
  }

  dualPrintf(
      "# [M1 STEP] PWM=%3d (%5.1f%%) | A: rpm=%5.1f (hz=%6.1f) | B: rpm=%5.1f (hz=%6.1f)\n",
      m1CurrentPwm, (m1CurrentPwm / 255.0) * 100.0,
      meanRpmA, motorA.loadPulseHzFilt, meanRpmB, motorB.loadPulseHzFilt);

  if (m1CurrentPwm >= 255) {
    dualPrintln("# ==================== MODE 1 SWEEP SUMMARY ====================");
    finishMode1MotorReport(motorA);
    finishMode1MotorReport(motorB);
    saveConfigToNvs();
    dualPrintln("# -> Saved calibration to NVS Flash! Type 'sysid' to identify G(s) + auto-tune SIMC, then 'm2' / 'm3'.");
    dualPrintln("# ==============================================================");
    resetAllPidAndStop(MODE_STOP);
    return;
  }

  int nextPwm = m1CurrentPwm + M1_PWM_STEP;
  if (nextPwm > 255) {
    nextPwm = 255;
  }
  m1CurrentPwm = nextPwm;
  m1StepStartMs = millis();
  motorA.m1StepRpmSum = 0.0;
  motorA.m1StepSamples = 0;
  motorB.m1StepRpmSum = 0.0;
  motorB.m1StepSamples = 0;
}

// ============================================================================
// SYSID — OPEN-LOOP FOPDT IDENTIFICATION  G(s) = Kdc e^(-Ls)/(tau s + 1)   (sysid)
// PWM SYSID_PWM_LOW (settle) -> SYSID_PWM_HIGH (record), Smith two-point method.
// ============================================================================
void startSysId() {
  resetMotorPidState(motorA);
  resetMotorPidState(motorB);
  MotorChannel *ms[2] = {&motorA, &motorB};
  for (MotorChannel *m : ms) {
    m->sidSs0Sum = m->sidSs1Sum = 0.0;
    m->sidSs0N = m->sidSs1N = 0;
    m->sidTraceN = 0;
  }
  sysIdPhase = 0;
  sysIdPhaseStartMs = millis();
  controlMode = MODE_SYSID;
  dualPrintln("# ======================================================================");
  dualPrintf("# [SYSID START] Open-loop step PWM %d -> %d | Active=%s | keep wheels FREE (no load)\n",
             SYSID_PWM_LOW, SYSID_PWM_HIGH, activeMotorsLabel());
  dualPrintln("# ======================================================================");
}

bool identifyMotorPlant(MotorChannel &m, const float *trace, int n) {
  const double ss0 = (m.sidSs0N > 0) ? (m.sidSs0Sum / m.sidSs0N) : 0.0;
  const double ss1 = (m.sidSs1N > 0) ? (m.sidSs1Sum / m.sidSs1N) : 0.0;
  const double dRpm = ss1 - ss0;
  const double dPwm = static_cast<double>(SYSID_PWM_HIGH - SYSID_PWM_LOW);
  if (dRpm < 3.0 || n < 4) {
    dualPrintf("# [SYSID %s FAIL] dRPM=%.2f too small (ss0=%.2f ss1=%.2f). Check wheel is free/encoder/power.\n",
               m.label, dRpm, ss0, ss1);
    return false;
  }
  double t283 = -1.0, t632 = -1.0;
  double prevY = 0.0, prevT = 0.0;
  for (int i = 0; i < n; i++) {
    const double t = sysIdTraceT[i];
    const double y = (trace[i] - ss0) / dRpm;
    if (t283 < 0.0 && y >= 0.283) {
      t283 = (y > prevY) ? prevT + (0.283 - prevY) / (y - prevY) * (t - prevT) : t;
    }
    if (t632 < 0.0 && y >= 0.632) {
      t632 = (y > prevY) ? prevT + (0.632 - prevY) / (y - prevY) * (t - prevT) : t;
      break;
    }
    prevY = y;
    prevT = t;
  }
  double tau = 0.3, L = 0.05;
  bool smithOk = (t283 >= 0.0 && t632 > t283);
  if (smithOk) {
    tau = 1.5 * (t632 - t283);
    L = t632 - tau;
  } else {
    dualPrintf("# [SYSID %s WARN] Could not locate 28.3%%/63.2%% points -> using tau=%.2f L=%.2f defaults\n",
               m.label, tau, L);
  }
  m.plantTauSec = constrain(tau, 0.05, 2.0);
  m.plantDeadTimeSec = constrain(L, 0.025, 0.4);
  m.plantKdc = dRpm / dPwm;
  m.plantRpmRef = ss0 + m.plantKdc * static_cast<double>(MOTOR_RUN_PWM - SYSID_PWM_LOW);
  m.plantValid = true;
  dualPrintf(
      "# [SYSID %s RESULT] Kdc=%.4f RPM/PWM | tau=%.3f s | L=%.3f s | RPM@%d=%.2f | (ss0=%.2f ss1=%.2f t28=%.3f t63=%.3f)\n",
      m.label, m.plantKdc, m.plantTauSec, m.plantDeadTimeSec, MOTOR_RUN_PWM, m.plantRpmRef,
      ss0, ss1, t283, t632);
  applySimcTuning(m);
  return true;
}

void updateSysId() {
  if (controlMode != MODE_SYSID) {
    return;
  }
  const uint32_t elapsed = millis() - sysIdPhaseStartMs;
  const double cmd = (sysIdPhase == 0) ? SYSID_PWM_LOW : SYSID_PWM_HIGH;
  setMotorOutput(motorA, motorA.activeInTest ? cmd : 0.0);
  setMotorOutput(motorB, motorB.activeInTest ? cmd : 0.0);

  if (sysIdPhase == 0) {
    if (elapsed >= SYSID_LOW_HOLD_MS - 700) {
      if (motorA.activeInTest) { motorA.sidSs0Sum += fabs(motorA.rpmFilt); motorA.sidSs0N++; }
      if (motorB.activeInTest) { motorB.sidSs0Sum += fabs(motorB.rpmFilt); motorB.sidSs0N++; }
    }
    if (elapsed >= SYSID_LOW_HOLD_MS) {
      sysIdPhase = 1;
      sysIdPhaseStartMs = millis();
    }
    return;
  }

  if (motorA.sidTraceN < kSysIdTraceMax) {
    const int i = motorA.sidTraceN;
    sysIdTraceT[i] = elapsed / 1000.0f;
    sysIdTraceA[i] = static_cast<float>(fabs(motorA.rpmFilt));
    sysIdTraceB[i] = static_cast<float>(fabs(motorB.rpmFilt));
    motorA.sidTraceN++;
    motorB.sidTraceN++;
  }
  if (elapsed >= SYSID_HIGH_HOLD_MS - 700) {
    if (motorA.activeInTest) { motorA.sidSs1Sum += fabs(motorA.rpmFilt); motorA.sidSs1N++; }
    if (motorB.activeInTest) { motorB.sidSs1Sum += fabs(motorB.rpmFilt); motorB.sidSs1N++; }
  }
  if (elapsed < SYSID_HIGH_HOLD_MS) {
    return;
  }

  dualPrintln("# ==================== SYSID SUMMARY ====================");
  bool any = false;
  if (motorA.activeInTest) { any |= identifyMotorPlant(motorA, sysIdTraceA, motorA.sidTraceN); }
  if (motorB.activeInTest) { any |= identifyMotorPlant(motorB, sysIdTraceB, motorB.sidTraceN); }
  if (any) {
    saveConfigToNvs();
    dualPrintln("# -> Saved G(s) + SIMC gains to NVS. Type 'm2' / 'm3' to verify (dyn=0 to compare static FF).");
  }
  dualPrintln("# =======================================================");
  resetAllPidAndStop(MODE_STOP);
}

// ============================================================================
// MODE 2 — NO-LOAD STEP RESPONSE (m2 / m2=0 / m2=30)
// Steps setpoint from 0 (or 30% RPM_max) directly to target SP under no load.
// Computes and prints Overshoot (%), Settling Time (s), Steady-State Ripple (%),
// and No-Load PWM headroom check against industrial benchmarks.
// ============================================================================
void resetMotorM3Tracker(MotorChannel &m);

void initMotorM2Step(MotorChannel &m, double startRatio) {
  const double targetSp =
      (m.userManualSetpoint && fabs(m.setpointRpm) > 1.0)
          ? fabs(m.setpointRpm)
          : m.recommendedSpRpm;
  m.m2StartRpm = startRatio * m.maxRpm;
  m.m2TargetRpm = targetSp;
  m.setpointRpm = m.m2StartRpm;
  m.m2PeakRpm = m.m2StartRpm;
  m.m2SettledTimeMs = 0;
  m.m2CurrentlySettled = false;
  m.m2InBandTicks = 0;
  m.m2OutBandTicks = 0;
  m.m2SteadyRpmSum = 0.0;
  m.m2SteadyPwmSum = 0.0;
  m.m2SteadyRpmMin = 1e9;
  m.m2SteadyRpmMax = -1e9;
  m.m2SteadySamples = 0;
}

void startMode2Step(double startRatio = 0.0) {
  m2StartRatio = constrain(startRatio, 0.0, 0.50);
  m2Phase = 0;
  m2PhaseStartMs = millis();
  resetMotorPidState(motorA);
  resetMotorPidState(motorB);
  resetMotorM3Tracker(motorA);
  resetMotorM3Tracker(motorB);
  initMotorM2Step(motorA, m2StartRatio);
  initMotorM2Step(motorB, m2StartRatio);
  controlMode = MODE_M2_STEP;

  dualPrintln("# ======================================================================");
  dualPrintf(
      "# [MODE 2 START] No-Load Step Response (%.0f%% -> Target SP) | Active=%s\n"
      "#   - Motor A: %.1f -> %.1f RPM | Motor B: %.1f -> %.1f RPM\n",
      m2StartRatio * 100.0, activeMotorsLabel(),
      motorA.m2StartRpm, motorA.m2TargetRpm,
      motorB.m2StartRpm, motorB.m2TargetRpm);
  dualPrintln("# ======================================================================");
}

void sampleMotorM2Metrics(MotorChannel &m, uint32_t stepElapsedMs) {
  if (!m.activeInTest) {
    return;
  }
  if (m.rpmFilt > m.m2PeakRpm) {
    m.m2PeakRpm = m.rpmFilt;
  }
  // Quantization-aware settling band (+/-6% or 1.4 RPM, with hysteresis against 1-pulse spikes)
  const double enterBand = fmax(1.4, fabs(m.m2TargetRpm) * 0.06);
  const double exitBand = enterBand * 1.45;
  const double absErr = fabs(m.m2TargetRpm - m.rpmFilt);

  if (absErr <= enterBand) {
    m.m2OutBandTicks = 0;
    if (!m.m2CurrentlySettled) {
      m.m2CurrentlySettled = true;
      m.m2SettledTimeMs = stepElapsedMs;
    }
  } else if (absErr > exitBand) {
    m.m2OutBandTicks++;
    if (m.m2OutBandTicks >= 3) {
      m.m2CurrentlySettled = false;
    }
  }

  // Steady-state window over the last 40% of the step evaluation duration
  if (stepElapsedMs >= (M2_STEP_EVAL_MS * 60) / 100) {
    m.m2SteadyRpmSum += m.rpmFilt;
    m.m2SteadyPwmSum += fabs(m.pwmCommand);
    if (m.rpmFilt < m.m2SteadyRpmMin) {
      m.m2SteadyRpmMin = m.rpmFilt;
    }
    if (m.rpmFilt > m.m2SteadyRpmMax) {
      m.m2SteadyRpmMax = m.rpmFilt;
    }
    m.m2SteadySamples++;
  }
}

void printMotorM2Report(const MotorChannel &m) {
  if (!m.activeInTest) {
    return;
  }
  const double stepMag = fmax(1.0, m.m2TargetRpm - m.m2StartRpm);
  const double overshootPct =
      (m.m2PeakRpm > m.m2TargetRpm)
          ? (((m.m2PeakRpm - m.m2TargetRpm) / stepMag) * 100.0)
          : 0.0;
  const double settleSec =
      m.m2CurrentlySettled ? (m.m2SettledTimeMs / 1000.0) : (M2_STEP_EVAL_MS / 1000.0);
  const double meanRpm =
      (m.m2SteadySamples > 0) ? (m.m2SteadyRpmSum / m.m2SteadySamples) : m.rpmFilt;
  const double meanPwm =
      (m.m2SteadySamples > 0) ? (m.m2SteadyPwmSum / m.m2SteadySamples) : fabs(m.pwmCommand);
  const double meanPct = (meanPwm / 255.0) * 100.0;
  const double ripplePct =
      (m.m2SteadySamples > 1 && m.m2TargetRpm > 0.5)
          ? (((m.m2SteadyRpmMax - m.m2SteadyRpmMin) / (2.0 * m.m2TargetRpm)) * 100.0)
          : 0.0;

  const bool passOvershoot = (overshootPct <= BENCH_MAX_OVERSHOOT_PCT);
  const bool passSettle = m.m2CurrentlySettled && (settleSec <= BENCH_MAX_SETTLE_S);
  const bool passRipple = (ripplePct <= BENCH_MAX_RIPPLE_PCT);
  const bool passHeadroom =
      (meanPwm >= BENCH_MIN_NOLOAD_PWM && meanPwm <= BENCH_MAX_NOLOAD_PWM);

  dualPrintf(
      "# [M2 STEP REPORT Motor %s] Step %.1f -> %.1f RPM:\n"
      "#   - Overshoot         : %5.1f%%  (Target < %.0f%%)          [%s]\n"
      "#   - Settling Time     : %5.2f s (Target %.1f-%.1f s)       [%s]\n"
      "#   - Steady-State RPM  : %5.2f RPM (Ripple +/-%4.1f%% <= %.0f%%) [%s]\n"
      "#   - No-Load PWM Zone  : %5.0f/255 (%4.1f%% | Target 150-190) [%s - %.1f%% headroom]\n",
      m.label, m.m2StartRpm, m.m2TargetRpm,
      overshootPct, BENCH_MAX_OVERSHOOT_PCT, passOvershoot ? "PASS" : "CHECK",
      settleSec, BENCH_MIN_SETTLE_S, BENCH_MAX_SETTLE_S, passSettle ? "PASS" : "CHECK",
      meanRpm, ripplePct, BENCH_MAX_RIPPLE_PCT, passRipple ? "PASS" : "CHECK",
      meanPwm, meanPct, passHeadroom ? "PASS" : "CHECK", 100.0 - meanPct);
}

void updateMode2Step() {
  if (controlMode != MODE_M2_STEP) {
    return;
  }
  const uint32_t elapsedMs = millis() - m2PhaseStartMs;

  if (m2Phase == 0) {
    if (elapsedMs >= M2_PRESTEP_HOLD_MS) {
      m2Phase = 1;
      m2PhaseStartMs = millis();
      motorA.setpointRpm = motorA.activeInTest ? motorA.m2TargetRpm : 0.0;
      motorB.setpointRpm = motorB.activeInTest ? motorB.m2TargetRpm : 0.0;
      motorA.m2PeakRpm = motorA.rpmFilt;
      motorB.m2PeakRpm = motorB.rpmFilt;
      dualPrintf(
          "# [M2 STEP TRIGGER] Setpoint stepped to target (spA=%.1f, spB=%.1f RPM)\n",
          motorA.setpointRpm, motorB.setpointRpm);
    }
    return;
  }

  if (m2Phase == 1) {
    sampleMotorM2Metrics(motorA, elapsedMs);
    sampleMotorM2Metrics(motorB, elapsedMs);
    if (elapsedMs >= M2_STEP_EVAL_MS) {
      m2Phase = 2;
      dualPrintln("# ==================== MODE 2 STEP RESPONSE SUMMARY ====================");
      printMotorM2Report(motorA);
      printMotorM2Report(motorB);
      dualPrintln("# -> Holding steady at 65% RPM_max (send 'm3' for Load Test or 'stop').");
      dualPrintln("# ======================================================================");
    }
  }
}

// ============================================================================
// MODE 3 — LOAD DISTURBANCE REJECTION (m3)
// Holds steady at 65% RPM_max so user can manually apply friction/load for
// 2-3 s and release (3x). Automatically detects load & recovery cycles and
// reports Load Recovery Time (target 0.2 - 0.6 s) and PWM boost headroom.
// ============================================================================
void resetMotorM3Tracker(MotorChannel &m) {
  m.m3InLoad = false;
  m.m3Recovering = false;
  m.m3LoadDetectTicks = 0;
  m.m3SettleDetectTicks = 0;
  m.m3LoadStartMs = 0;
  m.m3RecoveryStartMs = 0;
  m.m3BaselinePwm = static_cast<double>(MOTOR_RUN_PWM);
  m.m3MinLoadRpm = m.setpointRpm;
  m.m3PeakLoadPwm = 0.0;
  m.m3SteadyMinRpm = m.setpointRpm;
  m.m3SteadyMaxRpm = m.setpointRpm;
  m.m3CycleCount = 0;
}

void startMode3Load() {
  if (!motorA.userManualSetpoint || fabs(motorA.setpointRpm) < 1.0) {
    motorA.setpointRpm = motorA.recommendedSpRpm;
  }
  if (!motorB.userManualSetpoint || fabs(motorB.setpointRpm) < 1.0) {
    motorB.setpointRpm = motorB.recommendedSpRpm;
  }
  resetMotorPidState(motorA);
  resetMotorPidState(motorB);
  resetMotorM3Tracker(motorA);
  resetMotorM3Tracker(motorB);
  controlMode = MODE_M3_LOAD;

  dualPrintln("# ======================================================================");
  dualPrintf(
      "# [MODE 3 START] Load Disturbance Rejection (65%% RPM_max) | Active=%s\n"
      "#   - Target SP: spA=%.1f RPM (max %.0f), spB=%.1f RPM (max %.0f)\n"
      "#   - Apply manual friction/load for 2-3 s and release (repeat 3x)!\n",
      activeMotorsLabel(),
      motorA.setpointRpm, motorA.maxRpm,
      motorB.setpointRpm, motorB.maxRpm);
  dualPrintln("# ======================================================================");
}

void updateMotorM3Tracker(MotorChannel &m, uint32_t nowMs) {
  if (!m.activeInTest || fabs(m.setpointRpm) < 1.0) {
    return;
  }
  const double sp = fabs(m.setpointRpm);
  const double rpm = fabs(m.rpmFilt);
  const double pwm = fabs(m.pwmCommand);
  const double err = sp - rpm;
  const double dropThresh = fmax(1.8, sp * 0.12);
  const double settleBand = fmax(0.8, sp * 0.06);

  if (!m.m3InLoad) {
    // Track baseline steady-state no-load PWM when inside settling band
    if (fabs(err) <= settleBand) {
      m.m3BaselinePwm = 0.92 * m.m3BaselinePwm + 0.08 * pwm;
    }
    // Detect load disturbance application
    if (err >= dropThresh || (pwm - m.m3BaselinePwm) >= 22.0) {
      m.m3LoadDetectTicks++;
      if (m.m3LoadDetectTicks >= 3) {
        m.m3InLoad = true;
        m.m3Recovering = false;
        m.m3LoadStartMs = nowMs;
        m.m3RecoveryStartMs = nowMs;
        m.m3MinLoadRpm = rpm;
        m.m3PeakLoadPwm = pwm;
        m.m3SettleDetectTicks = 0;
        dualPrintf(
            "# [M3 LOAD DETECTED Motor %s] RPM dropped %.1f -> %.1f | PWM boosting %.0f -> %.0f...\n",
            m.label, sp, rpm, m.m3BaselinePwm, pwm);
      }
    } else {
      m.m3LoadDetectTicks = 0;
    }
    return;
  }

  // While in load event: track worst RPM drop and peak PWM boost
  if (rpm < m.m3MinLoadRpm) {
    m.m3MinLoadRpm = rpm;
    m.m3RecoveryStartMs = nowMs;  // Reset recovery timer at maximum dip trough
  }
  if (pwm > m.m3PeakLoadPwm) {
    m.m3PeakLoadPwm = pwm;
  }

  // Detect recovery back into the steady-state band
  if (fabs(err) <= settleBand) {
    m.m3SettleDetectTicks++;
    if (m.m3SettleDetectTicks >= 3) {
      m.m3CycleCount++;
      const double recSec = (nowMs - m.m3RecoveryStartMs) / 1000.0;
      const double maxDrop = sp - m.m3MinLoadRpm;
      const double pwmBoost = m.m3PeakLoadPwm - m.m3BaselinePwm;
      const bool passRec = (recSec <= BENCH_MAX_RECOVERY_S);

      dualPrintf(
          "# [M3 RECOVERY Motor %s | Cycle #%d] MaxDrop=-%.1f RPM (min %.1f) | "
          "PeakPWM=%.0f/255 (%4.1f%%, boost +%+.0f) | Recovery=%.2f s (Target %.1f-%.1f s) [%s]\n",
          m.label, m.m3CycleCount, maxDrop, m.m3MinLoadRpm,
          m.m3PeakLoadPwm, (m.m3PeakLoadPwm / 255.0) * 100.0, pwmBoost,
          recSec, BENCH_MIN_RECOVERY_S, BENCH_MAX_RECOVERY_S,
          passRec ? "PASS" : "CHECK");

      m.m3InLoad = false;
      m.m3Recovering = false;
      m.m3LoadDetectTicks = 0;
      m.m3SettleDetectTicks = 0;
    }
  } else {
    m.m3SettleDetectTicks = 0;
  }
}

// ============================================================================
// MODE 4 — RAMP / SINE TRACKING (m4 / m4=ramp / m4=sine)
// Dynamically varies setpoint between 35% and 75% of RPM_max using a
// selectable Trapezoidal Ramp or Sine Wave profile. Verifies tracking phase
// lag and confirms PWM does not saturate at 255 on wave peaks.
// ============================================================================
void resetMotorM4Stats(MotorChannel &m, uint32_t nowMs) {
  m.m4PeakPwm = 0.0;
  m.m4SqErrSum = 0.0;
  m.m4MaxAbsErr = 0.0;
  m.m4Samples = 0;
  m.m4CycleMaxSp = 0.0;
  m.m4CycleMaxRpm = 0.0;
  m.m4SpPeakMs = nowMs;
  m.m4RpmPeakMs = nowMs;
}

void startMode4Tracking(WaveProfile profile, uint32_t periodMs = M4_DEFAULT_PERIOD_MS) {
  m4WaveProfile = profile;
  m4PeriodMs = constrain(periodMs, 2000UL, 20000UL);
  m4WaveStartMs = millis();
  m4CycleIndex = 0;
  resetMotorPidState(motorA);
  resetMotorPidState(motorB);
  resetMotorM4Stats(motorA, m4WaveStartMs);
  resetMotorM4Stats(motorB, m4WaveStartMs);
  controlMode = MODE_M4_TRACK;

  dualPrintln("# ======================================================================");
  dualPrintf(
      "# [MODE 4 START] %s Tracking (35%% <-> 75%% RPM_max, Period=%.1f s) | Active=%s\n"
      "#   - Motor A wave: %.1f <-> %.1f RPM | Motor B wave: %.1f <-> %.1f RPM\n",
      (m4WaveProfile == WAVE_SINE) ? "SINE WAVE" : "TRAPEZOIDAL RAMP",
      m4PeriodMs / 1000.0, activeMotorsLabel(),
      M4_MIN_RPM_RATIO * motorA.maxRpm, M4_MAX_RPM_RATIO * motorA.maxRpm,
      M4_MIN_RPM_RATIO * motorB.maxRpm, M4_MAX_RPM_RATIO * motorB.maxRpm);
  dualPrintln("# ======================================================================");
}

double computeMode4Ratio(double phase01) {
  phase01 = constrain(phase01, 0.0, 1.0);
  if (m4WaveProfile == WAVE_SINE) {
    const double mid = 0.5 * (M4_MIN_RPM_RATIO + M4_MAX_RPM_RATIO);
    const double amp = 0.5 * (M4_MAX_RPM_RATIO - M4_MIN_RPM_RATIO);
    return mid - amp * cos(2.0 * M_PI * phase01);
  }
  // Trapezoidal Ramp: 0..0.25 ramp up, 0.25..0.50 hold high, 0.50..0.75 ramp down, 0.75..1.0 hold low
  if (phase01 < 0.25) {
    const double u = phase01 / 0.25;
    return M4_MIN_RPM_RATIO + u * (M4_MAX_RPM_RATIO - M4_MIN_RPM_RATIO);
  }
  if (phase01 < 0.50) {
    return M4_MAX_RPM_RATIO;
  }
  if (phase01 < 0.75) {
    const double u = (phase01 - 0.50) / 0.25;
    return M4_MAX_RPM_RATIO - u * (M4_MAX_RPM_RATIO - M4_MIN_RPM_RATIO);
  }
  return M4_MIN_RPM_RATIO;
}

void updateMotorM4Stats(MotorChannel &m, double ratio, uint32_t nowMs) {
  if (!m.activeInTest) {
    m.setpointRpm = 0.0;
    return;
  }
  m.setpointRpm = ratio * m.maxRpm;
  const double absPwm = fabs(m.pwmCommand);
  const double absErr = fabs(m.setpointRpm - m.rpmFilt);
  if (absPwm > m.m4PeakPwm) {
    m.m4PeakPwm = absPwm;
  }
  if (absErr > m.m4MaxAbsErr) {
    m.m4MaxAbsErr = absErr;
  }
  m.m4SqErrSum += absErr * absErr;
  m.m4Samples++;

  if (m.setpointRpm > m.m4CycleMaxSp) {
    m.m4CycleMaxSp = m.setpointRpm;
    m.m4SpPeakMs = nowMs;
  }
  if (m.rpmFilt > m.m4CycleMaxRpm) {
    m.m4CycleMaxRpm = m.rpmFilt;
    m.m4RpmPeakMs = nowMs;
  }
}

void printMotorM4CycleReport(const MotorChannel &m, int cycleNum) {
  if (!m.activeInTest || m.m4Samples <= 0) {
    return;
  }
  const double rmsErr = sqrt(m.m4SqErrSum / m.m4Samples);
  const bool noSat = (m.m4PeakPwm < 252.0);
  const long lagMs =
      (m.m4RpmPeakMs >= m.m4SpPeakMs)
          ? static_cast<long>(m.m4RpmPeakMs - m.m4SpPeakMs)
          : 0L;

  dualPrintf(
      "# [M4 %s Motor %s | Cycle #%d] SP=%.1f..%.1f RPM | RMS_Err=%.2f RPM (Max=%.1f) | "
      "PeakPWM=%.0f/255 (%4.1f%%) [%s] | Lag=~%ld ms\n",
      (m4WaveProfile == WAVE_SINE) ? "SINE" : "RAMP",
      m.label, cycleNum,
      M4_MIN_RPM_RATIO * m.maxRpm, M4_MAX_RPM_RATIO * m.maxRpm,
      rmsErr, m.m4MaxAbsErr,
      m.m4PeakPwm, (m.m4PeakPwm / 255.0) * 100.0,
      noSat ? "PASS: NO SATURATION" : "WARN: PWM SATURATED 255",
      lagMs);
}

void updateMode4Tracking(uint32_t nowMs) {
  if (controlMode != MODE_M4_TRACK) {
    return;
  }
  const uint32_t elapsedMs = nowMs - m4WaveStartMs;
  const int curCycle = static_cast<int>(elapsedMs / m4PeriodMs);
  if (curCycle > m4CycleIndex) {
    m4CycleIndex = curCycle;
    printMotorM4CycleReport(motorA, m4CycleIndex);
    printMotorM4CycleReport(motorB, m4CycleIndex);
    resetMotorM4Stats(motorA, nowMs);
    resetMotorM4Stats(motorB, nowMs);
  }
  const double phase01 =
      static_cast<double>(elapsedMs % m4PeriodMs) / static_cast<double>(m4PeriodMs);
  const double ratio = computeMode4Ratio(phase01);
  updateMotorM4Stats(motorA, ratio, nowMs);
  updateMotorM4Stats(motorB, ratio, nowMs);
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

// --- Open-Loop Diagnostic Test Mode (diag / diag=255 / diaga=255 / diagb=255) ---
void startOpenLoopDiag(double pwmA, double pwmB) {
  pwmA = constrain(pwmA, static_cast<double>(PID_PWM_MIN), static_cast<double>(PID_PWM_MAX));
  pwmB = constrain(pwmB, static_cast<double>(PID_PWM_MIN), static_cast<double>(PID_PWM_MAX));
  motorA.openLoopPwm = pwmA;
  motorB.openLoopPwm = pwmB;
  resetMotorPidState(motorA);
  resetMotorPidState(motorB);
  controlMode = MODE_DIAG;
  setMotorOutput(motorA, pwmA);
  setMotorOutput(motorB, pwmB);
  lastDiagLogMs = millis();
  dualPrintf(
      "# [DIAG START] Open-Loop Diagnostic Mode (PID=OFF) | pwmA=%.0f, pwmB=%.0f | "
      "Logging dt_ms, d_enc, chA/chB edges, pulse_hz, raw/filt RPM...\n",
      pwmA, pwmB);
}

void printDiagReport(uint32_t nowMs, double dt) {
  const double dtMs = dt * 1000.0;
  dualPrintf(
      "# [DIAG t=%7lums dt=%5.1fms] "
      "A(pwm=%+4.0f): d_enc=%+4ld edg=%3lu/%3lu hz=%6.1f rpm=%.1f(filt:%.1f) | "
      "B(pwm=%+4.0f): d_enc=%+4ld edg=%3lu/%3lu hz=%6.1f rpm=%.1f(filt:%.1f)\n",
      static_cast<unsigned long>(nowMs), dtMs,
      motorA.pwmCommand, motorA.encoderDelta, motorA.deltaEdgesChA, motorA.deltaEdgesChB,
      motorA.rawPulseHz, motorA.rpm, motorA.rpmFilt,
      motorB.pwmCommand, motorB.encoderDelta, motorB.deltaEdgesChA, motorB.deltaEdgesChB,
      motorB.rawPulseHz, motorB.rpm, motorB.rpmFilt);
}

void printCsvRow(uint32_t nowMs, double dt, const MotorChannel &m) {
  const double err = m.setpointRpm - m.rpmFilt;
  dualPrintf(
      "# CSV_%s,%lu,%.2f,%.2f,%.2f,%ld,%.1f,%.2f,%.1f,%.1f,%.1f,%.0f\n",
      m.label, static_cast<unsigned long>(nowMs), dt * 1000.0,
      m.setpointRpm, m.rpmFilt, m.encoderDelta, m.rawPulseHz,
      err, m.lastP, m.lastI, m.lastD, m.pwmCommand);
}

bool isClosedLoopPidMode(ControlMode m) {
  return (m == MODE_M2_STEP || m == MODE_M3_LOAD || m == MODE_M4_TRACK ||
          m == MODE_AUTOTEST);
}

void formatSideLoadStatus(const MotorChannel &m, char *outBuf, size_t cap) {
  if (!m.activeInTest) {
    snprintf(outBuf, cap, "DISABLED (Inactive in current test)");
    return;
  }
  const double absPwm = fabs(m.pwmCommand);
  const double pct = (absPwm / 255.0) * 100.0;
  if (absPwm < 3.0) {
    snprintf(outBuf, cap, "STOPPED (PWM=0)");
    return;
  }
  if (controlMode == MODE_M1_SWEEP) {
    snprintf(outBuf, cap, "M1 SWEEP (PWM=%+.0f | DZ=%d | Max=%.1f RPM)",
             m.pwmCommand, m.detectedPwmMin, m.detectedRpmMax);
    return;
  }
  if (controlMode == MODE_DIAG || controlMode == MODE_OPEN_LOOP) {
    snprintf(outBuf, cap, "OPEN_LOOP (Fixed PWM=%+.0f / %.1f%% | hz=%.1f)",
             m.pwmCommand, pct, m.rawPulseHz);
    return;
  }
  if (isClosedLoopPidMode(controlMode)) {
    const double err = m.setpointRpm - m.rpmFilt;
    const double headroomPct = fmax(0.0, 100.0 - pct);
    if (absPwm >= 250.0 && err > 2.0) {
      snprintf(outBuf, cap,
               "[SATURATED PWM=255] RPM=%.1f < SP=%.1f (err=%+.1f)",
               m.rpmFilt, m.setpointRpm, err);
      return;
    }
    if (m.m3InLoad || err >= fmax(1.8, fabs(m.setpointRpm) * 0.12)) {
      snprintf(outBuf, cap,
               "[LOAD COMPENSATING] err=%+.1f RPM -> PWM=%+.0f (%.1f%% | headroom=%.1f%%)",
               err, m.pwmCommand, pct, headroomPct);
      return;
    }
    snprintf(outBuf, cap,
             "PI TRACKING (PWM=%+.0f / %.1f%% | Headroom=+%.1f%%)",
             m.pwmCommand, pct, headroomPct);
    return;
  }
  snprintf(outBuf, cap, "RUNNING (PWM=%+.0f)", m.pwmCommand);
}

void printSidePulseReport(MotorChannel &m, const EncoderSnapshot &snap,
                          int lvlA, int lvlB, const char *in1Name,
                          const char *in2Name, bool updateReportCounters) {
  const double pwm = m.pwmCommand;
  const double pct = (fabs(pwm) / 255.0) * 100.0;
  const char *dirStr = (pwm > 0.5) ? "FWD" : ((pwm < -0.5) ? "REV" : "STP");
  const double rpmErr = m.setpointRpm - m.rpmFilt;

  const long d500 = snap.count - m.lastReportEncCount;
  const unsigned long dEdgA500 = snap.edgesChA - m.lastReportEdgesChA;
  const unsigned long dEdgB500 = snap.edgesChB - m.lastReportEdgesChB;
  if (updateReportCounters) {
    m.lastReportEncCount = snap.count;
    m.lastReportEdgesChA = snap.edgesChA;
    m.lastReportEdgesChB = snap.edgesChB;
  }

  char statusText[116];
  formatSideLoadStatus(m, statusText, sizeof(statusText));

  dualPrintf(
      "#   SIDE %s (GPIO%2d/%2d): PWM=%+4.0f/255 (%5.1f%% %s) [%s=%3d,%s=%3d] "
      "| PI[FF=%+4.0f P=%+4.0f I=%+4.0f D=%+3.0f] "
      "| SP=%5.1f | RPM=%5.1f (err %+5.1f) | Hz=%6.1f "
      "| Enc%s(%d,%d): cnt=%6ld (d=%+4ld/0.5s, dEdg=%lu/%lu, lvl=%d/%d) "
      "| %s\n",
      m.label, m.pinIn1, m.pinIn2, pwm, pct, dirStr, in1Name, m.lastDutyIn1,
      in2Name, m.lastDutyIn2, m.lastFF, m.lastP, m.lastI, m.lastD,
      m.setpointRpm, m.rpmFilt, rpmErr, m.loadPulseHzFilt,
      m.label, m.pinEncA, m.pinEncB,
      snap.count, d500, dEdgA500, dEdgB500, lvlA, lvlB, statusText);
}

void printHeartbeat(bool updateReportCounters = true) {
  const int lvl4 = gpio_get_level(static_cast<gpio_num_t>(ENCODER_A_CHA_PIN));
  const int lvl5 = gpio_get_level(static_cast<gpio_num_t>(ENCODER_A_CHB_PIN));
  const int lvl6 = gpio_get_level(static_cast<gpio_num_t>(ENCODER_B_CHA_PIN));
  const int lvl7 = gpio_get_level(static_cast<gpio_num_t>(ENCODER_B_CHB_PIN));

  const EncoderSnapshot snapA = takeEncoderSnapshotA();
  const EncoderSnapshot snapB = takeEncoderSnapshotB();

  const char *subState =
      (controlMode == MODE_SELF_TEST) ? kSelfTestSeq[selfTestStepIdx].name : "";

  dualPrintf(
      "# -------------------- [t=%6.1fs | Ts=%lums (dt=%5.2fms) | MODE=%s | ACTIVE=%s %s] --------------------\n",
      millis() / 1000.0, static_cast<unsigned long>(sampleTimeMs),
      lastPidDt * 1000.0, modeToString(controlMode), activeMotorsLabel(), subState);
  printSidePulseReport(motorA, snapA, lvl4, lvl5, "IN1", "IN2", updateReportCounters);
  printSidePulseReport(motorB, snapB, lvl6, lvl7, "IN3", "IN4", updateReportCounters);

  if (pinScannerEnabled) {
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
}

void printStatus() {
  dualPrintln("# ==========================================================================");
  dualPrintf(
      "# MODE: %s | ACTIVE: %s | Ts=%lu ms (dt=%.2f ms) | KF=%d(Q=%.2f,R=%.2f) | ALPHA=%.2f | HB=%d PLOT=%d CSV=%d\n"
      "#   - Motor A: maxRpm=%.1f | recSp=%.1f | sp=%.1f | Kp=%.2f Ki=%.2f Kd=%.2f Kff=%.2f Dz=%d(St=%d)\n"
      "#   - Motor B: maxRpm=%.1f | recSp=%.1f | sp=%.1f | Kp=%.2f Ki=%.2f Kd=%.2f Kff=%.2f Dz=%d(St=%d)\n",
      modeToString(controlMode), activeMotorsLabel(),
      static_cast<unsigned long>(sampleTimeMs), lastPidDt * 1000.0,
      kalmanEnabled ? 1 : 0, kalmanQ, kalmanR, lpfAlpha,
      heartbeatEnabled ? 1 : 0, teleplotEnabled ? 1 : 0, csvLogEnabled ? 1 : 0,
      motorA.maxRpm, motorA.recommendedSpRpm, motorA.setpointRpm,
      motorA.kp, motorA.ki, motorA.kd, motorA.kff, motorA.deadzonePwm, motorA.detectedPwmMin,
      motorB.maxRpm, motorB.recommendedSpRpm, motorB.setpointRpm,
      motorB.kp, motorB.ki, motorB.kd, motorB.kff, motorB.deadzonePwm, motorB.detectedPwmMin);
  dualPrintf("#   - DYN=%d DESAT=%d lambda=%.2f | Plant A: %s Kdc=%.4f tau=%.3f L=%.3f | Plant B: %s Kdc=%.4f tau=%.3f L=%.3f\n",
             dynamicPidEnabled ? 1 : 0, desatEnabled ? 1 : 0, simcLambdaRatio,
             motorA.plantValid ? "OK" : "n/a", motorA.plantKdc, motorA.plantTauSec, motorA.plantDeadTimeSec,
             motorB.plantValid ? "OK" : "n/a", motorB.plantKdc, motorB.plantTauSec, motorB.plantDeadTimeSec);
  printHeartbeat(false);
  dualPrintln("# ==========================================================================");
}

void printHelp() {
  dualPrintln("# ================ ESP32-S3 INDUSTRIAL PID TEST SUITE CLI ================");
  dualPrintln("# [TEST MODES]");
  dualPrintln("#   stop                 : Immediately stop both motors (MODE_STOP)");
  dualPrintln("#   m1 (or m1=1500)      : Mode 1 - Open-Loop & Deadzone Sweep (0..255 step 10)");
  dualPrintln("#   sysid                : Open-loop FOPDT G(s)=Kdc*e^(-Ls)/(tau*s+1) ID + SIMC auto Kp/Ki/Kd (keep wheel free)");
  dualPrintln("#   dyn=1|0 / lambda=X / desat=1|0 : Dynamic gains+inverse FF / SIMC speed ratio / anti-saturation governor");
  dualPrintln("#   m2 (or m2=0, m2=30)  : Mode 2 - No-Load Step Response (0/30% -> 65% RPM_max)");
  dualPrintln("#   m3                   : Mode 3 - Load Disturbance Rejection (steady 65% RPM_max)");
  dualPrintln("#   m4 / m4=ramp / m4=sine : Mode 4 - Ramp or Sine Tracking (35%..75% RPM_max)");
  dualPrintln("#   diag / diag=255      : Raw Open-Loop Counter Diagnostic (diaga=X, diagb=X)");
  dualPrintln("# [MOTOR SELECTION]");
  dualPrintln("#   a / b / both         : Select active motor(s) for tests & tuning commands");
  dualPrintln("# [RUNTIME TUNING]");
  dualPrintln("#   sp=X (spa=X, spb=X)  : Set target RPM (targets active motor(s); sp=0 stops)");
  dualPrintln("#   kp=X (kpa=X, kpb=X)  : Set proportional gain Kp");
  dualPrintln("#   ki=X (kia=X, kib=X)  : Set integral gain Ki");
  dualPrintln("#   kd=X (kda=X, kdb=X)  : Set derivative gain Kd (default 0.0 for PI)");
  dualPrintln("#   ff=X (ffa=X, ffb=X)  : Set feedforward gain Kff");
  dualPrintln("#   dz=X (dza=X, dzb=X)  : Set deadzone PWM (0..120)");
  dualPrintln("#   maxrpm=X (maxrpma/b) : Set measured RPM_max & auto-update 65% SP + Kff");
  dualPrintln("#   ts=X                 : Set sampling period Ts in ms (50..100 ms, default 50)");
  dualPrintln("#   kf=1|0 / kfq=X / kfr=X : Enable/tune 1D Velocity Kalman Filter (Q=0.45, R=1.80)");
  dualPrintln("#   alpha=X              : Set EMA low-pass filter alpha (0.05..1.0, default 0.25)");
  dualPrintln("#   pwm=X / pct=X        : Direct open-loop PWM (-255..255) or % (-100..100%)");
  dualPrintln("#   zero -> caldone=N    : Hand-turn CPR calibration | dirflip / cpr=X");
  dualPrintln("#   resetcfg             : Clear NVS Flash config & restore config.h defaults");
  dualPrintln("#   hb=1|0  plot=1|0  csv=1|0  status  help");
  dualPrintln("# ========================================================================");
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

  const bool passOvershoot = overshootPct <= BENCH_MAX_OVERSHOOT_PCT;
  const bool passSteady = (fabs(target) < 1.0) ? (fabs(steadyMeanRpm) < 3.0)
                                               : (steadyAbsErr <= 6.0);
  const bool passSettling =
      m.stageCurrentlySettled && (m.stageSettledTimeMs <= 1000);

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

  const double band = fmax(2.0, fabs(target) * 0.05);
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

void applyPctToMotor(MotorChannel &m, double pct) {
  pct = constrain(pct, -100.0, 100.0);
  const double p = static_cast<double>(lround((pct / 100.0) * 255.0));
  m.openLoopPwm = p;
  m.m3BaselinePwm = fabs(p);
  resetMotorPidState(m);

  if (isClosedLoopPidMode(controlMode)) {
    if (fabs(p) < 1.0) {
      m.setpointRpm = 0.0;
      setMotorOutput(m, 0.0);
    } else {
      const double magSp =
          (fabs(m.setpointRpm) > 1.0) ? fabs(m.setpointRpm) : m.recommendedSpRpm;
      m.setpointRpm = (p >= 0.0) ? magSp : -magSp;
      m.kff = fabs(p) / magSp;
      setMotorOutput(m, p);
    }
  } else {
    if (controlMode != MODE_DIAG) {
      controlMode = MODE_OPEN_LOOP;
    }
    setMotorOutput(m, p);
  }
  saveConfigToNvs();
}

void applySetpointToMotor(MotorChannel &m, double newSp) {
  if (fabs(newSp) < 0.5 || fabs(newSp - m.setpointRpm) >= 1.0 ||
      (newSp * m.setpointRpm) < 0.0) {
    resetMotorPidState(m);
  }
  m.setpointRpm = newSp;
  m.userManualSetpoint = (fabs(newSp) >= 0.5);
  m.baselineLocked = true;
  resetMotorM3Tracker(m);
  saveConfigToNvs();
}

void updateMotorMaxRpm(MotorChannel &m, double newMaxRpm) {
  if (newMaxRpm <= 1.0) {
    return;
  }
  m.maxRpm = newMaxRpm;
  m.detectedRpmMax = newMaxRpm;
  m.recommendedSpRpm = TARGET_HEADROOM_RATIO * newMaxRpm;
  m.setpointRpm = m.recommendedSpRpm;
  m.userManualSetpoint = false;
  m.kff = static_cast<double>(MOTOR_RUN_PWM) / m.recommendedSpRpm;
  resetMotorPidState(m);
  resetMotorM3Tracker(m);
  saveConfigToNvs();
  dualPrintf(
      "# [OK Motor %s] RPM_max=%.1f -> 65%% Setpoint=%.1f RPM, Kff=%.3f (saved to NVS)\n",
      m.label, m.maxRpm, m.recommendedSpRpm, m.kff);
}

void selectActiveMotors(bool enableA, bool enableB) {
  motorA.activeInTest = enableA;
  motorB.activeInTest = enableB;
  if (!enableA) {
    resetMotorPidState(motorA);
    setMotorOutput(motorA, 0.0);
    motorA.rpm = 0.0;
    motorA.rpmFilt = 0.0;
    motorA.rawPulseHz = 0.0;
    motorA.loadPulseHzFilt = 0.0;
  }
  if (!enableB) {
    resetMotorPidState(motorB);
    setMotorOutput(motorB, 0.0);
    motorB.rpm = 0.0;
    motorB.rpmFilt = 0.0;
    motorB.rawPulseHz = 0.0;
    motorB.loadPulseHzFilt = 0.0;
  }
  saveConfigToNvs();
  dualPrintf("# [OK] Active Motor Selection = %s (saved to NVS Flash)\n", activeMotorsLabel());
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
  String valLower = valStr;
  valLower.toLowerCase();

  if (sep < 0) {
    if (name == "help" || name == "?") {
      printHelp();
    } else if (name == "status") {
      printStatus();
    } else if (name == "a") {
      selectActiveMotors(true, false);
    } else if (name == "b") {
      selectActiveMotors(false, true);
    } else if (name == "both" || name == "ab") {
      selectActiveMotors(true, true);
    } else if (name == "m1") {
      startMode1Sweep(M1_STEP_HOLD_MS);
    } else if (name == "sysid") {
      startSysId();
    } else if (name == "m2") {
      startMode2Step(0.0);
    } else if (name == "m3" || name == "pid") {
      startMode3Load();
    } else if (name == "m4" || name == "ramp") {
      startMode4Tracking(WAVE_TRAPEZOID_RAMP, m4PeriodMs);
    } else if (name == "sine") {
      startMode4Tracking(WAVE_SINE, m4PeriodMs);
    } else if (name == "selftest" || name == "test") {
      startSelfTest();
    } else if (name == "diag") {
      startOpenLoopDiag(DIAG_DEFAULT_PWM, DIAG_DEFAULT_PWM);
    } else if (name == "stop") {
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
      resetMotorPidState(motorA);
      resetMotorPidState(motorB);
      dualPrintf("# [OK] Flipped DIR_A=%+d, DIR_B=%+d\n",
                 motorA.encoderDirectionSign, motorB.encoderDirectionSign);
    } else if (name == "dirflipa") {
      motorA.encoderDirectionSign = -motorA.encoderDirectionSign;
      resetMotorPidState(motorA);
      dualPrintf("# [OK] Flipped DIR_A -> %+d\n", motorA.encoderDirectionSign);
    } else if (name == "dirflipb") {
      motorB.encoderDirectionSign = -motorB.encoderDirectionSign;
      resetMotorPidState(motorB);
      dualPrintf("# [OK] Flipped DIR_B -> %+d\n", motorB.encoderDirectionSign);
    } else if (name == "autotest") {
      startAutoTest(true, true);
    } else if (name == "autotesta") {
      startAutoTest(true, false);
    } else if (name == "autotestb") {
      startAutoTest(false, true);
    } else if (name == "resetcfg" || name == "default") {
      clearNvsConfig();
    } else {
      dualPrintf("# [WARN] Unknown command '%s'. Type 'help' for list.\n",
                 line.c_str());
    }
    return;
  }

  // String-valued key=value commands
  if (name == "motor" || name == "sel") {
    if (valLower == "a") {
      selectActiveMotors(true, false);
    } else if (valLower == "b") {
      selectActiveMotors(false, true);
    } else if (valLower == "both" || valLower == "ab") {
      selectActiveMotors(true, true);
    } else {
      dualPrintf("# [ERR] Use motor=a, motor=b, or motor=both\n");
    }
    return;
  }

  if (name == "m4") {
    if (valLower == "sine" || valLower == "sin" || valLower == "1") {
      startMode4Tracking(WAVE_SINE, m4PeriodMs);
    } else {
      startMode4Tracking(WAVE_TRAPEZOID_RAMP, m4PeriodMs);
    }
    return;
  }

  if (name == "mode") {
    if (valLower == "stop") {
      resetAllPidAndStop(MODE_STOP);
      dualPrintln("# [OK] MODE_STOP");
    } else if (valLower == "m1" || valLower == "sweep") {
      startMode1Sweep(M1_STEP_HOLD_MS);
    } else if (valLower == "m2" || valLower == "step") {
      startMode2Step(0.0);
    } else if (valLower == "m3" || valLower == "pid" || valLower == "load") {
      startMode3Load();
    } else if (valLower == "m4" || valLower == "ramp") {
      startMode4Tracking(WAVE_TRAPEZOID_RAMP, m4PeriodMs);
    } else if (valLower == "sine") {
      startMode4Tracking(WAVE_SINE, m4PeriodMs);
    } else if (valLower == "cal") {
      resetAllPidAndStop(MODE_CALIBRATE);
      dualPrintln("# [OK] MODE_CALIBRATE");
    } else if (valLower == "selftest" || valLower == "test") {
      startSelfTest();
    } else if (valLower == "diag") {
      startOpenLoopDiag(DIAG_DEFAULT_PWM, DIAG_DEFAULT_PWM);
    } else if (valLower == "pwm" || valLower == "open") {
      resetMotorPidState(motorA);
      resetMotorPidState(motorB);
      controlMode = MODE_OPEN_LOOP;
      setMotorOutput(motorA, motorA.openLoopPwm);
      setMotorOutput(motorB, motorB.openLoopPwm);
      dualPrintf("# [OK] MODE_OPEN_LOOP (pwmA=%.0f, pwmB=%.0f)\n",
                 motorA.openLoopPwm, motorB.openLoopPwm);
    }
    return;
  }

  char *end = nullptr;
  const double value = strtod(valStr.c_str(), &end);
  if (end == valStr.c_str() || *end != '\0' || !isfinite(value)) {
    dualPrintf("# [ERR] Invalid numeric value in '%s'\n", line.c_str());
    return;
  }

  if (name == "m1") {
    startMode1Sweep(static_cast<uint32_t>(constrain(value, 500.0, 5000.0)));
  } else if (name == "m2") {
    const double ratio = (value >= 1.0) ? (value / 100.0) : value;
    startMode2Step(ratio);
  } else if (name == "m4period" && value >= 1.0) {
    m4PeriodMs = static_cast<uint32_t>(constrain(value * 1000.0, 2000.0, 20000.0));
    dualPrintf("# [OK] Mode 4 wave period = %.1f s\n", m4PeriodMs / 1000.0);
  } else if (name == "ts") {
    sampleTimeMs = static_cast<uint32_t>(
        constrain(lround(value), static_cast<long>(MIN_SAMPLE_TIME_MS),
                  static_cast<long>(MAX_SAMPLE_TIME_MS)));
    sampleTimeUs = sampleTimeMs * 1000UL;
    // Keep Teleplot interval >= 40 ms (<= 25 Hz) so 115200 baud UART0 never saturates
    telemetryIntervalUs = (sampleTimeUs >= 40000UL) ? sampleTimeUs : 40000UL;
    dualPrintf("# [OK] Sampling period Ts = %lu ms (%.1f Hz control loop)\n",
               static_cast<unsigned long>(sampleTimeMs), 1000.0 / sampleTimeMs);
  } else if (name == "maxrpm" && value > 1.0) {
    if (motorA.activeInTest) {
      updateMotorMaxRpm(motorA, value);
    }
    if (motorB.activeInTest) {
      updateMotorMaxRpm(motorB, value);
    }
  } else if (name == "maxrpma" && value > 1.0) {
    updateMotorMaxRpm(motorA, value);
  } else if (name == "maxrpmb" && value > 1.0) {
    updateMotorMaxRpm(motorB, value);
  } else if (name == "diag") {
    startOpenLoopDiag(value, value);
  } else if (name == "diaga") {
    startOpenLoopDiag(value, 0.0);
  } else if (name == "diagb") {
    startOpenLoopDiag(0.0, value);
  } else if (name == "pct") {
    if (motorA.activeInTest) {
      applyPctToMotor(motorA, value);
    }
    if (motorB.activeInTest) {
      applyPctToMotor(motorB, value);
    }
    const double actualPwm = motorA.activeInTest ? motorA.openLoopPwm : motorB.openLoopPwm;
    const double actualPct = (actualPwm / 255.0) * 100.0;
    dualPrintf("# [OK] Power (%s) = %.1f%% (PWM = %.0f/255, MODE=%s)\n",
               activeMotorsLabel(), actualPct, actualPwm,
               modeToString(controlMode));
  } else if (name == "pcta") {
    applyPctToMotor(motorA, value);
    dualPrintf("# [OK] Power Side A = %.1f%% (PWM = %.0f/255, MODE=%s)\n",
               (motorA.openLoopPwm / 255.0) * 100.0, motorA.openLoopPwm,
               modeToString(controlMode));
  } else if (name == "pctb") {
    applyPctToMotor(motorB, value);
    dualPrintf("# [OK] Power Side B = %.1f%% (PWM = %.0f/255, MODE=%s)\n",
               (motorB.openLoopPwm / 255.0) * 100.0, motorB.openLoopPwm,
               modeToString(controlMode));
  } else if (name == "kp" && value >= 0.0) {
    if (motorA.activeInTest) {
      motorA.kp = value;
    }
    if (motorB.activeInTest) {
      motorB.kp = value;
    }
    dualPrintf("# [OK] kp (%s) = %.4f (kpA=%.3f, kpB=%.3f)\n",
               activeMotorsLabel(), value, motorA.kp, motorB.kp);
  } else if (name == "kpa" && value >= 0.0) {
    motorA.kp = value;
    dualPrintf("# [OK] kpA = %.4f\n", value);
  } else if (name == "kpb" && value >= 0.0) {
    motorB.kp = value;
    dualPrintf("# [OK] kpB = %.4f\n", value);
  } else if (name == "ki" && value >= 0.0) {
    if (motorA.activeInTest) {
      motorA.ki = value;
    }
    if (motorB.activeInTest) {
      motorB.ki = value;
    }
    dualPrintf("# [OK] ki (%s) = %.4f (kiA=%.3f, kiB=%.3f)\n",
               activeMotorsLabel(), value, motorA.ki, motorB.ki);
  } else if (name == "kia" && value >= 0.0) {
    motorA.ki = value;
    dualPrintf("# [OK] kiA = %.4f\n", value);
  } else if (name == "kib" && value >= 0.0) {
    motorB.ki = value;
    dualPrintf("# [OK] kiB = %.4f\n", value);
  } else if (name == "kd" && value >= 0.0) {
    if (motorA.activeInTest) {
      motorA.kd = value;
    }
    if (motorB.activeInTest) {
      motorB.kd = value;
    }
    dualPrintf("# [OK] kd (%s) = %.4f (kdA=%.3f, kdB=%.3f)\n",
               activeMotorsLabel(), value, motorA.kd, motorB.kd);
  } else if (name == "kda" && value >= 0.0) {
    motorA.kd = value;
    dualPrintf("# [OK] kdA = %.4f\n", value);
  } else if (name == "kdb" && value >= 0.0) {
    motorB.kd = value;
    dualPrintf("# [OK] kdB = %.4f\n", value);
  } else if (name == "ff" || name == "kff") {
    if (motorA.activeInTest) {
      motorA.kff = fmax(0.0, value);
    }
    if (motorB.activeInTest) {
      motorB.kff = fmax(0.0, value);
    }
    dualPrintf("# [OK] kff (%s) = %.4f (kffA=%.3f, kffB=%.3f)\n",
               activeMotorsLabel(), value, motorA.kff, motorB.kff);
  } else if (name == "ffa") {
    motorA.kff = fmax(0.0, value);
    dualPrintf("# [OK] kffA = %.4f\n", motorA.kff);
  } else if (name == "ffb") {
    motorB.kff = fmax(0.0, value);
    dualPrintf("# [OK] kffB = %.4f\n", motorB.kff);
  } else if (name == "dz") {
    const int dz = constrain(static_cast<int>(lround(value)), 0, 120);
    if (motorA.activeInTest) {
      motorA.deadzonePwm = dz;
    }
    if (motorB.activeInTest) {
      motorB.deadzonePwm = dz;
    }
    dualPrintf("# [OK] deadzonePwm (%s) = %d\n", activeMotorsLabel(), dz);
  } else if (name == "dza") {
    motorA.deadzonePwm = constrain(static_cast<int>(lround(value)), 0, 120);
    dualPrintf("# [OK] deadzonePwmA = %d\n", motorA.deadzonePwm);
  } else if (name == "dzb") {
    motorB.deadzonePwm = constrain(static_cast<int>(lround(value)), 0, 120);
    dualPrintf("# [OK] deadzonePwmB = %d\n", motorB.deadzonePwm);
  } else if (name == "alpha") {
    lpfAlpha = constrain(value, 0.05, 1.0);
    dualPrintf("# [OK] EMA LPF alpha = %.2f\n", lpfAlpha);
  } else if (name == "kf") {
    kalmanEnabled = (value != 0.0);
    motorA.kfInitialized = false;
    motorB.kfInitialized = false;
    dualPrintf("# [OK] 1D Velocity Kalman Filter = %s (Q=%.3f, R=%.3f)\n",
               kalmanEnabled ? "ON" : "OFF", kalmanQ, kalmanR);
  } else if (name == "dyn") {
    dynamicPidEnabled = (value != 0.0);
    motorA.integral = 0.0;
    motorB.integral = 0.0;
    saveConfigToNvs();
    dualPrintf("# [OK] Dynamic PID + inverse G(s) FF = %s\n", dynamicPidEnabled ? "ON" : "OFF");
  } else if (name == "desat") {
    desatEnabled = (value != 0.0);
    saveConfigToNvs();
    dualPrintf("# [OK] De-Saturation Governor = %s\n", desatEnabled ? "ON" : "OFF");
  } else if (name == "lambda") {
    simcLambdaRatio = constrain(value, 0.4, 2.0);
    dualPrintf("# [OK] SIMC lambda ratio = %.2f\n", simcLambdaRatio);
    if (motorA.activeInTest) { applySimcTuning(motorA); }
    if (motorB.activeInTest) { applySimcTuning(motorB); }
    saveConfigToNvs();
  } else if (name == "kfq" && value > 0.0) {
    kalmanQ = constrain(value, 0.001, 50.0);
    dualPrintf("# [OK] Kalman Process Noise Q = %.3f\n", kalmanQ);
  } else if (name == "kfr" && value > 0.0) {
    kalmanR = constrain(value, 0.01, 100.0);
    dualPrintf("# [OK] Kalman Measurement Noise R = %.3f\n", kalmanR);
  } else if (name == "sp") {
    if (motorA.activeInTest) {
      applySetpointToMotor(motorA, value);
    }
    if (motorB.activeInTest) {
      applySetpointToMotor(motorB, value);
    }
    if (!isClosedLoopPidMode(controlMode)) {
      controlMode = MODE_M3_LOAD;
    }
    dualPrintf("# [OK] setpointRpm (%s) -> spA=%.2f, spB=%.2f RPM (MODE=%s)\n",
               activeMotorsLabel(), motorA.setpointRpm, motorB.setpointRpm,
               modeToString(controlMode));
  } else if (name == "spa") {
    applySetpointToMotor(motorA, value);
    if (!isClosedLoopPidMode(controlMode)) {
      controlMode = MODE_M3_LOAD;
    }
    dualPrintf("# [OK] setpointRpmA = %.2f RPM (spB=%.2f)\n",
               motorA.setpointRpm, motorB.setpointRpm);
  } else if (name == "spb") {
    applySetpointToMotor(motorB, value);
    if (!isClosedLoopPidMode(controlMode)) {
      controlMode = MODE_M3_LOAD;
    }
    dualPrintf("# [OK] setpointRpmB = %.2f RPM (spA=%.2f)\n",
               motorB.setpointRpm, motorA.setpointRpm);
  } else if (name == "pwm") {
    const double p = constrain(value, static_cast<double>(PID_PWM_MIN),
                               static_cast<double>(PID_PWM_MAX));
    resetMotorPidState(motorA);
    resetMotorPidState(motorB);
    controlMode = MODE_OPEN_LOOP;
    if (motorA.activeInTest) {
      motorA.openLoopPwm = p;
      setMotorOutput(motorA, p);
    } else {
      motorA.openLoopPwm = 0.0;
      setMotorOutput(motorA, 0.0);
    }
    if (motorB.activeInTest) {
      motorB.openLoopPwm = p;
      setMotorOutput(motorB, p);
    } else {
      motorB.openLoopPwm = 0.0;
      setMotorOutput(motorB, 0.0);
    }
    dualPrintf("# [OK] MODE_OPEN_LOOP pwm (%s) = %.0f (%.1f%%)\n",
               activeMotorsLabel(), p, (fabs(p) / 255.0) * 100.0);
  } else if (name == "pwma") {
    motorA.openLoopPwm = constrain(value, static_cast<double>(PID_PWM_MIN),
                                   static_cast<double>(PID_PWM_MAX));
    resetMotorPidState(motorA);
    if (controlMode != MODE_OPEN_LOOP) {
      resetMotorPidState(motorB);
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
    resetMotorPidState(motorB);
    if (controlMode != MODE_OPEN_LOOP) {
      resetMotorPidState(motorA);
      motorA.openLoopPwm = 0.0;
      setMotorOutput(motorA, 0.0);
      controlMode = MODE_OPEN_LOOP;
    }
    setMotorOutput(motorB, motorB.openLoopPwm);
    dualPrintf("# [OK] MODE_OPEN_LOOP pwmB = %.0f (pwmA = %.0f)\n",
               motorB.openLoopPwm, motorA.openLoopPwm);
  } else if (name == "cpr" && value > 0.0) {
    if (motorA.activeInTest) {
      motorA.countsPerRev = value;
    }
    if (motorB.activeInTest) {
      motorB.countsPerRev = value;
    }
    dualPrintf("# [OK] CPR (%s) = %.2f (CPR_A=%.1f, CPR_B=%.1f)\n",
               activeMotorsLabel(), value, motorA.countsPerRev, motorB.countsPerRev);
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
    const int d = (value >= 0.0) ? 1 : -1;
    if (motorA.activeInTest) {
      motorA.encoderDirectionSign = d;
      resetMotorPidState(motorA);
    }
    if (motorB.activeInTest) {
      motorB.encoderDirectionSign = d;
      resetMotorPidState(motorB);
    }
    dualPrintf("# [OK] DIR (%s) = %+d\n", activeMotorsLabel(), d);
  } else if (name == "dira") {
    motorA.encoderDirectionSign = (value >= 0.0) ? 1 : -1;
    resetMotorPidState(motorA);
    dualPrintf("# [OK] DIR_A = %+d\n", motorA.encoderDirectionSign);
  } else if (name == "dirb") {
    motorB.encoderDirectionSign = (value >= 0.0) ? 1 : -1;
    resetMotorPidState(motorB);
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
  } else if (name == "csv") {
    csvLogEnabled = (value != 0.0);
    dualPrintf("# [OK] CSV diagnostic log = %s\n",
               csvLogEnabled ? "ON" : "OFF");
  } else if (name == "fallback") {
    loadPulseFallbackEnabled = (value != 0.0);
    motorA.hasFullHallSignal = !loadPulseFallbackEnabled;
    motorB.hasFullHallSignal = !loadPulseFallbackEnabled;
    resetMotorPidState(motorA);
    resetMotorPidState(motorB);
    dualPrintf("# [OK] Load-Pulse Fallback Mode = %s (%s)\n",
               loadPulseFallbackEnabled ? "ON" : "OFF",
               loadPulseFallbackEnabled ? "Synthetic Load Drop" : "True Hall Quadrature");
  } else if (name == "scan") {
    pinScannerEnabled = (value != 0.0);
    if (pinScannerEnabled && !pinScannerInitialized) {
      initCandidatePinScanner();
    }
    dualPrintf("# [OK] Candidate GPIO Pin Scanner = %s\n",
               pinScannerEnabled ? "ON" : "OFF");
  } else {
    dualPrintf("# [WARN] Unhandled parameter '%s'\n", line.c_str());
    return;
  }
  saveConfigToNvs();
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

// Physical BOOT button (GPIO 0) non-blocking mode & motor switcher (read-only after boot):
// - Short press (50..700 ms): Cycle M3 -> M1 -> M2 -> M4_RAMP -> M4_SINE -> STOP
// - Long press (>= 900 ms): Cycle BOTH (A&B) -> MOTOR A ONLY -> MOTOR B ONLY
bool bootBtnPressed = false;
bool bootBtnLongHandled = false;
uint32_t bootBtnDownMs = 0;

void pollBootButton() {
  const uint32_t nowMs = millis();
  if (nowMs < 3000) {
    return;
  }
  const bool isDown = (gpio_get_level(GPIO_NUM_0) == 0);
  if (isDown && !bootBtnPressed) {
    bootBtnPressed = true;
    bootBtnLongHandled = false;
    bootBtnDownMs = nowMs;
  } else if (isDown && bootBtnPressed && !bootBtnLongHandled) {
    if ((nowMs - bootBtnDownMs) >= 900) {
      bootBtnLongHandled = true;
      if (motorA.activeInTest && motorB.activeInTest) {
        selectActiveMotors(true, false);
      } else if (motorA.activeInTest) {
        selectActiveMotors(false, true);
      } else {
        selectActiveMotors(true, true);
      }
    }
  } else if (!isDown && bootBtnPressed) {
    const uint32_t heldMs = nowMs - bootBtnDownMs;
    bootBtnPressed = false;
    if (!bootBtnLongHandled && heldMs >= 50) {
      if (controlMode == MODE_M3_LOAD) {
        startMode1Sweep(M1_STEP_HOLD_MS);
      } else if (controlMode == MODE_M1_SWEEP) {
        startMode2Step(0.0);
      } else if (controlMode == MODE_M2_STEP) {
        startMode4Tracking(WAVE_TRAPEZOID_RAMP, m4PeriodMs);
      } else if (controlMode == MODE_M4_TRACK && m4WaveProfile == WAVE_TRAPEZOID_RAMP) {
        startMode4Tracking(WAVE_SINE, m4PeriodMs);
      } else if (controlMode == MODE_M4_TRACK) {
        resetAllPidAndStop(MODE_STOP);
        dualPrintln("# [BOOT BTN] Switched to MODE_STOP.");
      } else {
        startMode3Load();
      }
    }
  }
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

void setup() {
  initMotorChannelDefaults();
  const bool loadedNvs = loadConfigFromNvs();

  Serial.begin(115200);
#if DUAL_USB_UART_SERIAL
  Serial.setTxTimeoutMs(0);
  Serial0.setTxBufferSize(2048);
  Serial0.begin(115200);
#endif

  pinMode(ENCODER_A_CHA_PIN, INPUT_PULLUP);
  pinMode(ENCODER_A_CHB_PIN, INPUT_PULLUP);
  pinMode(ENCODER_B_CHA_PIN, INPUT_PULLUP);
  pinMode(ENCODER_B_CHB_PIN, INPUT_PULLUP);
  if (pinScannerEnabled) {
    initCandidatePinScanner();
  }

  initMotorPwm(motorA);
  initMotorPwm(motorB);

  attachInterrupt(digitalPinToInterrupt(ENCODER_A_CHA_PIN), onEncoderAChange, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENCODER_A_CHB_PIN), onEncoderAChBEdge, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENCODER_B_CHA_PIN), onEncoderBChange, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENCODER_B_CHB_PIN), onEncoderBChBEdge, CHANGE);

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
  motorA.lastEdgesChA = initA.edgesChA;
  motorA.lastEdgesChB = initA.edgesChB;
  motorB.lastEncoderCount = initB.count;
  motorB.lastEdgesChA = initB.edgesChA;
  motorB.lastEdgesChB = initB.edgesChB;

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

void loop() {
  pollSerialInput();
  pollBootButton();
  pollCandidatePinScanner();
  const uint32_t now = micros();

  if (static_cast<uint32_t>(now - lastRpmTimeUs) >= sampleTimeUs) {
    const uint32_t elapsedUs = now - lastRpmTimeUs;
    const double dt = static_cast<double>(elapsedUs) / 1000000.0;

    // Phase-locked sample scheduling (prevents drift; resyncs if delayed by >2 periods)
    if (elapsedUs >= sampleTimeUs * 2) {
      lastRpmTimeUs = now;
    } else {
      lastRpmTimeUs += sampleTimeUs;
    }
    lastPidDt = dt;

    // Atomic per-encoder snapshot (count + ChA edges + ChB edges in a single critical section)
    const EncoderSnapshot snapA = takeEncoderSnapshotA();
    const EncoderSnapshot snapB = takeEncoderSnapshotB();

    sampleMotorRpm(motorA, snapA, dt);
    sampleMotorRpm(motorB, snapB, dt);

    const uint32_t nowMs = millis();

    if (controlMode == MODE_M1_SWEEP) {
      updateMode1Sweep();
    } else if (controlMode == MODE_SYSID) {
      updateSysId();
    } else if (controlMode == MODE_M2_STEP) {
      updateMode2Step();
      runMotorPid(motorA, dt);
      runMotorPid(motorB, dt);
    } else if (controlMode == MODE_M3_LOAD) {
      runMotorPid(motorA, dt);
      runMotorPid(motorB, dt);
      updateMotorM3Tracker(motorA, nowMs);
      updateMotorM3Tracker(motorB, nowMs);
    } else if (controlMode == MODE_M4_TRACK) {
      updateMode4Tracking(nowMs);
      runMotorPid(motorA, dt);
      runMotorPid(motorB, dt);
    } else if (controlMode == MODE_AUTOTEST) {
      updateAutoTest();
      if (controlMode == MODE_AUTOTEST) {
        runMotorPid(motorA, dt);
        runMotorPid(motorB, dt);
      }
    } else if (controlMode == MODE_SELF_TEST) {
      updateSelfTest();
    } else if (controlMode == MODE_OPEN_LOOP || controlMode == MODE_DIAG) {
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

    if (controlMode == MODE_DIAG && (nowMs - lastDiagLogMs) >= DIAG_LOG_INTERVAL_MS) {
      lastDiagLogMs = nowMs;
      printDiagReport(nowMs, dt);
    }
    if (csvLogEnabled) {
      printCsvRow(nowMs, dt, motorA);
      printCsvRow(nowMs, dt, motorB);
    }
  }

  const uint32_t nowMs = millis();
  if (heartbeatEnabled && (nowMs - lastHeartbeatMs) >= HEARTBEAT_INTERVAL_MS) {
    lastHeartbeatMs = nowMs;
    printHeartbeat(true);
  }

  if (teleplotEnabled &&
      static_cast<uint32_t>(now - lastTelemetryTimeUs) >= telemetryIntervalUs) {
    if (static_cast<uint32_t>(now - lastTelemetryTimeUs) >= telemetryIntervalUs * 2) {
      lastTelemetryTimeUs = now;
    } else {
      lastTelemetryTimeUs += telemetryIntervalUs;
    }

    const bool pidActive = isClosedLoopPidMode(controlMode);
    const double spA = (pidActive && motorA.activeInTest) ? motorA.setpointRpm : 0.0;
    const double spB = (pidActive && motorB.activeInTest) ? motorB.setpointRpm : 0.0;
    const double errA = spA - motorA.rpmFilt;
    const double errB = spB - motorB.rpmFilt;
    const double pctA = (fabs(motorA.pwmCommand) / 255.0) * 100.0;
    const double pctB = (fabs(motorB.pwmCommand) / 255.0) * 100.0;
    const double boostA = motorA.lastP + motorA.lastI;
    const double boostB = motorB.lastP + motorB.lastI;

    teleplotPrintf(
        ">sp_a:%.2f\n>rpm_a:%.2f\n>pwm_a:%.0f\n>pct_a:%.1f\n>err_a:%.2f\n>pid_boost_a:%.1f\n>pulse_hz_a:%.1f\n>enc_a:%ld\n"
        ">sp_b:%.2f\n>rpm_b:%.2f\n>pwm_b:%.0f\n>pct_b:%.1f\n>err_b:%.2f\n>pid_boost_b:%.1f\n>pulse_hz_b:%.1f\n>enc_b:%ld\n",
        spA, motorA.rpmFilt, motorA.pwmCommand, pctA, errA, boostA,
        motorA.loadPulseHzFilt, motorA.lastEncoderCount,
        spB, motorB.rpmFilt, motorB.pwmCommand, pctB, errB, boostB,
        motorB.loadPulseHzFilt, motorB.lastEncoderCount);
  }

  // Yield 1 FreeRTOS tick only when at least 2 ms away from the next sample edge
  const uint32_t elapsedSinceSampleUs = micros() - lastRpmTimeUs;
  if (elapsedSinceSampleUs + 2000 < sampleTimeUs) {
    vTaskDelay(pdMS_TO_TICKS(1));
  }
}
