#include "test_modes.h"

#include <Arduino.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#include "motor_hw.h"
#include "nvs_storage.h"
#include "pid_a.h"
#include "pid_b.h"

// ============================================================================
// SHARED TEST MODE STATE
// ============================================================================
struct StepStage {
  double targetRpm;
  uint32_t durationMs;
};

static constexpr int AUTOTEST_STAGE_COUNT = 5;
static const StepStage kDefaultAutoTest[AUTOTEST_STAGE_COUNT] = {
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

static constexpr int SELFTEST_STEP_COUNT = 10;
static const SelfTestStep kSelfTestSeq[SELFTEST_STEP_COUNT] = {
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

// Saved motor selection while autotest/autotesta/autotestb temporarily overrides it
bool autoTestSelSaved = false;
bool autoTestPrevActiveA = true;
bool autoTestPrevActiveB = true;

// Mode 1 state
static int m1CurrentPwm = 0;
static uint32_t m1StepStartMs = 0;
static uint32_t m1StepHoldMs = M1_STEP_HOLD_MS;
static int m1CandidatePwmMinA = 0;
static int m1CandidatePwmMinB = 0;

// SYSID state
static constexpr int kSysIdTraceMax = 64;
static int sysIdPhase = 0;  // 0 = low step settle, 1 = high step record
static uint32_t sysIdPhaseStartMs = 0;
static float sysIdTraceA[kSysIdTraceMax];
static float sysIdTraceB[kSysIdTraceMax];
static float sysIdTraceT[kSysIdTraceMax];

// Mode 2 state
int m2Phase = 0;  // 0 = pre-step baseline, 1 = step evaluation, 2 = reported & holding
static uint32_t m2PhaseStartMs = 0;
static double m2StartRatio = 0.0;

// Mode 4 state
WaveProfile m4WaveProfile = WAVE_TRAPEZOID_RAMP;
static uint32_t m4WaveStartMs = 0;
uint32_t m4PeriodMs = M4_DEFAULT_PERIOD_MS;
static int m4CycleIndex = 0;

// Self-test state
static int selfTestStepIdx = 0;
static uint32_t selfTestStepStartMs = 0;
static long selfTestStepStartEncA = 0;
static long selfTestStepStartEncB = 0;
static long ch1FwdDeltaEncA = 0, ch1FwdDeltaEncB = 0;
static long ch1RevDeltaEncA = 0, ch1RevDeltaEncB = 0;
static long ch2FwdDeltaEncA = 0, ch2FwdDeltaEncB = 0;
static long ch2RevDeltaEncA = 0, ch2RevDeltaEncB = 0;

// Open-loop diag state
uint32_t lastDiagLogMs = 0;

// Automated PID step-test state
static StepStage activeAutoTest[AUTOTEST_STAGE_COUNT];
static int autoTestStageIdx = 0;
static uint32_t stageStartMs = 0;

const char *currentSelfTestStepName() {
  return kSelfTestSeq[selfTestStepIdx].name;
}

// ============================================================================
// MODE 1 — OPEN-LOOP & DEADZONE SWEEP (m1)
// ============================================================================
static void resetMotorM1Stats(MotorChannel &m) {
  m.m1DeadzoneFound = false;
  m.detectedRpmMax = 0.0;
  m.detectedNominalRpm = 0.0;
  m.m1StepRpmSum = 0.0;
  m.m1StepSamples = 0;
  m.m1NominalRpmSum = 0.0;
  m.m1NominalSamples = 0;
  if (&m == &motorA) {
    m1CandidatePwmMinA = 0;
  } else {
    m1CandidatePwmMinB = 0;
  }
}

void startMode1Sweep(uint32_t holdMs) {
  m1StepHoldMs = constrain(holdMs, 500UL, 5000UL);
  m1CurrentPwm = 0;
  m1StepStartMs = millis();
  resetPidAState();
  resetPidBState();
  if (motorA.activeInTest) {
    resetMotorM1Stats(motorA);
  }
  if (motorB.activeInTest) {
    resetMotorM1Stats(motorB);
  }
  controlMode = MODE_M1_SWEEP;
  setMotorOutput(motorA, 0.0);
  setMotorOutput(motorB, 0.0);

  dualPrintln("# ======================================================================");
  dualPrintf(
      "# [MODE 1 START] Open-Loop & Deadzone Sweep (0 -> 255, step=%d, hold=%lu ms) | Active=%s\n",
      M1_PWM_STEP, static_cast<unsigned long>(m1StepHoldMs), activeMotorsLabel());
  dualPrintln("# ======================================================================");
}

static bool finishMode1MotorReport(MotorChannel &m) {
  if (!m.activeInTest) {
    return false;
  }
  const double rpmMax = m.detectedRpmMax;
  if (rpmMax < 8.0) {
    m.detectedRpmMax = m.maxRpm;
    dualPrintf(
        "# [M1 ABORT Motor %s] Measured RPM_max = %.2f RPM (< 8.0 RPM). "
        "Check 12V battery/switch & encoder wiring! Keeping previous SP=%.1f RPM, Kff=%.3f, St=%d (NVS NOT overwritten).\n",
        m.label, rpmMax, m.setpointRpm, m.kff, m.detectedPwmMin);
    return false;
  }
  const int candPwmMin = (&m == &motorA) ? m1CandidatePwmMinA : m1CandidatePwmMinB;
  const int pwmMin = (m.m1DeadzoneFound && candPwmMin > 0) ? candPwmMin : m.detectedPwmMin;
  const double nomRpm =
      (m.m1NominalSamples > 0) ? (m.m1NominalRpmSum / m.m1NominalSamples) : 0.0;
  m.detectedNominalRpm = nomRpm;

  double recSp = TARGET_HEADROOM_RATIO * rpmMax;
  if (nomRpm > 5.0) {
    recSp = constrain(nomRpm, 0.50 * rpmMax, 0.78 * rpmMax);
  }
  const double recKff = constrain(static_cast<double>(MOTOR_RUN_PWM) / recSp, 0.5, 20.0);

  m.maxRpm = rpmMax;
  m.recommendedSpRpm = recSp;
  m.setpointRpm = recSp;
  m.userManualSetpoint = false;
  m.plantValid = false;
  m.kff = recKff;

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
  return true;
}

void updateMode1Sweep() {
  if (controlMode != MODE_M1_SWEEP) {
    return;
  }
  const uint32_t elapsedMs = millis() - m1StepStartMs;

  setMotorOutput(motorA, motorA.activeInTest ? static_cast<double>(m1CurrentPwm) : 0.0);
  setMotorOutput(motorB, motorB.activeInTest ? static_cast<double>(m1CurrentPwm) : 0.0);

  if (elapsedMs >= (m1StepHoldMs * 60) / 100) {
    if (motorA.activeInTest) {
      motorA.m1StepRpmSum += motorA.rpmFilt;
      motorA.m1StepSamples++;
    }
    if (motorB.activeInTest) {
      motorB.m1StepRpmSum += motorB.rpmFilt;
      motorB.m1StepSamples++;
    }
  }

  if (elapsedMs < m1StepHoldMs) {
    return;
  }

  const double meanRpmA = (motorA.m1StepSamples > 0)
                              ? (motorA.m1StepRpmSum / motorA.m1StepSamples)
                              : motorA.rpmFilt;
  const double meanRpmB = (motorB.m1StepSamples > 0)
                              ? (motorB.m1StepRpmSum / motorB.m1StepSamples)
                              : motorB.rpmFilt;

  bool reversedPolarity = false;
  if (motorA.activeInTest && m1CurrentPwm >= 80 && meanRpmA < -2.0) {
    dualPrintf("# [FAULT M1 Motor A] Encoder polarity is REVERSED (RPM=%.1f < 0 at PWM=+%d)! Send 'dirflipa'.\n",
               meanRpmA, m1CurrentPwm);
    reversedPolarity = true;
  }
  if (motorB.activeInTest && m1CurrentPwm >= 80 && meanRpmB < -2.0) {
    dualPrintf("# [FAULT M1 Motor B] Encoder polarity is REVERSED (RPM=%.1f < 0 at PWM=+%d)! Send 'dirflipb'.\n",
               meanRpmB, m1CurrentPwm);
    reversedPolarity = true;
  }
  if (reversedPolarity) {
    dualPrintln("# -> [M1 ABORT] Stopped motors immediately due to reversed encoder polarity.");
    resetAllPidAndStop(MODE_STOP);
    return;
  }

  if (motorA.activeInTest && !motorA.m1DeadzoneFound && m1CurrentPwm > 0 &&
      meanRpmA >= M1_DEADZONE_RPM_THRESHOLD) {
    motorA.m1DeadzoneFound = true;
    m1CandidatePwmMinA = m1CurrentPwm;
  }
  if (motorB.activeInTest && !motorB.m1DeadzoneFound && m1CurrentPwm > 0 &&
      meanRpmB >= M1_DEADZONE_RPM_THRESHOLD) {
    motorB.m1DeadzoneFound = true;
    m1CandidatePwmMinB = m1CurrentPwm;
  }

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

  if (motorA.activeInTest && meanRpmA > motorA.detectedRpmMax) {
    motorA.detectedRpmMax = meanRpmA;
  }
  if (motorB.activeInTest && meanRpmB > motorB.detectedRpmMax) {
    motorB.detectedRpmMax = meanRpmB;
  }

  dualPrintf(
      "# [M1 STEP] PWM=%3d (%5.1f%%) | A: rpm=%5.1f (hz=%6.1f) | B: rpm=%5.1f (hz=%6.1f)\n",
      m1CurrentPwm, (m1CurrentPwm / 255.0) * 100.0,
      meanRpmA, motorA.loadPulseHzFilt, meanRpmB, motorB.loadPulseHzFilt);

  if (m1CurrentPwm >= 255) {
    dualPrintln("# ==================== MODE 1 SWEEP SUMMARY ====================");
    const bool okA = finishMode1MotorReport(motorA);
    const bool okB = finishMode1MotorReport(motorB);
    if (okA || okB) {
      saveConfigToNvs();
      dualPrintln("# -> Saved calibration to NVS Flash! Type 'sysid' to identify G(s) + auto-tune SIMC, then 'm2' / 'm3'.");
    } else {
      dualPrintln("# -> [WARN] M1 sweep detected no motor rotation (< 8 RPM). NVS Flash NOT overwritten.");
    }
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
  setMotorOutput(motorA, motorA.activeInTest ? static_cast<double>(m1CurrentPwm) : 0.0);
  setMotorOutput(motorB, motorB.activeInTest ? static_cast<double>(m1CurrentPwm) : 0.0);
}

// ============================================================================
// SYSID — OPEN-LOOP FOPDT IDENTIFICATION  G(s) = Kdc e^(-Ls)/(tau s + 1)
// ============================================================================
void startSysId() {
  resetPidAState();
  resetPidBState();
  MotorChannel *ms[2] = {&motorA, &motorB};
  for (MotorChannel *m : ms) {
    m->sidSs0Sum = m->sidSs1Sum = 0.0;
    m->sidSs0N = m->sidSs1N = 0;
    m->sidTraceN = 0;
  }
  sysIdPhase = 0;
  sysIdPhaseStartMs = millis();
  controlMode = MODE_SYSID;
  setMotorOutput(motorA, motorA.activeInTest ? static_cast<double>(SYSID_PWM_LOW) : 0.0);
  setMotorOutput(motorB, motorB.activeInTest ? static_cast<double>(SYSID_PWM_LOW) : 0.0);
  dualPrintln("# ======================================================================");
  dualPrintf("# [SYSID START] Open-loop step PWM %d -> %d | Active=%s | keep wheels FREE (no load)\n",
             SYSID_PWM_LOW, SYSID_PWM_HIGH, activeMotorsLabel());
  dualPrintln("# ======================================================================");
}

static bool identifyMotorPlant(MotorChannel &m, const float *trace, int n) {
  const double ss0 = (m.sidSs0N > 0) ? (m.sidSs0Sum / m.sidSs0N) : 0.0;
  const double ss1 = (m.sidSs1N > 0) ? (m.sidSs1Sum / m.sidSs1N) : 0.0;
  if (ss0 < -2.0 || ss1 < -2.0) {
    dualPrintf("# [SYSID %s FAIL] Encoder polarity is REVERSED (ss0=%.2f, ss1=%.2f < 0). Send 'dirflip%c' and retry!\n",
               m.label, ss0, ss1, (m.label[0] == 'A') ? 'a' : 'b');
    return false;
  }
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
  const bool smithOk = (t283 >= 0.0 && t632 > t283);
  if (!smithOk) {
    dualPrintf("# [SYSID %s FAIL] Could not locate 28.3%%/63.2%% step response points (t28=%.3f, t63=%.3f). Plant G(s) NOT updated.\n",
               m.label, t283, t632);
    return false;
  }
  const double filterLagSec =
      (!kalmanEnabled && lpfAlpha > 0.05 && lpfAlpha < 0.99)
          ? (static_cast<double>(sampleTimeMs) / 1000.0) * ((1.0 - lpfAlpha) / lpfAlpha)
          : 0.0;
  const double tauMeas = 1.5 * (t632 - t283);
  const double lMeas = t632 - tauMeas;
  // Skogestad Half-Rule: compensate single-stage EMA filter lag equally from tau and L
  const double tau = tauMeas - 0.5 * filterLagSec;
  const double L = lMeas - 0.5 * filterLagSec;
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
  if (elapsed >= 500) {
    MotorChannel *ms[2] = {&motorA, &motorB};
    for (MotorChannel *m : ms) {
      if (m->activeInTest && m->rpmFilt < -5.0) {
        m->oppositePolarityTicks++;
        if (m->oppositePolarityTicks >= 6) {
          dualPrintf(
              "# [SYSID %s FAIL] Encoder polarity is REVERSED (RPM=%.1f < 0 at +PWM). "
              "Send 'dirflip%c'. Aborting SYSID.\n",
              m->label, m->rpmFilt, (m->label[0] == 'A') ? 'a' : 'b');
          resetAllPidAndStop(MODE_STOP);
          return;
        }
      } else {
        m->oppositePolarityTicks = 0;
      }
    }
  }

  if (sysIdPhase == 0) {
    if (elapsed >= SYSID_LOW_HOLD_MS - 700) {
      if (motorA.activeInTest) { motorA.sidSs0Sum += motorA.rpmFilt; motorA.sidSs0N++; }
      if (motorB.activeInTest) { motorB.sidSs0Sum += motorB.rpmFilt; motorB.sidSs0N++; }
    }
    if (elapsed >= SYSID_LOW_HOLD_MS) {
      sysIdPhase = 1;
      sysIdPhaseStartMs = millis();
      setMotorOutput(motorA, motorA.activeInTest ? static_cast<double>(SYSID_PWM_HIGH) : 0.0);
      setMotorOutput(motorB, motorB.activeInTest ? static_cast<double>(SYSID_PWM_HIGH) : 0.0);
      return;
    }
    setMotorOutput(motorA, motorA.activeInTest ? static_cast<double>(SYSID_PWM_LOW) : 0.0);
    setMotorOutput(motorB, motorB.activeInTest ? static_cast<double>(SYSID_PWM_LOW) : 0.0);
    return;
  }

  setMotorOutput(motorA, motorA.activeInTest ? static_cast<double>(SYSID_PWM_HIGH) : 0.0);
  setMotorOutput(motorB, motorB.activeInTest ? static_cast<double>(SYSID_PWM_HIGH) : 0.0);

  const int traceIdx = motorA.activeInTest ? motorA.sidTraceN : motorB.sidTraceN;
  if (traceIdx < kSysIdTraceMax) {
    sysIdTraceT[traceIdx] = elapsed / 1000.0f;
    sysIdTraceA[traceIdx] = static_cast<float>(motorA.rpmFilt);
    sysIdTraceB[traceIdx] = static_cast<float>(motorB.rpmFilt);
    if (motorA.activeInTest) { motorA.sidTraceN++; }
    if (motorB.activeInTest) { motorB.sidTraceN++; }
  }
  if (elapsed >= SYSID_HIGH_HOLD_MS - 700) {
    if (motorA.activeInTest) { motorA.sidSs1Sum += motorA.rpmFilt; motorA.sidSs1N++; }
    if (motorB.activeInTest) { motorB.sidSs1Sum += motorB.rpmFilt; motorB.sidSs1N++; }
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
// ============================================================================
static void initMotorM2Step(MotorChannel &m, double startRatio) {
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

void startMode2Step(double startRatio) {
  m2StartRatio = constrain(startRatio, 0.0, 0.50);
  m2Phase = 0;
  m2PhaseStartMs = millis();
  resetPidAState();
  resetPidBState();
  resetM3TrackerA();
  resetM3TrackerB();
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

static void sampleMotorM2Metrics(MotorChannel &m, uint32_t stepElapsedMs) {
  if (!m.activeInTest) {
    return;
  }
  if (m.rpmFilt > m.m2PeakRpm) {
    m.m2PeakRpm = m.rpmFilt;
  }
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

static void printMotorM2Report(const MotorChannel &m) {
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

  const bool validMotion = !m.encoderFault && !m.encoderFaultHalted && !m.polarityFault &&
                           (meanRpm >= 0.5 * m.m2TargetRpm);
  const bool passOvershoot = validMotion && (overshootPct <= BENCH_MAX_OVERSHOOT_PCT);
  const bool passSettle = validMotion && m.m2CurrentlySettled && (settleSec <= BENCH_MAX_SETTLE_S);
  const bool passRipple = validMotion && (ripplePct <= BENCH_MAX_RIPPLE_PCT);
  const bool passHeadroom =
      validMotion && (meanPwm >= BENCH_MIN_NOLOAD_PWM && meanPwm <= BENCH_MAX_NOLOAD_PWM);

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
      if (motorA.activeInTest && fabs(motorA.rpmFilt) < 0.4 * fabs(motorA.m2TargetRpm)) {
        motorA.startupRampTimerSec = 0.65;
      }
      if (motorB.activeInTest && fabs(motorB.rpmFilt) < 0.4 * fabs(motorB.m2TargetRpm)) {
        motorB.startupRampTimerSec = 0.65;
      }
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
      dualPrintln("# -> Transitioned to MODE 3 steady load-compensation tracking (send 'stop' to halt).");
      dualPrintln("# ======================================================================");
      resetM3TrackerA();
      resetM3TrackerB();
      controlMode = MODE_M3_LOAD;
    }
  }
}

// ============================================================================
// MODE 3 — LOAD DISTURBANCE REJECTION (m3)
// ============================================================================
void startMode3Load() {
  if (!motorA.userManualSetpoint || fabs(motorA.setpointRpm) < 1.0) {
    motorA.setpointRpm = motorA.recommendedSpRpm;
  }
  if (!motorB.userManualSetpoint || fabs(motorB.setpointRpm) < 1.0) {
    motorB.setpointRpm = motorB.recommendedSpRpm;
  }
  resetPidAState();
  resetPidBState();
  if (motorA.activeInTest && fabs(motorA.rpmFilt) < 0.4 * fabs(motorA.setpointRpm)) {
    motorA.startupRampTimerSec = 0.65;
  }
  if (motorB.activeInTest && fabs(motorB.rpmFilt) < 0.4 * fabs(motorB.setpointRpm)) {
    motorB.startupRampTimerSec = 0.65;
  }
  resetM3TrackerA();
  resetM3TrackerB();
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

// ============================================================================
// MODE 4 — RAMP / SINE TRACKING (m4 / m4=ramp / m4=sine)
// ============================================================================
static void resetMotorM4Stats(MotorChannel &m, uint32_t nowMs) {
  (void)nowMs;
  m.m4PeakPwm = 0.0;
  m.m4SqErrSum = 0.0;
  m.m4MaxAbsErr = 0.0;
  m.m4Samples = 0;
  m.m4SpMidCrossed = false;
  m.m4RpmMidCrossed = false;
  m.m4SpMidMs = 0;
  m.m4RpmMidMs = 0;
  m.m4PrevSp = m.setpointRpm;
  m.m4PrevRpm = m.rpmFilt;
}

void startMode4Tracking(WaveProfile profile, uint32_t periodMs) {
  m4WaveProfile = profile;
  m4PeriodMs = constrain(periodMs, 2000UL, 20000UL);
  m4WaveStartMs = millis();
  m4CycleIndex = 0;
  resetPidAState();
  resetPidBState();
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

static double computeMode4Ratio(double phase01) {
  phase01 = constrain(phase01, 0.0, 1.0);
  if (m4WaveProfile == WAVE_SINE) {
    const double mid = 0.5 * (M4_MIN_RPM_RATIO + M4_MAX_RPM_RATIO);
    const double amp = 0.5 * (M4_MAX_RPM_RATIO - M4_MIN_RPM_RATIO);
    return mid - amp * cos(2.0 * M_PI * phase01);
  }
  if (phase01 < 0.25) {
    return M4_MIN_RPM_RATIO + (phase01 / 0.25) * (M4_MAX_RPM_RATIO - M4_MIN_RPM_RATIO);
  }
  if (phase01 < 0.50) {
    return M4_MAX_RPM_RATIO;
  }
  if (phase01 < 0.75) {
    return M4_MAX_RPM_RATIO - ((phase01 - 0.50) / 0.25) * (M4_MAX_RPM_RATIO - M4_MIN_RPM_RATIO);
  }
  return M4_MIN_RPM_RATIO;
}

static void updateMotorM4Stats(MotorChannel &m, double ratio, uint32_t nowMs, double phase01) {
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

  const double midSp = 0.5 * (M4_MIN_RPM_RATIO + M4_MAX_RPM_RATIO) * m.maxRpm;
  if (phase01 < 0.50) {
    if (!m.m4SpMidCrossed && m.m4PrevSp < midSp && m.setpointRpm >= midSp) {
      m.m4SpMidCrossed = true;
      m.m4SpMidMs = nowMs;
    }
    if (m.m4SpMidCrossed && !m.m4RpmMidCrossed && m.rpmFilt >= midSp) {
      m.m4RpmMidCrossed = true;
      m.m4RpmMidMs = nowMs;
    }
  }
  m.m4PrevSp = m.setpointRpm;
  m.m4PrevRpm = m.rpmFilt;
}

static void printMotorM4CycleReport(const MotorChannel &m, int cycleNum) {
  if (!m.activeInTest || m.m4Samples <= 0) {
    return;
  }
  const double rmsErr = sqrt(m.m4SqErrSum / m.m4Samples);
  const bool noSat = (m.m4PeakPwm < 252.0);
  const bool hasLag =
      m.m4SpMidCrossed && m.m4RpmMidCrossed && (m.m4RpmMidMs >= m.m4SpMidMs);
  char lagStr[24];
  if (hasLag) {
    snprintf(lagStr, sizeof(lagStr), "~%ld ms",
             static_cast<long>(m.m4RpmMidMs - m.m4SpMidMs));
  } else {
    snprintf(lagStr, sizeof(lagStr), "n/a");
  }

  dualPrintf(
      "# [M4 %s Motor %s | Cycle #%d] SP=%.1f..%.1f RPM | RMS_Err=%.2f RPM (Max=%.1f) | "
      "PeakPWM=%.0f/255 (%4.1f%%) [%s] | Lag=%s\n",
      (m4WaveProfile == WAVE_SINE) ? "SINE" : "RAMP",
      m.label, cycleNum,
      M4_MIN_RPM_RATIO * m.maxRpm, M4_MAX_RPM_RATIO * m.maxRpm,
      rmsErr, m.m4MaxAbsErr,
      m.m4PeakPwm, (m.m4PeakPwm / 255.0) * 100.0,
      noSat ? "PASS: NO SATURATION" : "WARN: PWM SATURATED 255",
      lagStr);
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
  updateMotorM4Stats(motorA, ratio, nowMs, phase01);
  updateMotorM4Stats(motorB, ratio, nowMs, phase01);
}

// ============================================================================
// SELF-TEST ROUTINE (10-step wiring verification)
// ============================================================================
static void beginSelfTestStep(int idx) {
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

static void printSelfTestSummary() {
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
  resetPidAState();
  resetPidBState();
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

// ============================================================================
// OPEN-LOOP DIAGNOSTIC & CSV LOGGER
// ============================================================================
void startOpenLoopDiag(double pwmA, double pwmB) {
  pwmA = constrain(pwmA, static_cast<double>(PID_PWM_MIN), static_cast<double>(PID_PWM_MAX));
  pwmB = constrain(pwmB, static_cast<double>(PID_PWM_MIN), static_cast<double>(PID_PWM_MAX));
  motorA.openLoopPwm = pwmA;
  motorB.openLoopPwm = pwmB;
  resetPidAState();
  resetPidBState();
  controlMode = MODE_DIAG;
  setMotorOutput(motorA, motorA.activeInTest ? pwmA : 0.0);
  setMotorOutput(motorB, motorB.activeInTest ? pwmB : 0.0);
  lastDiagLogMs = millis();
  dualPrintf(
      "# [DIAG START] Open-Loop Diagnostic Mode (PID=OFF) | pwmA=%.0f, pwmB=%.0f | "
      "Logging dt_ms, d_enc, rawEdg, pulse_hz, raw/filt RPM...\n",
      motorA.activeInTest ? pwmA : 0.0, motorB.activeInTest ? pwmB : 0.0);
}

void printDiagReport(uint32_t nowMs, double dt) {
  const double dtMs = dt * 1000.0;
  dualPrintf(
      "# [DIAG t=%7lums dt=%5.1fms] "
      "A(pwm=%+4.0f): d_enc=%+4ld rawEdg=%3lu hz=%6.1f rpm=%.1f(filt:%.1f) | "
      "B(pwm=%+4.0f): d_enc=%+4ld rawEdg=%3lu hz=%6.1f rpm=%.1f(filt:%.1f)\n",
      static_cast<unsigned long>(nowMs), dtMs,
      motorA.pwmCommand, motorA.encoderDelta, motorA.deltaRawEdges,
      motorA.rawPulseHz, motorA.rpm, motorA.rpmFilt,
      motorB.pwmCommand, motorB.encoderDelta, motorB.deltaRawEdges,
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

// ============================================================================
// LEGACY 5-STAGE AUTOTEST & CPR CALIBRATION
// ============================================================================
static void initMotorStageMetrics(MotorChannel &m, double target) {
  m.stagePrevTargetRpm = m.rpmFilt;
  m.setpointRpm = m.activeInTest ? target : 0.0;
  m.stagePeakRpm = m.rpmFilt;
  m.stageMinRpm = m.rpmFilt;
  m.stageSettledTimeMs = 0;
  m.stageCurrentlySettled = false;
  m.stageSteadySumRpm = 0.0;
  m.stageSteadyAbsErrSum = 0.0;
  m.stageSteadySamples = 0;
}

static void beginAutoTestStage(int idx) {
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

static void reportMotorStage(const MotorChannel &m, uint32_t durationMs) {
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

static void updateMotorStageMetrics(MotorChannel &m, uint32_t elapsedMs,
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

void restoreAutoTestSelection() {
  if (!autoTestSelSaved) {
    return;
  }
  autoTestSelSaved = false;
  motorA.activeInTest = autoTestPrevActiveA;
  motorB.activeInTest = autoTestPrevActiveB;
  if (!motorA.activeInTest) {
    resetPidAState();
    setMotorOutput(motorA, 0.0);
  }
  if (!motorB.activeInTest) {
    resetPidBState();
    setMotorOutput(motorB, 0.0);
  }
}

void startAutoTest(bool testA, bool testB, double customStepRpm) {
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
  if (!autoTestSelSaved) {
    autoTestPrevActiveA = motorA.activeInTest;
    autoTestPrevActiveB = motorB.activeInTest;
    autoTestSelSaved = true;
  }
  motorA.activeInTest = testA;
  motorB.activeInTest = testB;
  resetPidAState();
  resetPidBState();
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
      restoreAutoTestSelection();
      resetAllPidAndStop(MODE_STOP);
    }
  }
}

bool calibrateMotorFromCounts(MotorChannel &m, long totalCounts, double turns) {
  if (labs(totalCounts) < 4) {
    dualPrintf(
        "# [CAL WARN Motor %s] Count change < 4 (%ld). Skipped (check Enc%s GPIO%d/GPIO%d).\n",
        m.label, totalCounts, m.label, m.pinEncA, m.pinEncB);
    return false;
  }
  m.countsPerRev = static_cast<double>(labs(totalCounts)) / turns;
  m.encoderDirectionSign = (totalCounts >= 0) ? 1 : -1;
  m.hasEncoderFeedback = true;
  m.plantValid = false;
  dualPrintf(
      "# [CAL DONE Motor %s] Turns=%.2f | RawCounts=%ld -> CPR_%s = %.2f | DIR_%s = %+d\n"
      "#   Save in src/config.h: constexpr double ENCODER_%s_CPR_OVERRIDE = %.2f; "
      "constexpr int ENCODER_%s_DIRECTION_SIGN = %d;\n",
      m.label, turns, totalCounts, m.label, m.countsPerRev, m.label,
      m.encoderDirectionSign, m.label, m.countsPerRev, m.label,
      m.encoderDirectionSign);
  return true;
}
