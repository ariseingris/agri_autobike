#include "nvs_storage.h"

#include <Preferences.h>
#include <math.h>
#include <stdio.h>

#include "config.h"
#include "motor_hw.h"
#include "pid_a.h"
#include "pid_b.h"
#include "pid_common.h"
#include "test_modes.h"

static Preferences nvsPrefs;
static constexpr const char *kNvsNamespace = "pid_cfg";
static constexpr int kNvsSchemaVersion = 4;  // v4: 4x PCNT quadrature CPR (1920) + single-stage LPF (v2/v3 auto-migrated)

struct MotorNvsDefaults {
  double maxRpm;
  double spRpm;
  double kp;
  double ki;
  double kd;
  double kff;
  int stictionPwm;
  int dirSign;
  double cpr;
};

static const MotorNvsDefaults kDefaultsA = {
    MOTOR_A_MAX_RPM, PID_SETPOINT_RPM_A, PID_KP_A, PID_KI_A, PID_KD_A,
    PID_KFF_A, MOTOR_A_STICTION_PWM, ENCODER_A_DIRECTION_SIGN, ENCODER_A_COUNTS_PER_REV};

static const MotorNvsDefaults kDefaultsB = {
    MOTOR_B_MAX_RPM, PID_SETPOINT_RPM_B, PID_KP_B, PID_KI_B, PID_KD_B,
    PID_KFF_B, MOTOR_B_STICTION_PWM, ENCODER_B_DIRECTION_SIGN, ENCODER_B_COUNTS_PER_REV};

static void makeKey(char *buf, size_t cap, const char *prefix, char ch) {
  snprintf(buf, cap, "%s%c", prefix, ch);
}

static void saveMotorChannelNvs(const MotorChannel &m, char ch) {
  char k[12];
  // Never overwrite saved Setpoint with a temporary wave/step setpoint from M2, M4, or AUTOTEST
  const bool isTransientWaveSp =
      (controlMode == MODE_M2_STEP || controlMode == MODE_M4_TRACK ||
       controlMode == MODE_AUTOTEST);
  const double persistedSp =
      (!isTransientWaveSp && m.userManualSetpoint) ? m.setpointRpm : m.recommendedSpRpm;

  makeKey(k, sizeof(k), "pv", ch);     nvsPrefs.putBool(k, m.plantValid);
  makeKey(k, sizeof(k), "kdc", ch);    nvsPrefs.putDouble(k, m.plantKdc);
  makeKey(k, sizeof(k), "tau", ch);    nvsPrefs.putDouble(k, m.plantTauSec);
  makeKey(k, sizeof(k), "lt", ch);     nvsPrefs.putDouble(k, m.plantDeadTimeSec);
  makeKey(k, sizeof(k), "rf", ch);     nvsPrefs.putDouble(k, m.plantRpmRef);
  makeKey(k, sizeof(k), "max", ch);    nvsPrefs.putDouble(k, m.maxRpm);
  makeKey(k, sizeof(k), "recSp", ch);  nvsPrefs.putDouble(k, m.recommendedSpRpm);
  makeKey(k, sizeof(k), "sp", ch);     nvsPrefs.putDouble(k, persistedSp);
  makeKey(k, sizeof(k), "manSp", ch);  nvsPrefs.putBool(k, !isTransientWaveSp && m.userManualSetpoint);
  makeKey(k, sizeof(k), "kp", ch);     nvsPrefs.putDouble(k, m.kp);
  makeKey(k, sizeof(k), "ki", ch);     nvsPrefs.putDouble(k, m.ki);
  makeKey(k, sizeof(k), "kd", ch);     nvsPrefs.putDouble(k, m.kd);
  makeKey(k, sizeof(k), "kff", ch);    nvsPrefs.putDouble(k, m.kff);
  makeKey(k, sizeof(k), "dz", ch);     nvsPrefs.putInt(k, m.deadzonePwm);
  makeKey(k, sizeof(k), "stDz", ch);   nvsPrefs.putInt(k, m.detectedPwmMin);
  makeKey(k, sizeof(k), "dir", ch);    nvsPrefs.putInt(k, m.encoderDirectionSign);
  makeKey(k, sizeof(k), "cpr", ch);    nvsPrefs.putDouble(k, m.countsPerRev);
}

static void loadMotorChannelNvs(MotorChannel &m, char ch, const MotorNvsDefaults &def,
                                bool &hadSavedCpr) {
  char k[12];
  makeKey(k, sizeof(k), "pv", ch);     m.plantValid = nvsPrefs.getBool(k, false);
  makeKey(k, sizeof(k), "kdc", ch);    m.plantKdc = nvsPrefs.getDouble(k, 0.0);
  makeKey(k, sizeof(k), "tau", ch);    m.plantTauSec = nvsPrefs.getDouble(k, 0.0);
  makeKey(k, sizeof(k), "lt", ch);     m.plantDeadTimeSec = nvsPrefs.getDouble(k, 0.0);
  makeKey(k, sizeof(k), "rf", ch);     m.plantRpmRef = nvsPrefs.getDouble(k, 0.0);
  makeKey(k, sizeof(k), "max", ch);    m.maxRpm = nvsPrefs.getDouble(k, def.maxRpm);
  m.detectedRpmMax = m.maxRpm;
  makeKey(k, sizeof(k), "recSp", ch);  m.recommendedSpRpm = nvsPrefs.getDouble(k, def.spRpm);
  makeKey(k, sizeof(k), "sp", ch);     m.setpointRpm = nvsPrefs.getDouble(k, m.recommendedSpRpm);
  makeKey(k, sizeof(k), "manSp", ch);  m.userManualSetpoint = nvsPrefs.getBool(k, false);
  makeKey(k, sizeof(k), "kp", ch);     m.kp = nvsPrefs.getDouble(k, def.kp);
  makeKey(k, sizeof(k), "ki", ch);     m.ki = nvsPrefs.getDouble(k, def.ki);
  makeKey(k, sizeof(k), "kd", ch);     m.kd = nvsPrefs.getDouble(k, def.kd);
  makeKey(k, sizeof(k), "kff", ch);    m.kff = nvsPrefs.getDouble(k, def.kff);
  makeKey(k, sizeof(k), "dz", ch);     m.deadzonePwm = nvsPrefs.getInt(k, MOTOR_DEADZONE_PWM);
  makeKey(k, sizeof(k), "stDz", ch);   m.detectedPwmMin = nvsPrefs.getInt(k, def.stictionPwm);
  makeKey(k, sizeof(k), "dir", ch);    m.encoderDirectionSign = (nvsPrefs.getInt(k, def.dirSign) >= 0) ? 1 : -1;
  makeKey(k, sizeof(k), "cpr", ch);
  hadSavedCpr = nvsPrefs.isKey(k);
  const double cpr = nvsPrefs.getDouble(k, def.cpr);
  m.countsPerRev = (isfinite(cpr) && cpr > 0.0) ? cpr : def.cpr;
}

static bool repairMotorChannelNvs(MotorChannel &m, const MotorNvsDefaults &def) {
  constexpr double kNvsMinValidMaxRpm = 8.0;
  constexpr double kNvsMaxValidMaxRpm = 260.0;
  constexpr double kNvsMinValidSpRpm = 5.0;
  constexpr double kNvsMinValidKff = 0.5;
  constexpr double kNvsMaxValidKff = 25.0;
  constexpr double kNvsMinValidKdc = 0.03;
  constexpr double kNvsMaxValidKdc = 1.50;

  bool repaired = false;
  if (!isfinite(m.maxRpm) || m.maxRpm < kNvsMinValidMaxRpm || m.maxRpm > kNvsMaxValidMaxRpm ||
      !isfinite(m.recommendedSpRpm) || m.recommendedSpRpm < kNvsMinValidSpRpm ||
      m.recommendedSpRpm > m.maxRpm ||
      !isfinite(m.kff) || m.kff < kNvsMinValidKff || m.kff > kNvsMaxValidKff) {
    m.maxRpm = def.maxRpm;
    m.detectedRpmMax = def.maxRpm;
    m.recommendedSpRpm = def.spRpm;
    m.setpointRpm = def.spRpm;
    m.userManualSetpoint = false;
    m.kff = def.kff;
    m.plantValid = false;
    repaired = true;
  } else {
    const double maxAllowedSp = fmax(20.0, m.maxRpm * 1.25);
    if (!isfinite(m.setpointRpm) || fabs(m.setpointRpm) > maxAllowedSp) {
      m.setpointRpm = m.recommendedSpRpm;
      m.userManualSetpoint = false;
      repaired = true;
    } else if (!m.userManualSetpoint &&
               (fabs(m.setpointRpm) < kNvsMinValidSpRpm || fabs(m.setpointRpm) > m.maxRpm)) {
      m.setpointRpm = m.recommendedSpRpm;
      repaired = true;
    }
  }
  if (!isfinite(m.kp) || m.kp < 0.0 || m.kp > 20.0 ||
      !isfinite(m.ki) || m.ki < 0.0 || m.ki > 50.0 ||
      !isfinite(m.kd) || m.kd < 0.0 || m.kd > 5.0) {
    m.kp = def.kp;
    m.ki = def.ki;
    m.kd = def.kd;
    repaired = true;
  }
  if (m.deadzonePwm < 0 || m.deadzonePwm > 120) {
    m.deadzonePwm = MOTOR_DEADZONE_PWM;
    repaired = true;
  }
  if (m.detectedPwmMin < 0 || m.detectedPwmMin > 120) {
    m.detectedPwmMin = def.stictionPwm;
    repaired = true;
  }
  if (m.plantValid &&
      (!isfinite(m.plantKdc) || m.plantKdc < kNvsMinValidKdc || m.plantKdc > kNvsMaxValidKdc ||
       !isfinite(m.plantTauSec) || m.plantTauSec < 0.05 || m.plantTauSec > 2.0 ||
       !isfinite(m.plantDeadTimeSec) || m.plantDeadTimeSec < 0.025 || m.plantDeadTimeSec > 0.4 ||
       !isfinite(m.plantRpmRef) || m.plantRpmRef < kNvsMinValidSpRpm ||
       m.plantRpmRef > kNvsMaxValidMaxRpm)) {
    m.plantValid = false;
    m.kp = def.kp;
    m.ki = def.ki;
    m.kd = def.kd;
    m.kff = def.kff;
    repaired = true;
  }
  return repaired;
}

void saveConfigToNvs() {
  if (!nvsPrefs.begin(kNvsNamespace, false)) {
    return;
  }
  nvsPrefs.putInt("ver", kNvsSchemaVersion);
  nvsPrefs.putBool("valid", true);
  nvsPrefs.putBool("dyn", dynamicPidEnabled);
  nvsPrefs.putBool("desat", desatEnabled);
  nvsPrefs.putDouble("lam", simcLambdaRatio);
  // Persist the user's selection, not the temporary autotest override
  nvsPrefs.putBool("actA", autoTestSelSaved ? autoTestPrevActiveA : motorA.activeInTest);
  nvsPrefs.putBool("actB", autoTestSelSaved ? autoTestPrevActiveB : motorB.activeInTest);
  nvsPrefs.putBool("kfEn", kalmanEnabled);
  nvsPrefs.putDouble("kfQ", kalmanQ);
  nvsPrefs.putDouble("kfR", kalmanR);
  nvsPrefs.putDouble("alpha", lpfAlpha);
  nvsPrefs.putULong("tsMs", sampleTimeMs);
  nvsPrefs.putULong("m4Per", m4PeriodMs);
  saveMotorChannelNvs(motorA, 'A');
  saveMotorChannelNvs(motorB, 'B');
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
  bool repairedNvs = false;
  if (!isfinite(simcLambdaRatio) || simcLambdaRatio < 0.4 || simcLambdaRatio > 2.0) {
    simcLambdaRatio = IMC_LAMBDA_RATIO;
    repairedNvs = true;
  }
  // Restore user's active motor selection ('a', 'b', or 'both') across WCH CH343 DTR/RTS reset
  // when opening VS Code Teleplot. Fallback to BOTH if both flags were somehow false.
  motorA.activeInTest = nvsPrefs.getBool("actA", true);
  motorB.activeInTest = nvsPrefs.getBool("actB", true);
  if (!motorA.activeInTest && !motorB.activeInTest) {
    motorA.activeInTest = true;
    motorB.activeInTest = true;
  }
  kalmanEnabled = nvsPrefs.getBool("kfEn", ENABLE_KALMAN_FILTER);
  kalmanQ = nvsPrefs.getDouble("kfQ", KALMAN_PROCESS_NOISE_Q);
  if (!isfinite(kalmanQ) || kalmanQ < 0.001 || kalmanQ > 50.0) {
    kalmanQ = KALMAN_PROCESS_NOISE_Q;
    repairedNvs = true;
  }
  kalmanR = nvsPrefs.getDouble("kfR", KALMAN_MEASUREMENT_NOISE_R);
  if (!isfinite(kalmanR) || kalmanR < 0.01 || kalmanR > 100.0) {
    kalmanR = KALMAN_MEASUREMENT_NOISE_R;
    repairedNvs = true;
  }
  lpfAlpha = nvsPrefs.getDouble("alpha", RPM_LPF_ALPHA);
  if (!isfinite(lpfAlpha) || lpfAlpha < 0.05 || lpfAlpha > 1.0) {
    lpfAlpha = RPM_LPF_ALPHA;
    repairedNvs = true;
  }
  const uint32_t savedTs = nvsPrefs.getULong("tsMs", DEFAULT_SAMPLE_TIME_MS);
  sampleTimeMs = constrain(savedTs, MIN_SAMPLE_TIME_MS, MAX_SAMPLE_TIME_MS);
  sampleTimeUs = sampleTimeMs * 1000UL;
  telemetryIntervalUs = (sampleTimeUs >= 40000UL) ? sampleTimeUs : 40000UL;
  const uint32_t savedM4Per = nvsPrefs.getULong("m4Per", M4_DEFAULT_PERIOD_MS);
  m4PeriodMs = constrain(savedM4Per, 2000UL, 20000UL);
  bool hadSavedCprA = false;
  bool hadSavedCprB = false;
  loadMotorChannelNvs(motorA, 'A', kDefaultsA, hadSavedCprA);
  loadMotorChannelNvs(motorB, 'B', kDefaultsB, hadSavedCprB);
  nvsPrefs.end();

  // Auto-migrate v2/v3 (2x software ISR + 2-stage Kalman+EMA) to v4 (4x hardware PCNT + 1-stage EMA)
  if (ver < 4) {
    if (hadSavedCprA && motorA.countsPerRev > 200.0 && motorA.countsPerRev <= 4000.0) {
      motorA.countsPerRev = fmin(20000.0, motorA.countsPerRev * 2.0);
    }
    if (hadSavedCprB && motorB.countsPerRev > 200.0 && motorB.countsPerRev <= 4000.0) {
      motorB.countsPerRev = fmin(20000.0, motorB.countsPerRev * 2.0);
    }
    // Invalidate legacy G(s) + SIMC gains identified under old 2-stage filter lag (~0.4s)
    motorA.plantValid = false;
    motorA.kp = kDefaultsA.kp;
    motorA.ki = kDefaultsA.ki;
    motorA.kd = kDefaultsA.kd;
    motorB.plantValid = false;
    motorB.kp = kDefaultsB.kp;
    motorB.ki = kDefaultsB.ki;
    motorB.kd = kDefaultsB.kd;
    kalmanEnabled = ENABLE_KALMAN_FILTER;
    lpfAlpha = RPM_LPF_ALPHA;
    desatEnabled = ENABLE_DESAT_GOVERNOR;
    repairedNvs = true;
  }
  repairedNvs |= repairMotorChannelNvs(motorA, kDefaultsA);
  repairedNvs |= repairMotorChannelNvs(motorB, kDefaultsB);
  if (repairedNvs) {
    saveConfigToNvs();
  }
  return true;
}

static void syncMotorSnapshotCounters(MotorChannel &m, const EncoderSnapshot &snap) {
  m.lastEncoderCount = snap.count;
  m.lastRawEdges = snap.rawEdges;
  m.lastReportEncCount = snap.count;
  m.lastReportRawEdges = snap.rawEdges;
}

void clearNvsConfig() {
  resetAllPidAndStop(MODE_STOP);
  autoTestSelSaved = false;
  if (nvsPrefs.begin(kNvsNamespace, false)) {
    nvsPrefs.clear();
    nvsPrefs.end();
  }
  initMotorChannelDefaults();
  syncMotorSnapshotCounters(motorA, takeEncoderSnapshotA());
  syncMotorSnapshotCounters(motorB, takeEncoderSnapshotB());
  dynamicPidEnabled = ENABLE_DYNAMIC_PID;
  desatEnabled = ENABLE_DESAT_GOVERNOR;
  simcLambdaRatio = IMC_LAMBDA_RATIO;
  kalmanEnabled = ENABLE_KALMAN_FILTER;
  kalmanQ = KALMAN_PROCESS_NOISE_Q;
  kalmanR = KALMAN_MEASUREMENT_NOISE_R;
  lpfAlpha = RPM_LPF_ALPHA;
  encoderPpr = ENCODER_PPR;
  encoderGearRatio = ENCODER_GEAR_RATIO;
  sampleTimeMs = DEFAULT_SAMPLE_TIME_MS;
  sampleTimeUs = RPM_SAMPLE_TIME_US;
  telemetryIntervalUs = TELEMETRY_INTERVAL_US;
  m4PeriodMs = M4_DEFAULT_PERIOD_MS;
  dualPrintln("# [OK] Cleared NVS Flash config & restored config.h defaults (MODE_STOP).");
}
