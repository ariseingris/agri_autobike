#include "cli_telemetry.h"

#include <driver/gpio.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#include "config.h"
#include "motor_hw.h"
#include "nvs_storage.h"
#include "pid_a.h"
#include "pid_b.h"
#include "pid_common.h"
#include "test_modes.h"

// ============================================================================
// 1. HEARTBEAT, STATUS, HELP & TELEPLOT STREAMING
// ============================================================================
static void formatSideLoadStatus(const MotorChannel &m, char *outBuf, size_t cap) {
  if (m.polarityFault) {
    snprintf(outBuf, cap,
             "[FAULT: ENCODER POLARITY REVERSED -> HALTED] (Send 'dirflip%c')",
             (m.label[0] == 'A') ? 'a' : 'b');
    return;
  }
  if (m.encoderFaultHalted) {
    snprintf(outBuf, cap,
             "[SAFE HALT: NO ENCODER PULSE -> PWM=0] (Fix wiring/stall, send 'm3')");
    return;
  }
  if (m.encoderFault) {
    snprintf(outBuf, cap,
             "[FAULT: NO ENCODER PULSE / STALL] (PWM=%+.0f, d_enc=0)",
             m.pwmCommand);
    return;
  }
  if (!m.activeInTest) {
    if (fabs(m.rpmFilt) >= 0.5 || m.encoderDelta != 0) {
      snprintf(outBuf, cap,
               "DISABLED (PWM=0 | Wheel moving RPM=%+.1f, hz=%.1f)",
               m.rpmFilt, m.rawPulseHz);
    } else {
      snprintf(outBuf, cap, "DISABLED (Inactive in current test)");
    }
    return;
  }
  const double absPwm = fabs(m.pwmCommand);
  const double pct = (absPwm / 255.0) * 100.0;
  if (absPwm < 3.0) {
    if (fabs(m.rpmFilt) >= 0.5 || m.encoderDelta != 0) {
      snprintf(outBuf, cap, "COAST / HAND-TURN (PWM=0 | RPM=%+.1f, hz=%.1f)",
               m.rpmFilt, m.rawPulseHz);
    } else {
      snprintf(outBuf, cap, "STOPPED (PWM=0)");
    }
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
    if (absPwm >= 250.0 && (fabs(err) > 0.25 || fabs(m.rpmFilt) < 0.5)) {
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

static void printSidePulseReport(MotorChannel &m, const EncoderSnapshot &snap,
                                 int lvlA, int lvlB, const char *in1Name,
                                 const char *in2Name, bool updateReportCounters) {
  const double pwm = m.pwmCommand;
  const double pct = (fabs(pwm) / 255.0) * 100.0;
  const char *dirStr = (pwm > 0.5) ? "FWD" : ((pwm < -0.5) ? "REV" : "STP");
  const double rpmErr = m.setpointRpm - m.rpmFilt;

  const long d500 = snap.count - m.lastReportEncCount;
  const unsigned long dRaw500 = snap.rawEdges - m.lastReportRawEdges;
  if (updateReportCounters) {
    m.lastReportEncCount = snap.count;
    m.lastReportRawEdges = snap.rawEdges;
  }

  char statusText[116];
  formatSideLoadStatus(m, statusText, sizeof(statusText));

  dualPrintf(
      "#   SIDE %s (GPIO%2d/%2d): PWM=%+4.0f/255 (%5.1f%% %s) [%s=%3d,%s=%3d] "
      "| PI[FF=%+4.0f P=%+4.0f I=%+4.0f D=%+3.0f] "
      "| SP=%5.1f | RPM=%5.1f (err %+5.1f) | Hz=%6.1f "
      "| Enc%s(%d,%d): cnt=%6ld (d=%+4ld/0.5s, rawEdg=%lu, lvl=%d/%d) "
      "| %s\n",
      m.label, m.pinIn1, m.pinIn2, pwm, pct, dirStr, in1Name, m.lastDutyIn1,
      in2Name, m.lastDutyIn2, m.lastFF, m.lastP, m.lastI, m.lastD,
      m.setpointRpm, m.rpmFilt, rpmErr, m.loadPulseHzFilt,
      m.label, m.pinEncA, m.pinEncB,
      snap.count, d500, dRaw500, lvlA, lvlB, statusText);
}

void printHeartbeat(bool updateReportCounters) {
  const int lvl4 = gpio_get_level(static_cast<gpio_num_t>(ENCODER_A_CHA_PIN));
  const int lvl5 = gpio_get_level(static_cast<gpio_num_t>(ENCODER_A_CHB_PIN));
  const int lvl6 = gpio_get_level(static_cast<gpio_num_t>(ENCODER_B_CHA_PIN));
  const int lvl7 = gpio_get_level(static_cast<gpio_num_t>(ENCODER_B_CHB_PIN));

  const EncoderSnapshot snapA = takeEncoderSnapshotA();
  const EncoderSnapshot snapB = takeEncoderSnapshotB();

  const char *subState =
      (controlMode == MODE_SELF_TEST) ? currentSelfTestStepName() : "";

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
  dualPrintln("#   dyn=1|0 / lambda=X / desat=1|0 : Dynamic gains+inverse FF / SIMC speed ratio / saturation warning monitor (never mutates SP)");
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
  dualPrintln("#   alpha=X              : Set single-stage EMA LPF alpha (0.05..1.0, default 0.35)");
  dualPrintln("#   kf=1|0 / kfq=X / kfr=X : Optional 1D Kalman Filter (default OFF; replaces EMA when ON)");
  dualPrintln("#   pwm=X / pct=X        : Direct open-loop PWM (-255..255) or % (-100..100%)");
  dualPrintln("#   zero -> caldone=N    : Hand-turn CPR calibration | dirflip / cpr=X");
  dualPrintln("#   resetcfg             : Clear NVS Flash config & restore config.h defaults");
  dualPrintln("#   hb=1|0  plot=1|0  csv=1|0  status  help");
  dualPrintln("# ========================================================================");
}

void streamTeleplot() {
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

// ============================================================================
// 2. MOTOR SELECTION & INTERACTIVE SERIAL CLI
// ============================================================================
static void enterManualSetpointMode(bool targetA, bool targetB) {
  const bool wasPid = isClosedLoopPidMode(controlMode);
  const bool m2Holding = (controlMode == MODE_M2_STEP && m2Phase >= 2);
  if (controlMode == MODE_M3_LOAD || m2Holding) {
    return;
  }
  if (controlMode == MODE_AUTOTEST) {
    restoreAutoTestSelection();
  }
  if (!wasPid) {
    if (!targetA) {
      motorA.setpointRpm = 0.0;
      resetPidAState();
    }
    if (!targetB) {
      motorB.setpointRpm = 0.0;
      resetPidBState();
    }
  }
  controlMode = MODE_M3_LOAD;
}

static void disableMotorChannel(MotorChannel &m) {
  resetMotorPidState(m);
  m.openLoopPwm = 0.0;
  setMotorOutput(m, 0.0);
}

void selectActiveMotors(bool enableA, bool enableB) {
  autoTestSelSaved = false;
  motorA.activeInTest = enableA;
  motorB.activeInTest = enableB;
  if (enableA && !isClosedLoopPidMode(controlMode) && !motorA.userManualSetpoint &&
      fabs(motorA.setpointRpm) < 1.0) {
    motorA.setpointRpm = motorA.recommendedSpRpm;
  }
  if (enableB && !isClosedLoopPidMode(controlMode) && !motorB.userManualSetpoint &&
      fabs(motorB.setpointRpm) < 1.0) {
    motorB.setpointRpm = motorB.recommendedSpRpm;
  }
  if (!enableA) {
    disableMotorChannel(motorA);
  }
  if (!enableB) {
    disableMotorChannel(motorB);
  }
  saveConfigToNvs();
  dualPrintf("# [OK] Active Motor Selection = %s (saved to NVS Flash)\n", activeMotorsLabel());
}

void handleCommandLine(String line) {
  line.trim();
  while (line.length() > 0) {
    const char ch = line.charAt(0);
    const bool validLead = (ch >= 'a' && ch <= 'z') || (ch >= 'A' && ch <= 'Z') ||
                           (ch >= '0' && ch <= '9') || (ch == '?');
    if (validLead) {
      break;
    }
    line.remove(0, 1);
  }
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
      startOpenLoopDiag(motorA.activeInTest ? DIAG_DEFAULT_PWM : 0.0,
                        motorB.activeInTest ? DIAG_DEFAULT_PWM : 0.0);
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
      motorA.rpm = motorA.rpmFilt = motorA.kfRpm = 0.0;
      motorB.rpm = motorB.rpmFilt = motorB.kfRpm = 0.0;
      motorA.kfInitialized = false;
      motorB.kfInitialized = false;
      resetPidAState();
      resetPidBState();
      saveConfigToNvs();
      dualPrintf("# [OK] Flipped DIR_A=%+d, DIR_B=%+d (saved to NVS)\n",
                 motorA.encoderDirectionSign, motorB.encoderDirectionSign);
    } else if (name == "dirflipa") {
      motorA.encoderDirectionSign = -motorA.encoderDirectionSign;
      motorA.rpm = motorA.rpmFilt = motorA.kfRpm = 0.0;
      motorA.kfInitialized = false;
      resetPidAState();
      saveConfigToNvs();
      dualPrintf("# [OK] Flipped DIR_A -> %+d (saved to NVS)\n", motorA.encoderDirectionSign);
    } else if (name == "dirflipb") {
      motorB.encoderDirectionSign = -motorB.encoderDirectionSign;
      motorB.rpm = motorB.rpmFilt = motorB.kfRpm = 0.0;
      motorB.kfInitialized = false;
      resetPidBState();
      saveConfigToNvs();
      dualPrintf("# [OK] Flipped DIR_B -> %+d (saved to NVS)\n", motorB.encoderDirectionSign);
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
    } else if (valLower == "sysid") {
      startSysId();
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
      startOpenLoopDiag(motorA.activeInTest ? DIAG_DEFAULT_PWM : 0.0,
                        motorB.activeInTest ? DIAG_DEFAULT_PWM : 0.0);
    } else if (valLower == "pwm" || valLower == "open") {
      resetPidAState();
      resetPidBState();
      controlMode = MODE_OPEN_LOOP;
      const double outA = motorA.activeInTest ? motorA.openLoopPwm : 0.0;
      const double outB = motorB.activeInTest ? motorB.openLoopPwm : 0.0;
      setMotorOutput(motorA, outA);
      setMotorOutput(motorB, outB);
      dualPrintf("# [OK] MODE_OPEN_LOOP (Active=%s, pwmA=%.0f, pwmB=%.0f)\n",
                 activeMotorsLabel(), outA, outB);
    } else {
      dualPrintf("# [ERR] Unknown mode '%s'\n", valStr.c_str());
    }
    return;
  }

  char *end = nullptr;
  const double value = strtod(valStr.c_str(), &end);
  if (end == valStr.c_str() || *end != '\0' || !isfinite(value)) {
    dualPrintf("# [ERR] Invalid numeric value in '%s'\n", line.c_str());
    return;
  }

  bool shouldSaveNvs = false;

  if (name == "m1") {
    startMode1Sweep(static_cast<uint32_t>(constrain(value, 500.0, 5000.0)));
  } else if (name == "m2") {
    const double ratio = (value >= 1.0) ? (value / 100.0) : value;
    startMode2Step(ratio);
  } else if (name == "m4period" && value >= 1.0) {
    m4PeriodMs = static_cast<uint32_t>(constrain(value * 1000.0, 2000.0, 20000.0));
    shouldSaveNvs = true;
    dualPrintf("# [OK] Mode 4 wave period = %.1f s\n", m4PeriodMs / 1000.0);
  } else if (name == "ts") {
    sampleTimeMs = static_cast<uint32_t>(
        constrain(lround(value), static_cast<long>(MIN_SAMPLE_TIME_MS),
                  static_cast<long>(MAX_SAMPLE_TIME_MS)));
    sampleTimeUs = sampleTimeMs * 1000UL;
    telemetryIntervalUs = (sampleTimeUs >= 40000UL) ? sampleTimeUs : 40000UL;
    shouldSaveNvs = true;
    dualPrintf("# [OK] Sampling period Ts = %lu ms (%.1f Hz control loop)\n",
               static_cast<unsigned long>(sampleTimeMs), 1000.0 / sampleTimeMs);
  } else if (name == "maxrpm" && value > 1.0) {
    if (motorA.activeInTest) { updateMaxRpmA(value); }
    if (motorB.activeInTest) { updateMaxRpmB(value); }
  } else if (name == "maxrpma" && value > 1.0) {
    updateMaxRpmA(value);
  } else if (name == "maxrpmb" && value > 1.0) {
    updateMaxRpmB(value);
  } else if (name == "diag") {
    startOpenLoopDiag(motorA.activeInTest ? value : 0.0,
                      motorB.activeInTest ? value : 0.0);
  } else if (name == "diaga") {
    autoTestSelSaved = false;
    motorA.activeInTest = true;
    motorB.activeInTest = false;
    disableMotorChannel(motorB);
    startOpenLoopDiag(value, 0.0);
  } else if (name == "diagb") {
    autoTestSelSaved = false;
    motorB.activeInTest = true;
    motorA.activeInTest = false;
    disableMotorChannel(motorA);
    startOpenLoopDiag(0.0, value);
  } else if (name == "pct") {
    if (motorA.activeInTest) { applyPctToMotorA(value); }
    if (motorB.activeInTest) { applyPctToMotorB(value); }
    const double actualPwm = motorA.activeInTest ? motorA.openLoopPwm : motorB.openLoopPwm;
    const double actualPct = (actualPwm / 255.0) * 100.0;
    dualPrintf("# [OK] Open-Loop Power (%s) = %.1f%% (PWM = %.0f/255, MODE=%s)\n",
               activeMotorsLabel(), actualPct, actualPwm,
               modeToString(controlMode));
  } else if (name == "pcta") {
    autoTestSelSaved = false;
    motorA.activeInTest = true;
    motorB.activeInTest = false;
    disableMotorChannel(motorB);
    applyPctToMotorA(value);
    dualPrintf("# [OK] Open-Loop Power Side A = %.1f%% (PWM = %.0f/255, B=OFF, MODE=%s)\n",
               (motorA.openLoopPwm / 255.0) * 100.0, motorA.openLoopPwm,
               modeToString(controlMode));
  } else if (name == "pctb") {
    autoTestSelSaved = false;
    motorB.activeInTest = true;
    motorA.activeInTest = false;
    disableMotorChannel(motorA);
    applyPctToMotorB(value);
    dualPrintf("# [OK] Open-Loop Power Side B = %.1f%% (PWM = %.0f/255, A=OFF, MODE=%s)\n",
               (motorB.openLoopPwm / 255.0) * 100.0, motorB.openLoopPwm,
               modeToString(controlMode));
  } else if (name == "kp" && value >= 0.0) {
    if (motorA.activeInTest) { motorA.kp = value; }
    if (motorB.activeInTest) { motorB.kp = value; }
    shouldSaveNvs = true;
    dualPrintf("# [OK] kp (%s) = %.4f (kpA=%.3f, kpB=%.3f)\n",
               activeMotorsLabel(), value, motorA.kp, motorB.kp);
  } else if (name == "kpa" && value >= 0.0) {
    motorA.kp = value;
    shouldSaveNvs = true;
    dualPrintf("# [OK] kpA = %.4f\n", value);
  } else if (name == "kpb" && value >= 0.0) {
    motorB.kp = value;
    shouldSaveNvs = true;
    dualPrintf("# [OK] kpB = %.4f\n", value);
  } else if (name == "ki" && value >= 0.0) {
    if (motorA.activeInTest) { motorA.ki = value; }
    if (motorB.activeInTest) { motorB.ki = value; }
    shouldSaveNvs = true;
    dualPrintf("# [OK] ki (%s) = %.4f (kiA=%.3f, kiB=%.3f)\n",
               activeMotorsLabel(), value, motorA.ki, motorB.ki);
  } else if (name == "kia" && value >= 0.0) {
    motorA.ki = value;
    shouldSaveNvs = true;
    dualPrintf("# [OK] kiA = %.4f\n", value);
  } else if (name == "kib" && value >= 0.0) {
    motorB.ki = value;
    shouldSaveNvs = true;
    dualPrintf("# [OK] kiB = %.4f\n", value);
  } else if (name == "kd" && value >= 0.0) {
    if (motorA.activeInTest) { motorA.kd = value; }
    if (motorB.activeInTest) { motorB.kd = value; }
    shouldSaveNvs = true;
    dualPrintf("# [OK] kd (%s) = %.4f (kdA=%.3f, kdB=%.3f)\n",
               activeMotorsLabel(), value, motorA.kd, motorB.kd);
  } else if (name == "kda" && value >= 0.0) {
    motorA.kd = value;
    shouldSaveNvs = true;
    dualPrintf("# [OK] kdA = %.4f\n", value);
  } else if (name == "kdb" && value >= 0.0) {
    motorB.kd = value;
    shouldSaveNvs = true;
    dualPrintf("# [OK] kdB = %.4f\n", value);
  } else if (name == "ff" || name == "kff") {
    if (motorA.activeInTest) {
      motorA.kff = fmax(0.0, value);
      motorA.plantValid = false;
    }
    if (motorB.activeInTest) {
      motorB.kff = fmax(0.0, value);
      motorB.plantValid = false;
    }
    shouldSaveNvs = true;
    dualPrintf("# [OK] kff (%s) = %.4f (kffA=%.3f, kffB=%.3f)\n",
               activeMotorsLabel(), value, motorA.kff, motorB.kff);
  } else if (name == "ffa") {
    motorA.kff = fmax(0.0, value);
    motorA.plantValid = false;
    shouldSaveNvs = true;
    dualPrintf("# [OK] kffA = %.4f\n", motorA.kff);
  } else if (name == "ffb") {
    motorB.kff = fmax(0.0, value);
    motorB.plantValid = false;
    shouldSaveNvs = true;
    dualPrintf("# [OK] kffB = %.4f\n", motorB.kff);
  } else if (name == "dz") {
    const int dz = constrain(static_cast<int>(lround(value)), 0, 120);
    if (motorA.activeInTest) { motorA.deadzonePwm = dz; }
    if (motorB.activeInTest) { motorB.deadzonePwm = dz; }
    shouldSaveNvs = true;
    dualPrintf("# [OK] deadzonePwm (%s) = %d\n", activeMotorsLabel(), dz);
  } else if (name == "dza") {
    motorA.deadzonePwm = constrain(static_cast<int>(lround(value)), 0, 120);
    shouldSaveNvs = true;
    dualPrintf("# [OK] deadzonePwmA = %d\n", motorA.deadzonePwm);
  } else if (name == "dzb") {
    motorB.deadzonePwm = constrain(static_cast<int>(lround(value)), 0, 120);
    shouldSaveNvs = true;
    dualPrintf("# [OK] deadzonePwmB = %d\n", motorB.deadzonePwm);
  } else if (name == "alpha") {
    lpfAlpha = constrain(value, 0.05, 1.0);
    shouldSaveNvs = true;
    dualPrintf("# [OK] EMA LPF alpha = %.2f\n", lpfAlpha);
  } else if (name == "kf") {
    kalmanEnabled = (value != 0.0);
    motorA.kfInitialized = false;
    motorB.kfInitialized = false;
    shouldSaveNvs = true;
    dualPrintf("# [OK] 1D Velocity Kalman Filter = %s (Q=%.3f, R=%.3f)\n",
               kalmanEnabled ? "ON" : "OFF", kalmanQ, kalmanR);
  } else if (name == "dyn") {
    dynamicPidEnabled = (value != 0.0);
    motorA.integral = 0.0;
    motorB.integral = 0.0;
    shouldSaveNvs = true;
    dualPrintf("# [OK] Dynamic PID + inverse G(s) FF = %s\n", dynamicPidEnabled ? "ON" : "OFF");
  } else if (name == "desat") {
    desatEnabled = (value != 0.0);
    shouldSaveNvs = true;
    dualPrintf("# [OK] Saturation Warning Monitor = %s\n", desatEnabled ? "ON" : "OFF");
  } else if (name == "lambda") {
    simcLambdaRatio = constrain(value, 0.4, 2.0);
    dualPrintf("# [OK] SIMC lambda ratio = %.2f\n", simcLambdaRatio);
    if (motorA.activeInTest) { applySimcTuningA(); }
    if (motorB.activeInTest) { applySimcTuningB(); }
    shouldSaveNvs = true;
  } else if (name == "kfq" && value > 0.0) {
    kalmanQ = constrain(value, 0.001, 50.0);
    shouldSaveNvs = true;
    dualPrintf("# [OK] Kalman Process Noise Q = %.3f\n", kalmanQ);
  } else if (name == "kfr" && value > 0.0) {
    kalmanR = constrain(value, 0.01, 100.0);
    shouldSaveNvs = true;
    dualPrintf("# [OK] Kalman Measurement Noise R = %.3f\n", kalmanR);
  } else if (name == "sp") {
    enterManualSetpointMode(motorA.activeInTest, motorB.activeInTest);
    if (motorA.activeInTest) { applySetpointToMotorA(value); }
    if (motorB.activeInTest) { applySetpointToMotorB(value); }
    shouldSaveNvs = true;
    dualPrintf("# [OK] setpointRpm (%s) -> spA=%.2f, spB=%.2f RPM (MODE=%s)\n",
               activeMotorsLabel(), motorA.setpointRpm, motorB.setpointRpm,
               modeToString(controlMode));
  } else if (name == "spa") {
    motorA.activeInTest = true;
    enterManualSetpointMode(true, false);
    applySetpointToMotorA(value);
    shouldSaveNvs = true;
    dualPrintf("# [OK] setpointRpmA = %.2f RPM (spB=%.2f)\n",
               motorA.setpointRpm, motorB.setpointRpm);
  } else if (name == "spb") {
    motorB.activeInTest = true;
    enterManualSetpointMode(false, true);
    applySetpointToMotorB(value);
    shouldSaveNvs = true;
    dualPrintf("# [OK] setpointRpmB = %.2f RPM (spA=%.2f)\n",
               motorB.setpointRpm, motorA.setpointRpm);
  } else if (name == "pwm") {
    const double p = constrain(value, static_cast<double>(PID_PWM_MIN),
                               static_cast<double>(PID_PWM_MAX));
    resetPidAState();
    resetPidBState();
    controlMode = MODE_OPEN_LOOP;
    motorA.openLoopPwm = motorA.activeInTest ? p : 0.0;
    motorB.openLoopPwm = motorB.activeInTest ? p : 0.0;
    setMotorOutput(motorA, motorA.openLoopPwm);
    setMotorOutput(motorB, motorB.openLoopPwm);
    dualPrintf("# [OK] MODE_OPEN_LOOP pwm (%s) = %.0f (%.1f%%)\n",
               activeMotorsLabel(), p, (fabs(p) / 255.0) * 100.0);
  } else if (name == "pwma") {
    autoTestSelSaved = false;
    motorA.activeInTest = true;
    motorB.activeInTest = false;
    disableMotorChannel(motorB);
    motorA.openLoopPwm = constrain(value, static_cast<double>(PID_PWM_MIN),
                                   static_cast<double>(PID_PWM_MAX));
    resetPidAState();
    controlMode = MODE_OPEN_LOOP;
    setMotorOutput(motorA, motorA.openLoopPwm);
    dualPrintf("# [OK] MODE_OPEN_LOOP pwmA = %.0f (pwmB = 0, B=OFF)\n",
               motorA.openLoopPwm);
  } else if (name == "pwmb") {
    autoTestSelSaved = false;
    motorB.activeInTest = true;
    motorA.activeInTest = false;
    disableMotorChannel(motorA);
    motorB.openLoopPwm = constrain(value, static_cast<double>(PID_PWM_MIN),
                                   static_cast<double>(PID_PWM_MAX));
    resetPidBState();
    controlMode = MODE_OPEN_LOOP;
    setMotorOutput(motorB, motorB.openLoopPwm);
    dualPrintf("# [OK] MODE_OPEN_LOOP pwmB = %.0f (pwmA = 0, A=OFF)\n",
               motorB.openLoopPwm);
  } else if (name == "cpr" && value > 0.0) {
    if (motorA.activeInTest) {
      motorA.countsPerRev = value;
      motorA.plantValid = false;
    }
    if (motorB.activeInTest) {
      motorB.countsPerRev = value;
      motorB.plantValid = false;
    }
    shouldSaveNvs = true;
    dualPrintf("# [OK] CPR (%s) = %.2f (CPR_A=%.1f, CPR_B=%.1f)\n",
               activeMotorsLabel(), value, motorA.countsPerRev, motorB.countsPerRev);
  } else if (name == "cpra" && value > 0.0) {
    motorA.countsPerRev = value;
    motorA.plantValid = false;
    shouldSaveNvs = true;
    dualPrintf("# [OK] CPR_A = %.2f\n", value);
  } else if (name == "cprb" && value > 0.0) {
    motorB.countsPerRev = value;
    motorB.plantValid = false;
    shouldSaveNvs = true;
    dualPrintf("# [OK] CPR_B = %.2f\n", value);
  } else if (name == "ppr" && value > 0.0) {
    encoderPpr = value;
    if (encoderGearRatio > 0.0) {
      const double cpr = encoderPpr * ENCODER_DECODE_FACTOR * encoderGearRatio;
      if (motorA.activeInTest) {
        motorA.countsPerRev = cpr;
        motorA.plantValid = false;
      }
      if (motorB.activeInTest) {
        motorB.countsPerRev = cpr;
        motorB.plantValid = false;
      }
    }
    shouldSaveNvs = true;
    dualPrintf("# [OK] encoderPpr (%s) = %.2f (CPR_A=%.2f, CPR_B=%.2f)\n",
               activeMotorsLabel(), encoderPpr, motorA.countsPerRev, motorB.countsPerRev);
  } else if (name == "gear" && value > 0.0) {
    encoderGearRatio = value;
    if (encoderPpr > 0.0) {
      const double cpr = encoderPpr * ENCODER_DECODE_FACTOR * encoderGearRatio;
      if (motorA.activeInTest) {
        motorA.countsPerRev = cpr;
        motorA.plantValid = false;
      }
      if (motorB.activeInTest) {
        motorB.countsPerRev = cpr;
        motorB.plantValid = false;
      }
    }
    shouldSaveNvs = true;
    dualPrintf("# [OK] encoderGearRatio (%s) = %.2f (CPR_A=%.2f, CPR_B=%.2f)\n",
               activeMotorsLabel(), encoderGearRatio, motorA.countsPerRev, motorB.countsPerRev);
  } else if (name == "dir") {
    const int d = (value >= 0.0) ? 1 : -1;
    if (motorA.activeInTest) {
      motorA.encoderDirectionSign = d;
      motorA.rpm = motorA.rpmFilt = motorA.kfRpm = 0.0;
      motorA.kfInitialized = false;
      resetPidAState();
    }
    if (motorB.activeInTest) {
      motorB.encoderDirectionSign = d;
      motorB.rpm = motorB.rpmFilt = motorB.kfRpm = 0.0;
      motorB.kfInitialized = false;
      resetPidBState();
    }
    shouldSaveNvs = true;
    dualPrintf("# [OK] DIR (%s) = %+d\n", activeMotorsLabel(), d);
  } else if (name == "dira") {
    motorA.encoderDirectionSign = (value >= 0.0) ? 1 : -1;
    motorA.rpm = motorA.rpmFilt = motorA.kfRpm = 0.0;
    motorA.kfInitialized = false;
    resetPidAState();
    shouldSaveNvs = true;
    dualPrintf("# [OK] DIR_A = %+d\n", motorA.encoderDirectionSign);
  } else if (name == "dirb") {
    motorB.encoderDirectionSign = (value >= 0.0) ? 1 : -1;
    motorB.rpm = motorB.rpmFilt = motorB.kfRpm = 0.0;
    motorB.kfInitialized = false;
    resetPidBState();
    shouldSaveNvs = true;
    dualPrintf("# [OK] DIR_B = %+d\n", motorB.encoderDirectionSign);
  } else if ((name == "caldone" || name == "caldonea" || name == "caldoneb") && value > 0.0) {
    if (controlMode != MODE_CALIBRATE) {
      dualPrintln("# [ERR] Send 'zero' first to enter MODE_CALIBRATE, turn wheel(s) N turns, then send 'caldone=N'.");
      return;
    }
    bool calOk = false;
    if (name == "caldone" || name == "caldonea") {
      calOk |= calibrateMotorFromCounts(motorA, readEncoderCountA(), value);
    }
    if (name == "caldone" || name == "caldoneb") {
      calOk |= calibrateMotorFromCounts(motorB, readEncoderCountB(), value);
    }
    if (calOk) {
      shouldSaveNvs = true;
    }
  } else if (name == "step" && value > 0.0) {
    startAutoTest(true, true, value);
  } else if (name == "plot") {
    teleplotEnabled = (value != 0.0);
    dualPrintf("# [OK] Teleplot streaming = %s\n", teleplotEnabled ? "ON" : "OFF");
  } else if (name == "hb") {
    heartbeatEnabled = (value != 0.0);
    dualPrintf("# [OK] 500ms Heartbeat log = %s\n", heartbeatEnabled ? "ON" : "OFF");
  } else if (name == "csv") {
    csvLogEnabled = (value != 0.0);
    dualPrintf("# [OK] CSV diagnostic log = %s\n", csvLogEnabled ? "ON" : "OFF");
  } else if (name == "fallback") {
    dualPrintln("# [INFO] Load-Pulse Fallback has been permanently removed (0% fake code policy — 100% True Hall Quadrature).");
    return;
  } else if (name == "scan") {
    pinScannerEnabled = (value != 0.0);
    if (pinScannerEnabled && !pinScannerInitialized) {
      initCandidatePinScanner();
    }
    dualPrintf("# [OK] Candidate GPIO Pin Scanner = %s\n", pinScannerEnabled ? "ON" : "OFF");
  } else {
    dualPrintf("# [WARN] Unhandled parameter '%s'\n", line.c_str());
    return;
  }
  if (shouldSaveNvs) {
    saveConfigToNvs();
  }
}

// ============================================================================
// 3. SERIAL INPUT POLLING & PHYSICAL BOOT BUTTON
// ============================================================================
static char serialBufUsb[96];
static size_t serialBufUsbLen = 0;
static char serialBufUart[96];
static size_t serialBufUartLen = 0;

static void pollStreamInput(Stream &s, char *buf, size_t bufCap, size_t &bufLen) {
  int processed = 0;
  while (s.available() > 0 && processed < 64) {
    const char c = static_cast<char>(s.read());
    processed++;
    if (c == '\n' || c == '\r') {
      if (bufLen > 0) {
        buf[bufLen] = '\0';
        handleCommandLine(String(buf));
        bufLen = 0;
      }
    } else if (c == '\b' || static_cast<unsigned char>(c) == 0x7F) {
      if (bufLen > 0) {
        bufLen--;
      }
    } else if (static_cast<unsigned char>(c) >= 0x20 &&
               static_cast<unsigned char>(c) < 0x7F) {
      if (bufLen + 1 < bufCap) {
        buf[bufLen++] = c;
      }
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
static bool bootBtnPressed = false;
static bool bootBtnLongHandled = false;
static uint32_t bootBtnDownMs = 0;
static uint32_t bootBtnLastReleaseMs = 0;

void pollBootButton() {
  const uint32_t nowMs = millis();
  if (nowMs < 3000) {
    return;
  }
  const bool isDown = (gpio_get_level(GPIO_NUM_0) == 0);
  if (isDown && !bootBtnPressed) {
    if ((nowMs - bootBtnLastReleaseMs) < 250) {
      return;
    }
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
    bootBtnLastReleaseMs = nowMs;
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
      } else if (controlMode == MODE_STOP || controlMode == MODE_CALIBRATE) {
        dualPrintf("# [BOOT BTN] Safety lock in %s — send 'm3' via Serial to start.\n",
                   modeToString(controlMode));
      } else {
        startMode3Load();
      }
    }
  }
}
