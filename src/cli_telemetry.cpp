#include "cli_telemetry.h"

#include <driver/gpio.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#include "config.h"
#include "fs_storage.h"
#include "motor_hw.h"
#include "net_ota_ws.h"
#include "nvs_storage.h"
#include "pid_a.h"
#include "pid_b.h"
#include "pid_common.h"
#include "test_modes.h"

// ============================================================================
// 1. HEARTBEAT, STATUS, HELP & TELEPLOT STREAMING (0% FAKE DATA)
// ============================================================================
static void printSidePulseReport(MotorChannel &m, const EncoderSnapshot &snap,
                                 int lvlA, int lvlB, const char *in1Name,
                                 const char *in2Name, bool updateReportCounters) {
  const double pwm = m.pwmCommand;
  const double pct = (fabs(pwm) / 255.0) * 100.0;
  const char *dirStr = (pwm > 0.5) ? "FWD" : ((pwm < -0.5) ? "REV" : "STP");

  const long d500 = snap.count - m.lastReportEncCount;
  const unsigned long dEdgA = snap.edgesA - m.lastReportEdgesA;
  const unsigned long dEdgB = snap.edgesB - m.lastReportEdgesB;
  if (updateReportCounters) {
    m.lastReportEncCount = snap.count;
    m.lastReportEdgesA = snap.edgesA;
    m.lastReportEdgesB = snap.edgesB;
  }

  if (controlMode == MODE_PID) {
    const double sp = m.activeInTest ? m.setpointRpm : 0.0;
    dualPrintf(
        "#   SIDE %s (GPIO%2d/%2d): SP=%+6.1f | RPM=%+6.1f (raw %+6.1f) "
        "| PWM=%+4.0f/255 (%5.1f%% %s) [FF=%+4.0f P=%+4.0f I=%+4.0f] "
        "| Hz=%6.1f | cnt=%7ld (d=%+5ld/0.5s)\n",
        m.label, m.pinIn1, m.pinIn2, sp, m.rpmFilt, m.rpm,
        pwm, pct, dirStr, m.pidFfTerm, m.pidPTerm, m.pidITerm,
        m.loadPulseHzFilt, snap.count, d500);
    return;
  }

  dualPrintf(
      "#   SIDE %s (GPIO%2d/%2d): PWM=%+4.0f/255 (%5.1f%% %s) [%s=%3d,%s=%3d] "
      "| RPM=%6.1f (raw %6.1f) | Hz=%6.1f "
      "| Enc%s(%d,%d): cnt=%7ld (d=%+5ld/0.5s) | edg%d=%lu(+%lu) edg%d=%lu(+%lu) | lvl=%d/%d\n",
      m.label, m.pinIn1, m.pinIn2, pwm, pct, dirStr, in1Name, m.lastDutyIn1,
      in2Name, m.lastDutyIn2, m.rpmFilt, m.rpm, m.loadPulseHzFilt,
      m.label, m.pinEncA, m.pinEncB, snap.count, d500,
      m.pinEncA, snap.edgesA, dEdgA,
      m.pinEncB, snap.edgesB, dEdgB,
      lvlA, lvlB);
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
      "# -------------------- [t=%6.1fs | Ts=%lums (dt=%5.2fms) | MODE=%s | ACTIVE=%s %s| SYNC=%s(err=%+.0f dSP=%+.2f)] --------------------\n",
      millis() / 1000.0, static_cast<unsigned long>(sampleTimeMs),
      lastLoopDt * 1000.0, modeToString(controlMode), activeMotorsLabel(), subState,
      syncEnabled ? "ON" : "OFF", lastSyncErrCounts, lastSyncCorrRpm);
  printSidePulseReport(motorA, snapA, lvl4, lvl5, "IN1", "IN2", updateReportCounters);
  printSidePulseReport(motorB, snapB, lvl6, lvl7, "IN3", "IN4", updateReportCounters);

  if (pinScannerEnabled) {
    bool foundOtherPin = false;
    for (int i = 0; i < kScanPinCount; ++i) {
      if (scanToggleCount[i] >= 10) {
        if (!foundOtherPin) {
          dualPrintf("#   [GPIO SCANNER] Detected pulses on other GPIO: ");
          foundOtherPin = true;
        }
        dualPrintf("GPIO%d(%lu) ", kScanPins[i], scanToggleCount[i]);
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
      "# MODE: %s | ACTIVE: %s | Ts=%lu ms (dt=%.2f ms) | ALPHA=%.2f | HB=%d PLOT=%d SCAN=%d\n"
      "#   - Motor A: act=%d | SP=%+.1f RPM | Kp=%.2f Ki=%.2f Kd=%.2f Kff=%.2f | openPWM=%+.0f | CPR=%.1f DIR=%+d\n"
      "#   - Motor B: act=%d | SP=%+.1f RPM | Kp=%.2f Ki=%.2f Kd=%.2f Kff=%.2f | openPWM=%+.0f | CPR=%.1f DIR=%+d\n",
      modeToString(controlMode), activeMotorsLabel(),
      static_cast<unsigned long>(sampleTimeMs), lastLoopDt * 1000.0,
      lpfAlpha, heartbeatEnabled ? 1 : 0, teleplotEnabled ? 1 : 0, pinScannerEnabled ? 1 : 0,
      motorA.activeInTest ? 1 : 0, motorA.setpointRpm, motorA.kp, motorA.ki, motorA.kd, motorA.kff,
      motorA.openLoopPwm, motorA.countsPerRev, motorA.encoderDirectionSign,
      motorB.activeInTest ? 1 : 0, motorB.setpointRpm, motorB.kp, motorB.ki, motorB.kd, motorB.kff,
      motorB.openLoopPwm, motorB.countsPerRev, motorB.encoderDirectionSign);
  printHeartbeat(false);
  printNetStatus();
  printFsStatus();
  dualPrintln("# ==========================================================================");
}

void printHelp() {
  dualPrintln("# ============ ESP32-S3 CLEAN PI + FEEDFORWARD SPEED CLI ================");
  dualPrintln("#   stop (or 0)          : Stop both motors immediately (PWM=0, encoders live)");
  dualPrintln("#   pid (or m3)          : Run closed-loop PI+FF speed control (default SP=115 RPM)");
  dualPrintln("#   sp=X (spa=X/spb=X)   : Set target speed in RPM (e.g. sp=115, sp=-80, sp=0 stops)");
  dualPrintln("#   kp=X ki=X kd=X       : Live tune PI/PID gains (default Kp=0.70 Ki=2.00 Kd=0.00)");
  dualPrintln("#   kff=X (kffa/kffb)    : Live tune Feedforward gain (default KffA=1.45 KffB=1.43)");
  dualPrintln("#   run (or open)        : Switch to open-loop PWM (default PWM=166 / 65.1%)");
  dualPrintln("#   pwm=X (pwma/pwmb)    : Direct open-loop PWM (-255..255) | pct=X (pcta/pctb)");
  dualPrintln("#   a / b / both  | rev  : Select active motor(s) | Reverse current direction");
  dualPrintln("#   selftest (or test)   : 10-step CH1/CH2 FWD-REV + auto Encoder swap check");
  dualPrintln("#   zero -> caldone=N    : Zero counters, hand-turn N turns, compute CPR & DIR");
  dualPrintln("#   cpr=X (cpra/cprb)    : Set Counts-Per-Revolution | dirflip (dirflipa/b)");
  dualPrintln("#   sync=1|0 ksync=X trim=X : Straight-line A/B sync & wheel B diameter trim");
  dualPrintln("#   save | flush | fsinfo   : Save /config.json or /last_run.csv (STOP mode only)");
  dualPrintln("#   wifi | fs=1|0 | fsms=X  : SoftAP/OTA/WS status | WS failsafe toggle & timeout");
  dualPrintln("#   hb=1|0  plot=1|0  ts=X  alpha=X  scan=1|0  resetcfg  status  help");
  dualPrintln("# =======================================================================");
}

void streamTeleplot() {
  const double pctA = (motorA.pwmCommand / 255.0) * 100.0;
  const double pctB = (motorB.pwmCommand / 255.0) * 100.0;
  const double spA = (controlMode == MODE_PID && motorA.activeInTest) ? motorA.setpointRpm : 0.0;
  const double spB = (controlMode == MODE_PID && motorB.activeInTest) ? motorB.setpointRpm : 0.0;
  const double boostA = (controlMode == MODE_PID && motorA.activeInTest) ? motorA.pidBoost : 0.0;
  const double boostB = (controlMode == MODE_PID && motorB.activeInTest) ? motorB.pidBoost : 0.0;

  teleplotPrintf(
      ">sp_a:%.1f\n>rpm_a:%.2f\n>rpm_raw_a:%.2f\n>pwm_a:%.0f\n>pct_a:%.1f\n>pid_boost_a:%.1f\n>pulse_hz_a:%.1f\n>enc_a:%ld\n"
      ">sp_b:%.1f\n>rpm_b:%.2f\n>rpm_raw_b:%.2f\n>pwm_b:%.0f\n>pct_b:%.1f\n>pid_boost_b:%.1f\n>pulse_hz_b:%.1f\n>enc_b:%ld\n"
      ">sync_err_cnt:%.1f\n",
      spA, motorA.rpmFilt, motorA.rpm, motorA.pwmCommand, pctA, boostA,
      motorA.loadPulseHzFilt, motorA.lastEncoderCount,
      spB, motorB.rpmFilt, motorB.rpm, motorB.pwmCommand, pctB, boostB,
      motorB.loadPulseHzFilt, motorB.lastEncoderCount,
      lastSyncErrCounts);
}

// ============================================================================
// 2. MOTOR SELECTION & INTERACTIVE SERIAL CLI
// ============================================================================
void selectActiveMotors(bool enableA, bool enableB) {
  motorA.activeInTest = enableA;
  motorB.activeInTest = enableB;
  if (enableA && fabs(motorA.openLoopPwm) < 1.0) {
    motorA.openLoopPwm = kInitialOpenLoopPwm;
  }
  if (enableB && fabs(motorB.openLoopPwm) < 1.0) {
    motorB.openLoopPwm = kInitialOpenLoopPwm;
  }
  if (!enableA) {
    resetPidA();
    setMotorOutput(motorA, 0.0);
  } else if (controlMode == MODE_OPEN_LOOP) {
    setMotorOutput(motorA, motorA.openLoopPwm);
  }
  if (!enableB) {
    resetPidB();
    setMotorOutput(motorB, 0.0);
  } else if (controlMode == MODE_OPEN_LOOP) {
    setMotorOutput(motorB, motorB.openLoopPwm);
  }
  dualPrintf("# [OK] Active Motor Selection = %s\n", activeMotorsLabel());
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
    } else if (name == "stop" || name == "0") {
      stopAllMotors(MODE_STOP);
      dualPrintln("# [OK] Both motors stopped (PWM=0). Encoders remain live.");
    } else if (name == "pid" || name == "m3") {
      resetPidA();
      resetPidB();
      resetSyncReference();
      if (motorA.activeInTest && fabs(motorA.setpointRpm) < 0.5) {
        motorA.setpointRpm = PID_SETPOINT_RPM_A;
      }
      if (motorB.activeInTest && fabs(motorB.setpointRpm) < 0.5) {
        motorB.setpointRpm = PID_SETPOINT_RPM_B;
      }
      controlMode = MODE_PID;
      dualPrintf("# [OK] Closed-loop PID (%s): SP_A=%+.1f, SP_B=%+.1f RPM\n",
                 activeMotorsLabel(),
                 motorA.activeInTest ? motorA.setpointRpm : 0.0,
                 motorB.activeInTest ? motorB.setpointRpm : 0.0);
    } else if (name == "run" || name == "start" || name == "open") {
      resetPidA();
      resetPidB();
      if (fabs(motorA.openLoopPwm) < 1.0) { motorA.openLoopPwm = kInitialOpenLoopPwm; }
      if (fabs(motorB.openLoopPwm) < 1.0) { motorB.openLoopPwm = kInitialOpenLoopPwm; }
      controlMode = MODE_OPEN_LOOP;
      setMotorOutput(motorA, motorA.activeInTest ? motorA.openLoopPwm : 0.0);
      setMotorOutput(motorB, motorB.activeInTest ? motorB.openLoopPwm : 0.0);
      dualPrintf("# [OK] Running OPEN_LOOP (%s): pwmA=%+.0f, pwmB=%+.0f\n",
                 activeMotorsLabel(),
                 motorA.activeInTest ? motorA.openLoopPwm : 0.0,
                 motorB.activeInTest ? motorB.openLoopPwm : 0.0);
    } else if (name == "rev") {
      if (controlMode == MODE_PID) {
        resetPidA();
        resetPidB();
        if (motorA.activeInTest) {
          motorA.setpointRpm = (fabs(motorA.setpointRpm) < 0.5) ? -PID_SETPOINT_RPM_A : -motorA.setpointRpm;
        }
        if (motorB.activeInTest) {
          motorB.setpointRpm = (fabs(motorB.setpointRpm) < 0.5) ? -PID_SETPOINT_RPM_B : -motorB.setpointRpm;
        }
        dualPrintf("# [OK] Reversed PID (%s): SP_A=%+.1f, SP_B=%+.1f RPM\n",
                   activeMotorsLabel(),
                   motorA.activeInTest ? motorA.setpointRpm : 0.0,
                   motorB.activeInTest ? motorB.setpointRpm : 0.0);
      } else {
        if (motorA.activeInTest) {
          motorA.openLoopPwm = (fabs(motorA.openLoopPwm) < 1.0) ? -kInitialOpenLoopPwm : -motorA.openLoopPwm;
        }
        if (motorB.activeInTest) {
          motorB.openLoopPwm = (fabs(motorB.openLoopPwm) < 1.0) ? -kInitialOpenLoopPwm : -motorB.openLoopPwm;
        }
        controlMode = MODE_OPEN_LOOP;
        setMotorOutput(motorA, motorA.activeInTest ? motorA.openLoopPwm : 0.0);
        setMotorOutput(motorB, motorB.activeInTest ? motorB.openLoopPwm : 0.0);
        dualPrintf("# [OK] Reversed OPEN_LOOP (%s): pwmA=%+.0f, pwmB=%+.0f\n",
                   activeMotorsLabel(),
                   motorA.activeInTest ? motorA.openLoopPwm : 0.0,
                   motorB.activeInTest ? motorB.openLoopPwm : 0.0);
      }
    } else if (name == "a") {
      selectActiveMotors(true, false);
    } else if (name == "b") {
      selectActiveMotors(false, true);
    } else if (name == "both" || name == "ab") {
      selectActiveMotors(true, true);
    } else if (name == "selftest" || name == "test") {
      startSelfTest();
    } else if (name == "zero" || name == "cal" || name == "calstart") {
      stopAllMotors(MODE_CALIBRATE);
      zeroEncoders(true, true);
      dualPrintln(
          "# [CAL] Encoders zeroed & motors stopped. Turn wheel A and/or B forward N turns, "
          "then send 'caldone=N' (or caldonea=N / caldoneb=N).");
    } else if (name == "dirflip") {
      motorA.encoderDirectionSign = -motorA.encoderDirectionSign;
      motorB.encoderDirectionSign = -motorB.encoderDirectionSign;
      motorA.rpm = motorA.rpmFilt = 0.0;
      motorB.rpm = motorB.rpmFilt = 0.0;
      dualPrintf("# [OK] Flipped DIR_A=%+d, DIR_B=%+d\n",
                 motorA.encoderDirectionSign, motorB.encoderDirectionSign);
    } else if (name == "dirflipa") {
      motorA.encoderDirectionSign = -motorA.encoderDirectionSign;
      motorA.rpm = motorA.rpmFilt = 0.0;
      dualPrintf("# [OK] Flipped DIR_A -> %+d\n", motorA.encoderDirectionSign);
    } else if (name == "dirflipb") {
      motorB.encoderDirectionSign = -motorB.encoderDirectionSign;
      motorB.rpm = motorB.rpmFilt = 0.0;
      dualPrintf("# [OK] Flipped DIR_B -> %+d\n", motorB.encoderDirectionSign);
    } else if (name == "wifi" || name == "net") {
      printNetStatus();
    } else if (name == "fsinfo") {
      printFsStatus();
    } else if (name == "save") {
      saveConfigToFs();
    } else if (name == "flush") {
      flushFlightRingToFs();
    } else if (name == "resetcfg" || name == "default") {
      resetConfigOnFs();
      clearNvsConfig();
    } else {
      dualPrintf("# [WARN] Unknown command '%s'. Type 'help' for list.\n", line.c_str());
    }
    return;
  }

  if (name == "motor" || name == "sel") {
    if (valLower == "a") {
      selectActiveMotors(true, false);
    } else if (valLower == "b") {
      selectActiveMotors(false, true);
    } else if (valLower == "both" || valLower == "ab") {
      selectActiveMotors(true, true);
    } else {
      dualPrintln("# [ERR] Use motor=a, motor=b, or motor=both");
    }
    return;
  }

  char *end = nullptr;
  const double value = strtod(valStr.c_str(), &end);
  if (end == valStr.c_str() || *end != '\0' || !isfinite(value)) {
    dualPrintf("# [ERR] Invalid numeric value in '%s'\n", line.c_str());
    return;
  }

  if (name == "sp") {
    const double spA = constrain(value, -motorA.maxRpm, motorA.maxRpm);
    const double spB = constrain(value, -motorB.maxRpm, motorB.maxRpm);
    if (motorA.activeInTest) {
      if (fabs(spA - motorA.setpointRpm) > 15.0 || fabs(spA) < 0.5) { resetPidA(); }
      motorA.setpointRpm = spA;
    }
    if (motorB.activeInTest) {
      if (fabs(spB - motorB.setpointRpm) > 15.0 || fabs(spB) < 0.5) { resetPidB(); }
      motorB.setpointRpm = spB;
    }
    if (fabs(value) < 0.5) {
      stopAllMotors(MODE_STOP);
      dualPrintln("# [OK] SP = 0 -> Motors stopped (MODE_STOP).");
    } else {
      resetSyncReference();
      controlMode = MODE_PID;
      dualPrintf("# [OK] PID SP (%s) = %+.1f RPM\n", activeMotorsLabel(), value);
    }
  } else if (name == "spa") {
    const double spA = constrain(value, -motorA.maxRpm, motorA.maxRpm);
    motorA.activeInTest = true;
    if (fabs(spA - motorA.setpointRpm) > 15.0 || fabs(spA) < 0.5) { resetPidA(); }
    motorA.setpointRpm = spA;
    controlMode = MODE_PID;
    dualPrintf("# [OK] PID SP_A = %+.1f RPM\n", motorA.setpointRpm);
  } else if (name == "spb") {
    const double spB = constrain(value, -motorB.maxRpm, motorB.maxRpm);
    motorB.activeInTest = true;
    if (fabs(spB - motorB.setpointRpm) > 15.0 || fabs(spB) < 0.5) { resetPidB(); }
    motorB.setpointRpm = spB;
    controlMode = MODE_PID;
    dualPrintf("# [OK] PID SP_B = %+.1f RPM\n", motorB.setpointRpm);
  } else if (name == "kp" && value >= 0.0) {
    if (motorA.activeInTest) { motorA.kp = value; }
    if (motorB.activeInTest) { motorB.kp = value; }
    dualPrintf("# [OK] Kp (%s) = %.3f\n", activeMotorsLabel(), value);
  } else if (name == "ki" && value >= 0.0) {
    if (motorA.activeInTest) { motorA.ki = value; }
    if (motorB.activeInTest) { motorB.ki = value; }
    dualPrintf("# [OK] Ki (%s) = %.3f\n", activeMotorsLabel(), value);
  } else if (name == "kd" && value >= 0.0) {
    if (motorA.activeInTest) { motorA.kd = value; }
    if (motorB.activeInTest) { motorB.kd = value; }
    dualPrintf("# [OK] Kd (%s) = %.3f\n", activeMotorsLabel(), value);
  } else if (name == "kff" && value >= 0.0) {
    if (motorA.activeInTest) { motorA.kff = value; }
    if (motorB.activeInTest) { motorB.kff = value; }
    dualPrintf("# [OK] Kff (%s) = %.3f\n", activeMotorsLabel(), value);
  } else if (name == "kffa" && value >= 0.0) {
    motorA.kff = value;
    dualPrintf("# [OK] Kff_A = %.3f\n", value);
  } else if (name == "kffb" && value >= 0.0) {
    motorB.kff = value;
    dualPrintf("# [OK] Kff_B = %.3f\n", value);
  } else if (name == "pwm" || name == "diag") {
    resetPidA();
    resetPidB();
    const double p = constrain(value, static_cast<double>(PID_PWM_MIN),
                               static_cast<double>(PID_PWM_MAX));
    controlMode = (fabs(p) < 0.5) ? MODE_STOP : MODE_OPEN_LOOP;
    if (motorA.activeInTest) { motorA.openLoopPwm = p; }
    if (motorB.activeInTest) { motorB.openLoopPwm = p; }
    setMotorOutput(motorA, motorA.activeInTest ? p : 0.0);
    setMotorOutput(motorB, motorB.activeInTest ? p : 0.0);
    dualPrintf("# [OK] OPEN_LOOP PWM (%s) = %+.0f (%.1f%%)\n",
               activeMotorsLabel(), p, (fabs(p) / 255.0) * 100.0);
  } else if (name == "pwma" || name == "diaga") {
    motorA.activeInTest = true;
    motorB.activeInTest = false;
    motorA.openLoopPwm = constrain(value, static_cast<double>(PID_PWM_MIN),
                                   static_cast<double>(PID_PWM_MAX));
    controlMode = (fabs(motorA.openLoopPwm) < 0.5) ? MODE_STOP : MODE_OPEN_LOOP;
    setMotorOutput(motorB, 0.0);
    setMotorOutput(motorA, motorA.openLoopPwm);
    dualPrintf("# [OK] OPEN_LOOP pwmA = %+.0f (Side B = OFF)\n", motorA.openLoopPwm);
  } else if (name == "pwmb" || name == "diagb") {
    motorB.activeInTest = true;
    motorA.activeInTest = false;
    motorB.openLoopPwm = constrain(value, static_cast<double>(PID_PWM_MIN),
                                   static_cast<double>(PID_PWM_MAX));
    controlMode = (fabs(motorB.openLoopPwm) < 0.5) ? MODE_STOP : MODE_OPEN_LOOP;
    setMotorOutput(motorA, 0.0);
    setMotorOutput(motorB, motorB.openLoopPwm);
    dualPrintf("# [OK] OPEN_LOOP pwmB = %+.0f (Side A = OFF)\n", motorB.openLoopPwm);
  } else if (name == "pct") {
    const double pct = constrain(value, -100.0, 100.0);
    const double p = static_cast<double>(lround((pct / 100.0) * 255.0));
    controlMode = (fabs(p) < 0.5) ? MODE_STOP : MODE_OPEN_LOOP;
    if (motorA.activeInTest) { motorA.openLoopPwm = p; }
    if (motorB.activeInTest) { motorB.openLoopPwm = p; }
    setMotorOutput(motorA, motorA.activeInTest ? p : 0.0);
    setMotorOutput(motorB, motorB.activeInTest ? p : 0.0);
    dualPrintf("# [OK] OPEN_LOOP Power (%s) = %+.1f%% (PWM=%+.0f)\n",
               activeMotorsLabel(), (p / 255.0) * 100.0, p);
  } else if (name == "pcta") {
    const double p = static_cast<double>(lround((constrain(value, -100.0, 100.0) / 100.0) * 255.0));
    motorA.activeInTest = true;
    motorB.activeInTest = false;
    motorA.openLoopPwm = p;
    controlMode = (fabs(p) < 0.5) ? MODE_STOP : MODE_OPEN_LOOP;
    setMotorOutput(motorB, 0.0);
    setMotorOutput(motorA, p);
    dualPrintf("# [OK] OPEN_LOOP Side A = %+.1f%% (PWM=%+.0f, Side B = OFF)\n",
               (p / 255.0) * 100.0, p);
  } else if (name == "pctb") {
    const double p = static_cast<double>(lround((constrain(value, -100.0, 100.0) / 100.0) * 255.0));
    motorB.activeInTest = true;
    motorA.activeInTest = false;
    motorB.openLoopPwm = p;
    controlMode = (fabs(p) < 0.5) ? MODE_STOP : MODE_OPEN_LOOP;
    setMotorOutput(motorA, 0.0);
    setMotorOutput(motorB, p);
    dualPrintf("# [OK] OPEN_LOOP Side B = %+.1f%% (PWM=%+.0f, Side A = OFF)\n",
               (p / 255.0) * 100.0, p);
  } else if (name == "cpr" && value > 0.0) {
    if (motorA.activeInTest) { motorA.countsPerRev = value; }
    if (motorB.activeInTest) { motorB.countsPerRev = value; }
    dualPrintf("# [OK] CPR (%s) -> CPR_A=%.1f, CPR_B=%.1f\n",
               activeMotorsLabel(), motorA.countsPerRev, motorB.countsPerRev);
  } else if (name == "cpra" && value > 0.0) {
    motorA.countsPerRev = value;
    dualPrintf("# [OK] CPR_A = %.2f\n", value);
  } else if (name == "cprb" && value > 0.0) {
    motorB.countsPerRev = value;
    dualPrintf("# [OK] CPR_B = %.2f\n", value);
  } else if (name == "ppr" && value > 0.0) {
    encoderPpr = value;
    const double cpr = encoderPpr * ENCODER_DECODE_FACTOR * encoderGearRatio;
    if (motorA.activeInTest) { motorA.countsPerRev = cpr; }
    if (motorB.activeInTest) { motorB.countsPerRev = cpr; }
    dualPrintf("# [OK] PPR=%.2f -> CPR_A=%.1f, CPR_B=%.1f\n",
               encoderPpr, motorA.countsPerRev, motorB.countsPerRev);
  } else if (name == "gear" && value > 0.0) {
    encoderGearRatio = value;
    const double cpr = encoderPpr * ENCODER_DECODE_FACTOR * encoderGearRatio;
    if (motorA.activeInTest) { motorA.countsPerRev = cpr; }
    if (motorB.activeInTest) { motorB.countsPerRev = cpr; }
    dualPrintf("# [OK] GearRatio=%.2f -> CPR_A=%.1f, CPR_B=%.1f\n",
               encoderGearRatio, motorA.countsPerRev, motorB.countsPerRev);
  } else if (name == "dir") {
    const int d = (value >= 0.0) ? 1 : -1;
    if (motorA.activeInTest) { motorA.encoderDirectionSign = d; }
    if (motorB.activeInTest) { motorB.encoderDirectionSign = d; }
    dualPrintf("# [OK] DIR (%s) = %+d\n", activeMotorsLabel(), d);
  } else if (name == "dira") {
    motorA.encoderDirectionSign = (value >= 0.0) ? 1 : -1;
    dualPrintf("# [OK] DIR_A = %+d\n", motorA.encoderDirectionSign);
  } else if (name == "dirb") {
    motorB.encoderDirectionSign = (value >= 0.0) ? 1 : -1;
    dualPrintf("# [OK] DIR_B = %+d\n", motorB.encoderDirectionSign);
  } else if ((name == "caldone" || name == "caldonea" || name == "caldoneb") && value > 0.0) {
    if (name == "caldone" || name == "caldonea") {
      calibrateMotorFromCounts(motorA, readEncoderCountA(), value);
    }
    if (name == "caldone" || name == "caldoneb") {
      calibrateMotorFromCounts(motorB, readEncoderCountB(), value);
    }
  } else if (name == "ts") {
    sampleTimeMs = static_cast<uint32_t>(
        constrain(lround(value), static_cast<long>(MIN_SAMPLE_TIME_MS),
                  static_cast<long>(MAX_SAMPLE_TIME_MS)));
    sampleTimeUs = sampleTimeMs * 1000UL;
    telemetryIntervalUs = (sampleTimeUs >= 40000UL) ? sampleTimeUs : 40000UL;
    dualPrintf("# [OK] Sampling period Ts = %lu ms\n", static_cast<unsigned long>(sampleTimeMs));
  } else if (name == "alpha") {
    lpfAlpha = constrain(value, 0.05, 1.0);
    dualPrintf("# [OK] EMA LPF alpha = %.2f\n", lpfAlpha);
  } else if (name == "plot") {
    teleplotEnabled = (value != 0.0);
    dualPrintf("# [OK] Teleplot streaming = %s\n", teleplotEnabled ? "ON" : "OFF");
  } else if (name == "hb") {
    heartbeatEnabled = (value != 0.0);
    dualPrintf("# [OK] 500ms Heartbeat = %s\n", heartbeatEnabled ? "ON" : "OFF");
  } else if (name == "sync") {
    syncEnabled = (value != 0.0);
    resetSyncReference();
    dualPrintf("# [OK] Cross-Coupled A/B Sync = %s (ksync=%.4f, trim=%.4f)\n",
               syncEnabled ? "ON" : "OFF", syncKp, wheelTrimB);
  } else if (name == "ksync" && value >= 0.0) {
    syncKp = constrain(value, 0.0, 0.2);
    dualPrintf("# [OK] Sync gain ksync = %.4f RPM/count\n", syncKp);
  } else if (name == "trim" && value > 0.5) {
    wheelTrimB = constrain(value, 0.90, 1.10);
    resetSyncReference();
    dualPrintf("# [OK] Wheel B trim = %.4f\n", wheelTrimB);
  } else if (name == "fs") {
    wsFailsafeEnabled = (value != 0.0);
    dualPrintf("# [OK] WebSocket failsafe = %s (%lu ms)\n",
               wsFailsafeEnabled ? "ON" : "OFF",
               static_cast<unsigned long>(wsFailsafeTimeoutMs));
  } else if (name == "fsms") {
    wsFailsafeTimeoutMs = static_cast<uint32_t>(constrain(lround(value), 500L, 30000L));
    dualPrintf("# [OK] WebSocket failsafe timeout = %lu ms\n",
               static_cast<unsigned long>(wsFailsafeTimeoutMs));
  } else if (name == "scan") {
    pinScannerEnabled = (value != 0.0);
    if (pinScannerEnabled && !pinScannerInitialized) {
      initCandidatePinScanner();
    }
    dualPrintf("# [OK] GPIO Pin Scanner = %s\n", pinScannerEnabled ? "ON" : "OFF");
  } else {
    dualPrintf("# [WARN] Unhandled parameter '%s'. Type 'help'.\n", line.c_str());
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

// Physical BOOT button (GPIO 0):
// - Short press (50..700 ms): Toggle RUN (OPEN_LOOP) <-> STOP
// - Long press (>= 900 ms): Cycle BOTH -> MOTOR A -> MOTOR B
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
      if (controlMode == MODE_STOP || controlMode == MODE_CALIBRATE) {
        resetPidA();
        resetPidB();
        resetSyncReference();
        startNewFlightRun();
        controlMode = MODE_PID;
        dualPrintln("# [BOOT BTN] Switched to MODE_PID.");
      } else {
        stopAllMotors(MODE_STOP);
        dualPrintln("# [BOOT BTN] Switched to MODE_STOP.");
      }
    }
  }
}
