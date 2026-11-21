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

// --- Shared ISR state ---
volatile long encoderCount = 0;
volatile int64_t lastEdgeTimeUs = 0;
portMUX_TYPE encoderMux = portMUX_INITIALIZER_UNLOCKED;

// --- Runtime configurable parameters ---
ControlMode controlMode = MODE_CALIBRATE;
double encoderPpr = ENCODER_PPR;
double encoderGearRatio = ENCODER_GEAR_RATIO;
double countsPerRev = ENCODER_COUNTS_PER_OUTPUT_REV;
int encoderDirectionSign = (ENCODER_DIRECTION_SIGN >= 0) ? 1 : -1;

double setpointRpm = PID_SETPOINT_RPM;
double kp = PID_KP;
double ki = PID_KI;
double kd = PID_KD;
double kff = PID_KFF;
int deadzonePwm = MOTOR_DEADZONE_PWM;
double lpfAlpha = RPM_LPF_ALPHA;

// --- Control & telemetry state ---
double rpm = 0.0;
double rpmFilt = 0.0;
double prevRpmFilt = 0.0;
double pwmCommand = 0.0;
double openLoopPwm = static_cast<double>(MOTOR_RUN_DIRECTION >= 0 ? MOTOR_RUN_PWM : -MOTOR_RUN_PWM);
double integral = 0.0;
double prevError = 0.0;
double lastPidDt = 0.0;
long encoderDelta = 0;
long lastEncoderCount = 0;
uint32_t lastRpmTimeUs = 0;
uint32_t lastTelemetryTimeUs = 0;
bool rpmValid = false;
bool teleplotEnabled = (DEBUG_PLOT != 0);

// --- Safety polarity guard state ---
int oppositePolarityTicks = 0;

// --- Automated step-response test state ---
struct StepStage {
  double targetRpm;
  uint32_t durationMs;
};

constexpr int AUTOTEST_STAGE_COUNT = 5;
const StepStage kDefaultAutoTest[AUTOTEST_STAGE_COUNT] = {
    {0.0, 2000},
    {100.0, 4000},
    {180.0, 4000},
    {100.0, 4000},
    {0.0, 2000},
};

StepStage activeAutoTest[AUTOTEST_STAGE_COUNT];
int autoTestStageIdx = 0;
uint32_t stageStartMs = 0;
double stagePrevTargetRpm = 0.0;
double stagePeakRpm = 0.0;
double stageMinRpm = 0.0;
uint32_t stageSettledTimeMs = 0;
bool stageCurrentlySettled = false;
double stageSteadySumRpm = 0.0;
double stageSteadyAbsErrSum = 0.0;
int stageSteadySamples = 0;

// --- Serial line buffer ---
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

long readEncoderCount() {
  portENTER_CRITICAL(&encoderMux);
  const long count = encoderCount;
  portEXIT_CRITICAL(&encoderMux);
  return count;
}

void writeEncoderCount(long newCount) {
  portENTER_CRITICAL(&encoderMux);
  encoderCount = newCount;
  portEXIT_CRITICAL(&encoderMux);
  lastEncoderCount = newCount;
  encoderDelta = 0;
}

void IRAM_ATTR onEncoderAChange() {
  const int64_t nowUs = esp_timer_get_time();
  if (ENCODER_GLITCH_FILTER_US > 0 &&
      (nowUs - lastEdgeTimeUs) < static_cast<int64_t>(ENCODER_GLITCH_FILTER_US)) {
    return;
  }
  lastEdgeTimeUs = nowUs;

  const int channelA = gpio_get_level(static_cast<gpio_num_t>(ENCODER_A_PIN));
  const int channelB = gpio_get_level(static_cast<gpio_num_t>(ENCODER_B_PIN));
  portENTER_CRITICAL_ISR(&encoderMux);
  encoderCount += (channelA == channelB) ? 1 : -1;
  portEXIT_CRITICAL_ISR(&encoderMux);
}

void initPwmOutputs() {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(L298N_IN1_PIN, PWM_FREQUENCY_HZ, PWM_RESOLUTION_BITS);
  ledcAttach(L298N_IN2_PIN, PWM_FREQUENCY_HZ, PWM_RESOLUTION_BITS);
  ledcWrite(L298N_IN1_PIN, 0);
  ledcWrite(L298N_IN2_PIN, 0);
#else
  ledcSetup(PWM_CHANNEL_IN1, PWM_FREQUENCY_HZ, PWM_RESOLUTION_BITS);
  ledcSetup(PWM_CHANNEL_IN2, PWM_FREQUENCY_HZ, PWM_RESOLUTION_BITS);
  ledcAttachPin(L298N_IN1_PIN, PWM_CHANNEL_IN1);
  ledcAttachPin(L298N_IN2_PIN, PWM_CHANNEL_IN2);
  ledcWrite(PWM_CHANNEL_IN1, 0);
  ledcWrite(PWM_CHANNEL_IN2, 0);
#endif
}

void writePwmChannels(int dutyIn1, int dutyIn2) {
  dutyIn1 = constrain(dutyIn1, 0, PID_PWM_MAX);
  dutyIn2 = constrain(dutyIn2, 0, PID_PWM_MAX);
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(L298N_IN1_PIN, dutyIn1);
  ledcWrite(L298N_IN2_PIN, dutyIn2);
#else
  ledcWrite(PWM_CHANNEL_IN1, dutyIn1);
  ledcWrite(PWM_CHANNEL_IN2, dutyIn2);
#endif
}

void setMotorOutput(double command) {
  if (!isfinite(command)) {
    command = 0.0;
  }
  command = constrain(command, static_cast<double>(PID_PWM_MIN),
                      static_cast<double>(PID_PWM_MAX));
  pwmCommand = command;
  const int pwm = static_cast<int>(lround(fabs(command)));

  // Only zero the inactive channel so the active PWM pin never glitches to 0.
  if (pwm == 0) {
    writePwmChannels(0, 0);
  } else if (command > 0.0) {
    writePwmChannels(pwm, 0);
  } else {
    writePwmChannels(0, pwm);
  }
}

void resetPidState() {
  integral = 0.0;
  prevError = 0.0;
  prevRpmFilt = rpmFilt;
  oppositePolarityTicks = 0;
}

void resetPidAndStop(ControlMode nextMode = MODE_STOP) {
  resetPidState();
  setMotorOutput(0.0);
  controlMode = nextMode;
}

double applyDeadzone(double rawPwm, double targetRpm) {
  if (fabs(targetRpm) < 1.0 && fabs(rawPwm) < static_cast<double>(deadzonePwm)) {
    return 0.0;
  }
  if (deadzonePwm <= 0 || fabs(rawPwm) < 1.0) {
    return rawPwm;
  }
  if (rawPwm > 0.0 && rawPwm < static_cast<double>(deadzonePwm)) {
    return static_cast<double>(deadzonePwm);
  }
  if (rawPwm < 0.0 && rawPwm > -static_cast<double>(deadzonePwm)) {
    return -static_cast<double>(deadzonePwm);
  }
  return rawPwm;
}

bool runPid(double dt) {
  if (!isfinite(rpm) || !isfinite(rpmFilt) || !isfinite(setpointRpm) ||
      !isfinite(pwmCommand) || !isfinite(integral) || !isfinite(prevError) ||
      !isfinite(dt) || dt <= 0.0 || countsPerRev <= 0.0) {
    resetPidAndStop(MODE_STOP);
    return false;
  }

  // Clean stop when setpoint is 0 RPM and wheel has nearly stopped
  if (fabs(setpointRpm) < 0.5) {
    integral *= 0.7;
    if (fabs(rpmFilt) < 8.0) {
      resetPidState();
      setMotorOutput(0.0);
      return true;
    }
  }

  const double error = setpointRpm - rpmFilt;
  // Derivative on measurement avoids derivative kick on setpoint steps
  const double dMeasurement = (rpmFilt - prevRpmFilt) / dt;
  const double pTerm = kp * error;
  const double dTerm = -kd * dMeasurement;
  const double ffTerm = kff * setpointRpm;

  const double candidateIntegral = constrain(
      integral + ki * error * dt, -PID_INTEGRAL_LIMIT, PID_INTEGRAL_LIMIT);
  const double candidateTotal = ffTerm + pTerm + candidateIntegral + dTerm;
  const double candidateLimited =
      constrain(candidateTotal, static_cast<double>(PID_PWM_MIN),
                static_cast<double>(PID_PWM_MAX));

  // Conditional integration anti-windup
  if (candidateTotal == candidateLimited ||
      (candidateTotal > PID_PWM_MAX && error < 0.0) ||
      (candidateTotal < PID_PWM_MIN && error > 0.0)) {
    integral = candidateIntegral;
  }

  const double rawOutput = ffTerm + pTerm + integral + dTerm;
  const double withDeadzone = applyDeadzone(rawOutput, setpointRpm);
  const double limited =
      constrain(withDeadzone, static_cast<double>(PID_PWM_MIN),
                static_cast<double>(PID_PWM_MAX));

  if (!isfinite(error) || !isfinite(limited)) {
    resetPidAndStop(MODE_STOP);
    return false;
  }

  prevError = error;
  prevRpmFilt = rpmFilt;
  setMotorOutput(limited);

  // Automatic feedback polarity fault guard: if PWM is driving hard in one
  // direction for >=0.5 s while measured speed moves strongly in the opposite
  // direction, trip safety stop and tell the user how to fix encoder sign.
  if ((limited >= 90.0 && rpmFilt < -20.0) ||
      (limited <= -90.0 && rpmFilt > 20.0)) {
    oppositePolarityTicks++;
    if (oppositePolarityTicks >= 10) {
      resetPidAndStop(MODE_STOP);
      Serial.println(
          "# [FAULT] Positive feedback detected (RPM sign opposite to PWM)!");
      Serial.println(
          "# [FIX]   Send 'dirflip' (or 'dir=-1') over Serial, then retry.");
      return false;
    }
  } else {
    oppositePolarityTicks = 0;
  }

  return true;
}

void printStatus() {
  Serial.println("# ===========================================================");
  Serial.printf("# MODE: %s | CPR: %.2f | DIR_SIGN: %+d | RPM_VALID: %d\n",
                modeToString(controlMode), countsPerRev, encoderDirectionSign,
                rpmValid ? 1 : 0);
  Serial.printf("# ENCODER_COUNT: %ld | DELTA: %ld | RPM: %.2f | RPM_FILT: %.2f\n",
                readEncoderCount(), encoderDelta, rpm, rpmFilt);
  Serial.printf("# SETPOINT: %.2f RPM | PWM_CMD: %.0f | OPEN_LOOP_PWM: %.0f\n",
                setpointRpm, pwmCommand, openLoopPwm);
  Serial.printf(
      "# PID: kp=%.3f ki=%.3f kd=%.3f ff=%.3f dz=%d alpha=%.2f int=%.2f\n", kp,
      ki, kd, kff, deadzonePwm, lpfAlpha, integral);
  if (countsPerRev <= 0.0) {
    Serial.println("# [NEXT STEP] CPR is 0! To calibrate by hand:");
    Serial.println("#   1) Send 'zero'");
    Serial.println("#   2) Turn wheel forward by hand 1 (or 5) full turns");
    Serial.println("#   3) Send 'caldone=1' (or 'caldone=5')");
    Serial.println("#   Or send 'cpr=<value>' directly if known.");
  }
  Serial.println("# ===========================================================");
}

void printHelp() {
  Serial.println("# ---------------- SERIAL COMMAND CHEAT-SHEET ----------------");
  Serial.println("# status       : Show current mode, CPR, gains, RPM & counts");
  Serial.println("# help         : Show this command list");
  Serial.println("# stop         : Stop motor immediately (MODE_STOP)");
  Serial.println("# zero         : Reset encoder_count=0 (start hand calibration)");
  Serial.println("# caldone=N    : Finish hand calibration after N wheel turns");
  Serial.println("# cpr=X        : Set counts per output shaft rev directly");
  Serial.println("# ppr=X / gear=Y : Set encoder PPR and gearbox ratio");
  Serial.println("# dir=1 / dir=-1 / dirflip : Set or flip encoder direction sign");
  Serial.println("# pwm=X        : Run open-loop at PWM X (-255..255)");
  Serial.println("# pid          : Enter closed-loop PID mode at current sp");
  Serial.println("# sp=X         : Set target RPM (and enter PID if cpr>0)");
  Serial.println("# kp=X ki=X kd=X ff=X dz=X alpha=X : Tune PID live");
  Serial.println("# autotest     : Run 5-stage step response test & print metrics");
  Serial.println("# step=X       : Run 0 -> X -> 0 RPM step test & print metrics");
  Serial.println("# plot=1 / plot=0 : Enable/disable Teleplot streaming");
  Serial.println("# ------------------------------------------------------------");
}

void beginAutoTestStage(int idx, double prevTarget) {
  autoTestStageIdx = idx;
  stageStartMs = millis();
  stagePrevTargetRpm = prevTarget;
  setpointRpm = activeAutoTest[idx].targetRpm;
  stagePeakRpm = rpmFilt;
  stageMinRpm = rpmFilt;
  stageSettledTimeMs = 0;
  stageCurrentlySettled = false;
  stageSteadySumRpm = 0.0;
  stageSteadyAbsErrSum = 0.0;
  stageSteadySamples = 0;

  Serial.printf("# [AUTOTEST] Stage %d/%d -> target=%.1f RPM for %lu ms\n",
                idx + 1, AUTOTEST_STAGE_COUNT, setpointRpm,
                static_cast<unsigned long>(activeAutoTest[idx].durationMs));
}

void reportAutoTestStage() {
  const double target = activeAutoTest[autoTestStageIdx].targetRpm;
  const double stepSize = target - stagePrevTargetRpm;
  const double steadyMeanRpm =
      (stageSteadySamples > 0) ? (stageSteadySumRpm / stageSteadySamples) : rpmFilt;
  const double steadyAbsErr =
      (stageSteadySamples > 0) ? (stageSteadyAbsErrSum / stageSteadySamples)
                               : fabs(target - rpmFilt);

  double overshootPct = 0.0;
  if (stepSize > 5.0 && stagePeakRpm > target) {
    overshootPct = ((stagePeakRpm - target) / stepSize) * 100.0;
  } else if (stepSize < -5.0 && stageMinRpm < target) {
    overshootPct = ((target - stageMinRpm) / fabs(stepSize)) * 100.0;
  }

  const bool passOvershoot = overshootPct <= 15.0;
  const bool passSteady = (fabs(target) < 1.0) ? (fabs(steadyMeanRpm) < 3.0)
                                               : (steadyAbsErr <= 6.0);
  const bool passSettling =
      stageCurrentlySettled && (stageSettledTimeMs <= 1500);

  Serial.printf(
      "# [STEP REPORT] Stage %d (%.0f -> %.0f RPM): mean=%.1f RPM | "
      "ss_err=%.2f RPM | overshoot=%.1f%% | settle=%lu ms | %s\n",
      autoTestStageIdx + 1, stagePrevTargetRpm, target, steadyMeanRpm,
      steadyAbsErr, overshootPct,
      static_cast<unsigned long>(stageCurrentlySettled ? stageSettledTimeMs
                                                       : activeAutoTest[autoTestStageIdx].durationMs),
      (passOvershoot && passSteady && passSettling) ? "PASS" : "CHECK_TUNING");
}

void startAutoTest(double customStepRpm = -1.0) {
  if (countsPerRev <= 0.0) {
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
  resetPidState();
  controlMode = MODE_AUTOTEST;
  Serial.println("# [AUTOTEST] Starting automated PID step-response test...");
  beginAutoTestStage(0, rpmFilt);
}

void updateAutoTestMetrics() {
  if (controlMode != MODE_AUTOTEST) {
    return;
  }
  const uint32_t elapsedMs = millis() - stageStartMs;
  const StepStage &stage = activeAutoTest[autoTestStageIdx];
  const double target = stage.targetRpm;

  if (rpmFilt > stagePeakRpm) {
    stagePeakRpm = rpmFilt;
  }
  if (rpmFilt < stageMinRpm) {
    stageMinRpm = rpmFilt;
  }

  // Settling band: max(5 RPM, 5% of target)
  const double band = fmax(5.0, fabs(target) * 0.05);
  if (fabs(target - rpmFilt) <= band) {
    if (!stageCurrentlySettled) {
      stageCurrentlySettled = true;
      stageSettledTimeMs = elapsedMs;
    }
  } else {
    stageCurrentlySettled = false;
  }

  // Accumulate steady-state error over the last 35% of the stage duration
  if (elapsedMs >= (stage.durationMs * 65) / 100) {
    stageSteadySumRpm += rpmFilt;
    stageSteadyAbsErrSum += fabs(target - rpmFilt);
    stageSteadySamples++;
  }

  if (elapsedMs >= stage.durationMs) {
    reportAutoTestStage();
    if (autoTestStageIdx + 1 < AUTOTEST_STAGE_COUNT) {
      beginAutoTestStage(autoTestStageIdx + 1, target);
    } else {
      Serial.println("# [AUTOTEST] Completed all stages. Motor stopped.");
      resetPidAndStop(MODE_STOP);
    }
  }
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

  // Commands without '='
  if (sep < 0) {
    if (name == "help" || name == "?") {
      printHelp();
    } else if (name == "status") {
      printStatus();
    } else if (name == "stop") {
      resetPidAndStop(MODE_STOP);
      Serial.println("# [OK] Motor stopped (MODE_STOP).");
    } else if (name == "zero" || name == "cal" || name == "calstart") {
      resetPidAndStop(MODE_CALIBRATE);
      writeEncoderCount(0);
      Serial.println(
          "# [CAL] Encoder zeroed & motor stopped. Turn output shaft N full "
          "turns forward, then send 'caldone=N' (e.g. caldone=1 or caldone=5).");
    } else if (name == "dirflip") {
      encoderDirectionSign = -encoderDirectionSign;
      Serial.printf("# [OK] Flipped encoderDirectionSign -> %+d\n",
                    encoderDirectionSign);
    } else if (name == "pid") {
      if (countsPerRev <= 0.0) {
        Serial.println(
            "# [ERR] Cannot enable PID: CPR is 0! Calibrate with 'zero' -> "
            "'caldone=1' or set 'cpr=...' first.");
      } else {
        resetPidState();
        controlMode = MODE_PID;
        Serial.printf("# [OK] Switched to MODE_PID (setpoint=%.2f RPM)\n",
                      setpointRpm);
      }
    } else if (name == "autotest") {
      startAutoTest();
    } else {
      Serial.printf("# [WARN] Unknown command '%s'. Type 'help' for list.\n",
                    line.c_str());
    }
    return;
  }

  // Commands with '=value'
  if (name == "mode") {
    valStr.toLowerCase();
    if (valStr == "stop") {
      resetPidAndStop(MODE_STOP);
      Serial.println("# [OK] MODE_STOP");
    } else if (valStr == "cal") {
      resetPidAndStop(MODE_CALIBRATE);
      Serial.println("# [OK] MODE_CALIBRATE");
    } else if (valStr == "pwm" || valStr == "open") {
      resetPidState();
      controlMode = MODE_OPEN_LOOP;
      setMotorOutput(openLoopPwm);
      Serial.printf("# [OK] MODE_OPEN_LOOP (pwm=%.0f)\n", openLoopPwm);
    } else if (valStr == "pid") {
      if (countsPerRev <= 0.0) {
        Serial.println("# [ERR] Set CPR > 0 before entering MODE_PID.");
      } else {
        resetPidState();
        controlMode = MODE_PID;
        Serial.printf("# [OK] MODE_PID (sp=%.2f RPM)\n", setpointRpm);
      }
    }
    return;
  }

  char *end = nullptr;
  const double value = strtod(valStr.c_str(), &end);
  if (end == valStr.c_str() || *end != '\0' || !isfinite(value)) {
    Serial.printf("# [ERR] Invalid numeric value in '%s'\n", line.c_str());
    return;
  }

  if (name == "kp" && value >= 0.0) {
    kp = value;
    Serial.printf("# [OK] kp = %.4f\n", kp);
  } else if (name == "ki" && value >= 0.0) {
    ki = value;
    Serial.printf("# [OK] ki = %.4f\n", ki);
  } else if (name == "kd" && value >= 0.0) {
    kd = value;
    Serial.printf("# [OK] kd = %.4f\n", kd);
  } else if (name == "ff" || name == "kff") {
    kff = fmax(0.0, value);
    Serial.printf("# [OK] kff = %.4f\n", kff);
  } else if (name == "dz") {
    deadzonePwm = constrain(static_cast<int>(lround(value)), 0, 120);
    Serial.printf("# [OK] deadzonePwm = %d\n", deadzonePwm);
  } else if (name == "alpha") {
    lpfAlpha = constrain(value, 0.05, 1.0);
    Serial.printf("# [OK] lpfAlpha = %.2f\n", lpfAlpha);
  } else if (name == "sp") {
    setpointRpm = value;
    if (controlMode != MODE_PID && countsPerRev > 0.0) {
      resetPidState();
      controlMode = MODE_PID;
    }
    Serial.printf("# [OK] setpointRpm = %.2f (MODE=%s)\n", setpointRpm,
                  modeToString(controlMode));
  } else if (name == "pwm") {
    openLoopPwm = constrain(value, static_cast<double>(PID_PWM_MIN),
                            static_cast<double>(PID_PWM_MAX));
    resetPidState();
    controlMode = MODE_OPEN_LOOP;
    setMotorOutput(openLoopPwm);
    Serial.printf("# [OK] MODE_OPEN_LOOP pwm = %.0f\n", openLoopPwm);
  } else if (name == "cpr" && value > 0.0) {
    countsPerRev = value;
    Serial.printf(
        "# [OK] countsPerRev (CPR) = %.2f -> Copy to src/config.h: "
        "ENCODER_CPR_OVERRIDE = %.2f;\n",
        countsPerRev, countsPerRev);
  } else if (name == "ppr" && value > 0.0) {
    encoderPpr = value;
    if (encoderGearRatio > 0.0) {
      countsPerRev = encoderPpr * ENCODER_DECODE_FACTOR * encoderGearRatio;
    }
    Serial.printf("# [OK] encoderPpr = %.2f (CPR = %.2f)\n", encoderPpr,
                  countsPerRev);
  } else if (name == "gear" && value > 0.0) {
    encoderGearRatio = value;
    if (encoderPpr > 0.0) {
      countsPerRev = encoderPpr * ENCODER_DECODE_FACTOR * encoderGearRatio;
    }
    Serial.printf("# [OK] encoderGearRatio = %.2f (CPR = %.2f)\n",
                  encoderGearRatio, countsPerRev);
  } else if (name == "dir") {
    encoderDirectionSign = (value >= 0.0) ? 1 : -1;
    Serial.printf("# [OK] encoderDirectionSign = %+d\n", encoderDirectionSign);
  } else if (name == "caldone" && value > 0.0) {
    const long totalCounts = readEncoderCount();
    if (labs(totalCounts) < 4) {
      Serial.println(
          "# [ERR] Encoder count did not change (<4 counts). Check GPIO6/GPIO7 "
          "wiring and 3.3V/GND supply to encoder!");
    } else {
      countsPerRev = static_cast<double>(labs(totalCounts)) / value;
      encoderDirectionSign = (totalCounts >= 0) ? 1 : -1;
      Serial.println("# ===========================================================");
      Serial.printf("# [CAL DONE] Turns=%.2f | RawCounts=%ld\n", value,
                    totalCounts);
      Serial.printf("# -> Measured CPR = %.2f counts/rev | Direction sign = %+d\n",
                    countsPerRev, encoderDirectionSign);
      Serial.printf(
          "# -> To save permanently in src/config.h, set:\n"
          "#    constexpr double ENCODER_CPR_OVERRIDE = %.2f;\n"
          "#    constexpr int ENCODER_DIRECTION_SIGN = %d;\n",
          countsPerRev, encoderDirectionSign);
      Serial.println("# -> Ready! Test open-loop with 'pwm=150' or PID with 'sp=120' or 'autotest'.");
      Serial.println("# ===========================================================");
    }
  } else if (name == "step" && value > 0.0) {
    startAutoTest(value);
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

void setup() {
  Serial.begin(115200);
  pinMode(ENCODER_A_PIN, INPUT_PULLUP);
  pinMode(ENCODER_B_PIN, INPUT_PULLUP);
  initPwmOutputs();
  attachInterrupt(digitalPinToInterrupt(ENCODER_A_PIN), onEncoderAChange, CHANGE);

  const uint32_t now = micros();
  lastRpmTimeUs = now;
  lastTelemetryTimeUs = now;
  lastEncoderCount = readEncoderCount();

  if (countsPerRev <= 0.0) {
    // Boot safely into calibration mode with motor stopped so user can measure CPR
    controlMode = MODE_CALIBRATE;
    setMotorOutput(0.0);
  } else if (PID_CONTROL_ENABLED) {
    controlMode = MODE_PID;
    setMotorOutput(0.0);
  } else {
    controlMode = MODE_OPEN_LOOP;
    setMotorOutput(openLoopPwm);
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
    const long currentEncoderCount = readEncoderCount();
    encoderDelta = currentEncoderCount - lastEncoderCount;
    const double dt = static_cast<double>(elapsedUs) / 1000000.0;

    if (isfinite(dt) && dt > 0.0 && countsPerRev > 0.0) {
      rpm = (static_cast<double>(encoderDelta) * encoderDirectionSign * 60.0) /
            (countsPerRev * dt);
      if (isfinite(rpm)) {
        rpmFilt = (1.0 - lpfAlpha) * rpmFilt + lpfAlpha * rpm;
        rpmValid = true;
      } else {
        rpm = 0.0;
        rpmFilt = 0.0;
        rpmValid = false;
      }
    } else {
      rpm = 0.0;
      rpmFilt = 0.0;
      rpmValid = false;
    }

    lastEncoderCount = currentEncoderCount;
    lastRpmTimeUs = now;
    lastPidDt = dt;

    if (controlMode == MODE_PID || controlMode == MODE_AUTOTEST) {
      if (countsPerRev > 0.0) {
        updateAutoTestMetrics();
        runPid(dt);
      } else {
        resetPidAndStop(MODE_CALIBRATE);
      }
    } else if (controlMode == MODE_OPEN_LOOP) {
      setMotorOutput(openLoopPwm);
      // Warn if open-loop PWM and measured RPM have opposite signs
      if (rpmValid && ((openLoopPwm >= 80.0 && rpmFilt < -15.0) ||
                       (openLoopPwm <= -80.0 && rpmFilt > 15.0))) {
        oppositePolarityTicks++;
        if (oppositePolarityTicks == 15) {
          Serial.println(
              "# [WARN] Open-loop RPM is negative while PWM is positive (or "
              "vice versa). Send 'dirflip' before enabling PID!");
        }
      } else {
        oppositePolarityTicks = 0;
      }
    } else {
      setMotorOutput(0.0);
    }
  }

  if (teleplotEnabled &&
      static_cast<uint32_t>(now - lastTelemetryTimeUs) >= TELEMETRY_INTERVAL_US) {
    lastTelemetryTimeUs = now;
    const double activeTarget =
        (controlMode == MODE_PID || controlMode == MODE_AUTOTEST) ? setpointRpm
                                                                  : 0.0;
    Serial.printf(
        ">setpoint:%.2f\n>rpm:%.2f\n>rpm_filt:%.2f\n>pwm:%.0f\n"
        ">encoder_count:%ld\n>encoder_delta:%ld\n>rpm_valid:%d\n"
        ">mode:%d\n>cpr:%.2f\n",
        activeTarget, rpm, rpmFilt, pwmCommand, readEncoderCount(),
        encoderDelta, rpmValid ? 1 : 0, static_cast<int>(controlMode),
        countsPerRev);
  }

  vTaskDelayUntil(&lastWakeTime, pdMS_TO_TICKS(1));
}
