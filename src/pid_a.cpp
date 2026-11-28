#include "pid_a.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

MotorChannel motorA;

void initPidADefaults() {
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
  motorA.noPulseTimeSec = 0.0;
  motorA.encoderFault = false;
  motorA.encoderFaultHalted = false;
  motorA.polarityFault = false;
  motorA.startupRampTimerSec = 0.0;
  motorA.detectedPwmMin = MOTOR_A_STICTION_PWM;
  motorA.detectedRpmMax = MOTOR_A_MAX_RPM;
  motorA.m3BaselinePwm = 0.0;
}

void resetPidAState() {
  motorA.integral = 0.0;
  motorA.prevError = 0.0;
  motorA.prevRpmFilt = motorA.rpmFilt;
  motorA.lastFF = 0.0;
  motorA.lastP = 0.0;
  motorA.lastI = 0.0;
  motorA.lastD = 0.0;
  motorA.oppositePolarityTicks = 0;
  motorA.satTimeSec = 0.0;
  motorA.noPulseTimeSec = 0.0;
  motorA.encoderFault = false;
  motorA.encoderFaultHalted = false;
  motorA.polarityFault = false;
  motorA.startupRampTimerSec = 0.0;
}

double applyDeadzoneA(double rawPwm, double targetRpm) {
  if (fabs(targetRpm) < 0.5 || fabs(rawPwm) < 1.0) {
    return (fabs(targetRpm) < 0.5 && fabs(rawPwm) < static_cast<double>(motorA.deadzonePwm))
               ? 0.0
               : rawPwm;
  }
  const double dir = (targetRpm >= 0.0) ? 1.0 : -1.0;
  const double signedErr = (targetRpm - motorA.rpmFilt) * dir;
  // Only apply breakaway stiction floor when starting from rest (|RPM| < 1.0) and accelerating.
  if (fabs(motorA.rpmFilt) < 1.0) {
    const int breakaway =
        (motorA.detectedPwmMin > motorA.deadzonePwm)
            ? motorA.detectedPwmMin
            : motorA.deadzonePwm;
    if (breakaway > 0 && signedErr > 0.0 && (rawPwm * dir) > 0.0 &&
        fabs(rawPwm) < static_cast<double>(breakaway)) {
      return dir * static_cast<double>(breakaway);
    }
    return rawPwm;
  }
  // Smooth Coulomb running floor fades linearly to 0 as error -> 0 so PWM never chatters at low speed.
  if (signedErr <= 0.0 || motorA.deadzonePwm <= 0) {
    return rawPwm;
  }
  const double smoothFloor =
      static_cast<double>(motorA.deadzonePwm) * constrain(signedErr / 1.5, 0.0, 1.0);
  if ((rawPwm * dir) > 0.0 && fabs(rawPwm) < smoothFloor) {
    return dir * smoothFloor;
  }
  return rawPwm;
}

double updateKalmanFilterA(double rawRpm, double dt) {
  if (!isfinite(rawRpm)) {
    return 0.0;
  }
  if (!motorA.kfInitialized || motorA.kfCovP <= 0.0 || !isfinite(motorA.kfRpm) ||
      !isfinite(motorA.kfCovP)) {
    motorA.kfRpm = rawRpm;
    motorA.kfCovP = 1.0;
    motorA.kfInitialized = true;
    return rawRpm;
  }

  const double dtRatio = constrain(dt / 0.050, 0.25, 3.0);
  const double innovation = rawRpm - motorA.kfRpm;
  double qEff = fmax(0.001, kalmanQ) * dtRatio;
  if (fabs(innovation) > 3.2) {
    qEff += 0.22 * (fabs(innovation) - 3.2) * (fabs(innovation) - 3.2);
  }

  const double pPred = motorA.kfCovP + qEff;
  const double rMeas = fmax(0.01, kalmanR);
  const double kalmanGain = pPred / (pPred + rMeas);

  motorA.kfRpm = motorA.kfRpm + kalmanGain * innovation;
  motorA.kfCovP = (1.0 - kalmanGain) * pPred;
  return motorA.kfRpm;
}

void sampleRpmA(const EncoderSnapshot &snap, double dt) {
  const long signedDelta = snap.count - motorA.lastEncoderCount;
  const unsigned long dRaw = snap.rawEdges - motorA.lastRawEdges;
  motorA.lastEncoderCount = snap.count;
  motorA.lastRawEdges = snap.rawEdges;
  motorA.deltaRawEdges = dRaw;

  const long effectiveDelta = signedDelta;
  motorA.encoderDelta = effectiveDelta;

  if (!isfinite(dt) || dt <= 0.0 || motorA.countsPerRev <= 0.0) {
    motorA.rpm = 0.0;
    motorA.rpmFilt = 0.0;
    motorA.rawPulseHz = 0.0;
    motorA.loadPulseHzFilt = 0.0;
    motorA.rpmValid = false;
    return;
  }

  const unsigned long absDelta = static_cast<unsigned long>(labs(effectiveDelta));

  // Deterministic 4x hardware PCNT sampling over exact control loop interval dt
  // (eliminates the +/-15% edgeDt boundary jump spikes of the old 2x software ISR)
  const double instPulseHz = static_cast<double>(absDelta) / dt;
  motorA.rawPulseHz = instPulseHz;
  motorA.loadPulseHzFilt = (1.0 - lpfAlpha) * motorA.loadPulseHzFilt + lpfAlpha * instPulseHz;
  if (absDelta == 0 && motorA.loadPulseHzFilt < 0.8) {
    motorA.loadPulseHzFilt = 0.0;
  }
  motorA.hasEncoderFeedback = (absDelta > 0);

  // Real measurement only (0% fake code): compute physical RPM directly from 4x PCNT quadrature counts
  motorA.rpm = (static_cast<double>(effectiveDelta) * motorA.encoderDirectionSign * 60.0) /
               (motorA.countsPerRev * dt);
  if (isfinite(motorA.rpm)) {
    // Single-stage low-latency filter ONLY (never cascade Kalman + EMA in series)
    if (kalmanEnabled) {
      motorA.rpmFilt = updateKalmanFilterA(motorA.rpm, dt);
    } else {
      motorA.rpmFilt = (1.0 - lpfAlpha) * motorA.rpmFilt + lpfAlpha * motorA.rpm;
      motorA.kfRpm = motorA.rpmFilt;
    }
    if (effectiveDelta == 0 && fabs(motorA.rpmFilt) < 0.20) {
      motorA.rpmFilt = 0.0;
      motorA.kfRpm = 0.0;
    }
    motorA.rpmValid = true;
  } else {
    motorA.rpm = 0.0;
    motorA.rpmFilt = 0.0;
    motorA.kfRpm = 0.0;
    motorA.rpmValid = false;
  }

  // Truthful stall / missing-pulse detection when driven above stiction threshold
  const double faultPwmThresh =
      fmax(static_cast<double>(ENCODER_FAULT_MIN_PWM),
           static_cast<double>(motorA.detectedPwmMin + 25));
  if (absDelta > 0) {
    if (motorA.encoderFault || motorA.encoderFaultHalted) {
      dualPrintf("# [OK Motor A] Encoder pulse stream recovered (d_enc=%+ld, RPM=%.1f).\n",
                 effectiveDelta, motorA.rpmFilt);
    }
    motorA.noPulseTimeSec = 0.0;
    motorA.encoderFault = false;
    motorA.encoderFaultHalted = false;
  } else if (fabs(motorA.pwmCommand) >= faultPwmThresh && controlMode != MODE_STOP &&
             controlMode != MODE_CALIBRATE) {
    motorA.noPulseTimeSec += dt;
    if (!motorA.encoderFault && motorA.noPulseTimeSec >= ENCODER_FAULT_WARN_SEC) {
      motorA.encoderFault = true;
      dualPrintf(
          "# [FAULT Motor A] NO ENCODER PULSE / MOTOR STALL! (PWM=%+.0f for %.1fs but d_enc=0, rawEdg=%lu). "
          "Check Hall VCC/GND wiring, 12V power, or blocked wheel!\n",
          motorA.pwmCommand, motorA.noPulseTimeSec, dRaw);
    }
    if (!motorA.encoderFaultHalted && isClosedLoopPidMode(controlMode) &&
        motorA.noPulseTimeSec >= ENCODER_FAULT_HALT_SEC) {
      motorA.encoderFaultHalted = true;
      dualPrintf(
          "# [SAFE HALT Motor A] Continuous 0 encoder pulses for %.1fs in PID mode -> PWM=0! "
          "Fix encoder/stall then send 'm3' or 'stop'.\n",
          motorA.noPulseTimeSec);
    }
  } else if (fabs(motorA.pwmCommand) < 20.0) {
    motorA.noPulseTimeSec = 0.0;
    if (controlMode == MODE_STOP) {
      motorA.encoderFault = false;
      motorA.encoderFaultHalted = false;
    }
  }
}

double achievableRpmA(double pwm) {
  if (motorA.plantValid && motorA.plantKdc > 0.0) {
    return fmax(0.0, motorA.plantRpmRef +
                         motorA.plantKdc * (pwm - static_cast<double>(MOTOR_RUN_PWM)));
  }
  return motorA.maxRpm * pwm / 255.0;
}

double computeInversePlantFFA(double targetRpm) {
  if (fabs(targetRpm) < 0.3) {
    return 0.0;
  }
  if (!dynamicPidEnabled) {
    return motorA.kff * targetRpm;
  }
  if (motorA.plantValid && motorA.plantKdc > 0.0) {
    const double mag = static_cast<double>(MOTOR_RUN_PWM) +
                       (fabs(targetRpm) - motorA.plantRpmRef) / motorA.plantKdc;
    const double clamped = constrain(mag, 0.0, static_cast<double>(PID_PWM_MAX));
    return (targetRpm >= 0.0) ? clamped : -clamped;
  }
  // Affine Coulomb stiction feedforward when G(s) is not yet identified
  const double spRef = fmax(5.0, fabs(motorA.recommendedSpRpm));
  const double uNom = motorA.kff * spRef;
  const double u0 = constrain(static_cast<double>(motorA.deadzonePwm), 0.0, 0.5 * uNom);
  const double mag = u0 + ((uNom - u0) / spRef) * fabs(targetRpm);
  const double clamped = constrain(mag, 0.0, static_cast<double>(PID_PWM_MAX));
  return (targetRpm >= 0.0) ? clamped : -clamped;
}

void computeDynamicPidGainsA(double error, double rawEstPwm) {
  (void)rawEstPwm;
  motorA.effKp = motorA.kp;
  motorA.effKi = motorA.ki;
  motorA.effKd = motorA.kd;
  if (!dynamicPidEnabled) {
    return;
  }
  const double absErr = fabs(error);
  // Smooth continuous proportional gain schedule: calm inside +/-0.8 RPM steady band (0.85x),
  // ramping smoothly to 1.20x under load so PWM compensates proportionally without step kinks.
  const double kpScale = 0.85 + 0.35 * constrain((absErr - 0.8) / 4.0, 0.0, 1.0);
  motorA.effKp = kpScale * motorA.kp;
  const double kdScale = constrain((absErr - 0.8) / 1.5, 0.0, 1.0);
  motorA.effKd = kdScale * motorA.kd;
}

void applySimcTuningA() {
  if (!motorA.plantValid || motorA.plantKdc <= 0.0) {
    return;
  }
  const double tau = motorA.plantTauSec;
  const double L = motorA.plantDeadTimeSec;
  const double lambda = fmax(IMC_LAMBDA_MIN_S, simcLambdaRatio * tau);
  const double kpRaw = tau / (motorA.plantKdc * (lambda + L));
  const double kp0 = fmin(kpRaw, SIMC_KP_MAX);
  const double ti = fmin(tau, 4.0 * (lambda + L));
  const double ki0 = kp0 / ti;
  const double kd0 = fmin(SIMC_KD_MAX, kp0 * tau * L / (tau + L + lambda));
  motorA.kp = kp0;
  motorA.ki = ki0;
  motorA.kd = kd0;
  if (motorA.plantRpmRef > 0.5) {
    motorA.kff = static_cast<double>(MOTOR_RUN_PWM) / motorA.plantRpmRef;
  }
  motorA.integral = 0.0;
  dualPrintf("# [SIMC A] lambda=%.3fs (ratio %.2f) -> Kp=%.3f%s Ki=%.3f Kd=%.3f Kff=%.3f\n",
             lambda, simcLambdaRatio, kp0, (kpRaw > SIMC_KP_MAX) ? "(capped)" : "",
             ki0, kd0, motorA.kff);
}

bool runPidA(double dt) {
  if (!motorA.activeInTest) {
    resetPidAState();
    setMotorOutput(motorA, 0.0);
    return true;
  }
  if (!isfinite(motorA.rpm) || !isfinite(motorA.rpmFilt) || !isfinite(motorA.setpointRpm) ||
      !isfinite(motorA.pwmCommand) || !isfinite(motorA.integral) || !isfinite(motorA.prevError) ||
      !isfinite(dt) || dt <= 0.0 || motorA.countsPerRev <= 0.0) {
    resetPidAState();
    setMotorOutput(motorA, 0.0);
    return false;
  }

  if (fabs(motorA.setpointRpm) < 0.3) {
    resetPidAState();
    setMotorOutput(motorA, 0.0);
    return true;
  }

  if (motorA.polarityFault) {
    motorA.integral = 0.0;
    motorA.lastFF = 0.0;
    motorA.lastP = 0.0;
    motorA.lastI = 0.0;
    motorA.lastD = 0.0;
    motorA.prevRpmFilt = motorA.rpmFilt;
    setMotorOutput(motorA, 0.0);
    return false;
  }
  if (motorA.encoderFaultHalted) {
    motorA.integral = 0.0;
    motorA.lastFF = 0.0;
    motorA.lastP = 0.0;
    motorA.lastI = 0.0;
    motorA.lastD = 0.0;
    motorA.prevRpmFilt = motorA.rpmFilt;
    setMotorOutput(motorA, 0.0);
    return false;
  }

  if ((motorA.pwmCommand >= 90.0 && motorA.rpmFilt < -5.0) ||
      (motorA.pwmCommand <= -90.0 && motorA.rpmFilt > 5.0)) {
    motorA.oppositePolarityTicks++;
    if (motorA.oppositePolarityTicks >= 6) {
      motorA.polarityFault = true;
      motorA.integral = 0.0;
      motorA.lastFF = 0.0;
      motorA.lastP = 0.0;
      motorA.lastI = 0.0;
      motorA.lastD = 0.0;
      dualPrintf(
          "# [FAULT Motor A] ENCODER POLARITY REVERSED (PWM=%+.0f but RPM=%+.1f) -> HALTED (PWM=0)! "
          "Send 'dirflipa' (or 'zero -> caldonea=N') to fix direction.\n",
          motorA.pwmCommand, motorA.rpmFilt);
      setMotorOutput(motorA, 0.0);
      return false;
    }
  } else {
    motorA.oppositePolarityTicks = 0;
  }

  motorA.startupRampTimerSec = fmax(0.0, motorA.startupRampTimerSec - dt);

  const double error = motorA.setpointRpm - motorA.rpmFilt;
  const double dMeasurement = (motorA.rpmFilt - motorA.prevRpmFilt) / dt;
  // Unlock lower PWM bound to 0.0 (instead of detectedPwmMin = 50..110) so PID can freely
  // decelerate all the way to 0 PWM whenever wheel speed overshoots Setpoint.
  const double outUpper = (motorA.setpointRpm >= 0.0) ? static_cast<double>(PID_PWM_MAX) : 0.0;
  const double outLower = (motorA.setpointRpm >= 0.0) ? 0.0 : static_cast<double>(PID_PWM_MIN);

  // Non-mutating saturation monitor: only logs a warning if enabled; NEVER alters user Setpoint or Kff
  if (controlMode == MODE_M3_LOAD && desatEnabled &&
      fabs(motorA.pwmCommand) >= DESAT_PWM_THRESHOLD && error * motorA.setpointRpm > 0.0) {
    motorA.satTimeSec += dt;
    if (motorA.satTimeSec >= DESAT_HOLD_S) {
      dualPrintf(
          "# [WARN SATURATION Motor A] PWM=%+.0f (>=%.0f) for %.1fs | RPM=%.1f vs SP=%.1f (err=%+.1f). "
          "Setpoint kept unchanged.\n",
          motorA.pwmCommand, DESAT_PWM_THRESHOLD, DESAT_HOLD_S,
          motorA.rpmFilt, motorA.setpointRpm, error);
      motorA.satTimeSec = 0.0;
    }
  } else {
    motorA.satTimeSec = 0.0;
  }

  const double ffTerm = computeInversePlantFFA(motorA.setpointRpm);
  const double rawEstPwm = ffTerm + motorA.kp * error + motorA.integral;
  computeDynamicPidGainsA(error, rawEstPwm);
  const double pTerm = motorA.effKp * error;
  const double dTerm = -motorA.effKd * dMeasurement;

  double iScale = 1.0;
  if (motorA.startupRampTimerSec > 0.0 &&
      fabs(motorA.rpmFilt) < 0.55 * fabs(motorA.setpointRpm) &&
      (error * motorA.setpointRpm) > 0.0) {
    iScale = 0.35;
  }

  // Pure linear Back-Calculation Anti-Windup on physical bounds [outLower, outUpper] BEFORE deadzone:
  // - Inside [0, 255]: uSatLinear == uUnc -> 0 distortion, smooth proportional+integral load compensation.
  // - At 255 ceiling: uSatLinear - uUnc < 0 -> clamps integral right at the linear boundary so PWM drops
  //   immediately on the very first 50 ms tick when hand load is released.
  const double iCandidate = motorA.integral + (motorA.effKi * iScale * error) * dt;
  const double uUnc = ffTerm + pTerm + iCandidate + dTerm;
  const double uSatLinear = constrain(uUnc, outLower, outUpper);
  const double backCalcFactor = fmin(0.85, PID_BACKCALC_KB * dt);
  motorA.integral =
      constrain(iCandidate + backCalcFactor * (uSatLinear - uUnc),
                -PID_INTEGRAL_LIMIT, PID_INTEGRAL_LIMIT);

  const double rawOutput = ffTerm + pTerm + motorA.integral + dTerm;
  const double withDeadzone = applyDeadzoneA(rawOutput, motorA.setpointRpm);
  const double limited = constrain(withDeadzone, outLower, outUpper);

  if (!isfinite(error) || !isfinite(limited)) {
    resetPidAState();
    setMotorOutput(motorA, 0.0);
    return false;
  }

  motorA.lastFF = ffTerm;
  motorA.lastP = pTerm;
  motorA.lastI = motorA.integral;
  motorA.lastD = dTerm;
  motorA.prevError = error;
  motorA.prevRpmFilt = motorA.rpmFilt;
  setMotorOutput(motorA, limited);

  return true;
}

void resetM3TrackerA() {
  motorA.m3InLoad = false;
  motorA.m3Recovering = false;
  motorA.m3LoadDetectSec = 0.0;
  motorA.m3SettleDetectSec = 0.0;
  motorA.m3LoadStartMs = 0;
  motorA.m3RecoveryStartMs = 0;
  motorA.m3InBandStartMs = 0;
  motorA.m3BaselinePwm = 0.0;
  motorA.m3MinLoadRpm = motorA.setpointRpm;
  motorA.m3PeakLoadPwm = 0.0;
  motorA.m3CycleCount = 0;
}

void updateM3TrackerA(uint32_t nowMs) {
  if (!motorA.activeInTest || motorA.polarityFault || motorA.encoderFault ||
      motorA.encoderFaultHalted || fabs(motorA.setpointRpm) < 1.0) {
    return;
  }
  const double dtSec =
      (lastPidDt > 0.0) ? lastPidDt : (static_cast<double>(sampleTimeMs) / 1000.0);
  const double spSign = (motorA.setpointRpm >= 0.0) ? 1.0 : -1.0;
  const double sp = fabs(motorA.setpointRpm);
  const double rpm = motorA.rpmFilt * spSign;
  const double pwm = motorA.pwmCommand * spSign;
  const double err = sp - rpm;
  const double dropThresh = fmax(3.2, sp * 0.16);
  const double settleBand = fmax(1.2, sp * 0.07);

  if (!motorA.m3InLoad) {
    if (fabs(err) <= settleBand) {
      motorA.m3BaselinePwm =
          (motorA.m3BaselinePwm <= 0.0) ? pwm : (0.92 * motorA.m3BaselinePwm + 0.08 * pwm);
    }
    const bool rpmDrop = (err >= dropThresh);
    const bool pwmBoost = (motorA.m3BaselinePwm > 0.0) &&
                          ((pwm - motorA.m3BaselinePwm) >= 16.0);
    if (rpmDrop && pwmBoost) {
      motorA.m3LoadDetectSec += dtSec;
      if (motorA.m3LoadDetectSec >= 0.25) {
        motorA.m3InLoad = true;
        motorA.m3Recovering = false;
        motorA.m3LoadStartMs = nowMs;
        motorA.m3RecoveryStartMs = nowMs;
        motorA.m3MinLoadRpm = rpm;
        motorA.m3PeakLoadPwm = pwm;
        motorA.m3SettleDetectSec = 0.0;
        motorA.m3InBandStartMs = 0;
        dualPrintf(
            "# [M3 LOAD DETECTED Motor A] RPM dropped %.1f -> %.1f | PWM boosting %.0f -> %.0f...\n",
            sp, rpm, motorA.m3BaselinePwm, pwm);
      }
    } else {
      motorA.m3LoadDetectSec = 0.0;
    }
    return;
  }

  if (rpm < motorA.m3MinLoadRpm) {
    motorA.m3MinLoadRpm = rpm;
    motorA.m3RecoveryStartMs = nowMs;
  }
  if (pwm > motorA.m3PeakLoadPwm) {
    motorA.m3PeakLoadPwm = pwm;
  }

  if (fabs(err) <= settleBand) {
    if (motorA.m3SettleDetectSec <= 0.0) {
      motorA.m3InBandStartMs = nowMs;
    }
    motorA.m3SettleDetectSec += dtSec;
    if (motorA.m3SettleDetectSec >= 0.15) {
      motorA.m3CycleCount++;
      const uint32_t recEndMs = (motorA.m3InBandStartMs != 0) ? motorA.m3InBandStartMs : nowMs;
      const double recSec =
          (recEndMs >= motorA.m3RecoveryStartMs)
              ? (recEndMs - motorA.m3RecoveryStartMs) / 1000.0
              : 0.0;
      const double maxDrop = sp - motorA.m3MinLoadRpm;
      const double pwmBoost = motorA.m3PeakLoadPwm - motorA.m3BaselinePwm;
      const bool passRec = (recSec <= BENCH_MAX_RECOVERY_S);

      dualPrintf(
          "# [M3 RECOVERY Motor A | Cycle #%d] MaxDrop=-%.1f RPM (min %.1f) | "
          "PeakPWM=%.0f/255 (%4.1f%%, boost %+.0f) | Recovery=%.2f s (Target %.1f-%.1f s) [%s]\n",
          motorA.m3CycleCount, maxDrop, motorA.m3MinLoadRpm,
          motorA.m3PeakLoadPwm, (motorA.m3PeakLoadPwm / 255.0) * 100.0, pwmBoost,
          recSec, BENCH_MIN_RECOVERY_S, BENCH_MAX_RECOVERY_S,
          passRec ? "PASS" : "CHECK");

      motorA.m3InLoad = false;
      motorA.m3Recovering = false;
      motorA.m3LoadDetectSec = 0.0;
      motorA.m3SettleDetectSec = 0.0;
    }
  } else {
    motorA.m3SettleDetectSec = 0.0;
  }
}

void applyPctToMotorA(double pct) {
  pct = constrain(pct, -100.0, 100.0);
  const double p = static_cast<double>(lround((pct / 100.0) * 255.0));
  motorA.openLoopPwm = p;
  resetPidAState();
  if (controlMode != MODE_DIAG) {
    controlMode = MODE_OPEN_LOOP;
  }
  setMotorOutput(motorA, motorA.activeInTest ? p : 0.0);
}

void applySetpointToMotorA(double newSp) {
  const double maxAllowedSp = fmax(20.0, motorA.maxRpm * 1.25);
  newSp = constrain(newSp, -maxAllowedSp, maxAllowedSp);
  if (fabs(newSp) < 0.5 || fabs(newSp - motorA.setpointRpm) >= 1.0 ||
      (newSp * motorA.setpointRpm) < 0.0) {
    resetPidAState();
  }
  motorA.setpointRpm = newSp;
  motorA.userManualSetpoint = (fabs(newSp) >= 0.5);
  if (fabs(newSp) >= 0.5 && fabs(motorA.rpmFilt) < 0.4 * fabs(newSp)) {
    motorA.startupRampTimerSec = 0.65;
  }
  resetM3TrackerA();
}

void updateMaxRpmA(double newMaxRpm) {
  if (newMaxRpm <= 1.0) {
    return;
  }
  motorA.maxRpm = newMaxRpm;
  motorA.detectedRpmMax = newMaxRpm;
  motorA.recommendedSpRpm = TARGET_HEADROOM_RATIO * newMaxRpm;
  motorA.setpointRpm = motorA.recommendedSpRpm;
  motorA.userManualSetpoint = false;
  motorA.plantValid = false;
  motorA.kff = static_cast<double>(MOTOR_RUN_PWM) / motorA.recommendedSpRpm;
  resetPidAState();
  resetM3TrackerA();
  saveConfigToNvs();
  dualPrintf(
      "# [OK Motor A] RPM_max=%.1f -> 65%% Setpoint=%.1f RPM, Kff=%.3f (saved to NVS)\n",
      motorA.maxRpm, motorA.recommendedSpRpm, motorA.kff);
}
