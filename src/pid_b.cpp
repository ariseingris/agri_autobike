#include "pid_b.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

MotorChannel motorB;

void initPidBDefaults() {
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
  motorB.noPulseTimeSec = 0.0;
  motorB.encoderFault = false;
  motorB.encoderFaultHalted = false;
  motorB.polarityFault = false;
  motorB.startupRampTimerSec = 0.0;
  motorB.detectedPwmMin = MOTOR_B_STICTION_PWM;
  motorB.detectedRpmMax = MOTOR_B_MAX_RPM;
  motorB.m3BaselinePwm = 0.0;
}

void resetPidBState() {
  motorB.integral = 0.0;
  motorB.prevError = 0.0;
  motorB.prevRpmFilt = motorB.rpmFilt;
  motorB.lastFF = 0.0;
  motorB.lastP = 0.0;
  motorB.lastI = 0.0;
  motorB.lastD = 0.0;
  motorB.oppositePolarityTicks = 0;
  motorB.satTimeSec = 0.0;
  motorB.noPulseTimeSec = 0.0;
  motorB.encoderFault = false;
  motorB.encoderFaultHalted = false;
  motorB.polarityFault = false;
  motorB.startupRampTimerSec = 0.0;
}

double applyDeadzoneB(double rawPwm, double targetRpm) {
  if (fabs(targetRpm) < 0.5 || fabs(rawPwm) < 1.0) {
    return (fabs(targetRpm) < 0.5 && fabs(rawPwm) < static_cast<double>(motorB.deadzonePwm))
               ? 0.0
               : rawPwm;
  }
  const double dir = (targetRpm >= 0.0) ? 1.0 : -1.0;
  const double signedErr = (targetRpm - motorB.rpmFilt) * dir;
  // Only apply breakaway stiction floor when starting from rest (|RPM| < 1.0) and accelerating.
  if (fabs(motorB.rpmFilt) < 1.0) {
    const int breakaway =
        (motorB.detectedPwmMin > motorB.deadzonePwm)
            ? motorB.detectedPwmMin
            : motorB.deadzonePwm;
    if (breakaway > 0 && signedErr > 0.0 && (rawPwm * dir) > 0.0 &&
        fabs(rawPwm) < static_cast<double>(breakaway)) {
      return dir * static_cast<double>(breakaway);
    }
    return rawPwm;
  }
  // Smooth Coulomb running floor fades linearly to 0 as error -> 0 so PWM never chatters at low speed.
  if (signedErr <= 0.0 || motorB.deadzonePwm <= 0) {
    return rawPwm;
  }
  const double smoothFloor =
      static_cast<double>(motorB.deadzonePwm) * constrain(signedErr / 1.5, 0.0, 1.0);
  if ((rawPwm * dir) > 0.0 && fabs(rawPwm) < smoothFloor) {
    return dir * smoothFloor;
  }
  return rawPwm;
}

double updateKalmanFilterB(double rawRpm, double dt) {
  if (!isfinite(rawRpm)) {
    return 0.0;
  }
  if (!motorB.kfInitialized || motorB.kfCovP <= 0.0 || !isfinite(motorB.kfRpm) ||
      !isfinite(motorB.kfCovP)) {
    motorB.kfRpm = rawRpm;
    motorB.kfCovP = 1.0;
    motorB.kfInitialized = true;
    return rawRpm;
  }

  const double dtRatio = constrain(dt / 0.050, 0.25, 3.0);
  const double innovation = rawRpm - motorB.kfRpm;
  double qEff = fmax(0.001, kalmanQ) * dtRatio;
  if (fabs(innovation) > 3.2) {
    qEff += 0.22 * (fabs(innovation) - 3.2) * (fabs(innovation) - 3.2);
  }

  const double pPred = motorB.kfCovP + qEff;
  const double rMeas = fmax(0.01, kalmanR);
  const double kalmanGain = pPred / (pPred + rMeas);

  motorB.kfRpm = motorB.kfRpm + kalmanGain * innovation;
  motorB.kfCovP = (1.0 - kalmanGain) * pPred;
  return motorB.kfRpm;
}

void sampleRpmB(const EncoderSnapshot &snap, double dt) {
  const long signedDelta = snap.count - motorB.lastEncoderCount;
  const unsigned long dRaw = snap.rawEdges - motorB.lastRawEdges;
  motorB.lastEncoderCount = snap.count;
  motorB.lastRawEdges = snap.rawEdges;
  motorB.deltaRawEdges = dRaw;

  const long effectiveDelta = signedDelta;
  motorB.encoderDelta = effectiveDelta;

  if (!isfinite(dt) || dt <= 0.0 || motorB.countsPerRev <= 0.0) {
    motorB.rpm = 0.0;
    motorB.rpmFilt = 0.0;
    motorB.rawPulseHz = 0.0;
    motorB.loadPulseHzFilt = 0.0;
    motorB.rpmValid = false;
    return;
  }

  const unsigned long absDelta = static_cast<unsigned long>(labs(effectiveDelta));

  // Deterministic 4x hardware PCNT sampling over exact control loop interval dt
  // (eliminates the +/-15% edgeDt boundary jump spikes of the old 2x software ISR)
  const double instPulseHz = static_cast<double>(absDelta) / dt;
  motorB.rawPulseHz = instPulseHz;
  motorB.loadPulseHzFilt = (1.0 - lpfAlpha) * motorB.loadPulseHzFilt + lpfAlpha * instPulseHz;
  if (absDelta == 0 && motorB.loadPulseHzFilt < 0.8) {
    motorB.loadPulseHzFilt = 0.0;
  }
  motorB.hasEncoderFeedback = (absDelta > 0);

  // Real measurement only (0% fake code): compute physical RPM directly from 4x PCNT quadrature counts
  motorB.rpm = (static_cast<double>(effectiveDelta) * motorB.encoderDirectionSign * 60.0) /
               (motorB.countsPerRev * dt);
  if (isfinite(motorB.rpm)) {
    // Single-stage low-latency filter ONLY (never cascade Kalman + EMA in series)
    if (kalmanEnabled) {
      motorB.rpmFilt = updateKalmanFilterB(motorB.rpm, dt);
    } else {
      motorB.rpmFilt = (1.0 - lpfAlpha) * motorB.rpmFilt + lpfAlpha * motorB.rpm;
      motorB.kfRpm = motorB.rpmFilt;
    }
    if (effectiveDelta == 0 && fabs(motorB.rpmFilt) < 0.20) {
      motorB.rpmFilt = 0.0;
      motorB.kfRpm = 0.0;
    }
    motorB.rpmValid = true;
  } else {
    motorB.rpm = 0.0;
    motorB.rpmFilt = 0.0;
    motorB.kfRpm = 0.0;
    motorB.rpmValid = false;
  }

  // Truthful stall / missing-pulse detection when driven above stiction threshold
  const double faultPwmThresh =
      fmax(static_cast<double>(ENCODER_FAULT_MIN_PWM),
           static_cast<double>(motorB.detectedPwmMin + 25));
  if (absDelta > 0) {
    if (motorB.encoderFault || motorB.encoderFaultHalted) {
      dualPrintf("# [OK Motor B] Encoder pulse stream recovered (d_enc=%+ld, RPM=%.1f).\n",
                 effectiveDelta, motorB.rpmFilt);
    }
    motorB.noPulseTimeSec = 0.0;
    motorB.encoderFault = false;
    motorB.encoderFaultHalted = false;
  } else if (fabs(motorB.pwmCommand) >= faultPwmThresh && controlMode != MODE_STOP &&
             controlMode != MODE_CALIBRATE) {
    motorB.noPulseTimeSec += dt;
    if (!motorB.encoderFault && motorB.noPulseTimeSec >= ENCODER_FAULT_WARN_SEC) {
      motorB.encoderFault = true;
      dualPrintf(
          "# [FAULT Motor B] NO ENCODER PULSE / MOTOR STALL! (PWM=%+.0f for %.1fs but d_enc=0, rawEdg=%lu). "
          "Check Hall VCC/GND wiring, 12V power, or blocked wheel!\n",
          motorB.pwmCommand, motorB.noPulseTimeSec, dRaw);
    }
    if (!motorB.encoderFaultHalted && isClosedLoopPidMode(controlMode) &&
        motorB.noPulseTimeSec >= ENCODER_FAULT_HALT_SEC) {
      motorB.encoderFaultHalted = true;
      dualPrintf(
          "# [SAFE HALT Motor B] Continuous 0 encoder pulses for %.1fs in PID mode -> PWM=0! "
          "Fix encoder/stall then send 'm3' or 'stop'.\n",
          motorB.noPulseTimeSec);
    }
  } else if (fabs(motorB.pwmCommand) < 20.0) {
    motorB.noPulseTimeSec = 0.0;
    if (controlMode == MODE_STOP) {
      motorB.encoderFault = false;
      motorB.encoderFaultHalted = false;
    }
  }
}

double achievableRpmB(double pwm) {
  if (motorB.plantValid && motorB.plantKdc > 0.0) {
    return fmax(0.0, motorB.plantRpmRef +
                         motorB.plantKdc * (pwm - static_cast<double>(MOTOR_RUN_PWM)));
  }
  return motorB.maxRpm * pwm / 255.0;
}

double computeInversePlantFFB(double targetRpm) {
  if (fabs(targetRpm) < 0.3) {
    return 0.0;
  }
  if (!dynamicPidEnabled) {
    return motorB.kff * targetRpm;
  }
  if (motorB.plantValid && motorB.plantKdc > 0.0) {
    const double mag = static_cast<double>(MOTOR_RUN_PWM) +
                       (fabs(targetRpm) - motorB.plantRpmRef) / motorB.plantKdc;
    const double clamped = constrain(mag, 0.0, static_cast<double>(PID_PWM_MAX));
    return (targetRpm >= 0.0) ? clamped : -clamped;
  }
  // Affine Coulomb stiction feedforward when G(s) is not yet identified
  const double spRef = fmax(5.0, fabs(motorB.recommendedSpRpm));
  const double uNom = motorB.kff * spRef;
  const double u0 = constrain(static_cast<double>(motorB.deadzonePwm), 0.0, 0.5 * uNom);
  const double mag = u0 + ((uNom - u0) / spRef) * fabs(targetRpm);
  const double clamped = constrain(mag, 0.0, static_cast<double>(PID_PWM_MAX));
  return (targetRpm >= 0.0) ? clamped : -clamped;
}

void computeDynamicPidGainsB(double error, double rawEstPwm) {
  (void)rawEstPwm;
  motorB.effKp = motorB.kp;
  motorB.effKi = motorB.ki;
  motorB.effKd = motorB.kd;
  if (!dynamicPidEnabled) {
    return;
  }
  const double absErr = fabs(error);
  const double kpScale = 0.85 + 0.35 * constrain((absErr - 0.8) / 4.0, 0.0, 1.0);
  motorB.effKp = kpScale * motorB.kp;
  const double kdScale = constrain((absErr - 0.8) / 1.5, 0.0, 1.0);
  motorB.effKd = kdScale * motorB.kd;
}

void applySimcTuningB() {
  if (!motorB.plantValid || motorB.plantKdc <= 0.0) {
    return;
  }
  const double tau = motorB.plantTauSec;
  const double L = motorB.plantDeadTimeSec;
  const double lambda = fmax(IMC_LAMBDA_MIN_S, simcLambdaRatio * tau);
  const double kpRaw = tau / (motorB.plantKdc * (lambda + L));
  const double kp0 = fmin(kpRaw, SIMC_KP_MAX);
  const double ti = fmin(tau, 4.0 * (lambda + L));
  const double ki0 = kp0 / ti;
  const double kd0 = fmin(SIMC_KD_MAX, kp0 * tau * L / (tau + L + lambda));
  motorB.kp = kp0;
  motorB.ki = ki0;
  motorB.kd = kd0;
  if (motorB.plantRpmRef > 0.5) {
    motorB.kff = static_cast<double>(MOTOR_RUN_PWM) / motorB.plantRpmRef;
  }
  motorB.integral = 0.0;
  dualPrintf("# [SIMC B] lambda=%.3fs (ratio %.2f) -> Kp=%.3f%s Ki=%.3f Kd=%.3f Kff=%.3f\n",
             lambda, simcLambdaRatio, kp0, (kpRaw > SIMC_KP_MAX) ? "(capped)" : "",
             ki0, kd0, motorB.kff);
}

bool runPidB(double dt) {
  if (!motorB.activeInTest) {
    resetPidBState();
    setMotorOutput(motorB, 0.0);
    return true;
  }
  if (!isfinite(motorB.rpm) || !isfinite(motorB.rpmFilt) || !isfinite(motorB.setpointRpm) ||
      !isfinite(motorB.pwmCommand) || !isfinite(motorB.integral) || !isfinite(motorB.prevError) ||
      !isfinite(dt) || dt <= 0.0 || motorB.countsPerRev <= 0.0) {
    resetPidBState();
    setMotorOutput(motorB, 0.0);
    return false;
  }

  if (fabs(motorB.setpointRpm) < 0.3) {
    resetPidBState();
    setMotorOutput(motorB, 0.0);
    return true;
  }

  if (motorB.polarityFault) {
    motorB.integral = 0.0;
    motorB.lastFF = 0.0;
    motorB.lastP = 0.0;
    motorB.lastI = 0.0;
    motorB.lastD = 0.0;
    motorB.prevRpmFilt = motorB.rpmFilt;
    setMotorOutput(motorB, 0.0);
    return false;
  }
  if (motorB.encoderFaultHalted) {
    motorB.integral = 0.0;
    motorB.lastFF = 0.0;
    motorB.lastP = 0.0;
    motorB.lastI = 0.0;
    motorB.lastD = 0.0;
    motorB.prevRpmFilt = motorB.rpmFilt;
    setMotorOutput(motorB, 0.0);
    return false;
  }

  if ((motorB.pwmCommand >= 90.0 && motorB.rpmFilt < -5.0) ||
      (motorB.pwmCommand <= -90.0 && motorB.rpmFilt > 5.0)) {
    motorB.oppositePolarityTicks++;
    if (motorB.oppositePolarityTicks >= 6) {
      motorB.polarityFault = true;
      motorB.integral = 0.0;
      motorB.lastFF = 0.0;
      motorB.lastP = 0.0;
      motorB.lastI = 0.0;
      motorB.lastD = 0.0;
      dualPrintf(
          "# [FAULT Motor B] ENCODER POLARITY REVERSED (PWM=%+.0f but RPM=%+.1f) -> HALTED (PWM=0)! "
          "Send 'dirflipb' (or 'zero -> caldoneb=N') to fix direction.\n",
          motorB.pwmCommand, motorB.rpmFilt);
      setMotorOutput(motorB, 0.0);
      return false;
    }
  } else {
    motorB.oppositePolarityTicks = 0;
  }

  motorB.startupRampTimerSec = fmax(0.0, motorB.startupRampTimerSec - dt);

  const double error = motorB.setpointRpm - motorB.rpmFilt;
  const double dMeasurement = (motorB.rpmFilt - motorB.prevRpmFilt) / dt;
  // Unlock lower PWM bound to 0.0 (instead of detectedPwmMin = 50..110) so PID can freely
  // decelerate all the way to 0 PWM whenever wheel speed overshoots Setpoint.
  const double outUpper = (motorB.setpointRpm >= 0.0) ? static_cast<double>(PID_PWM_MAX) : 0.0;
  const double outLower = (motorB.setpointRpm >= 0.0) ? 0.0 : static_cast<double>(PID_PWM_MIN);

  // Non-mutating saturation monitor: only logs a warning if enabled; NEVER alters user Setpoint or Kff
  if (controlMode == MODE_M3_LOAD && desatEnabled &&
      fabs(motorB.pwmCommand) >= DESAT_PWM_THRESHOLD && error * motorB.setpointRpm > 0.0) {
    motorB.satTimeSec += dt;
    if (motorB.satTimeSec >= DESAT_HOLD_S) {
      dualPrintf(
          "# [WARN SATURATION Motor B] PWM=%+.0f (>=%.0f) for %.1fs | RPM=%.1f vs SP=%.1f (err=%+.1f). "
          "Setpoint kept unchanged.\n",
          motorB.pwmCommand, DESAT_PWM_THRESHOLD, DESAT_HOLD_S,
          motorB.rpmFilt, motorB.setpointRpm, error);
      motorB.satTimeSec = 0.0;
    }
  } else {
    motorB.satTimeSec = 0.0;
  }

  const double ffTerm = computeInversePlantFFB(motorB.setpointRpm);
  const double rawEstPwm = ffTerm + motorB.kp * error + motorB.integral;
  computeDynamicPidGainsB(error, rawEstPwm);
  const double pTerm = motorB.effKp * error;
  const double dTerm = -motorB.effKd * dMeasurement;

  double iScale = 1.0;
  if (motorB.startupRampTimerSec > 0.0 &&
      fabs(motorB.rpmFilt) < 0.55 * fabs(motorB.setpointRpm) &&
      (error * motorB.setpointRpm) > 0.0) {
    iScale = 0.35;
  }

  // Pure linear Back-Calculation Anti-Windup on physical bounds [outLower, outUpper] BEFORE deadzone
  const double iCandidate = motorB.integral + (motorB.effKi * iScale * error) * dt;
  const double uUnc = ffTerm + pTerm + iCandidate + dTerm;
  const double uSatLinear = constrain(uUnc, outLower, outUpper);
  const double backCalcFactor = fmin(0.85, PID_BACKCALC_KB * dt);
  motorB.integral =
      constrain(iCandidate + backCalcFactor * (uSatLinear - uUnc),
                -PID_INTEGRAL_LIMIT, PID_INTEGRAL_LIMIT);

  const double rawOutput = ffTerm + pTerm + motorB.integral + dTerm;
  const double withDeadzone = applyDeadzoneB(rawOutput, motorB.setpointRpm);
  const double limited = constrain(withDeadzone, outLower, outUpper);

  if (!isfinite(error) || !isfinite(limited)) {
    resetPidBState();
    setMotorOutput(motorB, 0.0);
    return false;
  }

  motorB.lastFF = ffTerm;
  motorB.lastP = pTerm;
  motorB.lastI = motorB.integral;
  motorB.lastD = dTerm;
  motorB.prevError = error;
  motorB.prevRpmFilt = motorB.rpmFilt;
  setMotorOutput(motorB, limited);

  return true;
}

void resetM3TrackerB() {
  motorB.m3InLoad = false;
  motorB.m3Recovering = false;
  motorB.m3LoadDetectSec = 0.0;
  motorB.m3SettleDetectSec = 0.0;
  motorB.m3LoadStartMs = 0;
  motorB.m3RecoveryStartMs = 0;
  motorB.m3InBandStartMs = 0;
  motorB.m3BaselinePwm = 0.0;
  motorB.m3MinLoadRpm = motorB.setpointRpm;
  motorB.m3PeakLoadPwm = 0.0;
  motorB.m3CycleCount = 0;
}

void updateM3TrackerB(uint32_t nowMs) {
  if (!motorB.activeInTest || motorB.polarityFault || motorB.encoderFault ||
      motorB.encoderFaultHalted || fabs(motorB.setpointRpm) < 1.0) {
    return;
  }
  const double dtSec =
      (lastPidDt > 0.0) ? lastPidDt : (static_cast<double>(sampleTimeMs) / 1000.0);
  const double spSign = (motorB.setpointRpm >= 0.0) ? 1.0 : -1.0;
  const double sp = fabs(motorB.setpointRpm);
  const double rpm = motorB.rpmFilt * spSign;
  const double pwm = motorB.pwmCommand * spSign;
  const double err = sp - rpm;
  const double dropThresh = fmax(3.2, sp * 0.16);
  const double settleBand = fmax(1.2, sp * 0.07);

  if (!motorB.m3InLoad) {
    if (fabs(err) <= settleBand) {
      motorB.m3BaselinePwm =
          (motorB.m3BaselinePwm <= 0.0) ? pwm : (0.92 * motorB.m3BaselinePwm + 0.08 * pwm);
    }
    const bool rpmDrop = (err >= dropThresh);
    const bool pwmBoost = (motorB.m3BaselinePwm > 0.0) &&
                          ((pwm - motorB.m3BaselinePwm) >= 16.0);
    if (rpmDrop && pwmBoost) {
      motorB.m3LoadDetectSec += dtSec;
      if (motorB.m3LoadDetectSec >= 0.25) {
        motorB.m3InLoad = true;
        motorB.m3Recovering = false;
        motorB.m3LoadStartMs = nowMs;
        motorB.m3RecoveryStartMs = nowMs;
        motorB.m3MinLoadRpm = rpm;
        motorB.m3PeakLoadPwm = pwm;
        motorB.m3SettleDetectSec = 0.0;
        motorB.m3InBandStartMs = 0;
        dualPrintf(
            "# [M3 LOAD DETECTED Motor B] RPM dropped %.1f -> %.1f | PWM boosting %.0f -> %.0f...\n",
            sp, rpm, motorB.m3BaselinePwm, pwm);
      }
    } else {
      motorB.m3LoadDetectSec = 0.0;
    }
    return;
  }

  if (rpm < motorB.m3MinLoadRpm) {
    motorB.m3MinLoadRpm = rpm;
    motorB.m3RecoveryStartMs = nowMs;
  }
  if (pwm > motorB.m3PeakLoadPwm) {
    motorB.m3PeakLoadPwm = pwm;
  }

  if (fabs(err) <= settleBand) {
    if (motorB.m3SettleDetectSec <= 0.0) {
      motorB.m3InBandStartMs = nowMs;
    }
    motorB.m3SettleDetectSec += dtSec;
    if (motorB.m3SettleDetectSec >= 0.15) {
      motorB.m3CycleCount++;
      const uint32_t recEndMs = (motorB.m3InBandStartMs != 0) ? motorB.m3InBandStartMs : nowMs;
      const double recSec =
          (recEndMs >= motorB.m3RecoveryStartMs)
              ? (recEndMs - motorB.m3RecoveryStartMs) / 1000.0
              : 0.0;
      const double maxDrop = sp - motorB.m3MinLoadRpm;
      const double pwmBoost = motorB.m3PeakLoadPwm - motorB.m3BaselinePwm;
      const bool passRec = (recSec <= BENCH_MAX_RECOVERY_S);

      dualPrintf(
          "# [M3 RECOVERY Motor B | Cycle #%d] MaxDrop=-%.1f RPM (min %.1f) | "
          "PeakPWM=%.0f/255 (%4.1f%%, boost %+.0f) | Recovery=%.2f s (Target %.1f-%.1f s) [%s]\n",
          motorB.m3CycleCount, maxDrop, motorB.m3MinLoadRpm,
          motorB.m3PeakLoadPwm, (motorB.m3PeakLoadPwm / 255.0) * 100.0, pwmBoost,
          recSec, BENCH_MIN_RECOVERY_S, BENCH_MAX_RECOVERY_S,
          passRec ? "PASS" : "CHECK");

      motorB.m3InLoad = false;
      motorB.m3Recovering = false;
      motorB.m3LoadDetectSec = 0.0;
      motorB.m3SettleDetectSec = 0.0;
    }
  } else {
    motorB.m3SettleDetectSec = 0.0;
  }
}

void applyPctToMotorB(double pct) {
  pct = constrain(pct, -100.0, 100.0);
  const double p = static_cast<double>(lround((pct / 100.0) * 255.0));
  motorB.openLoopPwm = p;
  resetPidBState();
  if (controlMode != MODE_DIAG) {
    controlMode = MODE_OPEN_LOOP;
  }
  setMotorOutput(motorB, motorB.activeInTest ? p : 0.0);
}

void applySetpointToMotorB(double newSp) {
  const double maxAllowedSp = fmax(20.0, motorB.maxRpm * 1.25);
  newSp = constrain(newSp, -maxAllowedSp, maxAllowedSp);
  if (fabs(newSp) < 0.5 || fabs(newSp - motorB.setpointRpm) >= 1.0 ||
      (newSp * motorB.setpointRpm) < 0.0) {
    resetPidBState();
  }
  motorB.setpointRpm = newSp;
  motorB.userManualSetpoint = (fabs(newSp) >= 0.5);
  if (fabs(newSp) >= 0.5 && fabs(motorB.rpmFilt) < 0.4 * fabs(newSp)) {
    motorB.startupRampTimerSec = 0.65;
  }
  resetM3TrackerB();
}

void updateMaxRpmB(double newMaxRpm) {
  if (newMaxRpm <= 1.0) {
    return;
  }
  motorB.maxRpm = newMaxRpm;
  motorB.detectedRpmMax = newMaxRpm;
  motorB.recommendedSpRpm = TARGET_HEADROOM_RATIO * newMaxRpm;
  motorB.setpointRpm = motorB.recommendedSpRpm;
  motorB.userManualSetpoint = false;
  motorB.plantValid = false;
  motorB.kff = static_cast<double>(MOTOR_RUN_PWM) / motorB.recommendedSpRpm;
  resetPidBState();
  resetM3TrackerB();
  saveConfigToNvs();
  dualPrintf(
      "# [OK Motor B] RPM_max=%.1f -> 65%% Setpoint=%.1f RPM, Kff=%.3f (saved to NVS)\n",
      motorB.maxRpm, motorB.recommendedSpRpm, motorB.kff);
}
