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
  motorA.motorPwmSign = (MOTOR_A_PWM_SIGN >= 0) ? 1 : -1;
  motorA.openLoopPwm = kInitialOpenLoopPwm;

  motorA.setpointRpm = PID_SETPOINT_RPM_A;
  motorA.maxRpm = MOTOR_A_MAX_RPM;
  motorA.pwmMin = MOTOR_A_PWM_MIN;
  motorA.kp = PID_KP_DEFAULT;
  motorA.ki = PID_KI_DEFAULT;
  motorA.kd = PID_KD_DEFAULT;
  motorA.kff = PID_KFF_A;
  resetPidA();
}

void resetPidA() {
  motorA.rampedSetpointRpm = 0.0;
  motorA.syncOffsetRpm = 0.0;
  motorA.integral = 0.0;
  motorA.prevRpmFilt = motorA.rpmFilt;
  motorA.pidFfTerm = 0.0;
  motorA.pidPTerm = 0.0;
  motorA.pidITerm = 0.0;
  motorA.pidDTerm = 0.0;
  motorA.pidBoost = 0.0;
}

void sampleRpmA(const EncoderSnapshot &snap, double dt) {
  const long signedDelta = snap.count - motorA.lastEncoderCount;
  motorA.deltaEdgesA = snap.edgesA - motorA.lastEdgesA;
  motorA.deltaEdgesB = snap.edgesB - motorA.lastEdgesB;
  motorA.lastEncoderCount = snap.count;
  motorA.lastEdgesA = snap.edgesA;
  motorA.lastEdgesB = snap.edgesB;
  motorA.encoderDelta = signedDelta;

  if (!isfinite(dt) || dt <= 0.0 || motorA.countsPerRev <= 0.0) {
    motorA.rpm = 0.0;
    motorA.rpmFilt = 0.0;
    motorA.rawPulseHz = 0.0;
    motorA.loadPulseHzFilt = 0.0;
    return;
  }

  const unsigned long absDelta = static_cast<unsigned long>(labs(signedDelta));
  const double instHz = static_cast<double>(absDelta) / dt;
  motorA.rawPulseHz = instHz;
  motorA.loadPulseHzFilt = (1.0 - lpfAlpha) * motorA.loadPulseHzFilt + lpfAlpha * instHz;
  if (absDelta == 0 && motorA.loadPulseHzFilt < 0.8) {
    motorA.loadPulseHzFilt = 0.0;
  }

  motorA.rpm = (static_cast<double>(signedDelta) * motorA.encoderDirectionSign * 60.0) /
               (motorA.countsPerRev * dt);
  if (isfinite(motorA.rpm)) {
    motorA.rpmFilt = (1.0 - lpfAlpha) * motorA.rpmFilt + lpfAlpha * motorA.rpm;
    if (signedDelta == 0 && fabs(motorA.rpmFilt) < 0.20) {
      motorA.rpmFilt = 0.0;
    }
  } else {
    motorA.rpm = 0.0;
    motorA.rpmFilt = 0.0;
  }
}

void runPidA(double dt) {
  if (!motorA.activeInTest || fabs(motorA.setpointRpm) < 0.5) {
    resetPidA();
    setMotorOutput(motorA, 0.0);
    return;
  }
  if (!isfinite(dt) || dt <= 0.0) {
    return;
  }

  // Soft-start ramp toward target setpoint (0 -> 115 RPM in 0.5 s)
  const double maxStep = PID_RAMP_RATE_RPM_PER_SEC * dt;
  const double spDiff = motorA.setpointRpm - motorA.rampedSetpointRpm;
  if (fabs(spDiff) <= maxStep) {
    motorA.rampedSetpointRpm = motorA.setpointRpm;
  } else {
    motorA.rampedSetpointRpm += (spDiff > 0.0) ? maxStep : -maxStep;
  }

  const double sp = constrain(motorA.rampedSetpointRpm + motorA.syncOffsetRpm,
                              -motorA.maxRpm, motorA.maxRpm);
  const double err = sp - motorA.rpmFilt;
  const double ffTerm = motorA.kff * sp;
  const double pTerm = motorA.kp * err;
  const double dTerm =
      (motorA.kd > 0.0) ? (-motorA.kd * (motorA.rpmFilt - motorA.prevRpmFilt) / dt) : 0.0;
  motorA.prevRpmFilt = motorA.rpmFilt;

  // Limit integral windup while wheels are stopped (e.g., before 12V power switch is ON)
  const double activeILimit =
      (fabs(motorA.rpmFilt) < 2.0) ? PID_STALL_INTEGRAL_LIMIT : PID_INTEGRAL_LIMIT;
  double iTerm = motorA.integral + motorA.ki * err * dt;
  iTerm = constrain(iTerm, -activeILimit, activeILimit);

  const double uUnsat = ffTerm + pTerm + iTerm + dTerm;
  double uSat = constrain(uUnsat, static_cast<double>(PID_PWM_MIN),
                          static_cast<double>(PID_PWM_MAX));

  // Back-Calculation Anti-Windup on physical PWM bounds [-255, 255]
  const double satErr = uSat - uUnsat;
  if (fabs(satErr) > 1e-6 && motorA.ki > 0.0) {
    const double kbDt = fmin(0.85, PID_ANTI_WINDUP_KB * dt);
    iTerm = constrain(iTerm + kbDt * satErr, -activeILimit, activeILimit);
    uSat = constrain(ffTerm + pTerm + iTerm + dTerm,
                     static_cast<double>(PID_PWM_MIN),
                     static_cast<double>(PID_PWM_MAX));
  }

  // Smooth coasting on overshoot instead of reverse-plugging H-bridge
  if (sp > 0.0 && uSat < 0.0) {
    uSat = 0.0;
  } else if (sp < 0.0 && uSat > 0.0) {
    uSat = 0.0;
  }

  motorA.integral = iTerm;
  motorA.pidFfTerm = ffTerm;
  motorA.pidPTerm = pTerm;
  motorA.pidITerm = iTerm;
  motorA.pidDTerm = dTerm;
  motorA.pidBoost = pTerm + iTerm + dTerm;

  setMotorOutput(motorA, uSat);
}
