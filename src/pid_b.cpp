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
  motorB.motorPwmSign = (MOTOR_B_PWM_SIGN >= 0) ? 1 : -1;
  motorB.openLoopPwm = kInitialOpenLoopPwm;

  motorB.setpointRpm = PID_SETPOINT_RPM_B;
  motorB.maxRpm = MOTOR_B_MAX_RPM;
  motorB.pwmMin = MOTOR_B_PWM_MIN;
  motorB.kp = PID_KP_DEFAULT;
  motorB.ki = PID_KI_DEFAULT;
  motorB.kd = PID_KD_DEFAULT;
  motorB.kff = PID_KFF_B;
  resetPidB();
}

void resetPidB() {
  motorB.rampedSetpointRpm = 0.0;
  motorB.syncOffsetRpm = 0.0;
  motorB.integral = 0.0;
  motorB.prevRpmFilt = motorB.rpmFilt;
  motorB.pidFfTerm = 0.0;
  motorB.pidPTerm = 0.0;
  motorB.pidITerm = 0.0;
  motorB.pidDTerm = 0.0;
  motorB.pidBoost = 0.0;
}

void sampleRpmB(const EncoderSnapshot &snap, double dt) {
  const long signedDelta = snap.count - motorB.lastEncoderCount;
  motorB.deltaEdgesA = snap.edgesA - motorB.lastEdgesA;
  motorB.deltaEdgesB = snap.edgesB - motorB.lastEdgesB;
  motorB.lastEncoderCount = snap.count;
  motorB.lastEdgesA = snap.edgesA;
  motorB.lastEdgesB = snap.edgesB;
  motorB.encoderDelta = signedDelta;

  if (!isfinite(dt) || dt <= 0.0 || motorB.countsPerRev <= 0.0) {
    motorB.rpm = 0.0;
    motorB.rpmFilt = 0.0;
    motorB.rawPulseHz = 0.0;
    motorB.loadPulseHzFilt = 0.0;
    return;
  }

  const unsigned long absDelta = static_cast<unsigned long>(labs(signedDelta));
  const double instHz = static_cast<double>(absDelta) / dt;
  motorB.rawPulseHz = instHz;
  motorB.loadPulseHzFilt = (1.0 - lpfAlpha) * motorB.loadPulseHzFilt + lpfAlpha * instHz;
  if (absDelta == 0 && motorB.loadPulseHzFilt < 0.8) {
    motorB.loadPulseHzFilt = 0.0;
  }

  motorB.rpm = (static_cast<double>(signedDelta) * motorB.encoderDirectionSign * 60.0) /
               (motorB.countsPerRev * dt);
  if (isfinite(motorB.rpm)) {
    motorB.rpmFilt = (1.0 - lpfAlpha) * motorB.rpmFilt + lpfAlpha * motorB.rpm;
    if (signedDelta == 0 && fabs(motorB.rpmFilt) < 0.20) {
      motorB.rpmFilt = 0.0;
    }
  } else {
    motorB.rpm = 0.0;
    motorB.rpmFilt = 0.0;
  }
}

void runPidB(double dt) {
  if (!motorB.activeInTest || fabs(motorB.setpointRpm) < 0.5) {
    resetPidB();
    setMotorOutput(motorB, 0.0);
    return;
  }
  if (!isfinite(dt) || dt <= 0.0) {
    return;
  }

  // Soft-start ramp toward target setpoint (0 -> 115 RPM in 0.5 s)
  const double maxStep = PID_RAMP_RATE_RPM_PER_SEC * dt;
  const double spDiff = motorB.setpointRpm - motorB.rampedSetpointRpm;
  if (fabs(spDiff) <= maxStep) {
    motorB.rampedSetpointRpm = motorB.setpointRpm;
  } else {
    motorB.rampedSetpointRpm += (spDiff > 0.0) ? maxStep : -maxStep;
  }

  const double sp = constrain(motorB.rampedSetpointRpm + motorB.syncOffsetRpm,
                              -motorB.maxRpm, motorB.maxRpm);
  const double err = sp - motorB.rpmFilt;
  const double ffTerm = motorB.kff * sp;
  const double pTerm = motorB.kp * err;
  const double dTerm =
      (motorB.kd > 0.0) ? (-motorB.kd * (motorB.rpmFilt - motorB.prevRpmFilt) / dt) : 0.0;
  motorB.prevRpmFilt = motorB.rpmFilt;

  // Limit integral windup while wheels are stopped (e.g., before 12V power switch is ON)
  const double activeILimit =
      (fabs(motorB.rpmFilt) < 2.0) ? PID_STALL_INTEGRAL_LIMIT : PID_INTEGRAL_LIMIT;
  double iTerm = motorB.integral + motorB.ki * err * dt;
  iTerm = constrain(iTerm, -activeILimit, activeILimit);

  const double uUnsat = ffTerm + pTerm + iTerm + dTerm;
  double uSat = constrain(uUnsat, static_cast<double>(PID_PWM_MIN),
                          static_cast<double>(PID_PWM_MAX));

  // Back-Calculation Anti-Windup on physical PWM bounds [-255, 255]
  const double satErr = uSat - uUnsat;
  if (fabs(satErr) > 1e-6 && motorB.ki > 0.0) {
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

  motorB.integral = iTerm;
  motorB.pidFfTerm = ffTerm;
  motorB.pidPTerm = pTerm;
  motorB.pidITerm = iTerm;
  motorB.pidDTerm = dTerm;
  motorB.pidBoost = pTerm + iTerm + dTerm;

  setMotorOutput(motorB, uSat);
}
