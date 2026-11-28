#pragma once

#include "pid_common.h"

extern MotorChannel motorA;

// --- Motor A (SIDE A: L298N OUT1/2 = GPIO 1/2, Encoder A = GPIO 4/5) PID API ---
void initPidADefaults();
void resetPidAState();
double applyDeadzoneA(double rawPwm, double targetRpm);
double updateKalmanFilterA(double rawRpm, double dt);
void sampleRpmA(const EncoderSnapshot &snap, double dt);
double achievableRpmA(double pwm);
double computeInversePlantFFA(double targetRpm);
void computeDynamicPidGainsA(double error, double rawEstPwm);
void applySimcTuningA();
bool runPidA(double dt);
void resetM3TrackerA();
void updateM3TrackerA(uint32_t nowMs);
void applyPctToMotorA(double pct);
void applySetpointToMotorA(double newSp);
void updateMaxRpmA(double newMaxRpm);
