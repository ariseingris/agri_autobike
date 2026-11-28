#pragma once

#include "pid_common.h"

extern MotorChannel motorB;

// --- Motor B (SIDE B: L298N OUT3/4 = GPIO 42/41, Encoder B = GPIO 6/7) PID API ---
void initPidBDefaults();
void resetPidBState();
double applyDeadzoneB(double rawPwm, double targetRpm);
double updateKalmanFilterB(double rawRpm, double dt);
void sampleRpmB(const EncoderSnapshot &snap, double dt);
double achievableRpmB(double pwm);
double computeInversePlantFFB(double targetRpm);
void computeDynamicPidGainsB(double error, double rawEstPwm);
void applySimcTuningB();
bool runPidB(double dt);
void resetM3TrackerB();
void updateM3TrackerB(uint32_t nowMs);
void applyPctToMotorB(double pct);
void applySetpointToMotorB(double newSp);
void updateMaxRpmB(double newMaxRpm);
