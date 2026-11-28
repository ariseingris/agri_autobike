#pragma once

#include "pid_common.h"

extern MotorChannel motorA;

// Motor A (SIDE A: L298N OUT1/2 = GPIO 1/2, Encoder A = GPIO 4/5) Measurement & PID API
void initPidADefaults();
void resetPidA();
void sampleRpmA(const EncoderSnapshot &snap, double dt);
void runPidA(double dt);
