#pragma once

#include "pid_common.h"

extern MotorChannel motorB;

// Motor B (SIDE B: L298N OUT3/4 = GPIO 42/41, Encoder B = GPIO 6/7) Measurement & PID API
void initPidBDefaults();
void resetPidB();
void sampleRpmB(const EncoderSnapshot &snap, double dt);
void runPidB(double dt);
