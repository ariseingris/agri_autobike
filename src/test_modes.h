#pragma once

#include "pid_common.h"

const char *currentSelfTestStepName();

// 10-step automatic CH1 / CH2 wiring & encoder verification
void startSelfTest();
void updateSelfTest();

// Manual hand-turn CPR calibration (zero -> caldone=N)
bool calibrateMotorFromCounts(MotorChannel &m, long totalCounts, double turns);
