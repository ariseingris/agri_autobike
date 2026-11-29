#pragma once

#include <Arduino.h>
#include <math.h>
#include <stdint.h>

#include "config.h"

enum ControlMode : int {
  MODE_STOP = 0,       // Both motors stopped (PWM = 0), encoders still measured live
  MODE_OPEN_LOOP = 1,  // Continuous open-loop PWM drive (never auto-halts)
  MODE_CALIBRATE = 2,  // Hand-turn CPR calibration (zero -> caldone=N)
  MODE_SELF_TEST = 3,  // 10-step automatic CH1 / CH2 forward-reverse & encoder check
  MODE_PID = 4,        // Closed-loop PI + Feedforward + Back-Calc Anti-Windup
  MODE_OTA = 5         // Safe OTA Flash update lock (PWM = 0, ISRs detached)
};

struct EncoderSnapshot {
  long count;            // 4x signed quadrature count
  unsigned long edgesA;  // Raw edge transitions on ChA (GPIO 4 or GPIO 6)
  unsigned long edgesB;  // Raw edge transitions on ChB (GPIO 5 or GPIO 7)
};

struct MotorChannel {
  const char *label;
  int pinIn1;
  int pinIn2;
  int pinEn;
  int pwmCh1;
  int pwmCh2;
  int pinEncA;
  int pinEncB;

  bool activeInTest;
  double countsPerRev;
  int encoderDirectionSign;
  int motorPwmSign;

  double openLoopPwm;
  double pwmCommand;
  int lastDutyIn1;
  int lastDutyIn2;

  // Closed-loop PI + Feedforward state
  double setpointRpm;
  double rampedSetpointRpm;
  double syncOffsetRpm;
  double maxRpm;
  double pwmMin;
  double kp;
  double ki;
  double kd;
  double kff;
  double integral;
  double prevRpmFilt;
  double pidFfTerm;
  double pidPTerm;
  double pidITerm;
  double pidDTerm;
  double pidBoost;

  double rpm;
  double rpmFilt;
  double rawPulseHz;
  double loadPulseHzFilt;

  long encoderDelta;
  long lastEncoderCount;
  long lastReportEncCount;
  unsigned long lastEdgesA;
  unsigned long lastEdgesB;
  unsigned long deltaEdgesA;
  unsigned long deltaEdgesB;
  unsigned long lastReportEdgesA;
  unsigned long lastReportEdgesB;
};

// Shared serial & PWM helpers (motor_hw.cpp)
void dualPrintln(const char *msg);
void dualPrintf(const char *fmt, ...);
void initMotorPwm(MotorChannel &m);
void writeMotorPwm(MotorChannel &m, int duty1, int duty2);
void setMotorOutput(MotorChannel &m, double command);

// Shared runtime state (main.cpp)
extern ControlMode controlMode;
extern double encoderPpr;
extern double encoderGearRatio;
extern double lpfAlpha;
extern const double kInitialOpenLoopPwm;
extern uint32_t sampleTimeMs;
extern uint32_t sampleTimeUs;
extern uint32_t telemetryIntervalUs;
extern double lastLoopDt;
extern bool teleplotEnabled;
extern bool heartbeatEnabled;

// Cross-coupled straight-line sync state (main.cpp)
extern bool syncEnabled;
extern double syncKp;
extern double wheelTrimB;
extern double lastSyncErrCounts;
extern double lastSyncCorrRpm;
void resetSyncReference();

// OTA safety interlock & WebSocket failsafe state (main.cpp)
extern volatile bool otaInProgress;
extern bool wsFailsafeEnabled;
extern uint32_t wsFailsafeTimeoutMs;
