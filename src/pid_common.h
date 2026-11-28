#pragma once

#include <Arduino.h>
#include <math.h>
#include <stdint.h>

#include "config.h"

enum ControlMode : int {
  MODE_STOP = 0,
  MODE_M1_SWEEP = 1,     // Mode 1: Open-Loop & Deadzone Sweep (0..255 step 10)
  MODE_M2_STEP = 2,      // Mode 2: No-Load Step Response (0 or 30% -> 65% RPM_max)
  MODE_M3_LOAD = 3,      // Mode 3: Load Disturbance Rejection (steady 65% RPM_max)
  MODE_M4_TRACK = 4,     // Mode 4: Ramp / Sine Tracking (35%..75% RPM_max)
  MODE_CALIBRATE = 5,    // Manual hand-turn CPR calibration (zero -> caldone=N)
  MODE_OPEN_LOOP = 6,    // Constant open-loop PWM (pwm=X)
  MODE_AUTOTEST = 7,     // Legacy 5-stage step test
  MODE_SELF_TEST = 8,    // 10-step hardware wiring verification
  MODE_DIAG = 9,         // Open-loop diagnostic raw counter logger (diag=255)
  MODE_SYSID = 10        // Open-loop FOPDT plant identification G(s) (sysid)
};

enum WaveProfile : int {
  WAVE_TRAPEZOID_RAMP = 0,
  WAVE_SINE = 1
};

struct EncoderSnapshot {
  long count;              // 4x hardware PCNT signed quadrature count
  unsigned long rawEdges;  // True hardware PCNT raw edge count (ChA + ChB)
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

  double maxRpm;
  double recommendedSpRpm;
  double setpointRpm;
  double kp;
  double ki;
  double kd;
  double kff;
  int deadzonePwm;

  double rpm;
  double rpmFilt;
  double prevRpmFilt;
  double kfRpm;
  double kfCovP;
  bool kfInitialized;
  double pwmCommand;
  int lastDutyIn1;
  int lastDutyIn2;
  double openLoopPwm;
  double integral;
  double prevError;
  double lastFF;
  double lastP;
  double lastI;
  double lastD;
  long encoderDelta;
  long lastEncoderCount;
  long lastReportEncCount;
  unsigned long lastRawEdges;
  unsigned long deltaRawEdges;
  unsigned long lastReportRawEdges;
  double rawPulseHz;
  double loadPulseHzFilt;
  bool rpmValid;
  bool hasEncoderFeedback;
  double noPulseTimeSec;
  bool encoderFault;
  bool encoderFaultHalted;
  bool polarityFault;
  double startupRampTimerSec;
  bool userManualSetpoint;
  int oppositePolarityTicks;

  // Identified FOPDT plant G(s) = plantKdc * e^(-L s) / (tau s + 1)  [RPM / PWM]
  bool plantValid;
  double plantKdc;
  double plantTauSec;
  double plantDeadTimeSec;
  double plantRpmRef;      // RPM at MOTOR_RUN_PWM (affine model operating point)
  double effKp;
  double effKi;
  double effKd;
  double satTimeSec;       // De-saturation governor timer
  double sidSs0Sum;
  int sidSs0N;
  double sidSs1Sum;
  int sidSs1N;
  int sidTraceN;

  // Mode 1 (Open-Loop & Deadzone Sweep) metrics
  bool m1DeadzoneFound;
  int detectedPwmMin;
  double detectedRpmMax;
  double detectedNominalRpm;
  double m1StepRpmSum;
  int m1StepSamples;
  double m1NominalRpmSum;
  int m1NominalSamples;

  // Mode 2 (No-Load Step Response) metrics
  double m2StartRpm;
  double m2TargetRpm;
  double m2PeakRpm;
  uint32_t m2SettledTimeMs;
  bool m2CurrentlySettled;
  int m2InBandTicks;
  int m2OutBandTicks;
  double m2SteadyRpmSum;
  double m2SteadyPwmSum;
  double m2SteadyRpmMin;
  double m2SteadyRpmMax;
  int m2SteadySamples;

  // Mode 3 (Load Disturbance Rejection) metrics
  bool m3InLoad;
  bool m3Recovering;
  double m3LoadDetectSec;
  double m3SettleDetectSec;
  uint32_t m3LoadStartMs;
  uint32_t m3RecoveryStartMs;
  uint32_t m3InBandStartMs;
  double m3BaselinePwm;
  double m3MinLoadRpm;
  double m3PeakLoadPwm;
  int m3CycleCount;

  // Mode 4 (Ramp / Sine Tracking) metrics
  double m4PeakPwm;
  double m4SqErrSum;
  double m4MaxAbsErr;
  int m4Samples;
  bool m4SpMidCrossed;
  bool m4RpmMidCrossed;
  uint32_t m4SpMidMs;
  uint32_t m4RpmMidMs;
  double m4PrevSp;
  double m4PrevRpm;

  // Legacy Autotest metrics
  double stagePrevTargetRpm;
  double stagePeakRpm;
  double stageMinRpm;
  uint32_t stageSettledTimeMs;
  bool stageCurrentlySettled;
  double stageSteadySumRpm;
  double stageSteadyAbsErrSum;
  int stageSteadySamples;
};

// Shared serial, PWM & NVS helpers (defined in motor_hw.cpp / nvs_storage.cpp)
void dualPrintln(const char *msg);
void dualPrintf(const char *fmt, ...);
void saveConfigToNvs();
void initMotorPwm(MotorChannel &m);
void writeMotorPwm(MotorChannel &m, int duty1, int duty2);
void setMotorOutput(MotorChannel &m, double command);
bool isClosedLoopPidMode(ControlMode m);

// Shared runtime PID, filter & timing state (defined in main.cpp / test_modes.cpp)
extern ControlMode controlMode;
extern WaveProfile m4WaveProfile;
extern bool csvLogEnabled;
extern double encoderPpr;
extern double encoderGearRatio;
extern double lpfAlpha;
extern bool kalmanEnabled;
extern double kalmanQ;
extern double kalmanR;
extern bool dynamicPidEnabled;
extern bool desatEnabled;
extern double simcLambdaRatio;
extern const double kInitialOpenLoopPwm;
extern uint32_t sampleTimeMs;
extern uint32_t sampleTimeUs;
extern uint32_t telemetryIntervalUs;
extern double lastPidDt;
extern bool teleplotEnabled;
extern bool heartbeatEnabled;

// Minimal per-channel dispatchers (implemented in motor_hw.cpp)
void resetMotorPidState(MotorChannel &m);
void applySimcTuning(MotorChannel &m);
