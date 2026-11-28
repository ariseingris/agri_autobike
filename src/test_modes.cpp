#include "test_modes.h"

#include <Arduino.h>
#include <stdlib.h>

#include "motor_hw.h"
#include "pid_a.h"
#include "pid_b.h"

struct SelfTestStep {
  const char *name;
  int pwmCh1;
  int pwmCh2;
  uint32_t durationMs;
};

static constexpr int SELFTEST_STEP_COUNT = 10;
static const SelfTestStep kSelfTestSeq[SELFTEST_STEP_COUNT] = {
    {"1/10 CH1_FWD (OUT1/2: GPIO1=PWM, GPIO2=0)", SELF_TEST_PWM, 0, 2500},
    {"2/10 STOP", 0, 0, 1200},
    {"3/10 CH1_REV (OUT1/2: GPIO1=0, GPIO2=PWM)", -SELF_TEST_PWM, 0, 2500},
    {"4/10 STOP", 0, 0, 1200},
    {"5/10 CH2_FWD (OUT3/4: GPIO42=PWM, GPIO41=0)", 0, SELF_TEST_PWM, 2500},
    {"6/10 STOP", 0, 0, 1200},
    {"7/10 CH2_REV (OUT3/4: GPIO42=0, GPIO41=PWM)", 0, -SELF_TEST_PWM, 2500},
    {"8/10 STOP", 0, 0, 1200},
    {"9/10 BOTH_FWD (CH1 & CH2 Forward)", SELF_TEST_PWM, SELF_TEST_PWM, 3000},
    {"10/10 SUMMARY & PAUSE", 0, 0, 2000},
};

static int selfTestStepIdx = 0;
static uint32_t selfTestStepStartMs = 0;
static long selfTestStepStartEncA = 0;
static long selfTestStepStartEncB = 0;
static long ch1FwdDeltaEncA = 0, ch1FwdDeltaEncB = 0;
static long ch1RevDeltaEncA = 0, ch1RevDeltaEncB = 0;
static long ch2FwdDeltaEncA = 0, ch2FwdDeltaEncB = 0;
static long ch2RevDeltaEncA = 0, ch2RevDeltaEncB = 0;

const char *currentSelfTestStepName() {
  return kSelfTestSeq[selfTestStepIdx].name;
}

static void beginSelfTestStep(int idx) {
  selfTestStepIdx = idx;
  selfTestStepStartMs = millis();
  selfTestStepStartEncA = readEncoderCountA();
  selfTestStepStartEncB = readEncoderCountB();

  const SelfTestStep &st = kSelfTestSeq[idx];
  setMotorOutput(motorA, st.pwmCh1);
  setMotorOutput(motorB, st.pwmCh2);

  dualPrintf(
      "# [SELF-TEST] >>> Step %s | SideA[IN1=%d,IN2=%d] | SideB[IN3=%d,IN4=%d]\n",
      st.name, motorA.lastDutyIn1, motorA.lastDutyIn2, motorB.lastDutyIn1,
      motorB.lastDutyIn2);
}

static void printSelfTestSummary() {
  dualPrintln("# ==================== SELF-TEST DIAGNOSTIC SUMMARY ====================");
  dualPrintf(
      "# 1) SIDE A / CH1 (OUT1/2, GPIO%d/%d):\n"
      "#    - CH1_FWD: EncA(GPIO%d/%d) = %+ld | EncB(GPIO%d/%d) = %+ld\n"
      "#    - CH1_REV: EncA(GPIO%d/%d) = %+ld | EncB(GPIO%d/%d) = %+ld\n",
      motorA.pinIn1, motorA.pinIn2, motorA.pinEncA, motorA.pinEncB,
      ch1FwdDeltaEncA, motorB.pinEncA, motorB.pinEncB, ch1FwdDeltaEncB,
      motorA.pinEncA, motorA.pinEncB, ch1RevDeltaEncA, motorB.pinEncA,
      motorB.pinEncB, ch1RevDeltaEncB);
  dualPrintf(
      "# 2) SIDE B / CH2 (OUT3/4, GPIO%d/%d):\n"
      "#    - CH2_FWD: EncA(GPIO%d/%d) = %+ld | EncB(GPIO%d/%d) = %+ld\n"
      "#    - CH2_REV: EncA(GPIO%d/%d) = %+ld | EncB(GPIO%d/%d) = %+ld\n",
      motorB.pinIn1, motorB.pinIn2, motorA.pinEncA, motorA.pinEncB,
      ch2FwdDeltaEncA, motorB.pinEncA, motorB.pinEncB, ch2FwdDeltaEncB,
      motorA.pinEncA, motorA.pinEncB, ch2RevDeltaEncA, motorB.pinEncA,
      motorB.pinEncB, ch2RevDeltaEncB);

  const long absA_on1 = labs(ch1FwdDeltaEncA) + labs(ch1RevDeltaEncA);
  const long absB_on1 = labs(ch1FwdDeltaEncB) + labs(ch1RevDeltaEncB);
  const long absA_on2 = labs(ch2FwdDeltaEncA) + labs(ch2RevDeltaEncA);
  const long absB_on2 = labs(ch2FwdDeltaEncB) + labs(ch2RevDeltaEncB);

  if (absA_on1 < 10 && absB_on1 > 30 && absB_on2 < 10 && absA_on2 > 30) {
    dualPrintln("# [DIAG: SWAPPED!] EncA(4,5) & EncB(6,7) are CROSS-SWAPPED relative to OUT1/2 & OUT3/4!");
  } else {
    if (absA_on1 < 10) {
      dualPrintln("# [DIAG SIDE A: NO PULSES] EncA(GPIO 4,5) did not count when CH1 ran!");
    } else if (ch1FwdDeltaEncA * motorA.encoderDirectionSign < 0) {
      dualPrintln("# [DIAG SIDE A: REVERSED] EncA counts negative on CH1_FWD (swap GPIO 4/5 or send 'dirflipa').");
    } else {
      dualPrintln("# [DIAG SIDE A: PASS] Motor A & EncA(4,5) matched and counting cleanly!");
    }

    if (absB_on2 < 10) {
      dualPrintln("# [DIAG SIDE B: NO PULSES] EncB(GPIO 6,7) did not count when CH2 ran!");
    } else if (ch2FwdDeltaEncB * motorB.encoderDirectionSign < 0) {
      dualPrintln("# [DIAG SIDE B: REVERSED] EncB counts negative on CH2_FWD (swap GPIO 6/7 or send 'dirflipb').");
    } else {
      dualPrintln("# [DIAG SIDE B: PASS] Motor B & EncB(6,7) matched and counting cleanly!");
    }
  }
  dualPrintln("# ======================================================================");
}

void startSelfTest() {
  controlMode = MODE_SELF_TEST;
  ch1FwdDeltaEncA = ch1FwdDeltaEncB = 0;
  ch1RevDeltaEncA = ch1RevDeltaEncB = 0;
  ch2FwdDeltaEncA = ch2FwdDeltaEncB = 0;
  ch2RevDeltaEncA = ch2RevDeltaEncB = 0;
  dualPrintln("# [SELF-TEST] Starting 10-step motor + encoder verification loop...");
  beginSelfTestStep(0);
}

void updateSelfTest() {
  if (controlMode != MODE_SELF_TEST) {
    return;
  }
  const uint32_t elapsedMs = millis() - selfTestStepStartMs;
  const SelfTestStep &st = kSelfTestSeq[selfTestStepIdx];

  if (elapsedMs >= st.durationMs) {
    const long dA = readEncoderCountA() - selfTestStepStartEncA;
    const long dB = readEncoderCountB() - selfTestStepStartEncB;
    if (selfTestStepIdx == 0) {
      ch1FwdDeltaEncA = dA;
      ch1FwdDeltaEncB = dB;
    } else if (selfTestStepIdx == 2) {
      ch1RevDeltaEncA = dA;
      ch1RevDeltaEncB = dB;
    } else if (selfTestStepIdx == 4) {
      ch2FwdDeltaEncA = dA;
      ch2FwdDeltaEncB = dB;
    } else if (selfTestStepIdx == 6) {
      ch2RevDeltaEncA = dA;
      ch2RevDeltaEncB = dB;
    } else if (selfTestStepIdx == 8) {
      printSelfTestSummary();
    }

    const int nextIdx = (selfTestStepIdx + 1) % SELFTEST_STEP_COUNT;
    beginSelfTestStep(nextIdx);
  }
}

bool calibrateMotorFromCounts(MotorChannel &m, long totalCounts, double turns) {
  if (labs(totalCounts) < 4) {
    dualPrintf(
        "# [CAL WARN Motor %s] Count change < 4 (%ld). Skipped (check Enc%s GPIO%d/GPIO%d).\n",
        m.label, totalCounts, m.label, m.pinEncA, m.pinEncB);
    return false;
  }
  m.countsPerRev = static_cast<double>(labs(totalCounts)) / turns;
  m.encoderDirectionSign = (totalCounts >= 0) ? 1 : -1;
  dualPrintf(
      "# [CAL DONE Motor %s] Turns=%.2f | Counts=%ld -> CPR_%s = %.2f | DIR_%s = %+d\n"
      "#   (To make permanent in src/config.h: ENCODER_%s_CPR_OVERRIDE = %.2f; ENCODER_%s_DIRECTION_SIGN = %d;)\n",
      m.label, turns, totalCounts, m.label, m.countsPerRev, m.label,
      m.encoderDirectionSign, m.label, m.countsPerRev, m.label,
      m.encoderDirectionSign);
  return true;
}
