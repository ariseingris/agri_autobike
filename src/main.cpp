#include <Arduino.h>
#include <stdarg.h>
#include <stdio.h>

#include "config.h"

// ============================================================================
// PURE MOTOR HARDWARE TEST (NO ENCODER, NO PID, 100% DIGITAL HIGH/LOW)
// Full PID + Encoder firmware is backed up in src/main2.cpp
// ============================================================================
// Wiring under test (Right header of ESP32-S3 N16R8):
//   L298N_IN1_PIN = GPIO 1   (Channel 1: OUT1/OUT2)
//   L298N_IN2_PIN = GPIO 2   (Channel 1: OUT1/OUT2)
//   L298N_IN3_PIN = GPIO 42  (Channel 2: OUT3/OUT4)
//   L298N_IN4_PIN = GPIO 41  (Channel 2: OUT3/OUT4)
// ============================================================================

#if defined(ARDUINO_USB_MODE) && ARDUINO_USB_MODE && \
    defined(ARDUINO_USB_CDC_ON_BOOT) && ARDUINO_USB_CDC_ON_BOOT
#define DUAL_USB_UART_SERIAL 1
#else
#define DUAL_USB_UART_SERIAL 0
#endif

void logPrintf(const char *fmt, ...) {
  char buf[256];
  va_list args;
  va_start(args, fmt);
  vsnprintf(buf, sizeof(buf), fmt, args);
  va_end(args);
  Serial.print(buf);
#if DUAL_USB_UART_SERIAL
  Serial0.print(buf);
#endif
}

void setMotorsRaw(int in1, int in2, int in3, int in4, const char *stepName) {
  if (L298N_ENA_PIN >= 0) {
    digitalWrite(L298N_ENA_PIN, HIGH);
  }
  if (L298N_ENB_PIN >= 0) {
    digitalWrite(L298N_ENB_PIN, HIGH);
  }

  digitalWrite(L298N_IN1_PIN, in1 ? HIGH : LOW);
  digitalWrite(L298N_IN2_PIN, in2 ? HIGH : LOW);
  digitalWrite(L298N_IN3_PIN, in3 ? HIGH : LOW);
  digitalWrite(L298N_IN4_PIN, in4 ? HIGH : LOW);

  logPrintf(
      "[t=%6.1fs] %-34s | GPIO1(IN1)=%d GPIO2(IN2)=%d | GPIO42(IN3)=%d GPIO41(IN4)=%d\n",
      millis() / 1000.0, stepName, in1, in2, in3, in4);
}

void waitWithHeartbeat(uint32_t durationMs, const char *stepName,
                       int in1, int in2, int in3, int in4) {
  const uint32_t startMs = millis();
  while (millis() - startMs < durationMs) {
    delay(500);
    logPrintf(
        "  -> [HB t=%6.1fs] Running: %-26s | IN[1,2,42,41]=[%d,%d,%d,%d]\n",
        millis() / 1000.0, stepName, in1, in2, in3, in4);
  }
}

void setup() {
  // Configure L298N pins as simple digital OUTPUTs immediately
  pinMode(L298N_IN1_PIN, OUTPUT);
  pinMode(L298N_IN2_PIN, OUTPUT);
  pinMode(L298N_IN3_PIN, OUTPUT);
  pinMode(L298N_IN4_PIN, OUTPUT);
  digitalWrite(L298N_IN1_PIN, LOW);
  digitalWrite(L298N_IN2_PIN, LOW);
  digitalWrite(L298N_IN3_PIN, LOW);
  digitalWrite(L298N_IN4_PIN, LOW);

  if (L298N_ENA_PIN >= 0) {
    pinMode(L298N_ENA_PIN, OUTPUT);
    digitalWrite(L298N_ENA_PIN, HIGH);
  }
  if (L298N_ENB_PIN >= 0) {
    pinMode(L298N_ENB_PIN, OUTPUT);
    digitalWrite(L298N_ENB_PIN, HIGH);
  }

  // Keep GPIO 4, 5, 6, 7 in safe INPUT_PULLUP state (no encoder ISR used)
  pinMode(ENCODER_A_CHA_PIN, INPUT_PULLUP);
  pinMode(ENCODER_A_CHB_PIN, INPUT_PULLUP);
  pinMode(ENCODER_B_CHA_PIN, INPUT_PULLUP);
  pinMode(ENCODER_B_CHB_PIN, INPUT_PULLUP);

  Serial.begin(115200);
#if DUAL_USB_UART_SERIAL
  Serial.setTxTimeoutMs(0);  // Do not block if Native USB is unconnected
  Serial0.begin(115200);     // Also transmit on UART0 (TX=43, RX=44)
#endif

  delay(1000);
  logPrintf("\n==============================================================\n");
  logPrintf("ESP32-S3 PURE MOTOR TEST (NO ENCODER / NO PID - 100%% HIGH/LOW)\n");
  logPrintf("Pins: IN1=GPIO%d, IN2=GPIO%d, IN3=GPIO%d, IN4=GPIO%d\n",
            L298N_IN1_PIN, L298N_IN2_PIN, L298N_IN3_PIN, L298N_IN4_PIN);
  logPrintf("Check: L298N ENA & ENB black jumpers MUST be installed!\n");
  logPrintf("==============================================================\n");
}

void loop() {
  // 1. BOTH MOTORS FORWARD (3.0 s)
  setMotorsRaw(1, 0, 1, 0, "STEP 1: BOTH MOTORS FORWARD");
  waitWithHeartbeat(3000, "BOTH_FORWARD", 1, 0, 1, 0);

  // 2. STOP BOTH (1.5 s)
  setMotorsRaw(0, 0, 0, 0, "STEP 2: STOP BOTH");
  waitWithHeartbeat(1500, "STOP", 0, 0, 0, 0);

  // 3. BOTH MOTORS REVERSE (3.0 s)
  setMotorsRaw(0, 1, 0, 1, "STEP 3: BOTH MOTORS REVERSE");
  waitWithHeartbeat(3000, "BOTH_REVERSE", 0, 1, 0, 1);

  // 4. STOP BOTH (1.5 s)
  setMotorsRaw(0, 0, 0, 0, "STEP 4: STOP BOTH");
  waitWithHeartbeat(1500, "STOP", 0, 0, 0, 0);

  // 5. ONLY CHANNEL 1 (OUT1/OUT2: GPIO1=HIGH, GPIO2=LOW) (2.5 s)
  setMotorsRaw(1, 0, 0, 0, "STEP 5: ONLY CH1 (GPIO1/2) FWD");
  waitWithHeartbeat(2500, "ONLY_CH1_FWD", 1, 0, 0, 0);

  // 6. ONLY CHANNEL 2 (OUT3/OUT4: GPIO42=HIGH, GPIO41=LOW) (2.5 s)
  setMotorsRaw(0, 0, 1, 0, "STEP 6: ONLY CH2 (GPIO42/41) FWD");
  waitWithHeartbeat(2500, "ONLY_CH2_FWD", 0, 0, 1, 0);

  // 7. STOP BOTH BEFORE NEXT CYCLE (1.5 s)
  setMotorsRaw(0, 0, 0, 0, "STEP 7: STOP (END OF CYCLE)");
  waitWithHeartbeat(1500, "STOP", 0, 0, 0, 0);
}
