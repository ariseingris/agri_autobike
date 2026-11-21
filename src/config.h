#pragma once

#include <stdint.h>

// ============================================================================
// 1. PIN CONFIGURATION — ESP32-S3 (N16R8) + L298N + 2x JGB37-545 (12V 200RPM)
// ============================================================================
// Physical wiring matched to your board:
// - Right header (near RX/TX/GND): GPIO 1, 2, 42, 41 -> L298N IN1, IN2, IN3, IN4
// - Left header: GPIO 4, 5, 6, 7 -> 2x Quadrature Encoders (4 & 5, 6 & 7).
// - L298N Enable (ENA / ENB): Both black jumpers installed on ENA & ENB (-1).

// --- Side A / Channel 1 (L298N OUT1 & OUT2) ---
constexpr int L298N_IN1_PIN = 1;
constexpr int L298N_IN2_PIN = 2;
constexpr int L298N_ENA_PIN = -1;      // -1 = ENA jumper installed on L298N
constexpr int ENCODER_A_CHA_PIN = 4;   // Left header GPIO 4
constexpr int ENCODER_A_CHB_PIN = 5;   // Left header GPIO 5

// --- Side B / Channel 2 (L298N OUT3 & OUT4) ---
constexpr int L298N_IN3_PIN = 42;
constexpr int L298N_IN4_PIN = 41;
constexpr int L298N_ENB_PIN = -1;      // -1 = ENB jumper installed on L298N
constexpr int ENCODER_B_CHA_PIN = 6;   // Left header GPIO 6
constexpr int ENCODER_B_CHB_PIN = 7;   // Left header GPIO 7

// ============================================================================
// 2. PWM & TIMING CONFIGURATION (4 LEDC Channels for IN1..IN4)
// ============================================================================
constexpr int PWM_CHANNEL_IN1 = 0;
constexpr int PWM_CHANNEL_IN2 = 1;
constexpr int PWM_CHANNEL_IN3 = 2;
constexpr int PWM_CHANNEL_IN4 = 3;
constexpr int PWM_FREQUENCY_HZ = 2000;   // 2 kHz suits L298N BJT switching speed
constexpr int PWM_RESOLUTION_BITS = 8;   // Duty range: 0..255

constexpr uint32_t RPM_SAMPLE_TIME_US = 50000;      // 50 ms (20 Hz control loop)
constexpr uint32_t TELEMETRY_INTERVAL_US = 50000;   // 50 ms (20 Hz Teleplot when plot=1)
constexpr uint32_t HEARTBEAT_INTERVAL_MS = 500;     // 500 ms per-side pulse & load report
constexpr uint32_t ENCODER_GLITCH_FILTER_US = 15;   // Ignore edges <15 us apart

#ifndef DEBUG_PLOT
#define DEBUG_PLOT 0
#endif

// ============================================================================
// 3. MOTOR, ENCODER & GEARBOX (2x JGB37-545 DC 12V 200 RPM)
// ============================================================================
constexpr double MOTOR_RATED_RPM = 200.0;
constexpr double ENCODER_PPR = 16.0;           // 16.0 (or 11.0 / 13.0 depending on batch)
constexpr double ENCODER_DECODE_FACTOR = 2.0;  // 2x decoding (both edges of Channel A)
constexpr double ENCODER_GEAR_RATIO = 30.0;    // 30:1 gearbox for 12V 200RPM JGB37-545

constexpr double ENCODER_A_CPR_OVERRIDE = 0.0;
constexpr double ENCODER_B_CPR_OVERRIDE = 0.0;

constexpr double DEFAULT_CALCULATED_CPR =
    ENCODER_PPR * ENCODER_DECODE_FACTOR * ENCODER_GEAR_RATIO;

constexpr double ENCODER_A_COUNTS_PER_REV =
    (ENCODER_A_CPR_OVERRIDE > 0.0) ? ENCODER_A_CPR_OVERRIDE : DEFAULT_CALCULATED_CPR;
constexpr double ENCODER_B_COUNTS_PER_REV =
    (ENCODER_B_CPR_OVERRIDE > 0.0) ? ENCODER_B_CPR_OVERRIDE : DEFAULT_CALCULATED_CPR;

constexpr int ENCODER_A_DIRECTION_SIGN = 1;
constexpr int ENCODER_B_DIRECTION_SIGN = 1;

// ============================================================================
// 4. DEFAULT 70% POWER & PID CONFIGURATION (2x JGB37-545 12V 200 RPM)
// ============================================================================
// Default normal operating power set to 70% (PWM = 179 / 255 = 70.2%).
// - Before encoder pulses arrive, both motors run steadily at 70% (PWM = 179)
//   instead of boosting to 96.5% (246), so you can test hand resistance at 70%.
// - When encoder pulses are active, baseline at SP=120 RPM is 70% (FF=179),
//   and PID boosts PWM from 70% (179) up to 100% (255) under load resistance.
constexpr bool AUTO_SELF_TEST_ON_BOOT = false;
constexpr double MOTOR_DEFAULT_POWER_PCT = 70.0;
constexpr int MOTOR_RUN_PWM = 179;             // 70.2% of 255 (default 70% power)
constexpr int SELF_TEST_PWM = 179;             // 70.2% of 255
constexpr int MOTOR_RUN_DIRECTION = 1;

constexpr bool PID_CONTROL_ENABLED = true;
constexpr double PID_SETPOINT_RPM = 120.0;

constexpr double PID_KP = 1.10;
constexpr double PID_KI = 2.20;
constexpr double PID_KD = 0.03;
// KFF = 179 / 120.0 so that at SP = 120 RPM the nominal base power is 70% (PWM 179)
constexpr double PID_KFF = static_cast<double>(MOTOR_RUN_PWM) / PID_SETPOINT_RPM;
constexpr int MOTOR_DEADZONE_PWM = 35;
constexpr double RPM_LPF_ALPHA = 0.35;

constexpr double PID_INTEGRAL_LIMIT = 200.0;
constexpr int PID_PWM_MIN = -255;
constexpr int PID_PWM_MAX = 255;
