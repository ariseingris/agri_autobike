#pragma once

#include <stdint.h>

// ============================================================================
// 1. PIN CONFIGURATION — ESP32-S3 (N16R8) + L298N + 2x JGB37-545 (DO NOT CHANGE)
// ============================================================================
// --- Side A / Channel 1 (L298N OUT1 & OUT2) ---
constexpr int L298N_IN1_PIN = 2;
constexpr int L298N_IN2_PIN = 1;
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
// 2. PWM & DETERMINISTIC SAMPLING CONFIGURATION
// ============================================================================
constexpr int PWM_CHANNEL_IN1 = 0;
constexpr int PWM_CHANNEL_IN2 = 1;
constexpr int PWM_CHANNEL_IN3 = 2;
constexpr int PWM_CHANNEL_IN4 = 3;
constexpr int PWM_FREQUENCY_HZ = 2000;   // 2 kHz for L298N BJT H-bridge
constexpr int PWM_RESOLUTION_BITS = 8;   // Duty range: 0..255
constexpr int PID_PWM_MIN = -255;
constexpr int PID_PWM_MAX = 255;

constexpr uint32_t DEFAULT_SAMPLE_TIME_MS = 50;               // 50 ms (20 Hz)
constexpr uint32_t MIN_SAMPLE_TIME_MS = 20;
constexpr uint32_t MAX_SAMPLE_TIME_MS = 200;
constexpr uint32_t RPM_SAMPLE_TIME_US = DEFAULT_SAMPLE_TIME_MS * 1000UL;
constexpr uint32_t TELEMETRY_INTERVAL_US = 50000;             // 50 ms (20 Hz Teleplot)
constexpr uint32_t HEARTBEAT_INTERVAL_MS = 500;               // 500 ms Serial summary

#ifndef DEBUG_PLOT
#define DEBUG_PLOT 1
#endif

// Mirror Teleplot & Heartbeat to UART0 (WCH CH343 /dev/ttyACM0) as well as Native USB
constexpr bool MIRROR_TELEPLOT_TO_UART0 = true;

// Optional GPIO scanner (OFF by default so unused pins are untouched)
constexpr bool ENABLE_CANDIDATE_PIN_SCANNER = false;

// ============================================================================
// 3. VERIFIED MOTOR & ENCODER PARAMETERS (MEASURED 2026-11-28, 4x QUADRATURE)
// ============================================================================
constexpr double ENCODER_PPR = 16.0;           // Nominal Hall PPR (overridden by measured CPR below)
constexpr double ENCODER_DECODE_FACTOR = 4.0;  // 4x full quadrature decoding (both edges of ChA & ChB)
constexpr double ENCODER_GEAR_RATIO = 30.0;    // Nominal 30:1 gearbox

// Verified mechanical 4x quadrature CPR (JGB37-545: 13 PPR * 4x * 36 = 1872 CPR).
// Unified on both sides so PID does not force an artificial 0.92% speed bias;
// use WHEEL_TRIM_B (CLI: trim=X) to compensate real tire/wheel diameter differences.
constexpr double ENCODER_A_CPR_OVERRIDE = 1872.0;
constexpr double ENCODER_B_CPR_OVERRIDE = 1872.0;

constexpr double DEFAULT_CALCULATED_CPR =
    ENCODER_PPR * ENCODER_DECODE_FACTOR * ENCODER_GEAR_RATIO;

constexpr double ENCODER_A_COUNTS_PER_REV =
    (ENCODER_A_CPR_OVERRIDE > 0.0) ? ENCODER_A_CPR_OVERRIDE : DEFAULT_CALCULATED_CPR;
constexpr double ENCODER_B_COUNTS_PER_REV =
    (ENCODER_B_CPR_OVERRIDE > 0.0) ? ENCODER_B_CPR_OVERRIDE : DEFAULT_CALCULATED_CPR;

// Physical motor direction & encoder sign (differential drive forward = +SP):
//   - Motor A: CCW (ngược chiều kim đồng hồ), EncA counts + -> DIR_A = +1
//   - Motor B: CW  (cùng chiều kim đồng hồ),  EncB counts - -> DIR_B = -1
constexpr int MOTOR_A_PWM_SIGN = -1;
constexpr int MOTOR_B_PWM_SIGN = 1;
constexpr int ENCODER_A_DIRECTION_SIGN = 1;
constexpr int ENCODER_B_DIRECTION_SIGN = -1;

// Measured open-loop static curve (2026-11-28):
//   PWM=255 (100%): Motor A = 173.0 RPM, Motor B = 175.0 RPM
//   PWM=166 ( 65%): Motor A = 116.5 RPM, Motor B = 117.6 RPM
//   PWM_min       : Motor A ~ 45 (31.6 RPM @ 50), Motor B ~ 38 (21.3 RPM @ 40)
constexpr double MOTOR_A_MAX_RPM = 173.0;
constexpr double MOTOR_B_MAX_RPM = 175.0;
constexpr double MOTOR_A_PWM_MIN = 45.0;
constexpr double MOTOR_B_PWM_MIN = 38.0;

// Default open-loop test power: 65% * 255 = 166/255 (~35% headroom for load boost)
constexpr int MOTOR_RUN_PWM = static_cast<int>(0.65 * 255.0 + 0.5);  // 166
constexpr double MOTOR_DEFAULT_POWER_PCT =
    (static_cast<double>(MOTOR_RUN_PWM) / 255.0) * 100.0;            // 65.1%
constexpr int SELF_TEST_PWM = MOTOR_RUN_PWM;
constexpr int MOTOR_RUN_DIRECTION = 1;

// ============================================================================
// 4. LIGHTWEIGHT PI + FEEDFORWARD SPEED CONTROLLER DEFAULTS
// ============================================================================
// Default closed-loop setpoint (~65% of max speed -> ~166 PWM no-load, +89 PWM load headroom)
constexpr double PID_SETPOINT_RPM_A = 115.0;
constexpr double PID_SETPOINT_RPM_B = 115.0;

// Linear Feedforward: PWM_ff = Kff * SP (measured Kdc ~ 0.69-0.70 RPM/PWM)
constexpr double PID_KFF_A = 1.45;   // 115.0 * 1.45 = 166.8 PWM
constexpr double PID_KFF_B = 1.43;   // 115.0 * 1.43 = 164.5 PWM

// Smooth proportional load compensation (no sudden 255 PWM jump under moderate load)
constexpr double PID_KP_DEFAULT = 0.70;
constexpr double PID_KI_DEFAULT = 2.00;
constexpr double PID_KD_DEFAULT = 0.00;
constexpr double PID_INTEGRAL_LIMIT = 120.0;
constexpr double PID_STALL_INTEGRAL_LIMIT = 15.0;  // Prevents 255 PWM jump when 12V switch turns on
constexpr double PID_ANTI_WINDUP_KB = 3.0;         // Back-calculation gain (Kb * dt = 0.15 @ 50 ms)
constexpr double PID_RAMP_RATE_RPM_PER_SEC = 230.0; // Soft-start: 0 -> 115 RPM in 0.5 s

// Cross-Coupled Straight-Line Synchronization (balances pulse counts between A & B)
constexpr bool SYNC_ENABLED_DEFAULT = true;
constexpr double SYNC_KP_RPM_PER_COUNT = 0.015;    // 100 counts drift -> +/-1.5 RPM trim
constexpr double SYNC_MAX_CORRECTION_RPM = 8.0;    // Smooth correction clamp
constexpr double WHEEL_TRIM_B_DEFAULT = 1.000;     // Tire diameter trim (CLI: trim=X)

// Single-stage EMA low-pass filter (low phase lag for early, smooth load response)
constexpr double RPM_LPF_ALPHA = 0.35;

// WebSocket supervision failsafe defaults (auto-stop if PC/Web client drops)
constexpr bool WS_FAILSAFE_ENABLED_DEFAULT = true;
constexpr uint32_t WS_FAILSAFE_TIMEOUT_MS_DEFAULT = 2500;
