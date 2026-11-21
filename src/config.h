#pragma once

#include <stdint.h>

// ============================================================================
// 1. PIN CONFIGURATION — 2x JGB37-545 DC 12V 200RPM + L298N + 2x Encoders
// ============================================================================
// Edit the GPIO numbers below to match your exact ESP32-S3 wiring.
// Safe ESP32-S3 GPIOs: 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 21, 38..42, 47, 48.
// Note: GPIO3 & GPIO46 are ESP32-S3 strapping pins (avoid pulling high at boot).
// Keep both ENA and ENB jumpers installed on L298N (PWM applied to IN1..IN4).

// --- Motor A (Left Wheel / L298N OUT1 & OUT2) ---
constexpr int L298N_IN1_PIN = 8;
constexpr int L298N_IN2_PIN = 3;
constexpr int ENCODER_A_CHA_PIN = 6;   // Motor A Encoder Phase A (interrupt)
constexpr int ENCODER_A_CHB_PIN = 7;   // Motor A Encoder Phase B

// --- Motor B (Right Wheel / L298N OUT3 & OUT4) ---
constexpr int L298N_IN3_PIN = 46;
constexpr int L298N_IN4_PIN = 9;
constexpr int ENCODER_B_CHA_PIN = 4;   // Motor B Encoder Phase A (interrupt) - EDIT IF NEEDED
constexpr int ENCODER_B_CHB_PIN = 5;   // Motor B Encoder Phase B             - EDIT IF NEEDED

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
constexpr uint32_t TELEMETRY_INTERVAL_US = 50000;   // 50 ms (20 Hz synced with RPM)
constexpr uint32_t ENCODER_GLITCH_FILTER_US = 15;   // Ignore edges <15 us apart

#ifndef DEBUG_PLOT
#define DEBUG_PLOT 1
#endif

// ============================================================================
// 3. MOTOR, ENCODER & GEARBOX (2x JGB37-545 DC 12V 200 RPM)
// ============================================================================
// JGB37-545 12V 200RPM standard specs:
// - Rated no-load speed at 12V: 200 RPM (~165-180 RPM effective behind L298N ~2V drop)
// - Gearbox reduction ratio: 30:1 (6000 RPM 545 motor core / 30 = 200 RPM)
// - Hall encoder disc: typically 16 PPR (960 CPR at 2x decode), 13 PPR (780 CPR), or 11 PPR (660 CPR).
//   Verify via Serial: `zero` -> turn wheels 1 or 5 turns -> `caldone=1` (or `caldone=5`).
constexpr double MOTOR_RATED_RPM = 200.0;
constexpr double ENCODER_PPR = 16.0;           // 16.0 (or 11.0 / 13.0 depending on batch)
constexpr double ENCODER_DECODE_FACTOR = 2.0;  // 2x decoding (both edges of Channel A)
constexpr double ENCODER_GEAR_RATIO = 30.0;    // 30:1 gearbox for 12V 200RPM JGB37-545

// Set >0.0 to override CPR individually for Motor A or Motor B after calibration
constexpr double ENCODER_A_CPR_OVERRIDE = 0.0;
constexpr double ENCODER_B_CPR_OVERRIDE = 0.0;

constexpr double DEFAULT_CALCULATED_CPR =
    ENCODER_PPR * ENCODER_DECODE_FACTOR * ENCODER_GEAR_RATIO;

constexpr double ENCODER_A_COUNTS_PER_REV =
    (ENCODER_A_CPR_OVERRIDE > 0.0) ? ENCODER_A_CPR_OVERRIDE : DEFAULT_CALCULATED_CPR;
constexpr double ENCODER_B_COUNTS_PER_REV =
    (ENCODER_B_CPR_OVERRIDE > 0.0) ? ENCODER_B_CPR_OVERRIDE : DEFAULT_CALCULATED_CPR;

// Direction sign (+1 or -1). Use `dirflipa` / `dirflipb` over Serial if RPM is negative at +PWM
constexpr int ENCODER_A_DIRECTION_SIGN = 1;
constexpr int ENCODER_B_DIRECTION_SIGN = 1;

// ============================================================================
// 4. OPERATING MODE & PID DEFAULTS (2x JGB37-545 12V 200 RPM on L298N)
// ============================================================================
// Keep PID setpoints <= 150 RPM so both motors retain PWM headroom under load.
constexpr bool PID_CONTROL_ENABLED = false;
constexpr double PID_SETPOINT_RPM = 120.0;

// Velocity PID + feedforward gains scaled for 200 RPM max / 255 PWM (~1.1 PWM/RPM)
constexpr double PID_KP = 1.10;                // Proportional gain (PWM per RPM error)
constexpr double PID_KI = 2.20;                // Integral gain (PWM per RPM*sec)
constexpr double PID_KD = 0.03;                // Derivative-on-measurement gain
constexpr double PID_KFF = 0.95;               // Velocity feedforward (PWM per target RPM)
constexpr int MOTOR_DEADZONE_PWM = 35;         // Minimum PWM to overcome 545+30:1 stiction
constexpr double RPM_LPF_ALPHA = 0.35;         // 1st-order LPF weight on new RPM sample

constexpr double PID_INTEGRAL_LIMIT = 200.0;
constexpr int PID_PWM_MIN = -255;
constexpr int PID_PWM_MAX = 255;

// Open-loop bench defaults (used when PID_CONTROL_ENABLED == false)
constexpr int MOTOR_RUN_PWM = 150;
constexpr int MOTOR_RUN_DIRECTION = 1;
