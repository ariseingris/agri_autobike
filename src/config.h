#pragma once

#include <stdint.h>

// ============================================================================
// 1. PIN CONFIGURATION (ESP32-S3 + L298N + Quadrature Encoder - Motor A)
// ============================================================================
// Note: GPIO3 is an ESP32-S3 strapping pin; ensure L298N IN2 does not pull it
// high during reset. Keep ENA jumper installed on L298N (PWM applied to IN1/IN2).
constexpr int L298N_IN1_PIN = 8;
constexpr int L298N_IN2_PIN = 3;
constexpr int L298N_IN3_PIN = 46;  // Reserved for Motor B
constexpr int L298N_IN4_PIN = 9;   // Reserved for Motor B
constexpr int ENCODER_A_PIN = 6;
constexpr int ENCODER_B_PIN = 7;

// ============================================================================
// 2. PWM & TIMING CONFIGURATION
// ============================================================================
constexpr int PWM_CHANNEL_IN1 = 0;
constexpr int PWM_CHANNEL_IN2 = 1;
constexpr int PWM_FREQUENCY_HZ = 2000;   // 2 kHz suits L298N switching speed
constexpr int PWM_RESOLUTION_BITS = 8;   // Duty range: 0..255

constexpr uint32_t RPM_SAMPLE_TIME_US = 50000;      // 50 ms (20 Hz control loop)
constexpr uint32_t TELEMETRY_INTERVAL_US = 50000;   // 50 ms (20 Hz synced with RPM)
constexpr uint32_t ENCODER_GLITCH_FILTER_US = 15;   // Ignore edges <15 us apart

#ifndef DEBUG_PLOT
#define DEBUG_PLOT 1
#endif

// ============================================================================
// 3. ENCODER & GEARBOX CONFIGURATION
// ============================================================================
// If you already know your encoder PPR and gear ratio, fill them below OR set
// ENCODER_CPR_OVERRIDE > 0.0 directly.
// If left at 0.0, firmware boots into calibration mode so you can measure CPR
// live over Serial (`zero` -> turn wheel N times -> `caldone=N`, or `cpr=...`).
constexpr double ENCODER_PPR = 0.0;            // Pulses per motor-shaft rev (e.g. 11.0)
constexpr double ENCODER_DECODE_FACTOR = 2.0;  // 2x decoding (both edges of Channel A)
constexpr double ENCODER_GEAR_RATIO = 0.0;     // Motor revs per output rev (e.g. 21.3)
constexpr double ENCODER_CPR_OVERRIDE = 0.0;   // Set >0 to directly specify output CPR

constexpr double ENCODER_COUNTS_PER_OUTPUT_REV =
    (ENCODER_CPR_OVERRIDE > 0.0)
        ? ENCODER_CPR_OVERRIDE
        : (ENCODER_PPR * ENCODER_DECODE_FACTOR * ENCODER_GEAR_RATIO);

constexpr int ENCODER_DIRECTION_SIGN = 1;      // Set to -1 if RPM is negative at +PWM

// ============================================================================
// 4. OPERATING MODE & PID DEFAULTS (12V 280 RPM DC Gearmotor on L298N)
// ============================================================================
// Set PID_CONTROL_ENABLED = true after locking in ENCODER_COUNTS_PER_OUTPUT_REV.
constexpr bool PID_CONTROL_ENABLED = false;
constexpr double PID_SETPOINT_RPM = 150.0;

// Balanced velocity PID + feedforward defaults for a 280 RPM motor (PWM -255..255)
constexpr double PID_KP = 0.80;                // Proportional gain (PWM per RPM error)
constexpr double PID_KI = 1.80;                // Integral gain (PWM per RPM*sec)
constexpr double PID_KD = 0.02;                // Derivative-on-measurement gain
constexpr double PID_KFF = 0.55;               // Velocity feedforward (PWM per target RPM)
constexpr int MOTOR_DEADZONE_PWM = 30;         // Minimum PWM to overcome gearbox stiction
constexpr double RPM_LPF_ALPHA = 0.35;         // 1st-order LPF weight on new RPM sample

constexpr double PID_INTEGRAL_LIMIT = 200.0;
constexpr int PID_PWM_MIN = -255;
constexpr int PID_PWM_MAX = 255;

// Open-loop bench defaults (used when mode=pwm)
constexpr int MOTOR_RUN_PWM = 150;
constexpr int MOTOR_RUN_DIRECTION = 1;
