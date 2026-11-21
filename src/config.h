#pragma once

#include <stdint.h>

// ============================================================================
// 1. PIN CONFIGURATION (ESP32-S3 + L298N + JGB37-545 DC 12V 200RPM - Motor A)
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
constexpr int PWM_FREQUENCY_HZ = 2000;   // 2 kHz suits L298N BJT switching speed
constexpr int PWM_RESOLUTION_BITS = 8;   // Duty range: 0..255

constexpr uint32_t RPM_SAMPLE_TIME_US = 50000;      // 50 ms (20 Hz control loop)
constexpr uint32_t TELEMETRY_INTERVAL_US = 50000;   // 50 ms (20 Hz synced with RPM)
constexpr uint32_t ENCODER_GLITCH_FILTER_US = 15;   // Ignore edges <15 us apart

#ifndef DEBUG_PLOT
#define DEBUG_PLOT 1
#endif

// ============================================================================
// 3. MOTOR, ENCODER & GEARBOX (JGB37-545 DC 12V 200 RPM)
// ============================================================================
// JGB37-545 12V 200RPM standard specs:
// - Rated no-load speed at 12V: 200 RPM (~165-180 RPM effective behind L298N ~2V drop)
// - Gearbox reduction ratio: 30:1 (6000 RPM 545 motor core / 30 = 200 RPM)
// - Hall encoder disc: typically 16 PPR (960 CPR at 2x decode) or 11 PPR (660 CPR at 2x).
//   Defaulted to 16 PPR * 2x * 30 = 960.0 CPR so RPM works out of the box.
//   Verify in 10s via Serial: `zero` -> turn wheel 1 full turn -> `caldone=1`.
constexpr double MOTOR_RATED_RPM = 200.0;
constexpr double ENCODER_PPR = 16.0;           // 16.0 (or 11.0 / 13.0 depending on batch)
constexpr double ENCODER_DECODE_FACTOR = 2.0;  // 2x decoding (both edges of Channel A)
constexpr double ENCODER_GEAR_RATIO = 30.0;    // 30:1 gearbox for 12V 200RPM JGB37-545
constexpr double ENCODER_CPR_OVERRIDE = 0.0;   // Set >0 to override PPR*2*GEAR directly

constexpr double ENCODER_COUNTS_PER_OUTPUT_REV =
    (ENCODER_CPR_OVERRIDE > 0.0)
        ? ENCODER_CPR_OVERRIDE
        : (ENCODER_PPR * ENCODER_DECODE_FACTOR * ENCODER_GEAR_RATIO);

constexpr int ENCODER_DIRECTION_SIGN = 1;      // Set to -1 (or send `dirflip`) if inverted

// ============================================================================
// 4. OPERATING MODE & PID DEFAULTS (JGB37-545 12V 200 RPM on L298N)
// ============================================================================
// Note: Because L298N drops ~2V, max no-load speed on a 12V supply is ~165-180 RPM.
// Keep PID setpoints <= 150 RPM so the controller retains voltage/PWM headroom.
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
