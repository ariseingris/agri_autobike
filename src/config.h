#pragma once

#include <stdint.h>

// ============================================================================
// 1. PIN CONFIGURATION — ESP32-S3 (N16R8) + L298N + 2x JGB37-545 (12V 200RPM)
// ============================================================================
// Physical wiring matched to your board:
// - Right header (near RX/TX/GND): GPIO 1, 2, 42, 41 -> L298N IN1, IN2, IN3, IN4
//   (Note: On ESP32-S3, UART0 is on GPIO43/44, so GPIO 1, 2, 42, 41 are 100%
//    safe regular GPIOs with no UART0, strapping-pin, or Octal-PSRAM conflict).
// - Left header: GPIO 4, 5, 6, 7 -> 2x Quadrature Encoders (4 & 5, 6 & 7).
// - L298N Enable (ENA / ENB): Keep the 2 black jumpers installed on ENA & ENB.
//   If you removed the jumpers and wired ENA/ENB to ESP32 GPIOs, set their GPIO
//   numbers in L298N_ENA_PIN / L298N_ENB_PIN below (otherwise leave at -1).

// --- Channel 1 (L298N OUT1 & OUT2 — connected to Motor on Channel A) ---
constexpr int L298N_IN1_PIN = 1;
constexpr int L298N_IN2_PIN = 2;
constexpr int L298N_ENA_PIN = -1;      // -1 = ENA jumper installed on L298N
constexpr int ENCODER_A_CHA_PIN = 4;   // Left header GPIO 4
constexpr int ENCODER_A_CHB_PIN = 5;   // Left header GPIO 5

// --- Channel 2 (L298N OUT3 & OUT4 — connected to Motor on Channel B) ---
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
constexpr uint32_t HEARTBEAT_INTERVAL_MS = 500;     // 500 ms diagnostic log on Serial
constexpr uint32_t ENCODER_GLITCH_FILTER_US = 15;   // Ignore edges <15 us apart

// Start with clean human-readable 500ms Heartbeat logs (send `plot=1` for Teleplot)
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
// 4. BOOT SELF-TEST & PID DEFAULTS (2x JGB37-545 12V 200 RPM on L298N)
// ============================================================================
// When AUTO_SELF_TEST_ON_BOOT = true, the board automatically runs a clear
// Forward -> Stop -> Reverse test on Channel 1 (GPIO 1/2), then Channel 2
// (GPIO 42/41), then Both Channels right after reset so you can verify motor
// movement and encoder pulses immediately without typing any Serial command.
constexpr bool AUTO_SELF_TEST_ON_BOOT = true;
constexpr int SELF_TEST_PWM = 180;             // ~70% duty cycle for unmistakable motion

constexpr bool PID_CONTROL_ENABLED = false;
constexpr double PID_SETPOINT_RPM = 120.0;

constexpr double PID_KP = 1.10;
constexpr double PID_KI = 2.20;
constexpr double PID_KD = 0.03;
constexpr double PID_KFF = 0.95;
constexpr int MOTOR_DEADZONE_PWM = 35;
constexpr double RPM_LPF_ALPHA = 0.35;

constexpr double PID_INTEGRAL_LIMIT = 200.0;
constexpr int PID_PWM_MIN = -255;
constexpr int PID_PWM_MAX = 255;

constexpr int MOTOR_RUN_PWM = 170;
constexpr int MOTOR_RUN_DIRECTION = 1;
