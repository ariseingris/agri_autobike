#pragma once

#include <stdint.h>

// ============================================================================
// 1. PIN CONFIGURATION — ESP32-S3 (N16R8) + L298N + 2x JGB37-545
// ============================================================================
// Physical wiring matched to your board (DO NOT CHANGE):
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
// 2. PWM & TIMING CONFIGURATION (Ts = 50 ms - 100 ms for Low-RPM Pulse Density)
// ============================================================================
constexpr int PWM_CHANNEL_IN1 = 0;
constexpr int PWM_CHANNEL_IN2 = 1;
constexpr int PWM_CHANNEL_IN3 = 2;
constexpr int PWM_CHANNEL_IN4 = 3;
constexpr int PWM_FREQUENCY_HZ = 2000;   // 2 kHz suits L298N BJT switching speed
constexpr int PWM_RESOLUTION_BITS = 8;   // Duty range: 0..255

// Deterministic sampling period Ts: 50 ms - 100 ms (10-20 Hz) tuned for <=40 RPM
// encoder pulse density to minimize quantization ripple. Configurable via 'ts=50..100'.
constexpr uint32_t DEFAULT_SAMPLE_TIME_MS = 50;               // 50 ms (20 Hz default)
constexpr uint32_t MIN_SAMPLE_TIME_MS = 50;                   // 50 ms (20 Hz max)
constexpr uint32_t MAX_SAMPLE_TIME_MS = 100;                  // 100 ms (10 Hz min)
constexpr uint32_t RPM_SAMPLE_TIME_US = DEFAULT_SAMPLE_TIME_MS * 1000UL;
constexpr uint32_t TELEMETRY_INTERVAL_US = 50000;             // 50 ms (20 Hz Teleplot stream)
constexpr uint32_t DIAG_LOG_INTERVAL_MS = 100;                // 100 ms (10 Hz Diagnostic log)
constexpr uint32_t HEARTBEAT_INTERVAL_MS = 500;               // 500 ms status summary
// ESP32-S3 Hardware PCNT APB glitch filter threshold (10-bit: 0..1023 APB clock cycles @ 80 MHz).
// 1000 cycles = 12.5 us symmetric hardware glitch rejection before quadrature state machine.
constexpr uint16_t ENCODER_PCNT_FILTER_APB_CYCLES = 1000;

#ifndef DEBUG_PLOT
#define DEBUG_PLOT 1
#endif

// IMPORTANT HARDWARE FACT:
// The board's UART/COM USB-C port uses a WCH CH343 bridge (USB ID 1a86:55d3), which
// enumerates on Linux as /dev/ttyACM0 via cdc_acm and connects to ESP32-S3 UART0 (Serial0).
// Therefore, Teleplot MUST always be mirrored to Serial0 (with a 2048-byte async TX ringbuffer).
constexpr bool MIRROR_TELEPLOT_TO_UART0 = true;

// Keep GPIO pin scanner OFF by default so unused pins (and strapping pins) are not pulled up.
constexpr bool ENABLE_CANDIDATE_PIN_SCANNER = false;

// 100% Pure Hall Quadrature measurement policy:
// No synthetic Load-Pulse Fallback is permitted. If encoder pulses are missing while
// PWM is driven above stiction, the firmware reports an explicit ENCODER/STALL fault.
constexpr int ENCODER_FAULT_MIN_PWM = 100;        // Minimum |PWM| to check for missing pulses / stall
constexpr double ENCODER_FAULT_WARN_SEC = 1.0;    // 1.0 s with 0 pulses while driven -> WARN FAULT
constexpr double ENCODER_FAULT_HALT_SEC = 3.0;    // 3.0 s continuous 0 pulses in closed-loop PID -> SAFE HALT (PWM=0)

// ============================================================================
// 3. MOTOR, ENCODER & GEARBOX (Actual Measured No-Load Speed <= 40 RPM @ PWM=255)
// ============================================================================
constexpr double MOTOR_RATED_RPM = 40.0;
constexpr double ENCODER_PPR = 16.0;           // 16.0 (or 11.0 / 13.0 depending on batch)
constexpr double ENCODER_DECODE_FACTOR = 4.0;  // 4x hardware PCNT quadrature decoding (both edges of ChA & ChB)
constexpr double ENCODER_GEAR_RATIO = 30.0;    // Default gear ratio factor (1920 CPR nominal @ 4x)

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
// 4. NON-SATURATED OPERATING ZONE (60%-75% PWM) & LOW-RPM PI CONFIGURATION
// ============================================================================
// Provisional bench defaults (assuming default 1920 CPR @ 4x PCNT; auto-updated & saved to NVS
// after Mode 1 'm1' sweep; physical CPR & L298N supply voltage vs 200 RPM rated spec
// remain to be verified via 'zero -> caldone=N' and multimeter check):
// - Motor A default: RPM_max = 36.0 RPM -> 65% Target SP_A = 23.5 RPM (Kff_A = 7.064)
// - Motor B default: RPM_max = 31.0 RPM -> 65% Target SP_B = 20.0 RPM (Kff_B = 8.300)
// - Steady-state no-load PWM: 65% * 255 = 166/255 (inside 150-190 / 60%-75%),
//   leaving ~35% (+89 PWM) headroom up to 255 for external load compensation.
constexpr bool AUTO_SELF_TEST_ON_BOOT = false;
constexpr bool AUTO_LOCK_70PCT_BASELINE_RPM = false;

constexpr int MOTOR_RUN_PWM = static_cast<int>(0.65 * 255.0 + 0.5);  // 166 (65% * 255 for both Motor A & B)
constexpr double MOTOR_DEFAULT_POWER_PCT =
    (static_cast<double>(MOTOR_RUN_PWM) / 255.0) * 100.0;            // 166 / 255 = 65.1% (exact match to PWM)
constexpr int SELF_TEST_PWM = MOTOR_RUN_PWM;
constexpr int DIAG_DEFAULT_PWM = 255;
constexpr int MOTOR_RUN_DIRECTION = 1;

constexpr bool PID_CONTROL_ENABLED = true;

// Per-motor default max RPM, breakaway stiction PWM, & nominal ~65% PWM setpoints
// (Auto-overwritten in NVS Flash whenever a valid Mode 1 'm1' sweep completes)
constexpr double MOTOR_A_MAX_RPM = 36.0;
constexpr double MOTOR_B_MAX_RPM = 31.0;
constexpr int MOTOR_A_STICTION_PWM = 50;          // Measured M1 breakaway stiction on Motor A (19.6%)
constexpr int MOTOR_B_STICTION_PWM = 50;          // Measured M1 breakaway stiction on Motor B (19.6%)
constexpr int MOTOR_A_NOMINAL_PWM = MOTOR_RUN_PWM; // 166 / 255 (65.1% no-load baseline for Motor A)
constexpr int MOTOR_B_NOMINAL_PWM = MOTOR_RUN_PWM; // 166 / 255 (65.1% no-load baseline for Motor B)
constexpr double TARGET_HEADROOM_RATIO = 0.65;    // 65% of RPM_max

constexpr double PID_SETPOINT_RPM_A = 23.5;       // ~65% of 36.0 RPM (maps to PWM ~166 on Motor A)
constexpr double PID_SETPOINT_RPM_B = 20.0;       // ~65% of 31.0 RPM (maps to PWM ~166 on Motor B)
constexpr double PID_SETPOINT_RPM = PID_SETPOINT_RPM_A;

// Default PI controller gains (Kd = 0.0 initially to avoid encoder quantization noise;
// tuned so 0.625 RPM/count quantization @ 1920 CPR, 50 ms does not cause self-induced PWM hunting at no-load)
constexpr double PID_KP_A = 1.50;
constexpr double PID_KI_A = 4.20;
constexpr double PID_KD_A = 0.00;
constexpr double PID_KFF_A = static_cast<double>(MOTOR_A_NOMINAL_PWM) / PID_SETPOINT_RPM_A; // 166 / 23.5 = 7.064

constexpr double PID_KP_B = 1.40;
constexpr double PID_KI_B = 4.00;
constexpr double PID_KD_B = 0.00;
constexpr double PID_KFF_B = static_cast<double>(MOTOR_B_NOMINAL_PWM) / PID_SETPOINT_RPM_B; // 166 / 20.0 = 8.300

constexpr double PID_KP = PID_KP_A;
constexpr double PID_KI = PID_KI_A;
constexpr double PID_KD = 0.00;
constexpr double PID_KFF = PID_KFF_A;

constexpr int MOTOR_DEADZONE_PWM = 25;            // Dynamic Coulomb running floor (breakaway stiction is tracked separately)
constexpr double RPM_LPF_ALPHA = 0.35;            // Single-stage low-latency EMA LPF (0.05..1.0, tau ~ 93 ms @ Ts=50ms)

// Optional 1D Adaptive Velocity Kalman Filter (OFF by default so only 1 lightweight EMA stage runs;
// if enabled via 'kf=1', it replaces EMA rather than cascading 2 filters in series)
constexpr bool ENABLE_KALMAN_FILTER = false;
constexpr double KALMAN_PROCESS_NOISE_Q = 0.20;   // Process noise variance Q (tunable via 'kfq=X')
constexpr double KALMAN_MEASUREMENT_NOISE_R = 2.50; // Measurement quantization variance R (tunable via 'kfr=X')

// --- Open-Loop FOPDT Plant ID G(s)=Kdc*e^(-Ls)/(tau*s+1) + SIMC auto-tune + Dynamic PID + Saturation Monitor ---
constexpr bool ENABLE_DYNAMIC_PID = true;         // 'dyn=1|0': dynamic gain zones + inverse G(s) feedforward
constexpr bool ENABLE_DESAT_GOVERNOR = false;     // 'desat=1|0': saturation warning monitor only (never mutates user Setpoint)
constexpr double IMC_LAMBDA_RATIO = 1.0;          // lambda = max(IMC_LAMBDA_MIN_S, ratio * tau) ('lambda=X', 0.4..2.0)
constexpr double IMC_LAMBDA_MIN_S = 0.18;
constexpr double SIMC_KP_MAX = 5.0;               // PWM/RPM cap (limits encoder-quantization noise amplification)
constexpr double SIMC_KD_MAX = 0.5;
constexpr int SYSID_PWM_LOW = 110;                // Open-loop step: 110 -> 210 (linear region, above stiction)
constexpr int SYSID_PWM_HIGH = 210;
constexpr uint32_t SYSID_LOW_HOLD_MS = 2500;
constexpr uint32_t SYSID_HIGH_HOLD_MS = 3000;
constexpr double PID_BACKCALC_KB = 10.0;          // Back-calculation anti-windup gain [1/s]
constexpr double DESAT_PWM_THRESHOLD = 225.0;     // |PWM| above this (no load) counts as saturated
constexpr double DESAT_HOLD_S = 1.5;

constexpr double PID_INTEGRAL_LIMIT = 220.0;
constexpr int PID_PWM_MIN = -255;
constexpr int PID_PWM_MAX = 255;

// ============================================================================
// 5. INDUSTRIAL TEST SUITE PARAMETERS & PASS/FAIL BENCHMARKS
// ============================================================================
// Mode 1: Open-Loop & Deadzone Sweep (0 -> 255 in steps of 10, hold 1.5 s each)
constexpr int M1_PWM_STEP = 10;
constexpr uint32_t M1_STEP_HOLD_MS = 1500;
constexpr double M1_DEADZONE_RPM_THRESHOLD = 0.8;

// Mode 2: No-Load Step Response (0 or 30% RPM_max -> 65% RPM_max)
constexpr uint32_t M2_PRESTEP_HOLD_MS = 1800;
constexpr uint32_t M2_STEP_EVAL_MS = 4500;
constexpr double M2_SETTLING_BAND_RATIO = 0.05;   // +/- 5% settling band

// Mode 4: Ramp / Sine Tracking (35% <-> 75% of RPM_max)
constexpr double M4_MIN_RPM_RATIO = 0.35;         // 35% of RPM_max
constexpr double M4_MAX_RPM_RATIO = 0.75;         // 75% of RPM_max
constexpr uint32_t M4_DEFAULT_PERIOD_MS = 6000;   // 6.0 s wave period

// Pass/Fail Benchmarks
constexpr double BENCH_MAX_OVERSHOOT_PCT = 15.0;  // Target: < 10% - 15%
constexpr double BENCH_MIN_SETTLE_S = 0.30;       // Target: 0.3 - 1.0 s
constexpr double BENCH_MAX_SETTLE_S = 1.00;
constexpr double BENCH_MIN_RECOVERY_S = 0.20;     // Target: 0.2 - 0.6 s
constexpr double BENCH_MAX_RECOVERY_S = 0.60;
constexpr double BENCH_MAX_RIPPLE_PCT = 8.0;      // Target: +/- 3% - 8%
constexpr int BENCH_MIN_NOLOAD_PWM = 150;         // Target: 150 - 190 (60% - 75%)
constexpr int BENCH_MAX_NOLOAD_PWM = 190;
