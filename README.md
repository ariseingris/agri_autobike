# ESP32-S3 Motor Encoder Calibration & Speed PID Testbench

## 1. Serial Port Permissions (Linux)
```bash
chmod +x setup_serial.sh
./setup_serial.sh
```

## 2. Wiring (Motor A — L298N + Quadrature Encoder)
- **Motor:** DC 12 V, rated speed 280 RPM
- **ESP32-S3 GPIO8** -> L298N `IN1`
- **ESP32-S3 GPIO3** -> L298N `IN2` *(Note: GPIO3 is a strapping pin; ensure L298N does not pull it high on boot)*
- **L298N `ENA`:** Keep the `ENA` jumper installed (2 kHz LEDC PWM is applied directly to `IN1`/`IN2`)
- **Motor leads:** Connect to L298N `OUT1` and `OUT2`
- **Power:** Connect external 12 V supply to L298N `12V`/`VMS`, and connect **ESP32 GND and L298N GND together**. Never power the motor from ESP32 3.3 V / 5 V pins.
- **Encoder Channel A** -> ESP32-S3 `GPIO6`
- **Encoder Channel B** -> ESP32-S3 `GPIO7`
- **Encoder Power:** 3.3 V-compatible signals and common `GND` with ESP32.

---

## 3. Step-by-Step Calibration & Stability Test Procedure (No Reflash Needed)

Open Serial Monitor or Teleplot at **115200 baud** (line ending: `Newline` or `Both NL & CR`).
When `ENCODER_COUNTS_PER_OUTPUT_REV` is `0.0` in `src/config.h`, the board boots safely into **`CALIBRATE`** mode with the motor stopped.

### Step 1 — Calibrate Encoder CPR & Direction Sign by Hand
1. Send `zero` over Serial (resets `encoder_count = 0` and keeps motor stopped).
2. Mark the wheel/output shaft and turn it **forward** by hand **1 full revolution** (or **5 full revolutions** for higher accuracy).
   - Check that `>encoder_count` changes smoothly in Teleplot / `status`.
3. Send `caldone=1` (or `caldone=5` if you turned it 5 times).
   - Firmware automatically calculates `countsPerRev (CPR)` and `encoderDirectionSign` (`+1` or `-1`), activates RPM calculation (`rpm_valid = 1`), and prints the exact lines to paste into `src/config.h` later.
   - *(Alternative: if you already know CPR, just send `cpr=468` directly).*

### Step 2 — Open-Loop Motor & Polarity Verification
1. Send `pwm=100`, then `pwm=150`, then `pwm=255`.
   - Verify the wheel spins smoothly in the forward direction and check the maximum unloaded RPM at `pwm=255`.
   - If `>rpm` is **negative** when `pwm` is **positive**, send `dirflip` (firmware will also warn you automatically).
2. Test reverse with `pwm=-150`, then stop with `stop`.

### Step 3 — Closed-Loop PID & Automated Stability Test
1. Send `sp=120` (or `pid`) to enter closed-loop PID control at 120 RPM.
   - *Safety guard:* If encoder feedback is inverted (positive feedback), the firmware detects it within 0.5 s, stops the motor automatically, and prompts you to run `dirflip`.
2. Send `autotest` (or `step=150`) to run the automated 5-stage step-response test (`0 -> 100 -> 180 -> 100 -> 0 RPM`).
   - At the end of each stage, firmware prints a `# [STEP REPORT]` line with:
     - **Steady-state mean RPM & steady-state error (`ss_err`)** — target `<= 5 RPM`
     - **Overshoot %** — target `<= 15%`
     - **Settling time (`settle`)** — target `<= 1500 ms`
     - **`PASS` / `CHECK_TUNING` verdict**
3. **Load disturbance check:** While holding `sp=120`, gently pinch/load the wheel shaft with your fingers and release. Verify PWM increases to hold speed and recovers smoothly without oscillation.

### Step 4 — Fine-Tuning Live (If Needed)
Adjust parameters live over Serial without reflashing:
- `kp=0.8` — Proportional gain (increase for faster response; decrease if oscillating at high frequency)
- `ki=1.8` — Integral gain ( eliminates steady-state error; decrease if slow hunting/overshoot occurs)
- `kd=0.02` — Derivative-on-measurement gain (damps overshoot without setpoint kick)
- `ff=0.55` — Velocity feedforward (`PWM / RPM`; set roughly to `150 / measured_rpm_at_pwm_150`)
- `dz=30` — Minimum deadzone PWM to overcome gearbox stiction
- `alpha=0.35` — RPM low-pass filter weight (`0.05..1.0`)

Once happy with the values, copy the printed `ENCODER_CPR_OVERRIDE`, `ENCODER_DIRECTION_SIGN`, and PID gains into `src/config.h` and set `PID_CONTROL_ENABLED = true`.

---

## 4. Serial Command Reference

| Command | Description |
| :--- | :--- |
| `help` or `?` | Print command cheat-sheet |
| `status` | Print mode, CPR, direction sign, encoder count, RPM, PWM, and PID gains |
| `stop` | Stop motor immediately and reset PID (`MODE_STOP`) |
| `zero` | Zero encoder count and stop motor to start hand calibration (`MODE_CALIBRATE`) |
| `caldone=N` | Compute CPR & direction sign after turning output shaft `N` full turns |
| `cpr=X` | Set output-shaft Counts Per Revolution directly |
| `ppr=X` / `gear=Y` | Set motor-shaft PPR and gearbox ratio |
| `dir=1` / `dir=-1` / `dirflip` | Set or flip encoder direction sign |
| `pwm=X` | Run open-loop at signed PWM `X` (`-255..255`) |
| `pid` | Enter closed-loop PID mode at current setpoint |
| `sp=X` | Set target RPM `X` (automatically enters `MODE_PID` if `cpr > 0`) |
| `kp=X` `ki=X` `kd=X` `ff=X` `dz=X` `alpha=X` | Live-tune PID gains, feedforward, deadzone, and filter |
| `autotest` | Run 5-stage step response test (`0 -> 100 -> 180 -> 100 -> 0 RPM`) and print report |
| `step=X` | Run custom step test around `X` RPM and print report |
| `plot=1` / `plot=0` | Enable or disable 20 Hz Teleplot streaming (`>setpoint`, `>rpm_filt`, `>pwm`, etc.) |
