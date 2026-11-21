# ESP32-S3 Motor Encoder Calibration & Speed PID Testbench (`JGB37-545 DC 12V 200RPM`)

## 1. Serial Port Permissions (Linux)
```bash
chmod +x setup_serial.sh
./setup_serial.sh
```

## 2. Hardware Specifications & Wiring (Motor A)
- **Motor:** **JGB37-545 DC 12 V, rated no-load speed 200 RPM**
  - **Gearbox ratio:** `30:1` (`ENCODER_GEAR_RATIO = 30.0`, 6,000 RPM 545 core stepped down to 200 RPM)
  - **Hall Quadrature Encoder:** Typically `16 PPR` (`960.0` counts/rev at 2× decoding) or `11 PPR` (`660.0` counts/rev at 2× decoding) or `13 PPR` (`780.0` counts/rev). Pre-configured to `16 PPR * 2 * 30 = 960.0 CPR` in `src/config.h` and verifiable in 10 seconds via Serial (`zero` -> 1 hand turn -> `caldone=1`).
  - **L298N Voltage Drop & Current Note:** Because the L298N BJT H-bridge drops ~1.8–2.2 V, a 12 V 200 RPM motor receives ~10 V at `PWM = 255` (~165–180 RPM effective max no-load speed). Keep closed-loop PID setpoints **$\le 150\text{ RPM}$** so the PID loop retains PWM headroom under load. Also monitor L298N heatsink temperature (the 545 motor has ~1.5–2 A loaded current and 4–6 A stall current vs. L298N's 2 A/channel continuous rating).
- **Pinout:**
  - **ESP32-S3 GPIO8** -> L298N `IN1`
  - **ESP32-S3 GPIO3** -> L298N `IN2` *(Note: GPIO3 is a strapping pin; ensure L298N does not pull it high on boot)*
  - **L298N `ENA`:** Keep the `ENA` jumper installed (2 kHz LEDC PWM is applied directly to `IN1`/`IN2`)
  - **Motor leads:** Connect to L298N `OUT1` and `OUT2`
  - **Power:** Connect external 12 V supply to L298N `12V`/`VMS`, and connect **ESP32 GND and L298N GND together**.
  - **Encoder Channel A** -> ESP32-S3 `GPIO6`
  - **Encoder Channel B** -> ESP32-S3 `GPIO7`
  - **Encoder Power:** 3.3 V-compatible signals and common `GND` with ESP32.

---

## 3. Step-by-Step Calibration & Stability Test Procedure (No Reflash Needed)

Open Serial Monitor or Teleplot at **115200 baud** (line ending: `Newline` or `Both NL & CR`).
With `ENCODER_PPR = 16.0` and `ENCODER_GEAR_RATIO = 30.0` (`CPR = 960.0`), the board starts in open-loop mode at `PWM = 150` and streams 20 Hz Teleplot RPM data immediately.

### Step 1 — Verify Exact Encoder CPR & Direction Sign (15 seconds)
Even though `960.0` CPR is preloaded, verify whether your JGB37-545 batch uses a `16`, `13`, or `11` PPR magnetic disc:
1. Send `zero` over Serial (stops motor and resets `encoder_count = 0`).
2. Mark the wheel/output shaft and turn it **forward** by hand **1 full revolution** (or **5 full revolutions**).
3. Send `caldone=1` (or `caldone=5`).
   - Firmware prints the exact measured CPR (e.g., `~960` for 16 PPR, `~780` for 13 PPR, or `~660` for 11 PPR) and sets `countsPerRev` and `encoderDirectionSign` automatically.

### Step 2 — Open-Loop Motor & Polarity Check
1. Send `pwm=150`, then `pwm=255`.
   - Confirm `>rpm_filt` is **positive** (if negative, send `dirflip`) and reaches ~165–190 RPM at `pwm=255`.
2. Send `stop`.

### Step 3 — Closed-Loop PID & Automated Stability Test
1. Send `sp=120` (or `pid`) to enter closed-loop PID control at 120 RPM.
   - *Safety guard:* If encoder feedback is inverted (positive feedback), the firmware detects it within 0.5 s, stops the motor automatically, and prompts you to run `dirflip`.
2. Send `autotest` (or `step=120`) to run the automated 5-stage step-response test (`0 -> 80 -> 140 -> 80 -> 0 RPM`).
   - At the end of each stage, firmware prints a `# [STEP REPORT]` line with:
     - **Steady-state mean RPM & steady-state error (`ss_err`)** — target `<= 5 RPM`
     - **Overshoot %** — target `<= 15%`
     - **Settling time (`settle`)** — target `<= 1500 ms`
     - **`PASS` / `CHECK_TUNING` verdict**
3. **Load disturbance check:** While holding `sp=120`, gently load the wheel shaft and release. Verify PWM increases to hold speed and recovers smoothly without oscillation.

### Step 4 — Fine-Tuning Live (If Needed)
- `kp=1.1` — Proportional gain
- `ki=2.2` — Integral gain
- `kd=0.03` — Derivative-on-measurement gain
- `ff=0.95` — Velocity feedforward (`PWM / RPM`)
- `dz=35` — Minimum deadzone PWM to overcome 545 + 30:1 gearbox stiction
- `alpha=0.35` — RPM low-pass filter weight (`0.05..1.0`)

---

## 4. Serial Command Reference

| Command | Description |
| :--- | :--- |
| `help` or `?` | Print command cheat-sheet |
| `status` | Print mode, CPR, direction sign, encoder count, RPM, PWM, and PID gains |
| `stop` | Stop motor immediately and reset PID (`MODE_STOP`) |
| `zero` | Zero encoder count and stop motor to start hand calibration (`MODE_CALIBRATE`) |
| `caldone=N` | Compute CPR & direction sign after turning output shaft `N` full turns |
| `cpr=X` | Set output-shaft Counts Per Revolution directly (e.g. `cpr=960` or `cpr=660`) |
| `ppr=X` / `gear=Y` | Set motor-shaft PPR (`16`, `13`, `11`) and gearbox ratio (`30`) |
| `dir=1` / `dir=-1` / `dirflip` | Set or flip encoder direction sign |
| `pwm=X` | Run open-loop at signed PWM `X` (`-255..255`) |
| `pid` | Enter closed-loop PID mode at current setpoint |
| `sp=X` | Set target RPM `X` (automatically enters `MODE_PID` if `cpr > 0`) |
| `kp=X` `ki=X` `kd=X` `ff=X` `dz=X` `alpha=X` | Live-tune PID gains, feedforward, deadzone, and filter |
| `autotest` | Run 5-stage step response test (`0 -> 80 -> 140 -> 80 -> 0 RPM`) and print report |
| `step=X` | Run custom step test around `X` RPM and print report |
| `plot=1` / `plot=0` | Enable or disable 20 Hz Teleplot streaming (`>setpoint`, `>rpm_filt`, `>pwm`, etc.) |
