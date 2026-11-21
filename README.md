# ESP32-S3 Dual-Motor Encoder Calibration & Speed PID Testbench (`2x JGB37-545 DC 12V 200RPM`)

## 1. Serial Port Permissions (Linux)
```bash
chmod +x setup_serial.sh
./setup_serial.sh
```

## 2. Hardware Specifications & Wiring (`Motor A` + `Motor B`)
- **Motors:** **2x JGB37-545 DC 12 V, rated no-load speed 200 RPM**
  - **Gearbox ratio:** `30:1` (`ENCODER_GEAR_RATIO = 30.0`, 6,000 RPM 545 core stepped down to 200 RPM)
  - **Hall Quadrature Encoders:** Defaulted to `16 PPR * 2x * 30 = 960.0` counts/rev (or `660.0` for 11 PPR / `780.0` for 13 PPR). Verify both wheels in 15 seconds via Serial (`zero` -> turn wheels -> `caldone=1`).
  - **L298N Voltage Drop & Current Note:** Because the L298N BJT H-bridge drops ~1.8–2.2 V, a 12 V 200 RPM motor reaches ~165–180 RPM effective max no-load speed at `PWM = 255`. Keep closed-loop PID setpoints **$\le 150\text{ RPM}$**.
- **Default Pinout in `src/config.h` (edit lines 13–23 to match your wiring):**
  - **Motor A (Left / L298N OUT1 & OUT2, ENA jumper installed):**
    - `L298N_IN1_PIN` = `GPIO8`
    - `L298N_IN2_PIN` = `GPIO3` *(strapping pin — change to a safe GPIO like `10` if convenient)*
    - `ENCODER_A_CHA_PIN` = `GPIO6`
    - `ENCODER_A_CHB_PIN` = `GPIO7`
  - **Motor B (Right / L298N OUT3 & OUT4, ENB jumper installed):**
    - `L298N_IN3_PIN` = `GPIO46` *(strapping pin — change to a safe GPIO like `11` if convenient)*
    - `L298N_IN4_PIN` = `GPIO9`
    - `ENCODER_B_CHA_PIN` = `GPIO4`
    - `ENCODER_B_CHB_PIN` = `GPIO5`

---

## 3. Step-by-Step Calibration & Stability Test Procedure (No Reflash Needed)

Open Serial Monitor or Teleplot at **115200 baud** (`Newline` enabled). Both motors boot safely **stopped** (`CALIBRATE` mode).

### Step 1 — Calibrate Both Encoders by Hand
1. Send `zero` (stops both motors and zeroes `enc_a` and `enc_b`).
2. Turn **Wheel A** and **Wheel B** forward by hand **1 full revolution** (or **5 full revolutions**).
3. Send `caldone=1` (or `caldone=5`).
   - *(Or calibrate one wheel at a time with `zero` -> turn Wheel A -> `caldonea=1`, then `zero` -> turn Wheel B -> `caldoneb=1`).*
   - Firmware prints measured `CPR_A`, `DIR_A`, `CPR_B`, `DIR_B` and the exact lines to paste into `src/config.h`.

### Step 2 — Verify Open-Loop Spin & Polarity (`Motor A` and `Motor B`)
1. Test Motor A alone: send `pwma=150` -> verify Wheel A spins forward and `>rpm_filt_a` is **positive** (if negative, send `dirflipa`).
2. Test Motor B alone: send `pwmb=150` -> verify Wheel B spins forward and `>rpm_filt_b` is **positive** (if negative, send `dirflipb`).
3. Test both together at max PWM: send `pwm=255` -> note max unloaded RPM of both wheels (~165–185 RPM), then send `stop`.

### Step 3 — Closed-Loop PID & Automated Stability Test
1. Send `sp=120` (or `spa=120` / `spb=120`) to run closed-loop PID on both wheels.
2. Send `autotest` (tests both wheels together) or `autotesta` / `autotestb` (one wheel at a time) through the 5-stage profile (`0 -> 80 -> 140 -> 80 -> 0 RPM`).
   - Firmware prints `# [STEP REPORT A]` and `# [STEP REPORT B]` at each step with steady-state mean RPM, steady-state error (`ss_err`), overshoot %, settling time (`settle`), and `PASS` / `CHECK_TUNING`.

---

## 4. Serial Command Reference

| Command | Description |
| :--- | :--- |
| `help` / `status` / `stop` | Show command cheat-sheet, dual-motor status table, or stop both motors |
| `zero` | Zero both encoder counts and stop both motors (`MODE_CALIBRATE`) |
| `caldone=N` (`caldonea=N`, `caldoneb=N`) | Compute CPR & direction sign after `N` full hand turns (both / A / B) |
| `cpr=X` (`cpra=X`, `cprb=X`) | Set output-shaft CPR directly for both, Motor A, or Motor B |
| `dirflip` (`dirflipa`, `dirflipb`) | Flip encoder direction sign for both, Motor A, or Motor B |
| `pwm=X` (`pwma=X`, `pwmb=X`) | Run open-loop at signed PWM `X` (`-255..255`) on both, Motor A, or Motor B |
| `pid` / `sp=X` (`spa=X`, `spb=X`) | Run closed-loop PID at target RPM `X` on both, Motor A, or Motor B |
| `kp=X` `ki=X` `kd=X` `ff=X` `dz=X` `alpha=X` | Tune PID for both motors (append `a` or `b` e.g. `kpa=`, `kpb=`, `ffa=`, `ffb=`, `dza=`, `dzb=` for per-wheel tuning) |
| `autotest` (`autotesta`, `autotestb`, `step=X`) | Run 5-stage PID step test (`0 -> 80 -> 140 -> 80 -> 0 RPM`) on both / A / B |
| `plot=1` / `plot=0` | Enable or disable 20 Hz Teleplot streaming |
