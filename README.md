# ESP32-S3 (`N16R8`) Dual-Motor Bring-Up & PID Testbench (`2x JGB37-545 DC 12V 200RPM`)

## 1. Serial Port Permissions (Linux)
```bash
chmod +x setup_serial.sh
./setup_serial.sh
```

## 2. Actual Hardware Pin Mapping (`src/config.h`)
- **MCU:** ESP32-S3 DevKit (`N16R8`) with 2 USB-C ports (`USB` native CDC + `UART`/`COM` bridge).
  - **Dual-USB Serial Mirroring:** Firmware outputs logs and accepts commands on **both** USB-C ports simultaneously (`Serial` = USB CDC, `Serial0` = UART0 on `GPIO43/44`) at `115200` baud.
- **L298N Control Pins (Right header near `RX/TX/GND`: `GPIO 1, 2, 42, 41`):**
  - *Note:* On ESP32-S3, UART0 is on `GPIO43/44` (not `GPIO 1/2`), and none of `GPIO 1, 2, 42, 41` are strapping pins or Octal-PSRAM pins (`GPIO 26..37`). No physical wire move is required.
  - **Channel 1 (`OUT1, OUT2` / `ENA`):**
    - `L298N_IN1_PIN` = `GPIO 1`
    - `L298N_IN2_PIN` = `GPIO 2`
    - `L298N_ENA_PIN` = `-1` *(Keep black `ENA` jumper installed on L298N; or set GPIO number if wired to ESP32)*
  - **Channel 2 (`OUT3, OUT4` / `ENB`):**
    - `L298N_IN3_PIN` = `GPIO 42`
    - `L298N_IN4_PIN` = `GPIO 41`
    - `L298N_ENB_PIN` = `-1` *(Keep black `ENB` jumper installed on L298N; or set GPIO number if wired to ESP32)*
- **Encoder Pins (Left header: `GPIO 4, 5, 6, 7`):**
  - **Encoder A:** `GPIO 4` (Phase A), `GPIO 5` (Phase B)
  - **Encoder B:** `GPIO 6` (Phase A), `GPIO 7` (Phase B)

---

## 3. Automatic Boot Self-Test Routine (`MODE_SELF_TEST`)

Immediately after reset/upload (after a 2.0-second Serial stabilization countdown), the firmware automatically runs a 10-step hardware verification loop (`PWM = 180`):
1. **Step 1 (`2.5 s`):** Channel 1 (`OUT1/2`, `GPIO 1/2`) **Forward** | Channel 2 Stop
2. **Step 2 (`1.2 s`):** Both **Stop**
3. **Step 3 (`2.5 s`):** Channel 1 (`OUT1/2`, `GPIO 1/2`) **Reverse** | Channel 2 Stop
4. **Step 4 (`1.2 s`):** Both **Stop**
5. **Step 5 (`2.5 s`):** Channel 2 (`OUT3/4`, `GPIO 42/41`) **Forward** | Channel 1 Stop
6. **Step 6 (`1.2 s`):** Both **Stop**
7. **Step 7 (`2.5 s`):** Channel 2 (`OUT3/4`, `GPIO 42/41`) **Reverse** | Channel 1 Stop
8. **Step 8 (`1.2 s`):** Both **Stop**
9. **Step 9 (`3.0 s`):** **Both Channel 1 & Channel 2 Forward**
10. **Step 10 (`2.0 s`):** Prints `# [SELF-TEST DIAGNOSTIC SUMMARY]` (automatically checking whether both encoders count pulses and whether `EncA` and `EncB` are swapped relative to `CH1` and `CH2`), then repeats.

Every `500 ms`, a `# [HB ...]` heartbeat line prints current PWM duties (`IN[1,2,42,41]`), encoder counts (`cnt`), 50 ms deltas (`d`), filtered RPM (`rpm`), live pin logic levels (`lvl`), and individual edge counts (`edg`) on `GPIO 4, 5, 6, 7`.

---

## 4. Interactive Serial Commands (115200 baud)

Send any command to exit the self-test loop and control/calibrate the motors:

| Command | Description |
| :--- | :--- |
| `stop` | Immediately stop both motors (`MODE_STOP`) |
| `m1` (or `m1=1500`) | **Mode 1 — Open-Loop & Deadzone Sweep:** Step PWM `0 -> 255` (step `10`, hold `1.5 s`), detect `PWM_min` & `RPM_max` (`<= 40 RPM`), auto-recommend `65% RPM_max` setpoint (`20–26 RPM`) |
| `m2` (or `m2=0`, `m2=30`) | **Mode 2 — No-Load Step Response:** Step from `0` (or `30% RPM_max`) to `65% RPM_max`, report **Overshoot (%)**, **Settling Time (s)**, **Ripple (%)**, and **No-Load PWM Headroom** |
| `m3` | **Mode 3 — Load Disturbance Rejection:** Hold steady at `65% RPM_max` (`SP_A=24`, `SP_B=24 RPM`, inside `20–26 RPM`), auto-detect manual load & release cycles and report **Load Recovery Time (s)** |
| `m4` (`m4=ramp`, `m4=sine`) | **Mode 4 — Ramp / Sine Tracking:** Track `35% <-> 75% RPM_max` trapezoidal ramp or sine wave, report **RMS Error**, **Peak PWM saturation check**, and **Phase Lag (ms)** |
| `a` / `b` / `both` | Select active motor (`Motor A only`, `Motor B only`, or `Both A & B`) for tests and tuning |
| `sp=X` (`spa=X`, `spb=X`) | Set target PID RPM on active motor(s) (`sp=0` stops immediately) |
| `kp=X` `ki=X` `kd=X` `ff=X` `dz=X` | Tune PI/PID gains (`Kd=0` by default) and deadzone PWM on active motor(s) |
| `ts=X` / `alpha=X` | Set deterministic sampling period $T_s$ (`50..100 ms`, default `50 ms`) or EMA LPF `alpha` (`0.05..1.0`, default `0.35`) |
| `maxrpm=X` (`maxrpma=X`, `maxrpmb=X`) | Update measured `RPM_max` (`<= 40 RPM`) and auto-recompute `65% RPM_max` setpoint & `Kff` |
| `diag` / `diag=X` (`diaga=X`, `diagb=X`) | **Open-Loop Diagnostic Test Mode** (`PID = OFF`, fixed `PWM = 255` or `X`, logs `dt_ms`, `d_enc`, `edg`, `hz`, `rpm` every `100 ms`) |
| `selftest` (or `test`) | Restart the automatic CH1/CH2 Forward-Stop-Reverse self-test loop |
| `status` / `help` | Print full per-motor configuration & status table, or print command cheat-sheet |
| `zero` -> `caldone=N` | Zero both encoders and compute CPR & direction sign after turning wheels `N` full revolutions |
| `pwm=X` / `pct=X` | Run open-loop PWM `X` (`-255..255`) or percentage (`-100..100%`, default `65.1%` = `PWM 166/255`) |
| `dirflip` (`dirflipa`, `dirflipb`) | Flip encoder direction sign (`+1` <-> `-1`) |
| `hb=1|0` `plot=1|0` `csv=1|0` | Enable/disable 500 ms Heartbeat, 20 Hz Teleplot (`>sp`, `>rpm`, `>pwm`, `>pct`, `>err`), or CSV output |

## System ID `G(s)` + SIMC + Dynamic PID (2026-11-22)

1. `m1` (calibrate deadzone/RPM_max) → 2. `sysid` (bánh quay **tự do**, PWM 110→210) đo FOPDT `G(s)=Kdc·e^(-Ls)/(τs+1)` bằng Smith 2 điểm, tự tính `Kp/Ki/Kd/Kff` theo SIMC cho từng motor và lưu NVS → 3. `m2` / `m3` kiểm chứng.

| Lệnh | Chức năng |
| :--- | :--- |
| `sysid` | Nhận dạng `G(s)` + auto-tune SIMC |
| `dyn=1\|0` | Dynamic gain zones + inverse `G(s)` feedforward |
| `lambda=X` | Tỉ số `λ/τ` (0.4..2.0, mặc định 1.0), tự tính lại gain |
| `desat=1\|0` | Governor chống kẹt `PWM ≥ 225` khi không tải (chỉ ở `m3`) |

Back-calculation anti-windup (`PID_BACKCALC_KB = 10 s⁻¹`) luôn bật. `Kp0` bị chặn `SIMC_KP_MAX = 5.0` để không khuếch đại nhiễu lượng tử hóa encoder.
