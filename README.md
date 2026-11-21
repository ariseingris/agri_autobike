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
| `selftest` (or `test`) | Restart the automatic CH1/CH2 Forward-Stop-Reverse self-test loop |
| `stop` / `status` / `help` | Stop both motors, print full status table, or print command cheat-sheet |
| `zero` | Stop motors and zero both encoders to start hand CPR calibration |
| `caldone=N` (`caldonea=N`, `caldoneb=N`) | Compute CPR & direction sign after turning wheels `N` full revolutions |
| `pwm=X` (`pwma=X`, `pwmb=X`) | Run open-loop PWM `X` (`-255..255`) on both, Channel 1 (`A`), or Channel 2 (`B`) |
| `sp=X` (`spa=X`, `spb=X`) | Run closed-loop PID at target RPM `X` (`<= 150 RPM`) on both, A, or B |
| `dirflip` (`dirflipa`, `dirflipb`) | Flip encoder direction sign (`+1` <-> `-1`) |
| `autotest` (`autotesta`, `autotestb`) | Run 5-stage PID step-response test (`0 -> 80 -> 140 -> 80 -> 0 RPM`) |
| `hb=1` / `hb=0` | Enable or disable 500 ms human-readable Heartbeat logs (default `ON`) |
| `plot=1` / `plot=0` | Enable or disable 20 Hz Teleplot graph streaming (default `OFF`) |
