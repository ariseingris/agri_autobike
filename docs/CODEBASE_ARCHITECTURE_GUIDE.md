# Tổng hợp Kiến trúc Codebase & Giải thích Từng File / Function (`pid_test`)

> **Dự án:** `pid_test` — Firmware Testbench Điều khiển PID 2 Động cơ (`ESP32-S3 N16R8 + L298N + 2× JGB37-545`) thuộc hệ sinh thái **Agri Autobike**.
> **Nguyên tắc thiết kế cốt lõi:** (1) **Đo thật 100% — 0% "code fake"** bằng ngoại vi phần cứng `PCNT` 4× Quadrature; (2) **Bù lực tỉ lệ mượt** (duy trì nền `~65% PWM`, tăng/giảm êm theo lực cản, không giật kịch `255`); (3) **An toàn phần cứng** (`Safe-Halt` khi mất xung `3.0 s` hoặc ngược cực `0.3 s`).
> **Ký hiệu đọc nhanh:** Các file/hàm được gắn dấu **⭐** là phần **QUAN TRỌNG NHẤT** quyết định luồng chạy chính, chất lượng đo vận tốc và độ mượt PID.

---

## 1. Tổng quan Kiến trúc & Luồng Thực thi Chính

Firmware được chia module thành **7 file `.cpp` biên dịch**, **6 file `.h`** và **2 file cấu hình môi trường**:

```mermaid
flowchart TD
    Boot["setup() trong main.cpp"] --> Loop["loop() chạy liên tục"]
    Loop --> Input["pollSerialInput() + pollBootButton() (cli_telemetry.cpp)"]
    Loop --> Tick{"Đủ chu kỳ Ts = 50 ms?"}
    Tick -- "Có (20 Hz)" --> Ctrl["⭐ runControlTick(dt, nowMs)"]
    Ctrl --> Snap["1. ⭐ takeEncoderSnapshotA/B() (PCNT 4x - motor_hw.cpp)"]
    Snap --> Rpm["2. ⭐ sampleRpmA/B() (Tính RPM + Lọc EMA + Safe-Halt - pid_a/b.cpp)"]
    Rpm --> Mode{"3. switch (controlMode)"}
    Mode -- "M2 / M3 / M4 / AUTOTEST" --> Modes["Cập nhật SP / Tracker (test_modes.cpp)"] --> Pid["4. ⭐ runPidA/B() (FF + Dynamic P/I/D + Anti-Windup)"]
    Mode -- "M1 / SYSID / SELF_TEST" --> OpenTest["Quét PWM / Nhận dạng G(s) (test_modes.cpp)"]
    Mode -- "OPEN_LOOP / DIAG / STOP" --> Direct["Xuất openLoopPwm hoặc 0"]
    Pid --> Out["5. ⭐ setMotorOutput() -> LEDC PWM (motor_hw.cpp)"]
    OpenTest --> Out
    Direct --> Out
    Loop --> HB["printHeartbeat() mỗi 500 ms (cli_telemetry.cpp)"]
    Loop --> Plot["⭐ streamTeleplot() mỗi 50 ms (cli_telemetry.cpp)"]
```

---

## 2. ⭐ TOP 7 Cơ chế & Function QUAN TRỌNG NHẤT (Nắm 80% Hệ thống)

Nếu bạn cần đọc nhanh để hiểu toàn bộ firmware hoạt động ra sao, hãy tập trung vào **7 điểm cốt lõi** sau:

1. **`runControlTick()`** ([`src/main.cpp`](file:///home/arise/workspace/embedded/pid_test/src/main.cpp#L118-L182)) — **Nhạc trưởng của toàn hệ thống (`20 Hz` / `50 ms`)**: Ép thứ tự bất biến mỗi chu kỳ: `Đọc PCNT` → `Tính RPM` → `Chạy state machine của Mode` → `Tính PID` → `Xuất PWM`. Nhờ vậy dữ liệu đầu vào PID luôn đồng bộ cùng một thời điểm lấy mẫu `dt`.
2. **`configurePcntQuadUnit()` & `takeEncoderSnapshotA/B()`** ([`src/motor_hw.cpp`](file:///home/arise/workspace/embedded/pid_test/src/motor_hw.cpp#L98-L243)) — **Bộ đếm xung phần cứng ESP32-S3 `PCNT` 4× Quadrature**: Dùng 2 unit `PCNT` đếm cả cạnh lên/xuống của pha `ChA` và `ChB` trực tiếp trong silicon (không tốn ngắt CPU), kèm bộ lọc glitch APB `1000` chu kỳ (`12.5 µs`) để chặn nhiễu chổi than L298N, và tự recenter khi chạm `±20000` để không bao giờ tràn 16-bit.
3. **`sampleRpmA/B()`** ([`src/pid_a.cpp`](file:///home/arise/workspace/embedded/pid_test/src/pid_a.cpp#L119-L210)) — **Đo vận tốc thật 100% & Bảo vệ mất xung**: Tính `RPM` trực tiếp từ hiệu xung `PCNT` (`signedDelta`), lọc **1 tầng duy nhất** (mặc định EMA `alpha = 0.35`, trễ chỉ ~`93 ms` để bắt sụt tốc ngay trong `50 ms` đầu tiên), đồng thời giám sát kẹt trục/đứt dây Hall (`1.0 s` báo `[FAULT]`, `3.0 s` bật `encoderFaultHalted` ngắt `PWM = 0`).
4. **`runPidA/B()`** ([`src/pid_a.cpp`](file:///home/arise/workspace/embedded/pid_test/src/pid_a.cpp#L283-L413)) — **Trái tim điều khiển bám tốc độ mượt**: Kết hợp `Feedforward nghịch G(s) / Affine` + `Gain Scheduling liên tục` + `Đạo hàm trên biến đo` + `Back-Calculation Anti-Windup` tính trên biên tuyến tính `[0, 255]` (trước `applyDeadzone()`) giúp tăng bù xung vừa đủ khi có lực cản và hạ ga mượt ngay lập tức khi nhả tải.
5. **`setMotorOutput()`** ([`src/motor_hw.cpp`](file:///home/arise/workspace/embedded/pid_test/src/motor_hw.cpp#L385-L403)) — **Tầng an toàn xuất lực cuối cùng**: Kiểm tra `isfinite()`, kẹp cứng trong `[-255, +255]`, chỉ giữ PWM trên đúng 1 chân (`IN1` hoặc `IN2`, chân kia bằng `0`) để không gây glitch phanh ngắn mạch cầu H L298N.
6. **`saveConfigToNvs()` & `loadConfigFromNvs()`** ([`src/nvs_storage.cpp`](file:///home/arise/workspace/embedded/pid_test/src/nvs_storage.cpp#L162-L265)) — **Chống mất cấu hình khi mở Teleplot**: Vì chip USB `WCH CH343` tự gửi xung `DTR/RTS` reset ESP32-S3 mỗi lần mở cổng Serial/Teleplot, cặp hàm này lưu/khôi phục toàn bộ `actA/actB`, `CPR`, `SP`, `Kp/Ki/Kd/Kff`, `G(s)`, `tsMs`, `m4Per` vào Flash NVS (`schema v4`), có tự sửa giá trị hỏng và migrate từ `v2/v3`.
7. **`updateSysId()` + `identifyMotorPlant()` & `streamTeleplot()`** ([`src/test_modes.cpp`](file:///home/arise/workspace/embedded/pid_test/src/test_modes.cpp#L330-L458), [`src/cli_telemetry.cpp`](file:///home/arise/workspace/embedded/pid_test/src/cli_telemetry.cpp#L211-L229)) — **Tự nhận dạng động cơ & Trực quan hóa `20 Hz`**: Đo đáp ứng bậc thang hở `110 -> 210 PWM` theo Smith 2 điểm để tự tính `Kdc, tau, L` và bộ `SIMC Kp/Ki/Kd`, đồng thời đẩy 16 kênh số liệu thật lên Teleplot qua cả 2 cổng USB-C.

---

## 3. Chi tiết Từng File & Tất cả Function trong Codebase

### 3.1. Cấu hình Build & Môi trường Linux

#### [`platformio.ini`](file:///home/arise/workspace/embedded/pid_test/platformio.ini)
- Khai báo board `esp32-s3-devkitm-1` (`framework = arduino`, `monitor_speed = 115200`).
- `build_src_filter`: Chỉ biên dịch 7 file `.cpp` chính (`main.cpp`, `pid_a.cpp`, `pid_b.cpp`, `motor_hw.cpp`, `nvs_storage.cpp`, `test_modes.cpp`, `cli_telemetry.cpp`), loại bỏ các file nháp nếu có.
- `build_flags`: Bật `-DARDUINO_USB_MODE=1 -DARDUINO_USB_CDC_ON_BOOT=1` để kích hoạt song song cổng Native USB (`Serial`) và UART0 CH343 (`Serial0`).

#### [`setup_serial.sh`](file:///home/arise/workspace/embedded/pid_test/setup_serial.sh)
- Script Linux idempotent tự nâng quyền `sudo`, thêm user vào các nhóm `dialout/uucp/plugdev/lock`, cài `udev` rules `/etc/udev/rules.d/99-serial-dev.rules` (gán `MODE="0666"`, chặn `ModemManager` chiếm cổng ESP32/CH340/CP210x/FTDI) và `chmod 666` cho `/dev/ttyACM*`, `/dev/ttyUSB*`.

---

### 3.2. [`src/config.h`](file:///home/arise/workspace/embedded/pid_test/src/config.h) ⭐ — Toàn bộ Hằng số Phần cứng & Tuning
File header chỉ chứa `constexpr` cấu hình tĩnh (5 nhóm):
1. **Pinout cố định:** `IN1=1, IN2=2, EncA=4/5`; `IN3=42, IN4=41, EncB=6/7`; `ENA/ENB = -1` (jumper `+5V`).
2. **PWM, Timing & An toàn:** `PWM_FREQUENCY_HZ = 2000`, `DEFAULT_SAMPLE_TIME_MS = 50` (`20 Hz`), `ENCODER_PCNT_FILTER_APB_CYCLES = 1000` (`12.5 µs`), `MIRROR_TELEPLOT_TO_UART0 = true`, `ENCODER_FAULT_WARN_SEC = 1.0`, `ENCODER_FAULT_HALT_SEC = 3.0`.
3. **Động cơ & Encoder:** `ENCODER_PPR = 16.0`, `ENCODER_DECODE_FACTOR = 4.0`, `ENCODER_GEAR_RATIO = 30.0` → mặc định `1920 CPR` (có `ENCODER_A/B_CPR_OVERRIDE`).
4. **Thông số PID & Bộ lọc mặc định:** `MOTOR_RUN_PWM = 166` (`65.1%`, chừa `~35%` dự trữ bù tải), `MOTOR_A_MAX_RPM = 36.0 / SP_A = 23.5 / Kp=1.50 / Ki=4.20 / Kff=7.064`, `MOTOR_B_MAX_RPM = 31.0 / SP_B = 20.0 / Kp=1.40 / Ki=4.00 / Kff=8.300`, `RPM_LPF_ALPHA = 0.35`, `ENABLE_KALMAN_FILTER = false`, `PID_BACKCALC_KB = 10.0`, `PID_INTEGRAL_LIMIT = 220.0`.
5. **Tham số Bài test `M1..M4` & Benchmarks:** Ngưỡng `M1_PWM_STEP = 10`, `M2` settling band `±5%`, `M4` dải `35%..75%`, chuẩn đạt `Overshoot < 15%`, `Settle <= 1.0 s`, `Recovery <= 0.6 s`.

---

### 3.3. [`src/pid_common.h`](file:///home/arise/workspace/embedded/pid_test/src/pid_common.h) ⭐ — Kiểu dữ liệu & Hợp đồng Giao tiếp Module
- **`enum ControlMode`:** 11 trạng thái hoạt động (`MODE_STOP`, `MODE_M1_SWEEP`, `MODE_M2_STEP`, `MODE_M3_LOAD`, `MODE_M4_TRACK`, `MODE_CALIBRATE`, `MODE_OPEN_LOOP`, `MODE_AUTOTEST`, `MODE_SELF_TEST`, `MODE_DIAG`, `MODE_SYSID`).
- **`enum WaveProfile`:** `WAVE_TRAPEZOID_RAMP`, `WAVE_SINE` cho Mode 4.
- **`struct EncoderSnapshot`:** Gói dữ liệu atomic lấy từ `PCNT` (`long count` có dấu và `unsigned long rawEdges` tổng sườn thô).
- **`struct MotorChannel`:** ⭐ Cấu trúc trung tâm chứa toàn bộ trạng thái của 1 bên động cơ (`motorA` hoặc `motorB`): pinout, hệ số PID/FF/Deadzone/CPR, biến đo (`rpm`, `rpmFilt`, `kfRpm`, `encoderDelta`, `loadPulseHzFilt`), cờ lỗi (`encoderFault`, `encoderFaultHalted`, `polarityFault`), mô hình `FOPDT` (`plantValid`, `plantKdc`, `plantTauSec`, `plantDeadTimeSec`, `plantRpmRef`), và toàn bộ biến thống kê của `M1`, `M2`, `M3`, `M4`, `AUTOTEST`.
- Khai báo `extern` các biến runtime dùng chung và helper xuyên module.

---

### 3.4. [`src/main.cpp`](file:///home/arise/workspace/embedded/pid_test/src/main.cpp) — Điểm vào & Vòng lặp Thời gian thực (`220` dòng)

| Function | Mức độ | Chức năng chi tiết |
| :--- | :---: | :--- |
| `setup()` | ⭐ | Khởi tạo mặc định `motorA/B`, nạp Flash NVS (`loadConfigFromNvs`), bật Dual-USB Serial (`Serial` + `Serial0` buffer `2048 B`), cấu hình `PCNT` & PWM, đồng bộ snapshot ban đầu, rồi tự vào `MODE_M3_LOAD` (hoặc `SELF_TEST`/`OPEN_LOOP`). |
| `runControlTick(dt, nowMs)` | ⭐⭐ | **Hàm điều phối lõi `20 Hz`:** Chụp `snapA/B` từ `PCNT`, gọi `sampleRpmA/B`, rẽ nhánh `switch (controlMode)` chạy state machine (`M1`, `SYSID`, `M2`, `M3`, `M4`, `AUTOTEST`, `SELF_TEST`, `OPEN_LOOP/DIAG`, `STOP`), gọi `runPidA/B` cho các mode vòng kín và xuất log `DIAG`/`CSV` nếu bật. |
| `loop()` | ⭐ | Đọc Serial CLI (`pollSerialInput`), nút cứng `BOOT` (`pollBootButton`), scanner (`pollCandidatePinScanner`); giữ nhịp xác định `sampleTimeUs` (`50 ms`), in Heartbeat mỗi `500 ms`, xuất Teleplot mỗi `50 ms`, và nhường CPU `vTaskDelay(1 ms)` khi còn dư thời gian. |

---

### 3.5. [`src/motor_hw.h`](file:///home/arise/workspace/embedded/pid_test/src/motor_hw.h) & [`src/motor_hw.cpp`](file:///home/arise/workspace/embedded/pid_test/src/motor_hw.cpp) — Tầng Phần cứng (`PCNT`, PWM, Dual-USB Serial)

#### Nhóm 1: Dual-USB Serial
| Function | Mức độ | Chức năng |
| :--- | :---: | :--- |
| `writeDualSerial(buf, len, mirrorToUart0)` | ⭐ | Ghi buffer byte đồng thời ra `Serial` (USB CDC) và `Serial0` (UART0 `/dev/ttyACM0`, khi `mirrorToUart0 = true`). |
| `dualPrintln(msg)` / `dualPrintf(fmt, ...)` | — | Wrapper định dạng log `#` an toàn độ dài (`480 B`) gửi ra cả 2 cổng USB. |
| `teleplotPrintf(fmt, ...)` | ⭐ | Định dạng gói Teleplot (`512 B`) gửi ra `Serial` và mirror sang `Serial0` theo `MIRROR_TELEPLOT_TO_UART0`. |

#### Nhóm 2: Encoder Phần cứng `PCNT` 4× & Atomic Snapshot
| Function | Mức độ | Chức năng |
| :--- | :---: | :--- |
| `checkPcntErr(unit, err)` | — | Kiểm tra `esp_err_t` lúc cấu hình `PCNT`; in `# [ERR] PCNT unit ...` nếu driver trả lỗi. |
| `configurePcntQuadUnit(unit, pinA, pinB)` | ⭐⭐ | Cấu hình 1 unit `PCNT` (`PCNT_UNIT_0/1`) giải mã **4× Quadrature** phần cứng (Channel 0 lấy `ChA` làm pulse & `ChB` làm hướng; Channel 1 đảo ngược) + bật bộ lọc glitch APB `12.5 µs` (`kPcntHighLimit/LowLimit = ±30000`). |
| `configurePcntRawEdgeUnit(unit, pinA, pinB)` | — | Cấu hình unit `PCNT_UNIT_2/3` đếm tổng số cạnh thô `rawEdges` trên cả 2 pha để chẩn đoán nhiễu/tín hiệu. |
| `enableEncoderPullups(pin)` | — | Bật điện trở kéo lên nội (`gpio_pullup_en`) cho chân encoder sau khi nối vào GPIO matrix. |
| `initEncoderHardware()` | ⭐ | Khởi tạo 4 unit `PCNT` (2 Quad + 2 Raw) và bật pull-up cho `GPIO 4, 5, 6, 7`. |
| `readPcntDeltaWithRecenter(unit, lastHwCount)` | ⭐ | Đọc thanh ghi 16-bit `PCNT`, tính `delta`; nếu bộ đếm chạm `±20000` thì tạm dừng, đọc, xóa về `0` và chạy tiếp để tích lũy `long` vô hạn không tràn 16-bit. |
| `takeEncoderSnapshotA()` / `takeEncoderSnapshotB()` | ⭐⭐ | Đọc `count` (4×) và `rawEdges` trong critical section `portENTER_CRITICAL` (atomic) rồi trả về `EncoderSnapshot`. |
| `readEncoderCountA()` / `readEncoderCountB()` | — | Tiện ích lấy nhanh `snap.count` hiện tại (dùng ở `SELF_TEST` và `caldone`). |
| `resetMotorEncoderRuntime(m)` / `resetPcntUnit(unit)` | — | Xóa biến runtime đo RPM/lỗi của `MotorChannel` và reset thanh ghi `PCNT` về `0`. |
| `zeroEncoders(zeroA, zeroB)` | ⭐ | Xóa toàn bộ bộ đếm `PCNT` & runtime của Motor A/B về `0` (dùng khi gõ `zero`). |

#### Nhóm 3: GPIO Scanner, PWM LEDC & Điều phối Chung
| Function | Mức độ | Chức năng |
| :--- | :---: | :--- |
| `initCandidatePinScanner()` / `pollCandidatePinScanner()` | — | Quét tùy chọn (`scan=1`) 14 chân GPIO dự phòng (đã loại trừ strapping pins `0, 3, 45, 46`) để phát hiện nếu cắm nhầm dây encoder sang chân khác. |
| `initMotorPwm(m)` | ⭐ | Gắn chân `IN1/IN2` (hoặc `IN3/IN4`) vào bộ phát PWM LEDC (`2 kHz`, `8-bit 0..255`), tương thích cả Arduino-ESP32 v2 và v3. |
| `writeMotorPwm(m, duty1, duty2)` | — | Ghi duty PWM thực tế xuống phần cứng và lưu `lastDutyIn1/2` để hiển thị Heartbeat. |
| `setMotorOutput(m, command)` | ⭐⭐ | Kẹp `command` trong `[-255, 255]`, kiểm tra `isfinite`, giữ `m.pwmCommand`, và đặt chân nghịch về `0` để điều khiển chiều thuận/nghịch không glitch. |
| `initMotorChannelDefaults()` | — | Gọi `initPidADefaults()` và `initPidBDefaults()`. |
| `isClosedLoopPidMode(m)` / `modeToString(m)` / `activeMotorsLabel()` | — | Hàm kiểm tra mode vòng kín (`M2, M3, M4, AUTOTEST`) và đổi enum sang chuỗi log. |
| `checkOpenLoopPolarity(m)` | — | Cảnh báo `# [WARN]` khi chạy `OPEN_LOOP`/`DIAG` (`|PWM| >= 80`) mà `RPM` ngược dấu quá `15` ticks (`0.75 s`). |
| `resetMotorPidState(m)` / `resetAllPidAndStop(nextMode)` / `applySimcTuning(m)` | ⭐ | Dispatcher tối thiểu gọi xuống `pid_a` hoặc `pid_b`; `resetAllPidAndStop()` dừng ngay cả 2 motor về `0` và chuyển mode an toàn. |

---

### 3.6. [`src/pid_a.h/.cpp`](file:///home/arise/workspace/embedded/pid_test/src/pid_a.cpp) & [`src/pid_b.h/.cpp`](file:///home/arise/workspace/embedded/pid_test/src/pid_b.cpp) ⭐⭐ — Lõi Đo Tốc độ & PID (Độc lập 2 Kênh)

*(Hai file có cấu trúc và 15 hàm đối xứng nhau cho `motorA` và `motorB`, chỉ khác tham số mặc định trong `config.h`.)*

| Function (`*` = `A` hoặc `B`) | Mức độ | Chức năng chi tiết |
| :--- | :---: | :--- |
| `initPid*Defaults()` | — | Nạp pinout, thông số mặc định từ `config.h` vào `motorA`/`motorB` (`m3BaselinePwm = 0.0` để tự học nền). |
| `resetPid*State()` | ⭐ | Xóa `integral = 0`, `prevError = 0`, cập nhật `prevRpmFilt`, xóa cờ lỗi `encoderFault`, `encoderFaultHalted`, `polarityFault` và timer chống bão hòa. |
| `applyDeadzone*(rawPwm, targetRpm)` | ⭐ | Bù vùng chết ma sát mượt: chỉ đẩy tối thiểu `detectedPwmMin` (ngưỡng đề-pa) khi bánh đang đứng yên (`|rpmFilt| < 1.0`); khi đã quay thì hạ sang sàn Coulomb trượt nhỏ (`deadzonePwm = 25`) giảm tuyến tính về `0` khi `err -> 0` để **không bị kẹt ga / giật rung**. |
| `updateKalmanFilter*(rawRpm, dt)` | — | Bộ lọc Kalman 1D thích nghi tùy chọn (tắt mặc định `kf=0`; chỉ thay thế EMA khi người dùng bật `kf=1`). |
| `sampleRpm*(snap, dt)` | ⭐⭐ | Tính `rawPulseHz`, `loadPulseHzFilt` và `rpm` thật từ `signedDelta` của `PCNT` 4×; lọc **1 tầng** (EMA `alpha = 0.35`); giám sát mất xung theo thời gian thực (`1.0 s` bật `encoderFault` cảnh báo, `3.0 s` trong chế độ PID bật `encoderFaultHalted` khóa `PWM = 0`). |
| `achievableRpm*(pwm)` | — | Ước lượng tốc độ đạt được ở mức `pwm` dựa trên mô hình `G(s)` (hoặc tỉ lệ tuyến tính `maxRpm`). |
| `computeInversePlantFF*(targetRpm)` | ⭐ | Tính Feedforward nền (`FF`): nếu `dyn=0` dùng `kff * SP`; nếu đã `sysid` (`plantValid=true`) dùng mô hình nghịch Affine `166 + (SP - rpmRef)/Kdc`; nếu chưa `sysid` dùng nội suy tuyến tính có cộng offset ma sát Coulomb `u0`. |
| `computeDynamicPidGains*(error, rawEstPwm)` | ⭐ | Lập lịch độ lợi liên tục khi `dyn=1`: ở dải tĩnh `|e| <= 0.8 RPM` giảm nhẹ `effKp = 0.85*Kp` cho êm; khi có tải `|e|` tăng từ `0.8 -> 4.8 RPM` thì tăng mượt `effKp` lên `1.20*Kp` (không có bước nhảy bậc đột ngột). |
| `applySimcTuning*()` | ⭐ | Tự động tính `Kp, Ki, Kd, Kff` theo công thức **SIMC (Skogestad)** từ `(Kdc, tau, L)` và `simcLambdaRatio`, kẹp trần `SIMC_KP_MAX = 5.0` / `SIMC_KD_MAX = 0.5` để không khuếch đại nhiễu lượng tử hóa. |
| `runPid*(dt)` | ⭐⭐ | **Hàm điều khiển PID cốt lõi:** (1) Khóa `PWM = 0` nếu `!activeInTest`, `|SP| < 0.3`, `polarityFault`, hoặc `encoderFaultHalted`; (2) Phát hiện ngược cực (`0.3 s` → `polarityFault`); (3) Cảnh báo bão hòa không sửa `SP` khi `desat=1`; (4) Tính `FF + P + I + D` (đạo hàm trên `rpmFilt` chống Derivative Kick, giảm `iScale = 0.35` lúc mới đề-pa); (5) **Back-Calculation Anti-Windup** trên biên `[outLower=0, outUpper=255]` với hệ số `fmin(0.85, Kb*dt)` trước `applyDeadzone*()`. |
| `resetM3Tracker*()` / `updateM3Tracker*(nowMs)` | ⭐ | Tự động học nền `m3BaselinePwm` khi không tải, phát hiện sự kiện ghì tải (`err >= max(3.2, 16%*SP)` và `PWM` tăng `>= 16` trong `0.25 s`) và đo **thời gian hồi phục** (`Recovery Time`) khi thả tay rồi in `[M3 RECOVERY ... PASS/CHECK]`. |
| `applyPctToMotor*(pct)` | — | Chuyển `% (-100..100)` sang `PWM (-255..255)` và đưa về `MODE_OPEN_LOOP` (trừ khi đang `MODE_DIAG`). |
| `applySetpointToMotor*(newSp)` | ⭐ | Đặt `setpointRpm` mới (kẹp biên `max(20, 1.25*maxRpm)`), reset PID nếu dừng hoặc đổi `SP >= 1.0 RPM`, bật `startupRampTimerSec = 0.65 s` nếu đề-pa từ thấp và reset `M3 Tracker`. |
| `updateMaxRpm*(newMaxRpm)` | — | Cập nhật `maxRpm`, tính lại `65% SP`, `Kff`, vô hiệu `plantValid` cũ và lưu NVS. |

---

### 3.7. [`src/nvs_storage.h`](file:///home/arise/workspace/embedded/pid_test/src/nvs_storage.h) & [`src/nvs_storage.cpp`](file:///home/arise/workspace/embedded/pid_test/src/nvs_storage.cpp) ⭐ — Lưu trữ Flash NVS

| Function | Mức độ | Chức năng |
| :--- | :---: | :--- |
| `makeKey(buf, cap, prefix, ch)` | — | Tạo tên khóa NVS ngắn gọn cho kênh `'A'` hoặc `'B'` (ví dụ `kpA`, `cprB`). |
| `saveMotorChannelNvs(m, ch)` | ⭐ | Lưu toàn bộ cấu hình kênh vào NVS; **chặn không lưu nhầm `setpointRpm` tạm thời** nếu đang ở mode sóng/bước nhảy (`M2`, `M4`, `AUTOTEST`). |
| `loadMotorChannelNvs(m, ch, def, hadSavedCpr)` | — | Đọc tham số kênh từ Flash NVS, ghi nhận cờ `hadSavedCpr` để phục vụ migration `CPR`. |
| `repairMotorChannelNvs(m, def)` | ⭐ | Tự kiểm tra tính hợp lệ (`isfinite`, miền giá trị `maxRpm [8..260]`, `Kff [0.5..25]`, `Kp/Ki/Kd`, `G(s)`); nếu dữ liệu bị nhiễm rác sẽ tự phục hồi về `config.h`. |
| `saveConfigToNvs()` | ⭐ | Ghi toàn bộ cấu hình chung (`ver = 4`, `actA/actB` của người dùng, `dyn`, `desat`, `lambda`, `kf*`, `alpha`, `tsMs`, `m4Per`) và 2 kênh `A/B` xuống Flash. |
| `loadConfigFromNvs()` | ⭐⭐ | Nạp cấu hình khi boot (sống sót qua auto-reset `DTR/RTS` của CH343), khôi phục đúng lựa chọn `actA/actB`, `tsMs`, `m4Per`, **tự động migrate schema `v2/v3 -> v4`** (nhân đôi `CPR` 2× → 4× và xóa `G(s)`/`SIMC` cũ). |
| `syncMotorSnapshotCounters(m, snap)` | — | Đồng bộ lại mốc đếm `lastEncoderCount` & `lastReportEncCount` sau khi reset cấu hình. |
| `clearNvsConfig()` | — | Lệnh `resetcfg`: dừng motor (`MODE_STOP`), xóa trắng namespace `pid_cfg` trong Flash và khôi phục mặc định `config.h`. |

---

### 3.8. [`src/test_modes.h`](file:///home/arise/workspace/embedded/pid_test/src/test_modes.h) & [`src/test_modes.cpp`](file:///home/arise/workspace/embedded/pid_test/src/test_modes.cpp) — 9 State Machine Kiểm thử & Hiệu chuẩn

| Cụm Mode | Functions | Chức năng & Ý nghĩa |
| :--- | :--- | :--- |
| **Mode 1 (`m1`)** | `resetMotorM1Stats`, `startMode1Sweep`, `finishMode1MotorReport`, `updateMode1Sweep` | Quét vòng hở `PWM = 0 -> 255` (bước `10`, giữ `1.5 s`), tìm ngưỡng khởi động `PWM_min`, `RPM_max`, tốc độ tại `PWM=166`, phát hiện ngược cực ngay tức thì; nếu `RPM_max >= 8.0` thì cập nhật `SP`, `Kff` và lưu NVS. |
| **`SYSID` (`sysid`)** ⭐ | `startSysId`, `identifyMotorPlant`, `updateSysId` | Cấp bậc thang hở `PWM 110 (2.5 s) -> 210 (3.0 s)` cho bánh quay tự do; định danh mô hình FOPDT $G(s) = \frac{K_{dc} e^{-Ls}}{\tau s + 1}$ bằng phương pháp **Smith 2 điểm (`28.3%` & `63.2%`)**, trừ nửa hằng số lọc EMA (Skogestad Half-Rule) rồi gọi `applySimcTuning()`. Báo `[SYSID FAIL]` nếu không tìm thấy điểm (0% fake). |
| **Mode 2 (`m2`)** ⭐ | `initMotorM2Step`, `startMode2Step`, `sampleMotorM2Metrics`, `printMotorM2Report`, `updateMode2Step` | Giữ `1.8 s` ở `0` (hoặc `30%`) rồi nhảy bậc lên `65% RPM_max` trong `4.5 s`; chấm `Overshoot`, `Settling Time`, `Ripple`, `No-Load PWM Zone` (có ràng buộc `validMotion` chống báo `[PASS]` giả khi kẹt/mất xung), xong tự chuyển về `MODE_M3_LOAD`. |
| **Mode 3 (`m3`)** | `startMode3Load` | Chế độ làm việc chính: giữ ổn định `65% RPM_max` với `M3 Tracker` đo phục hồi khi có lực cản ngoài. |
| **Mode 4 (`m4`)** | `resetMotorM4Stats`, `startMode4Tracking`, `computeMode4Ratio`, `updateMotorM4Stats`, `printMotorM4CycleReport`, `updateMode4Tracking` | Tạo quỹ đạo bám `Ramp` hình thang hoặc `Sine` (`35% <-> 75% RPM_max`, chu kỳ `m4PeriodMs`); tính sai số `RMS`, đỉnh `PWM`, và độ trễ pha `Lag` tại điểm cắt giữa sườn lên. |
| **`SELF_TEST`** | `currentSelfTestStepName`, `beginSelfTestStep`, `printSelfTestSummary`, `startSelfTest`, `updateSelfTest` | Chu trình 10 bước kiểm tra đấu dây thuận/nghịch từng kênh `CH1`, `CH2`, cả 2 kênh và in bảng đối chiếu xung `EncA`/`EncB`. |
| **`DIAG` & `CSV`** | `startOpenLoopDiag`, `printDiagReport`, `printCsvRow` | `diag=X`: xuất `PWM` cố định không PID và in log `dt, d_enc, rawEdg, hz, rpm` mỗi `100 ms`; `csv=1`: xuất dòng CSV chuẩn phân tích ngoại tuyến. |
| **`AUTOTEST`** | `initMotorStageMetrics`, `beginAutoTestStage`, `reportMotorStage`, `updateMotorStageMetrics`, `restoreAutoTestSelection`, `startAutoTest`, `updateAutoTest` | Bài test bậc thang 5 giai đoạn kế thừa (`0 -> 15 -> 24 -> 15 -> 0 RPM`), tự lưu và khôi phục lựa chọn motor `a/b/both` sau khi kết thúc. |
| **`CALIBRATE`** ⭐ | `calibrateMotorFromCounts(m, totalCounts, turns)` | Lệnh `zero` → xoay tay `N` vòng → `caldone=N`: tính trực tiếp `CPR = |totalCounts| / N` và `encoderDirectionSign` từ `PCNT` 4× (trả về `bool` để không lưu NVS khi `< 4` xung). |

---

### 3.9. [`src/cli_telemetry.h`](file:///home/arise/workspace/embedded/pid_test/src/cli_telemetry.h) & [`src/cli_telemetry.cpp`](file:///home/arise/workspace/embedded/pid_test/src/cli_telemetry.cpp) — Giao diện CLI, Nút `BOOT` & Telemetry

| Function | Mức độ | Chức năng chi tiết |
| :--- | :---: | :--- |
| `formatSideLoadStatus(m, outBuf, cap)` | ⭐ | Chuyển trạng thái kênh thành nhãn đọc nhanh ở cuối Heartbeat (`[FAULT: POLARITY]`, `[SAFE HALT]`, `[FAULT: NO ENCODER PULSE]`, `DISABLED`, `COAST`, `[SATURATED]`, `[LOAD COMPENSATING]`, `PI TRACKING`). |
| `printSidePulseReport(...)` | ⭐ | In 1 dòng chi tiết cho mỗi motor: `PWM`, `%`, `IN1..4`, `PI[FF,P,I,D]`, `SP`, `RPM`, `Hz`, `cnt`, `d/0.5s`, `rawEdg`, `lvl` chân GPIO và status. |
| `printHeartbeat(updateReportCounters)` | ⭐ | Đọc trực tiếp `gpio_get_level(4..7)`, lấy snapshot `PCNT`, in header chế độ + 2 dòng `SIDE A/B` mỗi `500 ms` (bắt đầu bằng `#` nên Teleplot bỏ qua). |
| `printStatus()` / `printHelp()` | — | In bảng thông số đầy đủ (`status`) và bảng tra cứu lệnh Serial (`help`). |
| `streamTeleplot()` | ⭐⭐ | Xuất `20 Hz` 16 kênh dữ liệu thực lên VS Code Teleplot (`>sp`, `>rpm`, `>pwm`, `>pct`, `>err`, `>pid_boost`, `>pulse_hz`, `>enc` cho cả A và B). |
| `enterManualSetpointMode(...)` / `disableMotorChannel(...)` / `selectActiveMotors(...)` | ⭐ | Quản lý chuyển chế độ an toàn khi gõ `sp/spa/spb` hoặc `a/b/both` (tắt PWM kênh không chọn, không tự đặt lại `SP` khi đang ở PID). |
| `handleCommandLine(line)` | ⭐⭐ | Bộ phân tích lệnh CLI (`50+` lệnh: `stop`, `a/b/both`, `m1..m4`, `sysid`, `diag`, `sp*`, `kp/ki/kd/ff/dz`, `cpr/ppr/gear/dirflip`, `zero/caldone`, `ts/alpha/kf/dyn/desat/lambda`, `pwm/pct`, `resetcfg`...); tự lọc ký tự nhiễu đầu dòng và chỉ lưu NVS với lệnh tham số cấu hình. |
| `pollStreamInput(...)` / `pollSerialInput()` | ⭐ | Đọc không chặn từ cả `Serial` và `Serial0`, giới hạn `64` byte/tick để không làm trễ vòng `50 ms`, hỗ trợ Backspace và lọc ký tự điều khiển. |
| `pollBootButton()` | — | Đọc nút `BOOT (GPIO 0)` có chống dội (`50 ms` press, `250 ms` release, khóa sau boot `3 s`): nhấn ngắn chuyển mode (`M3 -> M1 -> M2 -> M4_RAMP -> M4_SINE -> STOP`, bị khóa an toàn khi đang ở `STOP`/`CALIBRATE`), nhấn giữ `>= 900 ms` đổi `BOTH -> A -> B`. |

---

## 4. Bảng Tra cứu Nhanh ("Muốn sửa gì → Mở đúng chỗ này")

| Nhu cầu chỉnh sửa / kiểm tra | File cần mở | Function / Biến mục tiêu |
| :--- | :--- | :--- |
| Đổi chân GPIO, tỉ số truyền, `RPM_max`, `Kp/Ki/Kd` gốc | [`src/config.h`](file:///home/arise/workspace/embedded/pid_test/src/config.h) | Mục `1` (Pin), `3` (CPR), `4` (PID defaults) |
| Kiểm tra cấu hình đếm xung `PCNT` 4× hoặc xuất `PWM` | [`src/motor_hw.cpp`](file:///home/arise/workspace/embedded/pid_test/src/motor_hw.cpp) | `configurePcntQuadUnit()`, `takeEncoderSnapshotA/B()`, `setMotorOutput()` |
| Chỉnh bộ lọc tốc độ, bù ma sát, chống windup, bảo vệ mất xung | [`src/pid_a.cpp`](file:///home/arise/workspace/embedded/pid_test/src/pid_a.cpp), [`src/pid_b.cpp`](file:///home/arise/workspace/embedded/pid_test/src/pid_b.cpp) | `sampleRpm*()`, `applyDeadzone*()`, `runPid*()`, `computeInversePlantFF*()` |
| Sửa bài test `M1..M4`, `SYSID`, `SELF_TEST`, `caldone` | [`src/test_modes.cpp`](file:///home/arise/workspace/embedded/pid_test/src/test_modes.cpp) | `updateMode1Sweep()`, `identifyMotorPlant()`, `updateMode2Step()`, `calibrateMotorFromCounts()` |
| Sửa biến lưu Flash NVS hoặc quy tắc tự sửa khi boot | [`src/nvs_storage.cpp`](file:///home/arise/workspace/embedded/pid_test/src/nvs_storage.cpp) | `saveConfigToNvs()`, `loadConfigFromNvs()`, `repairMotorChannelNvs()` |
| Thêm/sửa lệnh Serial hoặc kênh vẽ đồ thị Teleplot | [`src/cli_telemetry.cpp`](file:///home/arise/workspace/embedded/pid_test/src/cli_telemetry.cpp) | `handleCommandLine()`, `streamTeleplot()`, `printHeartbeat()` |
| Điều chỉnh chu kỳ vòng lặp chính `50 ms` hoặc thứ tự chạy | [`src/main.cpp`](file:///home/arise/workspace/embedded/pid_test/src/main.cpp) | `runControlTick()`, `loop()` |
