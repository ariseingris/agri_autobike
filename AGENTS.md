# AGENTS.md — pid_test

## 1. Project Overview
- **Dự án cha:** **Agri Autobike** — xe nông nghiệp tự hành (Repo chung: `https://github.com/ariseingris/agri_autobike`, nhánh firmware testbench: `test-pid`).
- **Mục tiêu:** Testbench kiểm thử phần cứng, hiệu chỉnh (`CPR`, `Kp/Ki/Kd/Kff`, `deadzone`, `LPF`) và đánh giá bộ điều khiển PID tốc độ cho 02 động cơ giảm tốc **`JGB37-545 DC 12V 200 RPM`** trên **`ESP32-S3 (N16R8)` + `L298N`** trước khi tích hợp lên hệ thống xe vi sai thực tế. Yêu cầu cốt lõi: **(1) Đo thật 100% — 0% "code fake"** (Encoder khớp chuyển động thực của trục motor, không tự bịa `RPM` hay tự hạ `Setpoint`); **(2) Bù xung/bù lực tỉ lệ mượt vừa đủ để duy trì tốc độ ổn định liên tục kể cả khi có lực cản** (không đóng giật kịch trần `255 PWM` trừ khi lực cản vượt giới hạn vật lý của motor).
- **Phần cứng thực tế (đã xác nhận 2026-11-21):**
  - **MCU:** `ESP32-S3 DevKit (N16R8)` — 16 MB Flash, 8 MB Octal PSRAM, 2 cổng USB-C (`USB` Native CDC + `UART`/`COM` bridge).
  - **Driver:** Cầu H `L298N` (2 chốt jumper đen `ENA`/`ENB` cắm sẵn lên `+5V` nội bộ).
  - **Động cơ & Encoder:** 02× `JGB37-545 DC 12V 200 RPM` (nhãn định mức: hộp số `30:1`, encoder Hall 2 kênh A/B; tính toán mặc định ở **PCNT 4×** `16 PPR × 4x × 30 = 1920 CPR`, lý thuyết qua L298N ở `12V` đạt `~165–180 RPM`; **lưu ý thực nghiệm hiện hành:** trên testbench mới chỉ đo được `380–720 Hz` ≈ `24–50 RPM` @ `960 CPR` 2x cũ, nên `src/config.h` đang đặt tạm `MOTOR_A_MAX_RPM = 36.0 / SP_A = 23.5`, `MOTOR_B_MAX_RPM = 31.0 / SP_B = 20.0` và cập nhật qua `m1`; cần đo áp thực vào L298N và hoàn tất `zero` → `caldone=N` để xác nhận `CPR`/tỉ số truyền thực).
  - **Nguồn cấp:** Pin LiPo `1500 mAh` qua công tắc và mạch hạ áp Buck (chung `GND` giữa ESP32-S3, L298N và Buck).
- **Tech Stack:** C++ (PlatformIO / Arduino framework, `platform = espressif32`, `board = esp32-s3-devkitm-1`), Dual-USB Serial (`115200` baud), trực quan hóa bằng **VS Code Teleplot** (`20 Hz`), Bash (`setup_serial.sh`) cấp quyền Serial trên Linux.
- **Entry Points:**
  - `src/main.cpp` — Entry point tối giản (~200 dòng): giữ trạng thái runtime toàn cục, `setup()` và vòng lặp điều khiển chính `loop()` (`20 Hz` xác định).
  - `src/pid_common.h` — Định nghĩa `MotorChannel`, `EncoderSnapshot`, `ControlMode`, `WaveProfile` và các khai báo dùng chung giữa các module.
  - `src/pid_a.h` / `src/pid_a.cpp` & `src/pid_b.h` / `src/pid_b.cpp` — Logic đo tốc độ M/T trên 4× PCNT + lọc 1 tầng EMA (`alpha = 0.35`, tùy chọn thay bằng Kalman `kf=1`), Deadzone mượt, Inverse/Affine Feedforward, Gain Scheduling liên tục, Back-Calculation Anti-Windup, Saturation Warning Monitor (`desat=1` không sửa `SP`), Auto-Tune SIMC, Safe-Halt mất xung (`encoderFaultHalted` @ `3.0 s`) và M3 Tracker tách riêng cho Motor A và Motor B.
  - `src/motor_hw.h` / `src/motor_hw.cpp` — Tầng phần cứng: Dual-USB Serial (`Serial` + `Serial0`), bộ đếm phần cứng ESP32-S3 **PCNT 4× Quadrature** + bộ lọc glitch APB (`12.5 µs`) & atomic snapshot, GPIO scanner, PWM LEDC và dispatcher tối thiểu sang `pid_a`/`pid_b`.
  - `src/nvs_storage.h` / `src/nvs_storage.cpp` — Lưu/nạp/xóa cấu hình NVS Flash (`Preferences`, schema `v4`, tự migrate `v2/v3`, lưu `actA/actB`, `tsMs`, `m4Per`).
  - `src/test_modes.h` / `src/test_modes.cpp` — Toàn bộ state machine kiểm thử & hiệu chuẩn (`M1`, `SYSID`, `M2`, `M3`, `M4`, `SELF_TEST`, `DIAG`, `AUTOTEST`, `CALIBRATE`).
  - `src/cli_telemetry.h` / `src/cli_telemetry.cpp` — Bộ phân tích lệnh Serial CLI (`handleCommandLine`), nút `BOOT`, Heartbeat `500 ms`, `status`/`help` và xuất Teleplot `20 Hz`.
  - `src/config.h` — Toàn bộ cấu hình pinout, PWM/timing, thông số động cơ/encoder và hệ số PID mặc định (hiện hành `MOTOR_A_MAX_RPM = 36.0 / SP_A = 23.5`, `MOTOR_B_MAX_RPM = 31.0 / SP_B = 20.0`).
  - `setup_serial.sh` — Script Linux cấu hình `udev` rules và quyền đọc/ghi cổng `/dev/ttyACM*`, `/dev/ttyUSB*`.

## 2. Directory Structure
- `src/` — Mã nguồn firmware (`main.cpp`, `config.h`, `pid_common.h`, `pid_a.h/.cpp`, `pid_b.h/.cpp`, `motor_hw.h/.cpp`, `nvs_storage.h/.cpp`, `test_modes.h/.cpp`, `cli_telemetry.h/.cpp`; các file dự phòng như `main3.cpp` bị loại trừ khi build nhờ `build_src_filter` trong `platformio.ini`).
- `include/` — Thư mục header mặc định của PlatformIO *(hiện giữ trống; file cấu hình thực tế nằm tại `src/config.h`)*.
- `lib/` — Thư viện cục bộ của PlatformIO.
- `test/` — Thư mục unit test của PlatformIO *(dùng cho offline/native test thuật toán PID khi bổ sung)*.
- `platformio.ini` — Cấu hình build, Dual-USB flags (`-DARDUINO_USB_MODE=1`, `-DARDUINO_USB_CDC_ON_BOOT=1`), baudrate monitor `115200`.
- `setup_serial.sh` — Script idempotent cấp quyền cổng serial và chặn `ModemManager` trên Linux.
- `README.md` — Hướng dẫn nối dây thực tế, quy trình self-test và bảng lệnh Serial.
- `scripts/` & `logs/` *(khi được bổ sung cho phân tích log CSV/JSON bằng Python)* — KHÔNG tự ý xóa hoặc ghi đè dữ liệu thực nghiệm cũ trong `logs/`.

## 3. Obsidian Vault Reference Rule (BẮT BUỘC MỖI KHI THỰC HIỆN VIỆC)
> Mọi tác vụ (phân tích, sửa lỗi, refactor, tuning PID, cập nhật tài liệu) trong `pid_test` **BẮT BUỘC** phải kiểm tra bối cảnh từ Obsidian Vault trước khi hành động và tuân thủ hợp đồng vận hành tại `/home/arise/obsidian/AGENTS.md`.

### 3.1. Tài liệu cần kiểm tra trước khi bắt đầu
- **Vault root & quy tắc chung:** `/home/arise/obsidian/AGENTS.md` (đặc biệt Mục 2 *Operating principles*, Mục 8 *Safe editing protocol*, Mục 10 *Communication style*, Mục 11 *Project Documentation Handoff — Keep Obsidian Lean*).
- **Thư mục dự án:** `/home/arise/obsidian/02_Projects/Agri Autobike/`:
  1. `README.md` — Tổng quan kiến trúc, thông số phần cứng đã xác nhận và danh sách ghi chú.
  2. `Project Journal.md` — Nhật ký tiến độ mới nhất, commit baseline đang giữ (ví dụ `7fb6a98` / `2aec9c4`), các commit thử nghiệm đã hủy (tránh lặp lại hướng sai như `b1d995c`, `a24ac7a`, `2ed5e4b`).
  3. Các báo cáo kỹ thuật liên quan mới nhất (`ESP32-S3_Motor_Encoder_PID_Bringup_Report_2026-11-21.md`, `ESP32-S3_PID_Firmware_Audit_2026-11-22.md`, `PID_Gs_Dynamic_Desaturation_Plan_2026-11-22.md`, `REPORT_Gs_SIMC_Dynamic_PID_2026-11-22.md`, `ESP32-S3_PID_Codebase_Audit_2026-11-26.md`, `ESP32-S3_PID_Input_Data_Issues_Pareto_2026-11-26.md`, và bất kỳ note mới nào trong cùng thư mục).

### 3.2. Quy tắc đồng bộ ngược về Obsidian Vault (Keep Obsidian Lean)
- **Khi nào cập nhật:** Chỉ cập nhật sau các mốc thay đổi quan trọng (hoàn tất audit, chốt refactor, hiệu chuẩn được `CPR`/`PID` mới, phát hiện nguyên nhân phần cứng mới) hoặc khi người dùng yêu cầu trực tiếp — không cập nhật sau từng lệnh vụn vặt.
- **Cách ghi chú:** Lưu bản tóm tắt ngắn gọn, quyết định kỹ thuật, thông số đã xác nhận và liên kết tới file/commit gốc; **không copy source code dài hay raw telemetry log vào vault**.
- **Bảo toàn dữ liệu Vault:** Không đổi tên, di chuyển, ghi đè nội dung lớn hoặc xóa note trong vault khi chưa có sự đồng ý rõ ràng của chủ sở hữu; cập nhật `Project Journal.md` và `updated:` date một cách tối giản, trung thực (phân biệt rõ sự kiện đã xác nhận với giả thuyết).

## 4. Build, Flash & Analysis Commands
> Agent chỉ dùng các lệnh chuẩn dưới đây, không tự tạo script build thay thế:
- **Cấp quyền Serial (Linux, chạy khi thiếu quyền cổng):** `./setup_serial.sh`
- **Compile firmware:** `pio run`
- **Upload firmware:** `pio run -t upload` *(nếu báo `busy`, đóng Serial Monitor / Teleplot trước)*
- **Upload & Monitor:** `pio run -t upload && pio device monitor -b 115200` *(Lưu ý phần cứng quan trọng: cổng USB-C `UART/COM` trên board dùng chip **WCH CH343 `1a86:55d3`**, trên Linux nhận diện là **`/dev/ttyACM0`** qua driver `cdc_acm` và nối vào **`Serial0` (`UART0`, GPIO 43/44)** chứ không phải `Serial` Native USB; do đó bắt buộc phải luôn xuất Teleplot & Heartbeat ra cả `Serial` và `Serial0` với `Serial0.setTxBufferSize(2048)`)*
- **Run offline simulation / unit test:** `pio test` *(chỉ chạy sau khi bổ sung test case vào `test/`)*
- **Lệnh Serial tương tác (`115200` baud):** `help`, `status`, `stop`, `a`, `b`, `both`, `m1`, `m2`, `m3`, `m4`, `sysid`, `selftest`, `zero`, `caldone=N` (`caldonea`/`caldoneb`), `diag=X`, `pwm=X` (`pwma`/`pwmb`), `pct=X`, `sp=X` (`spa`/`spb`), `kp`/`ki`/`kd`/`kff`, `dyn=0|1`, `desat=0|1`, `lambda=X`, `kf=0|1`, `fallback=0|1`, `autotest`, `hb=0|1`, `plot=0|1`.
- **Plot telemetry:** Mở **VS Code Teleplot** nối vào `/dev/ttyACM0` @ `115200` baud (mặc định `DEBUG_PLOT = 1`, `20 Hz`). Nếu có script phân tích Python sau này trong `scripts/`, dùng đúng lệnh tương ứng trên `logs/`.

## 5. PID, Encoder & Control Loop Conventions
- **Chu kỳ lấy mẫu (`dt`):** Mặc định `RPM_SAMPLE_TIME_US = 50000` (`50 ms` / `20 Hz`), đo bằng `micros()` hoặc hardware timer; **KHÔNG dùng `delay()`** trong `loop()`. Tránh để `Serial0` (UART0 @ `115200` baud) gây blocking làm trôi `dt` hoặc lệch `vTaskDelayUntil()`.
- **Đọc Encoder & Nguyên tắc 0% "Code Fake":** Ưu tiên bộ đếm phần cứng **PCNT** 4× Quadrature của ESP32-S3 (kèm bộ lọc glitch phần cứng) hoặc giải mã Quadrature chuẩn cả 2 pha A/B. Luôn đọc snapshot `encoderCount` và `edges` trong **cùng một critical section (atomic)**. **Tuyệt đối không dùng "code fake"**: không tự bịa `RPM = Setpoint` (`Load-Pulse Fallback`), không tự ý hạ `setpointRpm` của người dùng (`Desat Governor`), không ép giả `rpm = 0` trên kênh tắt, và không tự điền tham số $G(s)$ giả khi nhận dạng lỗi; luôn cập nhật `rpm` và `pulse_hz` thật ở mọi chế độ.
- **Đặc tính Bù tải Mượt & Chống bão hòa tích phân (Anti-windup):** Khi có lực cản, PID phải nhận biết sớm (nhờ bộ lọc 1 tầng độ trễ thấp) và **bù thêm xung `PWM` tỉ lệ mượt vừa đủ thắng lực cản** để duy trì tốc độ `RPM` phẳng ổn định (không nhảy vọt kịch trần `255` gây giật xe). Bắt buộc tính Anti-windup (`PID_INTEGRAL_LIMIT` + Back-Calculation trên biên vật lý `[-255, 255]` trước Deadzone), cho phép hạ `PWM` mượt về `0` khi tốc độ vượt `SP`, và reset `integral` khi chuyển chế độ, dừng motor (`sp=0`) hoặc thay đổi setpoint lớn.
- **Đạo hàm (Derivative) & Bộ lọc:** Tính đạo hàm trên biến đo (`-Kd * d(rpmFilt)/dt`) thay vì sai số (`d(error)/dt`) để tránh Derivative Kick khi đổi setpoint; chỉ dùng **1 tầng lọc thông thấp độ trễ nhỏ** (tránh chồng nối tiếp Kalman + EMA làm trễ pha `~0.4 s` gây vọt lố/hunting).
- **Định dạng Telemetry Serial:**
  - **Teleplot `20 Hz` (mặc định):** `>sp_a`, `>rpm_a`, `>pwm_a`, `>pct_a`, `>pid_boost_a`, `>pulse_hz_a`, `>enc_a` (và tương ứng `*_b`).
  - **Heartbeat `500 ms`:** Dòng chú thích bắt đầu bằng `#` (để Teleplot bỏ qua); hiển thị trung thực số xung/sườn thực tế, không ngụy trang nhiễu `+1/-1` thành chuyển động thuận.
  - **CSV / Diagnostic (khi bổ sung chế độ log phân tích hoặc Open-Loop Test):** Hỗ trợ định dạng chuẩn dễ parse (`t_ms,dt_ms,setpoint,pv,delta_enc,hz,error,p_term,i_term,d_term,output`) mà không phá vỡ luồng Teleplot.

## 6. Hardware Safety & "Do Not Touch" Rules
- **Pinout cố định trong `src/config.h` — KHÔNG tự ý thay đổi khi chưa xác nhận nối dây vật lý:**
  - **L298N Kênh 1 (`Side A`, `OUT1/2`):** `L298N_IN1_PIN = GPIO 1`, `L298N_IN2_PIN = GPIO 2`, `L298N_ENA_PIN = -1` (jumper `+5V`).
  - **L298N Kênh 2 (`Side B`, `OUT3/4`):** `L298N_IN3_PIN = GPIO 42`, `L298N_IN4_PIN = GPIO 41`, `L298N_ENB_PIN = -1` (jumper `+5V`).
  - **Encoder A:** `ENCODER_A_CHA_PIN = GPIO 4`, `ENCODER_A_CHB_PIN = GPIO 5`.
  - **Encoder B:** `ENCODER_B_CHA_PIN = GPIO 6`, `ENCODER_B_CHB_PIN = GPIO 7`.
  - **Chân cấm xâm phạm trên ESP32-S3 (`N16R8`):** `GPIO 19, 20` (Native USB), `GPIO 43, 44` (UART0), `GPIO 26..37` (SPI Flash & Octal PSRAM), và `GPIO 0, 3, 45, 46` (Strapping pins — không được tự ý kéo `INPUT_PULLUP` khi boot/chạy).
- **Giới hạn an toàn phần cứng:**
  - Giá trị PWM xuất ra phải luôn được kiểm tra `isfinite()` và clamp trong `[PID_PWM_MIN, PID_PWM_MAX]` (`[-255, 255]`).
  - Mức công suất chạy không tải mặc định là **`65% * 255` (`MOTOR_RUN_PWM = 166/255`, `MOTOR_DEFAULT_POWER_PCT = 65.1%`)** để chừa **`~35%` (`+89 PWM`, `166 → 255`)** biên độ dự trữ; khi có lực cản, PID chỉ bù tăng `PWM` mượt tương ứng với tải (`166 → 180..225`) để giữ tốc độ ổn định, còn `PWM = 255` chỉ là trần giới hạn vật lý cuối cùng khi quá tải hoặc khi chạy bài test chẩn đoán Open-Loop có giám sát (tránh sụt áp LiPo 1500 mAh / mạch Buck / quá nhiệt L298N kéo dài).
  - Mọi thay đổi `Kp, Ki, Kd, Kff, CPR` phải được đánh dấu rõ ràng và luôn giữ cơ chế dừng khẩn cấp tức thì qua lệnh Serial `stop` (đồng thời `sp=0` bắt buộc phải dừng hẳn động cơ).
- **Bảo toàn cấu hình & dữ liệu:**
  - Không xóa `build_src_filter` (`main.cpp`, `pid_a.cpp`, `pid_b.cpp`, `motor_hw.cpp`, `nvs_storage.cpp`, `test_modes.cpp`, `cli_telemetry.cpp`) hoặc build flags Dual-USB trong `platformio.ini`.
  - Không sửa hoặc xóa dữ liệu thực nghiệm trong `logs/` (nếu có) hay file cấu hình môi trường `.env`.
  - Không tự ý refactor/ghi đè firmware khi người dùng mới chỉ yêu cầu kiểm tra hoặc chẩn đoán.

## 7. Agent Workflow & Self-Improvement Protocol
1. **Bước 0 — Kiểm tra Obsidian Vault (Bắt buộc):** Trước mỗi tác vụ, đọc tài liệu mới nhất trong `/home/arise/obsidian/02_Projects/Agri Autobike/` (và kiểm tra nguyên tắc trong `/home/arise/obsidian/AGENTS.md`) để nắm trạng thái phần cứng, lỗi tồn đọng và các quyết định gần nhất.
2. **Trước khi sửa code:** Đọc `src/config.h`, `platformio.ini`, kiểm tra cấu trúc Teleplot/Heartbeat hiện tại và đối chiếu các xung đột hàm đã ghi nhận trong báo cáo audit.
3. **Sau khi sửa code:** Bắt buộc chạy `pio run` để kiểm tra biên dịch sạch (không lỗi cú pháp, không cảnh báo tràn số nguyên/float). Không khẳng định đã đạt phần cứng khi chưa có log thực nghiệm từ ESP32-S3.
4. **Handoff & cập nhật `AGENTS.md`:**
   - Trả lời mặc định bằng **tiếng Việt**, giữ nguyên tên kỹ thuật, đường dẫn, lệnh và ký hiệu code chính xác.
   - Đồng bộ tóm tắt mốc công việc quan trọng về Obsidian Vault theo Mục 3.2.
   - Nếu trong quá trình làm việc phát hiện tên file, cổng serial (`/dev/ttyACM*` / `/dev/ttyUSB*`), baudrate, pinout, lệnh CLI hoặc format log thực tế thay đổi so với tài liệu này, đề xuất cập nhật trực tiếp vào `AGENTS.md` để giữ đồng bộ với codebase.
