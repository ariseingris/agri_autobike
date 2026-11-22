# AGENTS.md — pid_test

## 1. Project Overview
- **Dự án cha:** **Agri Autobike** — xe nông nghiệp tự hành (Repo chung: `https://github.com/ariseingris/agri_autobike`, nhánh firmware testbench: `test-pid`).
- **Mục tiêu:** Testbench kiểm thử phần cứng, hiệu chỉnh (`CPR`, `Kp/Ki/Kd/Kff`, `deadzone`, `LPF`) và đánh giá bộ điều khiển PID tốc độ cho 02 động cơ giảm tốc **`JGB37-545 DC 12V 200 RPM`** trên **`ESP32-S3 (N16R8)` + `L298N`** trước khi tích hợp lên hệ thống xe vi sai thực tế.
- **Phần cứng thực tế (đã xác nhận 2026-11-21):**
  - **MCU:** `ESP32-S3 DevKit (N16R8)` — 16 MB Flash, 8 MB Octal PSRAM, 2 cổng USB-C (`USB` Native CDC + `UART`/`COM` bridge).
  - **Driver:** Cầu H `L298N` (2 chốt jumper đen `ENA`/`ENB` cắm sẵn lên `+5V` nội bộ).
  - **Động cơ & Encoder:** 02× `JGB37-545 DC 12V 200 RPM` (hộp số `30:1`, encoder Hall 2 kênh A/B; tính toán mặc định `16 PPR × 2x × 30 = 960 CPR`, cần hiệu chuẩn thực tế qua `zero` → `caldone=N`; qua L298N sụt áp ~2V đạt ~165–180 RPM ở `PWM = 255`).
  - **Nguồn cấp:** Pin LiPo `1500 mAh` qua công tắc và mạch hạ áp Buck (chung `GND` giữa ESP32-S3, L298N và Buck).
- **Tech Stack:** C++ (PlatformIO / Arduino framework, `platform = espressif32`, `board = esp32-s3-devkitm-1`), Dual-USB Serial (`115200` baud), trực quan hóa bằng **VS Code Teleplot** (`20 Hz`), Bash (`setup_serial.sh`) cấp quyền Serial trên Linux.
- **Entry Points:**
  - `src/main.cpp` — Vòng lặp điều khiển chính, ISR Encoder, bộ PID, trình xử lý lệnh Serial, Heartbeat và Teleplot *(được chọn duy nhất qua `build_src_filter` trong `platformio.ini`)*.
  - `src/config.h` — Toàn bộ cấu hình pinout, PWM/timing, thông số động cơ/encoder và hệ số PID mặc định.
  - `setup_serial.sh` — Script Linux cấu hình `udev` rules và quyền đọc/ghi cổng `/dev/ttyACM*`, `/dev/ttyUSB*`.

## 2. Directory Structure
- `src/` — Mã nguồn firmware (`main.cpp`, `config.h`; các file dự phòng như `main3.cpp` bị loại trừ khi build nhờ `build_src_filter`).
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
  3. Các báo cáo kỹ thuật liên quan mới nhất (`ESP32-S3_Motor_Encoder_PID_Bringup_Report_2026-11-21.md`, `ESP32-S3_PID_Firmware_Audit_2026-11-22.md`, và bất kỳ note mới nào trong cùng thư mục).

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
- **Lệnh Serial tương tác (`115200` baud):** `help`, `status`, `stop`, `selftest`, `zero`, `caldone=N`, `pwm=X` (`pwma`/`pwmb`), `pct=X`, `sp=X` (`spa`/`spb`), `autotest`, `hb=0|1`, `plot=0|1` *(và lệnh Open-Loop Diagnostic `diag=255` khi được triển khai)*.
- **Plot telemetry:** Mở **VS Code Teleplot** nối vào `/dev/ttyACM0` @ `115200` baud (mặc định `DEBUG_PLOT = 1`, `20 Hz`). Nếu có script phân tích Python sau này trong `scripts/`, dùng đúng lệnh tương ứng trên `logs/`.

## 5. PID, Encoder & Control Loop Conventions
- **Chu kỳ lấy mẫu (`dt`):** Mặc định `RPM_SAMPLE_TIME_US = 50000` (`50 ms` / `20 Hz`), đo bằng `micros()` hoặc hardware timer; **KHÔNG dùng `delay()`** trong `loop()`. Tránh để `Serial0` (UART0 @ `115200` baud) gây blocking làm trôi `dt` hoặc lệch `vTaskDelayUntil()`.
- **Đọc Encoder:** Sử dụng Hardware Interrupt (`attachInterrupt` + `IRAM_ATTR` + `volatile` + `portMUX_TYPE`) hoặc bộ đếm phần cứng **PCNT** của ESP32-S3. Luôn đọc snapshot `encoderCount` và `edges` trong **cùng một critical section (atomic)**. Không trộn hai mô hình vật lý ngược chiều (Hall thuận vs. fallback đảo ngược) trong cùng một luồng đo và luôn cập nhật tần số xung live `pulse_hz` ở mọi chế độ.
- **Chống bão hòa tích phân (Anti-windup):** Bắt buộc kẹp thành phần tích phân (`PID_INTEGRAL_LIMIT` + dynamic clamping theo giới hạn `[-255, 255]`) và reset `integral` khi chuyển chế độ, dừng motor (`sp=0`), tự đảo cực encoder hoặc thay đổi setpoint lớn.
- **Đạo hàm (Derivative) & Bộ lọc:** Tính đạo hàm trên biến đo (`-Kd * d(rpmFilt)/dt`) thay vì sai số (`d(error)/dt`) để tránh Derivative Kick khi đổi setpoint, kết hợp bộ lọc thông thấp EMA (`RPM_LPF_ALPHA`).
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
  - Mức công suất chạy mặc định là **`65% * 255` (`MOTOR_RUN_PWM = 166/255`, `MOTOR_DEFAULT_POWER_PCT = 65.1%`)** để chừa **`~35%` (`+89 PWM`, `166 → 255`)** biên độ bù tải; chỉ cấp `PWM = 255` khi bù lực cản hoặc chạy bài test chẩn đoán Open-Loop có giám sát (tránh sụt áp LiPo 1500 mAh / mạch Buck / quá nhiệt L298N kéo dài).
  - Mọi thay đổi `Kp, Ki, Kd, Kff, CPR` phải được đánh dấu rõ ràng và luôn giữ cơ chế dừng khẩn cấp tức thì qua lệnh Serial `stop` (đồng thời `sp=0` bắt buộc phải dừng hẳn động cơ).
- **Bảo toàn cấu hình & dữ liệu:**
  - Không xóa `build_src_filter = -<*> +<main.cpp>` hoặc build flags Dual-USB trong `platformio.ini`.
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
