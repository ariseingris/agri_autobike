# Hướng dẫn Làm Nguồn, Đấu Nối & Checklist Kiểm tra Phần cứng (`ESP32-S3 N16R8 + L298N + 2× JGB37-545`)

> **Mục đích tài liệu:** Khắc phục triệt để tình trạng **`cnt=0, rawEdg=0, lvl=1/1`** và **`[SAFE HALT: NO ENCODER PULSE -> PWM=0]`** đã ghi nhận ngày `2026-11-27`, tách bạch rõ lỗi **nguồn động lực (Pin / Buck / L298N)** với lỗi **cụm Hall Encoder (`JGB37-545`)** trước khi hiệu chuẩn `CPR` và chạy PID.
> **Đối chiếu cấu hình firmware:** [`src/config.h`](file:///home/arise/workspace/embedded/pid_test/src/config.h) | **Báo cáo phần cứng gốc:** [`ESP32-S3_Motor_Encoder_PID_Bringup_Report_2026-11-21.md`](file:///home/arise/obsidian/02_Projects/Agri%20Autobike/ESP32-S3_Motor_Encoder_PID_Bringup_Report_2026-11-21.md)

---

## 1. Tóm tắt nguyên nhân từ log thực tế (`2026-11-27`)

- Khi chạy `diag=180` suốt `~7 s`, ESP32-S3 đã xuất xung chuẩn `IN1=180, IN2=0` (`GPIO 1/2`) và `IN3=180, IN4=0` (`GPIO 42/41`) với chu kỳ `dt = 50.01 ms`.
- Tuy nhiên, cả 4 chân Encoder (`GPIO 4, 5, 6, 7`) đứng cứng ở mức logic **`lvl = 1/1`**, `cnt = 0`, `rawEdg = 0` → không có xung kéo xuống `0V` đi vào ESP32-S3 (nên chế độ PID kích hoạt **`SAFE HALT`** sau `3.0 s` để bảo vệ mạch).
- Trước đây ISR phần mềm `15 µs` cũ từng biến gai nhiễu EMI `< 12.5 µs` từ chổi than/L298N thành xung tiến ảo; khi chuyển sang bộ đếm phần cứng **`PCNT` 4×** kèm bộ lọc glitch `12.5 µs`, nhiễu bị lọc sạch nên lộ rõ **tín hiệu Hall thật chưa về tới GPIO**.

---

## 2. Sơ đồ Kiến trúc Nguồn & Nối đất chung (`Common GND`)

### 2.1. Nguyên tắc làm nguồn bắt buộc
1. **Nhánh động lực (Motor 12V):**
   - `Pin LiPo 1500 mAh` → `Công tắc tổng` → cọc **`+12V`** và **`GND`** trên module cầu H **L298N**.
   - **Jumper ổn áp `5V_EN` trên L298N:** Chỉ cắm jumper này khi nguồn Pin cấp vào L298N **`<= 12V`** (Pin LiPo 2S `7.4–8.4V` hoặc 3S `11.1–12.6V` sát ngưỡng — nếu chạy `3S` đầy `12.6V` hoặc tải nặng khiến IC 78M05 trên L298N nóng rát, **nên tháo jumper `5V_EN` và cấp `5V` logic từ mạch Buck riêng**).
   - **Lưu ý sụt áp cầu H L298N:** Cầu H BJT L298N sụt áp khoảng **`1.8V – 2.5V`** so với áp pin (ví dụ dùng pin LiPo 2S `7.4V` thì áp ra motor chỉ còn `~5V`, giải thích một phần vì sao tốc độ tối đa đo được thấp hơn mức `200 RPM` @ `12V`).
2. **Nhánh logic (`ESP32-S3 N16R8`):**
   - **Khi testbench nối máy tính:** Cấp nguồn cho ESP32-S3 qua cổng USB-C **`UART/COM`** (chip WCH CH343, nhận `/dev/ttyACM0`). **Không** nối đồng thời đầu ra `5V` của mạch Buck vào chân `5V/VIN` của ESP32-S3 khi đang cắm cáp USB trừ khi có diode chống dòng ngược.
   - **Khi chạy độc lập bằng pin (không cắm USB):** `Pin LiPo` → `Mạch hạ áp Buck (chỉnh đúng 5.0V trước khi cắm)` → chân **`5V` (VIN)** và **`GND`** của ESP32-S3.
3. **Điểm nối đất chung (`COMMON GND` — Star Ground):**
   - **Bắt buộc** nối chung `GND Pin` ↔ `GND L298N` ↔ `GND Buck` ↔ `GND ESP32-S3` ↔ `GND Encoder A & B` về **cùng 1 điểm nút** (khuyên dùng cọc `GND` trung tâm trên cầu đấu L298N làm gốc, không xâu chuỗi lòng vòng).
   - Nếu thiếu dây `GND` chung giữa ESP32-S3 và L298N, tín hiệu PWM `IN1..IN4` sẽ bị trôi mức và motor không quay hoặc giật loạn.
4. **Nguồn nuôi cụm Hall Encoder (`3.3V` khuyến nghị):**
   - Lấy từ chân **`3V3`** (và **`GND`**) của ESP32-S3 cấp cho `VCC` + `GND` của cả 2 cụm Hall Encoder `JGB37-545`.
   - **Lý do dùng `3.3V` thay vì `5V`:** GPIO của ESP32-S3 chuẩn logic **`3.3V`** (không chịu 5V lâu dài); đa số mạch Hall trên `JGB37-545` chạy tốt ở `3.3V–5V` và kéo nội trở lên `VCC` của chính mạch encoder. Dùng `3.3V` vừa an toàn tuyệt đối cho ESP32-S3 vừa tránh sụt áp do mạch 78M05 trên L298N.

### 2.2. Sơ đồ khối đấu nối tổng thể

```text
  [ Pin LiPo 1500 mAh ]
     (+) ──► [ Công tắc ] ──┬──► L298N [ +12V / VMS ]
                            └──► [ Mạch Buck 5.0V ] ──► (Chỉ dùng khi rút cáp USB -> chân 5V ESP32-S3)
     (-) ───────────────────────► L298N [ GND ] ◄──(NÚT STAR GND CHUNG)──► GND Buck / GND ESP32-S3 / GND Hall A,B

  [ ESP32-S3 N16R8 ]                             [ L298N Driver (ENA & ENB cắm jumper +5V) ]
     GPIO 1  (Hàng phải) ──────────────────────► IN1  ──┐
     GPIO 2  (Hàng phải) ──────────────────────► IN2  ──┼──► OUT1, OUT2 ──► Motor A (M+, M-)
     GPIO 42 (Hàng phải) ──────────────────────► IN3  ──┐
     GPIO 41 (Hàng phải) ──────────────────────► IN4  ──┼──► OUT3, OUT4 ──► Motor B (M+, M-)

     3V3     (Hàng trái) ──────────────────────► VCC Encoder A & VCC Encoder B
     GND     ──────────────────────────────────► GND Encoder A & GND Encoder B (chung nút GND)
     GPIO 4  (Hàng trái, dưới RST) ◄─────────── Encoder A Pha A (C1)
     GPIO 5  (Hàng trái)           ◄─────────── Encoder A Pha B (C2)
     GPIO 6  (Hàng trái)           ◄─────────── Encoder B Pha A (C1)
     GPIO 7  (Hàng trái)           ◄─────────── Encoder B Pha B (C2)
```

---

## 3. Bảng Đấu Nối Chi Tiết (Khớp `src/config.h`)

### 3.1. Bảng chân ESP32-S3 (`N16R8`) ↔ L298N & Encoder

| Cụm | Ký hiệu | Chân ESP32-S3 | Vị trí vật lý trên DevKit | Ghi chú an toàn |
| :--- | :--- | :---: | :--- | :--- |
| **Motor A (Kênh 1)** | `IN1` / `IN2` | **`GPIO 1`** / **`GPIO 2`** | Hàng phải (ngay dưới `RX`) | An toàn (UART0 là `43/44`) |
| **Motor A (Enable)** | `ENA` | Jumper `+5V` (`-1`) | Chốt jumper đen trên L298N | Giữ nguyên cắm sẵn |
| **Motor B (Kênh 2)** | `IN3` / `IN4` | **`GPIO 42`** / **`GPIO 41`** | Hàng phải (dưới `GPIO 2`) | An toàn |
| **Motor B (Enable)** | `ENB` | Jumper `+5V` (`-1`) | Chốt jumper đen trên L298N | Giữ nguyên cắm sẵn |
| **Encoder A** | `C1 (A)` / `C2 (B)` | **`GPIO 4`** / **`GPIO 5`** | Hàng trái (dưới `3V3, 3V3, RST`) | Firmware bật `INPUT_PULLUP` + `PCNT` 4× |
| **Encoder B** | `C1 (A)` / `C2 (B)` | **`GPIO 6`** / **`GPIO 7`** | Hàng trái (liền dưới `GPIO 5`) | Firmware bật `INPUT_PULLUP` + `PCNT` 4× |

> [!WARNING]
> **Thứ tự chân hàng bên trái ESP32-S3 DevKit (`N16R8`)** từ trên xuống (phía ăng-ten):
> `1: 3V3` → `2: 3V3` → `3: RST` → **`4: GPIO 4`** → **`5: GPIO 5`** → **`6: GPIO 6`** → **`7: GPIO 7`** → `8: GPIO 15`...
> **Chân cấm xâm phạm:** `GPIO 19, 20` (Native USB), `GPIO 43, 44` (UART0), `GPIO 26..37` (SPI Flash & Octal PSRAM), `GPIO 0, 3, 45, 46` (Strapping pins).

### 3.2. Giắc 6 dây của Motor `JGB37-545`

| Thứ tự phổ biến | Màu dây tiêu chuẩn | Chức năng | Nối vào |
| :---: | :--- | :--- | :--- |
| **1** | Đỏ (`Red`) | Động lực Motor `M+` | `OUT1` (A) / `OUT3` (B) trên L298N |
| **2** | Đen (`Black`) | **`GND` mạch Hall Encoder** | **`GND` chung với ESP32-S3** |
| **3** | Vàng (`Yellow`) | **Tín hiệu Pha A (`C1`)** | **`GPIO 4`** (A) / **`GPIO 6`** (B) |
| **4** | Xanh lá (`Green`) | **Tín hiệu Pha B (`C2`)** | **`GPIO 5`** (A) / **`GPIO 7`** (B) |
| **5** | Xanh dương (`Blue`) | **`VCC` mạch Hall (`3.3V–5V`)** | **`3V3` trên ESP32-S3** |
| **6** | Trắng (`White`) | Động lực Motor `M-` | `OUT2` (A) / `OUT4` (B) trên L298N |

> [!CAUTION]
> **Không tin tuyệt đối vào màu dây!** Một số lô động cơ `JGB37-545` / `JGB37-520` trên thị trường bị đảo vị trí giữa cặp dây nguồn Hall (`Đen / Xanh dương`) hoặc dùng dây `Nâu / Cam`. Hãy **soi trực tiếp chữ in trên mạch PCB tròn màu đen/xanh ở đuôi motor** (`M1`, `M2`, `GND`, `C1/A`, `C2/B`, `VCC/+`) để dò từng sợi dây từ giắc về mạch. Nếu cấp ngược `VCC ↔ GND` vào IC Hall, mạch Hall sẽ nóng và chết ngay.

---

## 4. Checklist Kiểm tra Thực tế Từng bước (Dùng VOM & Serial Monitor)

### Bước 1 — Đo nguồn cấp bằng đồng hồ VOM (Thang `DC Voltage`)
- [ ] **Pin LiPo:** Đo trực tiếp hai cực pin sau công tắc. Pin `2S` phải `7.4V – 8.4V`, `3S` phải `11.1V – 12.6V` (nếu `2S < 6.8V` hoặc `3S < 10.2V` → sạc lại pin ngay).
- [ ] **Đầu vào L298N (`+12V` & `GND`):** Đo ngay trên ốc siết của L298N lúc chưa tải và lúc bật `diag=180`. Nếu áp sụt mạnh `> 1.5V` lúc bật tải → pin yếu hoặc dây nguồn/công tắc tiếp xúc kém.
- [ ] **Đầu ra Buck `5V` (nếu dùng):** Đo trước khi cắm vào ESP32-S3, đảm bảo đúng `4.95V – 5.05V`.
- [ ] **Nguồn nuôi Hall ngay tại đuôi 2 motor (`VCC` ↔ `GND`):** Chạm kim VOM trực tiếp lên mối hàn `VCC` và `GND` trên PCB tròn ở đuôi Motor A và Motor B — **bắt buộc phải đo được `~3.25V – 3.35V`** (nếu `0V` là đứt dây/lỏng giắc/chưa cắm `3V3` hoặc `GND`).

### Bước 2 — Kiểm tra thông mạch `Common GND` (Thang `Ω` / Còi thông mạch)
- [ ] Tắt hết nguồn (`Pin` & rút cáp `USB`), đo thông mạch từ cọc **`GND` L298N** tới:
  - [ ] Chân **`GND` ESP32-S3** (`< 1 Ω`).
  - [ ] Dây **`GND` (Đen)** tại giắc Encoder Motor A (`< 1 Ω`).
  - [ ] Dây **`GND` (Đen)** tại giắc Encoder Motor B (`< 1 Ω`).
  - [ ] Đầu ra **`GND` mạch Buck** (`< 1 Ω`).

### Bước 3 — Kiểm tra mạch công suất L298N & Chiều quay Motor (`diag=180`)
- [ ] Bật nguồn Pin, mở Serial Monitor `/dev/ttyACM0` (`115200` baud), gõ `diag=180`:
  - [ ] **Nếu 2 motor QUAY đều:** Phần nguồn động lực & L298N **ĐẠT** → chuyển thẳng sang Bước 4 & Bước 5 để tìm lỗi Encoder.
  - [ ] **Nếu motor KHÔNG QUAY:** Đo VOM ngay tại ốc `OUT1–OUT2` (Motor A) và `OUT3–OUT4` (Motor B) xem có điện áp DC `~5V–10V` không; đo tại `GPIO 1` và `GPIO 42` xem có áp trung bình `~2.3V` (`180/255 * 3.3V`) không; kiểm tra 2 jumper đen `ENA`/`ENB` trên L298N có cắm chặt không.

### Bước 4 — Test sống chân `GPIO 4, 5, 6, 7` & bộ đếm `PCNT` trên ESP32-S3 (Cô lập MCU)
- [ ] Gửi lệnh `zero` qua Serial Monitor (motor đứng yên ở `MODE_CALIBRATE`).
- [ ] Dùng 1 sợi dây jumper cắm từ **`GND`** của ESP32-S3, lần lượt chạm nhả nhanh `5–10` lần vào từng chân **`GPIO 4`**, **`GPIO 5`**, **`GPIO 6`**, **`GPIO 7`**:
  - [ ] Quan sát dòng `#   SIDE A/B ... EncA(4,5)` mỗi `0.5 s`: khi giữ chạm `GND`, **`lvl` phải đổi từ `1` sang `0`**, và `rawEdg` / `cnt` phải tăng ngay.
  - [ ] Nếu chạm trực tiếp `GND` mà `lvl` vẫn không xuống `0` → kiểm tra lại đúng chân `GPIO 4..7` trên board (hay bị cắm nhầm hàng/lệch chân dưới `RST`), hoặc test thử bằng lệnh `scan=1`.

### Bước 5 — Đo kiểm mạch Hall Encoder ở đuôi Motor A & B
- [ ] **Phân biệt dây động lực và dây Hall (khi rút giắc ra):** Đo điện trở bằng VOM — hai dây motor (`M+`, `M-`) có điện trở nhỏ (`~2–15 Ω`); 4 dây Hall không thông `Ω` thấp với 2 dây motor.
- [ ] **Test xung tĩnh bằng VOM (bài test quyết định nhất):**
  1. Chỉ cấp **`3.3V` vào `VCC`** và **`GND` vào `GND`** của cụm Encoder (không cần bật L298N).
  2. Đặt VOM thang `DC Voltage`, que đen đặt vào **`GND`**, que đỏ chạm vào chân **`C1` (Vàng / Pha A)**.
  3. **Xoay thật chậm trục bánh xe bằng tay** (từng chút một, vì hộp số `30:1` nên `1` vòng trục bánh = `30` vòng đĩa từ ở đuôi motor → chỉ cần nhích nhẹ trục bánh là đĩa từ đã quay qua nhiều cực nam châm):
     - [ ] **ĐẠT:** Điện áp VOM nhảy rõ rệt qua lại giữa **`~0.0V – 0.2V`** và **`~3.2V – 3.3V`**.
     - [ ] **LỖI:** Điện áp đứng im ở `0V` hoặc đứng im ở `3.3V` dù xoay tay nhiều vòng → kiểm tra lại đúng thứ tự `VCC/GND` trên PCB đuôi motor, đứt dây bên trong giắc 6 chân, đĩa từ bị trượt/rơi khỏi trục đuôi motor, hoặc IC Hall đã hỏng.
  4. Làm tương tự với dây **`C2` (Xanh lá / Pha B)** của cả Motor A và Motor B.
- [ ] **Nếu VOM đã nhảy `0V ↔ 3.3V` tốt mà cắm vào ESP32-S3 vẫn `cnt=0`:** Bật `scan=1` trong Serial Monitor rồi xoay tay bánh xe — nếu thấy dòng `# [GPIO SCANNER] Phat hien xung Encoder tren chan khac: GPIO...` tức là đang cắm lệch vị trí chân trên header trái.

### Bước 6 — Chống nhiễu EMI & Quy trình Hiệu chuẩn lại sau khi có xung thật
- [ ] **Chống nhiễu chổi than & L298N:** Nếu có sẵn tụ gốm **`100 nF` (`0.1 µF`, mã `104`)**, hàn/kẹp 1 tụ trực tiếp qua 2 cực motor `M+`/`M-` sát vỏ motor; đi bó 4 dây tín hiệu Encoder tách xa cặp dây động lực `M+`/`M-` và nguồn `12V`.
- [ ] Sau khi `zero` + xoay tay đã thấy `cnt` và `rawEdg` nhảy đều trên cả 2 kênh:
  1. Gửi `zero` → xoay tay bánh A và B thuận **đúng `5` vòng** → gửi `caldone=5` (chốt `CPR` thực tế cho `PCNT` 4×).
  2. Chạy `m1` (quét mở vòng `0..255` tìm `PWM_min` và `RPM_max`).
  3. Chạy `sysid` (để bánh quay tự do hoàn toàn, nhận dạng `G(s)` và tự tính `SIMC`).
  4. Chạy `m2` (kiểm tra bước nhảy không tải) → `m3` (ghì tải nhẹ/vừa bằng tay và xem đồ thị Teleplot `/dev/ttyACM0` kiểm tra độ mượt khi bù `PWM`).

---

## 5. Tài liệu & Link hướng dẫn tham khảo

- **ESP32-S3 Pinout & Phần cứng DevKit (Espressif chính thức):**
  - [ESP32-S3-DevKitC-1 User Guide & Pin Layout](https://docs.espressif.com/projects/esp-idf/en/latest/esp32s3/hw-reference/esp32-s3-devkitc-1.html)
  - [ESP32-S3 Pulse Counter (PCNT) Programming Guide](https://docs.espressif.com/projects/esp-idf/en/latest/esp32s3/api-reference/peripherals/pcnt.html)
  - [ESP32-S3 GPIO & RTC GPIO Reference](https://docs.espressif.com/projects/esp-idf/en/latest/esp32s3/api-reference/peripherals/gpio.html)
  - [Espressif ESP32-S3 Datasheets & Technical Reference Manual](https://www.espressif.com/en/support/documents/technical-documents?field_type_tid=1423)
- **Đấu nối Nguồn, Common GND & L298N với ESP32:**
  - [Random Nerd Tutorials — ESP32 with DC Motor and L298N Motor Driver](https://randomnerdtutorials.com/esp32-dc-motor-l298n-motor-driver-control-speed-direction/)
  - [Last Minute Engineers — L298N DC & Stepper Motor Driver Tutorial (Nguồn, 5V Jumper, Common GND)](https://lastminuteengineers.com/l298n-dc-stepper-driver-arduino-tutorial/)
- **Kiểm tra Giắc 6 dây & Cảm biến Hall Encoder trên Motor giảm tốc:**
  - [Element14 Community — Simple DC Motor Control with Quadrature Hall Encoder](https://community.element14.com/communities/do-it-yourself/b/blog/posts/simple-arduino-dc-motor-control-with-encoder-part-1)
