---
type: technical-report
status: implemented-not-hw-verified
created: 2026-11-22
project: "[[02_Projects/Agri Autobike/README|Agri Autobike]]"
tags: [pid, system-identification, simc, anti-windup, esp32-s3]
---

# Báo cáo: Nhận dạng `G(s)`, SIMC, Dynamic PID & Chống bão hòa (2026-11-22)

## 1. Bối cảnh & phát hiện
- Phân tích `am3test.webm`, log `m1/m2/m3`: Teleplot (DTR/RTS của CH343) reset ESP32-S3 → mất RAM, `SP` về `24 RPM`; dùng `scripts/teleplot_bridge.py` (`dtr=False, rts=False`) hoặc NVS để tránh.
- Sai số xác lập: Motor B vùng tuyến tính (`PWM=158`) `e_ss,mean = -0.03 RPM` (0.15%), gợn sóng ±10.9% do lượng tử hóa `1.25 RPM/xung` (960 CPR, Ts=50 ms). Motor A bị chặn sàn `PWM=70` → `-2.49 RPM`. `m3`: `+5.4..+10 RPM` do bão hòa `255` + "Integral Crushing".
- `Kp/Ki/Kd` trước đó là hằng số kinh nghiệm tĩnh, chưa có `G(s)`.

## 2. Thay đổi đã triển khai
| Hạng mục | Nội dung |
| :--- | :--- |
| Công suất mặc định | `MOTOR_RUN_PWM=166` (65%·255), `pct` khớp `pwm` |
| Đo tốc độ | M/T edge-to-edge + Kalman 1D thích nghi (`kf/kfq/kfr`) |
| Deadzone | 2 trạng thái stiction (`detectedPwmMin`) / Coulomb (`25`) |
| `sysid` | Bước vòng hở PWM 110→210, FOPDT `G(s)=Kdc·e^(-Ls)/(τs+1)`, Smith 2 điểm |
| SIMC | `λ=max(0.18, ratio·τ)`, `Kp0=τ/(Kdc(λ+L))` (chặn 5.0), `Ti=min(τ,4(λ+L))`, `Kd` chặn 0.5 |
| Inverse FF | `U_ff=166+(|SP|-RPM166)/Kdc` |
| Dynamic gain | 3 vùng: xác lập (`0.8Kp`, `Kd=0`), quá độ (`Kp·(1+0.45·min(1.5,|e|/4))`), taper `Ki` sát biên |
| Anti-windup | Back-calculation `Kb=10 s⁻¹` + integral separation |
| De-sat governor | `m3`, `PWM≥225` 1.5 s không tải → hạ `SP` về mức đạt được |
| Lưu trữ | NVS schema v3 (đọc được v2), `resetcfg` |
| CLI mới | `sysid`, `dyn`, `lambda`, `desat` |

Lệch kế hoạch: `IMC_LAMBDA_RATIO=1.0` (kế hoạch 0.85) và `SIMC_KP_MAX=5.0` do trễ lọc & nhiễu lượng tử hóa.

## 3. Trạng thái xác minh
- **Chưa** chạy `pio run` (sandbox chặn `pio`), **chưa** có log phần cứng cho `sysid`/dynamic PID. Chưa được khẳng định cải thiện độ chính xác.
- Giới hạn vật lý: lượng tử hóa encoder + backlash 30:1 → vẫn còn gợn sóng ~±1–3%.

## 4. Quy trình kiểm chứng
`pio run -t upload` → `m1` → `sysid` (bánh tự do) → `m2` → `m3`; so sánh `dyn=0` vs `dyn=1`; rung thì `lambda=1.4`.
Tiêu chí: `|e_ss,mean|<0.2 RPM`, overshoot <15%, settle 0.3–1.0 s, recovery 0.2–0.6 s, PWM không tải 150–190.

## 5. Ghi nhận thực nghiệm bất thường trên Motor A (2026-11-22 18:05)

### 5.1. Sự kiện đã quan sát (từ người dùng, lưu ý pin có thể đang yếu)
- **Chạy đồng thời cả 2 motor (`A & B`):**
  - `pwm_a` (và `pct_a`) luôn ở mức rất cao ngay cả trước khi ghì tải.
  - Khi tác động lực cản lên trục/bánh xe, `pwm_a` và `pct_a` lại có **xu hướng giảm xuống** thay vì tăng lên để bù tải.
- **Chạy riêng 1 mình Motor B (`B`):**
  - Hệ thống phản ứng và bám tốc độ **đúng như dự đoán**.

### 5.2. Các giả thuyết nguyên nhân cần tách biệt & kiểm chứng (chưa kết luận cuối cùng)
1. **Nguồn pin yếu & sụt áp khi kéo đồng thời 2 motor (Phần cứng):**
   - Motor A vốn yếu hơn Motor B (~`24.4` vs `30.8 RPM max`). Khi pin yếu và cấp tải cùng lúc cho cả 2 motor, điện áp vào L298N sụt mạnh → Motor A không đạt `SP` ngay khi không tải, buộc PID đẩy `pwm_a` lên sát trần. Khi chạy riêng Motor B, dòng tải giảm một nửa nên điện áp ít sụt và hệ hoạt động bình thường.
2. **Tương tác phần mềm chống bão hòa khi `pwm_a` đang sát trần (`src/main.cpp`):**
   - **`DESAT GOVERNOR` (`desat=1`):** Nếu `pwm_a >= 225` kéo dài `1.5 s` khi chưa gắn cờ `m3InLoad`, bộ governor tự hạ `SP_A` và xóa `m.integral = 0.0`, khiến `pwm_a`/`pct_a` tụt giảm đột ngột.
   - **Tương tác `effKi` taper (`0.30 * Ki`) + `Back-Calculation` (`Kb = 10.0`):** Khi `pwm_a` đang sát `255` mà có tải làm `pTerm + dTerm` tăng vọt (`uUnc > 255`), thành phần `-Kb*(uUnc - 255)` kéo mạnh `m.integral` đi xuống trong khi `effKi` bị giảm còn `30%`; ngay khi tốc độ dừng sụt (`dTerm` giảm), tổng `PWM` tụt dưới `255`.
3. **Nhiễu xung Encoder A hoặc bất thường phần cứng riêng kênh A / L298N `OUT1/2`:**
   - Nếu khi chịu tải dòng chổi than Motor A tăng tạo xung nhiễu giả trên `GPIO 4/5`, `rpm_a` đo ảo sẽ tăng cao hơn thực tế → PID tưởng bánh quay quá nhanh nên chủ động giảm `pwm_a`/`pct_a`.
4. **Biểu diễn đồ thị (Teleplot):**
   - Vì `pct_a = |pwm_a|/255 * 100` tính trực tiếp từ `pwm_a`, việc cả `pwm_a` và `pct_a` cùng giảm cho thấy lệnh PWM xuất từ firmware thực sự giảm; vẫn cần đối chiếu log chữ (`#`) kèm đồ thị để loại trừ nhầm kênh hoặc lỗi hiển thị trục.

### 5.3. Bước kiểm tra chẩn đoán đề xuất (lần đo tới khi đã sạc đầy pin)
1. Sạc đầy pin LiPo (hoặc đo điện áp đầu vào L298N khi chạy 1 motor vs 2 motor).
2. **Kiểm tra tính phi tuyến của cả 2 motor (`Motor A` và `Motor B`)** trên toàn dải hoạt động (đường cong tĩnh `PWM -> RPM` từ `0..255` qua `m1`, vùng ma sát tĩnh/deadzone, độ cong bão hòa ở vùng PWM cao, sai lệch giữa chạy đơn vs chạy song song) **trước khi chốt phương án xác định tham số PID cuối cùng**.
3. Test riêng 1 mình Motor A (`a` → `m3`) và đối chiếu với chạy cả 2 motor (`both` → `m3`).
4. Thử tắt tạm các lớp điều khiển mới (`desat=0`, `dyn=0`) và ghi lại dòng log `#` (đặc biệt xem có xuất hiện `# [DESAT GOVERNOR A]` hay `rpm_a` tăng bất thường lúc ghì tay không).

### 5.4. Quyết định định hướng tạm thời (2026-11-22 18:11)
- **Điều kiện tiên quyết để chốt PID cuối cùng:** Bắt buộc phải kiểm tra và đánh giá rõ **tính phi tuyến** của các motor trước khi lựa chọn/chốt phương pháp xác định tham số PID cuối cùng.
- **Phương án tạm thời hiện tại:** Tạm chọn chuẩn **Module Optimum (Modulus Optimum / Tối ưu mô-đun)** cho bước chỉnh định hiện tại trong lúc chờ dữ liệu đo tính phi tuyến đầy đủ của 2 motor.

## 6. Liên kết
Kế hoạch: [[PID_Gs_Dynamic_Desaturation_Plan_2026-11-22]] · Audit: [[ESP32-S3_PID_Firmware_Audit_2026-11-22]]
