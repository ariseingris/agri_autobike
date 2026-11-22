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

## 5. Liên kết
Kế hoạch: [[PID_Gs_Dynamic_Desaturation_Plan_2026-11-22]] · Audit: [[ESP32-S3_PID_Firmware_Audit_2026-11-22]]
