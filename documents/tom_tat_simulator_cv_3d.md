# Tóm tắt kế hoạch Agri Autobike CV và mô phỏng 3D

**Trạng thái:** Kế hoạch/giả định cho bản đầu; chưa có triển khai hay benchmark simulator.

## Mục tiêu và thứ tự

1. Xây Computer Vision workbench trên PC trước; xem camera/video và line/lane geometry cùng overlay trực tiếp.
2. Dùng cùng pipeline đó với camera trong mô phỏng Webots.
3. Chạy xe vi sai từ mũi tên `start`, đi zigzag qua đủ bốn luống, rồi ra cửa `out` trong [bản đồ top view](topview_map_simulation.png).
4. Thêm các roadblock tĩnh, lặp lại được. Xe đi vòng qua luống/lối khác, quay lại hoàn tất luống bị hoãn rồi mới ra `out`.

Kịch bản test phải luôn còn ít nhất một tuyến an toàn đi hết bốn luống. Trường hợp toàn bộ tuyến bị chặn (OOD/Out of Scope) nằm ngoài MVP. Xe không được bỏ luống rồi báo hoàn tất.

## Xe, cảm biến, môi trường

- Xe vi sai với encoder ở bánh.
- Bốn cảm biến khoảng cách hướng trước, sau, trái, phải.
- Camera gắn gimbal/trụ; có thể thay đổi góc và độ cao.
- Mô phỏng chọn **Webots**. Pi 5 và ESP32-S3 là bước triển khai phần cứng về sau.
- Môi trường mục tiêu ban đầu là blueprint hiện có: bốn luống, `start`, `out`, lối đi và roadblock.

## Kích thước khởi đầu (giả định)

Ước lượng từ tỉ lệ ảnh, lấy bề rộng khu vực là 12 m, rồi nới headland để thử quay đầu:

| Hạng mục | Giá trị |
|---|---:|
| Khu vực | 12.0 × 10.5 m |
| Luống | 1.05 × 6.3 m |
| Lối đi giữa luống | khoảng 1.8 m thông thủy |
| Headland đầu/cuối | khoảng 2.1 m |
| Cửa | khoảng 1.2 m rộng |
| Xe tạm giả định | 0.65 × 0.45 m |

Các số trên chỉ để dựng bản simulator đầu. Khoảng cách hàng cây ngoài thực tế phụ thuộc cây trồng và thiết bị; không coi đây là khuyến nghị canh tác. Khi có kích thước xe và một kích thước thực trên blueprint, scale lại và tính footprint/clearance/quay đầu.

## Thuật toán và phân lớp

- **CV:** OpenCV-first; ROI, threshold/contour và line/lane geometry trước. DL/YOLO không nằm trong MVP.
- **Coverage mission:** theo dõi trạng thái từng luống và thứ tự zigzag; luống bị hoãn vẫn phải hoàn tất.
- **A\*:** tìm các đoạn đường an toàn giữa waypoint/đầu luống và đường vòng quanh roadblock.
- **Pure Pursuit:** bám đường waypoint và chuyển thành lệnh bánh trái/phải.
- **Encoder odometry:** ước lượng pose từ góc quay bánh.
- **Range sensors:** cung cấp quan sát vật cản. Mô hình roadblock phải nằm trong phạm vi và hướng đo của sensor; vị trí bí mật trong Webots không được đưa thẳng vào thuật toán.

## Hiển thị

- Camera panel: frame live, line/lane đang phát hiện, sai lệch/trạng thái và local guidance.
- Top view: bản đồ, pose xe, start/out, đường toàn cục, furrow progress, roadblock và sensor readings.
- Dùng Webots để quan sát cảnh 3D; dùng một cửa sổ composite OpenCV cho camera và map/status trong MVP. Đường map chiếu lên ảnh camera chỉ khi có camera calibration và pose gimbal hiện tại.

## PC và hiệu năng ban đầu

- Theo thông tin người dùng: NVIDIA RTX 5060 16 GB, Intel Core i7 (model ghi “256K”, cần xác nhận để benchmark), RAM và OS hệ thống chưa chốt.
- Python 3.12, OpenCV, NumPy, PyYAML; Webots R2025a stable là mục tiêu.
- Mục tiêu prototype: ít nhất 15 FPS hiển thị trong 60 giây ở 640×480; đây là ngưỡng ban đầu, cần đo thực tế.

## Cần bổ sung khi sẵn sàng

- Một kích thước thực làm mốc và kích thước xe/khoảng cách hai bánh/đường kính bánh.
- CPR/PPR encoder; loại và tầm đo/góc mở của bốn range sensors.
- Camera FOV/resolution và giới hạn góc/độ cao gimbal.
- RAM, OS và tên CPU chính xác để lặp lại benchmark.

Thông số này có thể bắt đầu bằng giá trị giả lập cấu hình được. Chi tiết feature, yêu cầu nghiệm thu và plan nằm trong [spec](../specs/001-field-navigation-simulator/spec.md) và [implementation plan](../specs/001-field-navigation-simulator/plan.md).
