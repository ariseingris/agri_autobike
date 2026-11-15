# Tổng hợp dự án xe tự hành

## Raspberry Pi 5 (4GB) · Raspberry Pi Camera · ESP32-S3 · MPU6050 · Motor Driver

> **Mục đích tài liệu:** Ghi lại phần cứng đã được xác nhận, kiến trúc
> hệ thống được đề xuất, hướng triển khai PID và Computer Vision, giao
> tiếp giữa hai bộ xử lý, lộ trình phát triển và các thông tin còn cần
> xác minh.
>
> **Lưu ý về trạng thái:** Đây là bản tổng hợp kế hoạch từ cuộc trò
> chuyện, không phải báo cáo cho thấy hệ thống đã được lắp ráp, lập
> trình hoặc kiểm thử thành công.

------------------------------------------------------------------------

## 1. Tổng quan dự án

Dự án hướng tới xây dựng một **xe tự hành (Autonomous Mobile Robot)** có
khả năng quan sát môi trường bằng camera, xác định đường đi và điều
khiển động cơ dựa trên phản hồi cảm biến.

Hai nhóm công việc kỹ thuật chính:

1.  **Computer Vision và mô phỏng trên PC:** dựng môi trường 3D, lấy
    frame từ camera mô phỏng/camera kết nối, phát hiện line/lane, hiển
    thị đường đi và điều phối lộ trình tới cửa đích.
2.  **Điều khiển xe:** xe vi sai dùng encoder ở bánh; Raspberry Pi 5 và
    ESP32-S3 là kiến trúc triển khai phần cứng về sau, không phải điều
    kiện để phát triển/test mô phỏng CV trên PC.

Hướng phát triển ban đầu nên tập trung vào việc xe chạy ổn định và bám
đường đơn giản trước khi mở rộng sang nhận diện vật cản hoặc các chức
năng tự hành nâng cao.

## 2. Phần cứng hiện có và thông tin còn thiếu

### 2.1. Phần cứng đã được người dùng xác nhận

  -----------------------------------------------------------------------
  Thành phần              Thông tin đã biết       Vai trò dự kiến
  ----------------------- ----------------------- -----------------------
  Raspberry Pi 5          Bản 4GB RAM             Máy tính trung tâm, xử
                                                  lý ảnh và điều phối

  Raspberry Pi Camera     Có camera dành cho      Thu nhận hình ảnh
                          Raspberry Pi; chưa rõ   
                          model                   

  ESP32-S3                Có bo mạch ESP32-S3     Điều khiển thời gian
                                                  thực, giao tiếp cảm
                                                  biến và động cơ

  MPU6050                 Có module MPU6050       Đo gia tốc và vận tốc
                                                  góc

  Motor driver            Có driver; chưa rõ      Điều khiển công suất
                          model                   động cơ

  Cơ cấu xe               Xe vi sai; bánh xe có  Điều khiển chuyển động
                          encoder                và odometry

  Cảm biến khoảng cách    Bố trí bốn hướng       Phát hiện vật cản quanh
                                                  xe

  Camera và gimbal        Camera có thể thay đổi Thu ảnh; góc/độ cao có
                          góc/độ cao trên gimbal thể thay đổi trong test
  -----------------------------------------------------------------------

### 2.2. Thông tin chưa được xác nhận

Không nên tự giả định các thông tin sau khi thiết kế mạch hoặc viết
firmware:

-   Model chính xác của camera Raspberry Pi.
-   Model motor driver (ví dụ L298N, TB6612FNG, BTS7960 hoặc loại khác).
-   Loại động cơ, điện áp định mức và dòng điện định mức/stall.
-   Model encoder và số xung/vòng, đường kính bánh, khoảng cách hai bánh.
-   Pin/nguồn cấp, điện áp, dòng xả và bộ ổn áp cho Raspberry Pi/ESP32.
-   Số lượng động cơ, cách bố trí bánh và kích thước xe.
-   Mục tiêu vận hành: bám vạch trên mặt phẳng, nhận diện làn đường, hay
    tự hành và tránh vật cản.

Các thông tin này cần được xác định trước khi chốt sơ đồ chân, nguồn
điện, công thức điều khiển và thông số PID.

## 3. Kiến trúc hệ thống đề xuất

Đề xuất chia hệ thống thành hai tầng xử lý.

### 3.1. Raspberry Pi 5 --- xử lý cấp cao (High-level)

Nhiệm vụ:

-   Nhận hình ảnh từ camera.
-   Tiền xử lý ảnh bằng OpenCV.
-   Phát hiện vạch hoặc làn đường.
-   Ước lượng tâm đường, sai lệch và hướng đường.
-   Tạo lệnh mục tiêu như tốc độ và hướng lái.
-   Gửi lệnh đến ESP32-S3.
-   Nhận trạng thái, dữ liệu cảm biến và thông tin lỗi để giám sát/ghi
    log.

Raspberry Pi 5 chạy Linux, phù hợp với xử lý ảnh và các tác vụ tính toán
cấp cao. Tuy nhiên, Linux thông thường không bảo đảm thời gian thực
cứng; vì vậy không nên phụ thuộc vào Raspberry Pi để tạo vòng PID động
cơ có chu kỳ nghiêm ngặt.

### 3.2. ESP32-S3 --- điều khiển cấp thấp (Low-level)

Nhiệm vụ:

-   Đọc MPU6050 qua I2C.
-   Đọc encoder nếu xe có trang bị.
-   Chạy bộ điều khiển theo chu kỳ cố định.
-   Tạo PWM và tín hiệu chiều quay cho motor driver.
-   Giới hạn lệnh điều khiển.
-   Theo dõi timeout/mất kết nối với Raspberry Pi.
-   Đưa động cơ về trạng thái an toàn khi có lỗi.

ESP32-S3 nên tiếp tục chạy vòng điều khiển cục bộ ngay cả khi tác vụ xử
lý ảnh trên Pi bị chậm. Khi mất liên lạc quá thời gian cho phép, ESP32
phải dừng hoặc chuyển sang trạng thái an toàn đã định nghĩa, không giữ
vô thời hạn lệnh PWM cũ.

### 3.3. Sơ đồ luồng dữ liệu

``` text
Raspberry Pi Camera
        |
        v
Raspberry Pi 5 (4GB)
  - Picamera2
  - OpenCV / NumPy
  - Line/Lane Detection
  - Calculate position/heading error
  - Generate target commands
        |
        | USB Serial hoặc UART
        v
ESP32-S3
  - Read MPU6050
  - Read encoder (nếu có)
  - Control algorithm / PID
  - PWM + direction
        |
        v
Motor Driver
        |
        v
DC Motors / Steering mechanism
```

Phản hồi từ ESP32 (RPM, vận tốc góc, trạng thái và lỗi) có thể được gửi
ngược về Raspberry Pi để giám sát và ghi log.

### 3.4. Vì sao nên chia hai bộ xử lý?

-   Pi đảm nhiệm tác vụ nặng và có độ biến thiên thời gian xử lý cao như
    Computer Vision.
-   ESP32 đảm nhiệm vòng điều khiển có chu kỳ đều hơn.
-   Việc tách biệt giúp kiểm thử từng subsystem độc lập.
-   Có thể thay đổi thuật toán Vision mà không phải viết lại toàn bộ
    firmware điều khiển động cơ.

## 4. Thiết kế điều khiển PID

PID là bộ điều khiển phản hồi dựa trên sai số giữa giá trị mục tiêu và
giá trị đo được.

Công thức PID dạng liên tục:

\[ e(t)=r(t)-y(t) \]

\[ u(t)=K_p e(t)+K_i`\int `{=tex}e(t),dt+K_d`\frac{de(t)}{dt}`{=tex} \]

Trong đó:

-   (r(t)): giá trị mục tiêu (setpoint).
-   (y(t)): giá trị đo được (measurement).
-   (e(t)): sai số.
-   (K_p): hệ số tỉ lệ.
-   (K_i): hệ số tích phân.
-   (K_d): hệ số vi phân.
-   (u(t)): đầu ra bộ điều khiển.

Khi triển khai số trên ESP32, cần dùng chu kỳ lấy mẫu (T_s) xác định và
tính toán tích phân/vi phân theo thời gian thực tế hoặc chu kỳ đã cố
định.

### 4.1. Speed PID --- điều khiển tốc độ bánh xe

Mục tiêu: đưa tốc độ thực tế của động cơ/bánh xe về tốc độ mục tiêu.

\[
e_v\[k\]=v\_{`\text{target}`{=tex}}\[k\]-v\_{`\text{measured}`{=tex}}\[k\]
\]

Đầu ra PID được chuyển thành PWM (có giới hạn min/max phù hợp với driver
và động cơ).

**Điều kiện quan trọng:** Speed PID cần phép đo tốc độ thực tế. Encoder
là phương án phản hồi phổ biến: đếm xung trong một khoảng thời gian hoặc
đo thời gian giữa các xung để ước lượng RPM.

MPU6050 không đo trực tiếp tốc độ quay của bánh xe. Nếu không có encoder
hoặc cảm biến tốc độ tương đương, không thể thực hiện Speed PID bánh xe
theo cách phản hồi thông thường. Khi đó chỉ có thể điều khiển PWM hở
vòng hoặc dùng một phương pháp ước lượng khác với giới hạn rõ ràng.

Nếu có encoder, cần xác định: - Encoder gắn trên trục motor hay trục
bánh. - Số xung mỗi vòng (PPR/CPR) và cách tính theo quadrature. - Tỉ số
truyền hộp số. - Đường kính bánh xe. - Tốc độ lấy mẫu và cách lọc tốc
độ.

### 4.2. Steering/Heading Control --- điều khiển hướng

Nguồn thông tin có thể kết hợp:

-   Computer Vision: sai lệch vị trí xe so với tâm đường.
-   MPU6050: vận tốc góc đo bằng gyroscope, hỗ trợ điều khiển tốc độ
    quay và ổn định chuyển động.

Ví dụ tính sai lệch tâm đường từ ảnh:

\[ e_x=`\frac{x_{\text{target}}-W/2}{W/2}`{=tex} \]

Trong đó: - (W): chiều rộng ảnh. - (x\_{`\text{target}`{=tex}}): tọa độ
tâm đường được phát hiện. - (W/2): tâm ảnh.

Dấu của sai lệch phải được quy ước thống nhất với chiều dương trái/phải
của xe.

Có thể dùng sai lệch Vision làm đầu vào bộ điều khiển bên ngoài để tạo
lệnh quay mong muốn; vòng bên trong dùng gyroscope để điều khiển vận tốc
góc. Đây là một phương án **cascaded control** có thể xem xét, không
phải cấu hình bắt buộc trước khi biết cơ cấu lái và mô hình động học của
xe.

### 4.3. Hai loại cơ cấu lái không được nhầm lẫn

**Differential drive:** - Hai bánh trái/phải được điều khiển độc lập. -
Lệnh quay được chuyển thành chênh lệch tốc độ hai bánh. - Nếu có
encoder, có thể điều khiển tốc độ từng bánh.

**Servo steering:** - Động cơ truyền động tạo lực kéo. - Servo điều
khiển góc bánh lái. - Bộ điều khiển xuất lệnh góc servo; không dùng công
thức trộn tốc độ trái/phải như xe vi sai.

Cần xác định đúng cơ cấu trước khi viết thuật toán điều khiển.

### 4.4. Các lưu ý khi hiệu chỉnh PID

-   Kiểm tra chiều phản hồi và dấu sai số trước khi tăng hệ số.
-   Bắt đầu với (K_i=0), (K_d=0), sau đó điều chỉnh (K_p).
-   Thêm (K_i) khi có sai số tĩnh cần khử.
-   Thêm (K_d) nếu cần giảm dao động và có tín hiệu đo đủ sạch.
-   Có giới hạn đầu ra PWM.
-   Có anti-windup cho thành phần tích phân.
-   Có lọc phù hợp cho đạo hàm/tín hiệu cảm biến.
-   Chạy thử ở tốc độ thấp và có cơ chế dừng khẩn cấp.
-   Ghi log setpoint, measurement, error, PID output và PWM để đánh giá.

## 5. MPU6050

MPU6050 là IMU 6 trục, gồm:

-   Accelerometer 3 trục: đo gia tốc theo X, Y, Z.
-   Gyroscope 3 trục: đo vận tốc góc quanh X, Y, Z.

Vai trò dự kiến:

-   Đo vận tốc góc khi xe quay.
-   Hỗ trợ ổn định chuyển động quay.
-   Ước lượng góc nghiêng roll/pitch trong điều kiện phù hợp.
-   Cung cấp dữ liệu phản hồi cho bộ điều khiển.

Các bước triển khai:

1.  Kết nối MPU6050 với ESP32-S3 qua I2C.
2.  Kiểm tra địa chỉ I2C và đọc dữ liệu thô.
3.  Calibration khi cảm biến đứng yên để ước lượng bias.
4.  Chuyển dữ liệu raw sang đơn vị vật lý theo cấu hình thang đo.
5.  Lọc nhiễu và xử lý bias.
6.  Đưa vận tốc góc phù hợp vào bộ điều khiển.

Có thể sử dụng Complementary Filter để kết hợp Accelerometer và
Gyroscope cho góc nghiêng roll/pitch. Tuy nhiên, MPU6050 không có từ kế;
tích phân gyro quanh trục yaw sẽ bị drift theo thời gian. Accelerometer
không cung cấp tham chiếu yaw tuyệt đối, nên Complementary Filter đơn
giản không tự khắc phục được drift yaw.

Nếu cần hướng tuyệt đối dài hạn, cần xem xét thêm nguồn tham chiếu phù
hợp (ví dụ từ kế đã hiệu chuẩn, encoder kết hợp mô hình, camera/visual
odometry hoặc hệ định vị khác), tùy môi trường.

## 6. Computer Vision trên Raspberry Pi 5

### 6.1. Công nghệ khởi đầu

  Công nghệ     Vai trò
  ------------- ----------------------------------------------
  Picamera2     Điều khiển và lấy ảnh từ camera Raspberry Pi
  OpenCV        Xử lý ảnh
  NumPy         Tính toán ma trận và dữ liệu
  Python        Phát triển ứng dụng
  Serial/UART   Giao tiếp với ESP32-S3

Trên Raspberry Pi OS, có thể cài các gói hệ thống:

``` bash
sudo apt update
sudo apt install -y python3-picamera2 python3-opencv python3-numpy
```

Kiểm tra camera bằng:

``` bash
rpicam-hello -t 5000
```

Tên gói và khả năng tương thích cần được kiểm tra theo phiên bản
Raspberry Pi OS đang sử dụng.

### 6.2. Giai đoạn 1 --- Line Following

Ưu tiên đầu tiên nếu xe chạy trên nền có vạch tương phản rõ.

Pipeline xử lý cơ bản:

1.  Capture image.
2.  Chọn vùng quan tâm (ROI), thường ưu tiên phần dưới ảnh.
3.  Chuyển ảnh sang grayscale hoặc không gian màu phù hợp.
4.  Threshold để tách vạch khỏi nền.
5.  Tìm contour/connected components.
6.  Chọn vùng vạch phù hợp.
7.  Tính tâm vạch hoặc tâm đường.
8.  Tính sai lệch so với tâm ảnh.
9.  Gửi sai lệch và/hoặc lệnh mục tiêu đến ESP32.

Cần xử lý trường hợp không phát hiện được vạch: không gửi lệnh lái không
hợp lệ; chuyển sang trạng thái giảm tốc/dừng an toàn theo chính sách đã
thiết kế.

### 6.3. Giai đoạn 2 --- Lane Detection

Khi line following đơn giản hoạt động ổn định, có thể nâng cấp:

-   Region of Interest (ROI).
-   Perspective Transformation / Bird's-eye View.
-   Threshold theo màu hoặc độ sáng.
-   Edge Detection.
-   Hough Transform hoặc curve fitting.
-   Ước lượng tâm làn đường.
-   Ước lượng hướng và độ cong đường.

Mục tiêu là nhận diện hình học đường đi tốt hơn, đặc biệt khi đường cong
hoặc vạch không nằm ở một vị trí cố định.

### 6.4. Giai đoạn 3 --- Object Detection và tránh vật cản

Chỉ bổ sung sau khi hệ thống bám đường và điều khiển cơ bản đã ổn định.

Có thể nghiên cứu: - Mô hình object detection nhẹ. - Object tracking. -
Phát hiện vùng có vật cản. - Quyết định giảm tốc/dừng hoặc chọn hướng
tránh. - Kết hợp với cảm biến khoảng cách nếu cần ước lượng khoảng cách
đáng tin cậy.

Camera đơn không tự cung cấp khoảng cách chính xác chỉ từ bounding box.
Tránh vật cản an toàn có thể cần thêm cảm biến khoảng cách hoặc phương
pháp ước lượng chiều sâu đã được kiểm chứng.

## 7. Giao tiếp Raspberry Pi 5 ↔ ESP32-S3

Phương án dự kiến: USB Serial hoặc UART. Cần chọn một phương án sau khi
kiểm tra phần cứng, chân UART, mức logic và cách cấp nguồn.

### 7.1. Dữ liệu Pi gửi xuống ESP32

Các trường dữ liệu có thể gồm:

-   `target_speed`: tốc độ mục tiêu.
-   `steering` hoặc `yaw_rate_target`: lệnh hướng/quay, tùy cơ cấu xe.
-   `mode`: chế độ hoạt động.
-   `sequence`: số thứ tự gói tin.
-   `timestamp`: thời điểm tạo lệnh (nếu cần).
-   `enable`/`stop`: trạng thái cho phép chạy hoặc dừng.

Ví dụ minh họa, chưa phải giao thức cuối cùng:

``` json
{
  "sequence": 123,
  "target_speed": 100,
  "steering": 0.25,
  "mode": "autonomous"
}
```

### 7.2. Dữ liệu ESP32 gửi ngược lên Pi

Có thể gồm:

-   RPM trái/phải nếu có encoder.
-   Vận tốc góc từ MPU6050.
-   PWM thực tế.
-   Trạng thái điều khiển.
-   Cờ lỗi và trạng thái an toàn.

Ví dụ:

``` json
{
  "sequence": 123,
  "left_rpm": 95,
  "right_rpm": 98,
  "yaw_rate": 0.12,
  "status": "running"
}
```

### 7.3. Yêu cầu giao thức

Không nên chỉ gửi chuỗi tùy ý mà không có quy tắc đóng gói. Giao thức
nên có:

-   Delimiter hoặc packet framing rõ ràng.
-   Kiểm tra dữ liệu hợp lệ và giới hạn giá trị.
-   Sequence number để nhận biết gói cũ/lặp.
-   Checksum/CRC nếu cần độ tin cậy cao.
-   Timeout khi không nhận lệnh mới.
-   Watchdog và trạng thái fail-safe.
-   Lệnh dừng khẩn cấp có ưu tiên cao.

ESP32 phải tự xử lý timeout, không phụ thuộc vào Pi để phát hiện lỗi
điều khiển động cơ.

## 8. Tần số xử lý mục tiêu ban đầu

Các con số dưới đây là **giá trị thử nghiệm đề xuất**, chưa phải kết quả
đo trên phần cứng:

  Thành phần                                 Tần số mục tiêu ban đầu
  ---------------------------- -------------------------------------
  Computer Vision                                         15--30 FPS
  Vòng điều khiển trên ESP32     Khoảng 100 Hz để bắt đầu thử nghiệm
  Lệnh Pi → ESP32                                   Khoảng 20--50 Hz

Tần số cuối cùng phải được chọn theo tốc độ xe, động cơ, encoder, độ trễ
camera, độ ổn định cảm biến và khả năng xử lý thực tế.

Cần đo độ trễ đầu-cuối:

\[ T\_{`\text{total}`{=tex}} = T\_{`\text{camera}`{=tex}}+
T\_{`\text{processing}`{=tex}}+ T\_{`\text{communication}`{=tex}}+
T\_{`\text{control}`{=tex}} \]

Các thành phần cần đo riêng:

-   Camera capture latency.
-   Image processing latency.
-   Serial communication latency.
-   PID execution time.
-   End-to-end control latency.

Giảm độ phân giải ảnh, chỉ xử lý ROI và tránh cấp phát bộ nhớ không cần
thiết có thể giúp cải thiện hiệu năng trên Raspberry Pi 5 4GB.

## 9. Lộ trình phát triển

Nên phát triển từng subsystem độc lập, có bài kiểm thử và tiêu chí hoàn
thành rõ ràng trước khi tích hợp.

### Phase 1 --- Hardware Validation

-   Xác định model camera, motor driver và động cơ.
-   Kiểm tra điện áp/dòng điện và sơ đồ nguồn.
-   Kiểm tra Raspberry Pi, ESP32-S3 và MPU6050.
-   Kiểm tra chiều quay và khả năng điều khiển từng động cơ.
-   Xác nhận thông số encoder và quy đổi xung sang quãng đường bánh.
-   Xác nhận kích thước xe vi sai và thông số hình học cần cho odometry.

**Đầu ra:** sơ đồ phần cứng và danh sách thông số đã xác nhận.

### Phase 2 --- Motor Control

-   Viết firmware ESP32-S3 điều khiển PWM.
-   Điều khiển chiều quay.
-   Kiểm tra từng motor riêng biệt.
-   Kiểm tra driver ở tải phù hợp.
-   Xây dựng lệnh dừng và giới hạn công suất.

**Đầu ra:** có thể điều khiển động cơ bằng lệnh kiểm thử, an toàn ở tốc
độ thấp.

### Phase 3 --- Sensor và PID

-   Đọc MPU6050.
-   Calibration và lọc dữ liệu.
-   Đọc encoder nếu có.
-   Triển khai Speed PID nếu có phản hồi tốc độ.
-   Triển khai bộ điều khiển hướng phù hợp cơ cấu lái.
-   Ghi log và hiệu chỉnh thông số.

**Đầu ra:** bộ điều khiển cục bộ chạy ổn định trên ESP32-S3.

### Phase 4 --- Computer Vision

-   Kiểm tra camera trên Raspberry Pi.
-   Xây dựng pipeline OpenCV.
-   Hiển thị ảnh gốc và ảnh xử lý.
-   Phát hiện line/lane.
-   Tính tâm đường và sai lệch.
-   Đo FPS và thời gian xử lý.

**Đầu ra:** chương trình Vision trả về sai lệch có thể kiểm tra được.

### Phase 5 --- Communication

-   Chốt USB Serial hoặc UART.
-   Định nghĩa packet format.
-   Xây dựng chương trình gửi/nhận hai chiều.
-   Kiểm tra timeout, gói lỗi và mất kết nối.
-   Ghi log độ trễ.

**Đầu ra:** Pi và ESP32 trao đổi lệnh/trạng thái ổn định.

### Phase 6 --- System Integration

-   Kết nối Vision với bộ điều khiển.
-   Bắt đầu ở tốc độ thấp.
-   Kiểm tra hướng điều khiển và dấu sai lệch.
-   Điều chỉnh tốc độ theo độ cong nếu phù hợp.
-   Kiểm tra mất camera, mất Serial và lỗi cảm biến.
-   Đo độ trễ và đánh giá khả năng bám đường.

**Đầu ra:** nguyên mẫu xe tự hành bám đường trong môi trường thử nghiệm
có kiểm soát.

### Phase 7 --- Advanced Autonomous Driving

-   Lane detection nâng cao.
-   Object detection.
-   Obstacle avoidance.
-   Path planning.
-   Decision making.
-   Đánh giá độ tin cậy và an toàn.

**Đầu ra:** mở rộng chức năng sau khi nền tảng điều khiển đã ổn định.

## 10. Rủi ro kỹ thuật và hướng xử lý

  -----------------------------------------------------------------------
  Vấn đề                  Nguyên nhân/hạn chế     Hướng xử lý
  ----------------------- ----------------------- -----------------------
  MPU6050 drift           Bias gyro và sai số     Calibration, lọc; bổ
                          tích phân               sung tham chiếu hướng
                                                  nếu cần

  Không có encoder        Không đo được RPM bánh  Bổ sung encoder hoặc
                          trực tiếp               chấp nhận điều khiển hở
                                                  vòng

  PID dao động            Gain, chu kỳ lấy mẫu    Ghi log, chỉnh gain
                          hoặc phản hồi chưa phù  tuần tự, giới hạn đầu
                          hợp                     ra

  Vision chậm             Ảnh lớn hoặc pipeline   Giảm resolution, ROI,
                          nặng                    tối ưu OpenCV

  Lệnh điều khiển không   Pi chạy Linux và xử lý  Để ESP32 tự chạy vòng
  đều                     ảnh biến thiên          điều khiển cục bộ

  Mất Serial              Lỗi dây, tiến trình     Timeout, watchdog và
                          hoặc thiết bị           dừng an toàn

  Hai động cơ không đều   Khác biệt cơ khí/điện   Phản hồi tốc độ từng
                                                  bánh nếu có encoder

  Vào cua quá nhanh       Tốc độ mục tiêu không   Giảm tốc theo độ cong
                          phù hợp hình học đường  và giới hạn an toàn

  Nguồn không đủ          Dòng khởi động/stall    Tính nguồn theo tải,
                          cao, sụt áp             tách nhánh nguồn phù
                                                  hợp và nối mass đúng
                                                  cách
  -----------------------------------------------------------------------

### An toàn điện và cơ khí

-   Không cấp nguồn động cơ trực tiếp từ GPIO Raspberry Pi hoặc ESP32.
-   Kiểm tra dòng stall của động cơ và dòng tối đa thực tế của driver.
-   Chọn nguồn và dây dẫn phù hợp với dòng tải.
-   Kiểm tra điện áp logic và mức tín hiệu giữa các module.
-   Có công tắc ngắt nguồn động cơ hoặc cơ chế dừng khẩn cấp độc lập.
-   Thử nghiệm khi bánh xe được kê khỏi mặt đất trước khi cho xe chạy.
-   Bắt đầu với PWM/tốc độ thấp và khu vực thử nghiệm không có người/vật
    dễ bị va chạm.

## 11. Trạng thái dự án tại thời điểm tổng hợp

  -----------------------------------------------------------------------
  Hạng mục                            Trạng thái
  ----------------------------------- -----------------------------------
  Raspberry Pi 5 4GB                  Đã xác nhận có

  Raspberry Pi Camera                 Đã xác nhận có; chưa rõ model

  ESP32-S3                            Đã xác nhận có

  MPU6050                             Đã xác nhận có

  Motor driver                        Đã xác nhận có; chưa rõ model

  Kiến trúc Pi + ESP32                Đã đề xuất

  Encoder odometry                    Đã xác nhận có encoder; thông số
                                      chưa rõ/chưa triển khai

  Heading/Steering Control            Xe vi sai đã xác nhận; thuật toán
                                      chưa triển khai

  Cảm biến khoảng cách                Đã xác nhận bố trí bốn hướng; model
                                      và tầm đo chưa rõ

  Mô phỏng 3D và giao diện             Yêu cầu đã xác định; chưa xây dựng

  Computer Vision                     Đã đề xuất lộ trình; chưa xác nhận
                                      triển khai

  Serial Protocol                     Chưa chốt và chưa triển khai

  System Integration                  Chưa triển khai/kiểm thử
  -----------------------------------------------------------------------

## 12. Các quyết định cần chốt tiếp theo

Trước khi viết sơ đồ nối dây và code hoàn chỉnh, cần trả lời các câu
hỏi:

1.  **Motor driver/động cơ/nguồn:** model, điện áp và dòng stall.
2.  **Encoder:** loại, xung/vòng; đường kính bánh và khoảng cách hai
    bánh để tính odometry.
3.  **Camera/gimbal:** model, độ phân giải, góc nhìn và miền chuyển động.
4.  **Range sensors:** loại cảm biến, tầm đo, góc quét và vị trí lắp.
5.  **Blueprint:** kích thước khu vực, luống, lối đi, cửa và vật cản.
6.  **Goal:** tọa độ cửa, hướng tiếp cận và khoảng dừng trước cửa.

Sau khi có các thông tin này, có thể triển khai lần lượt:

-   Sơ đồ nối dây và phân phối nguồn.
-   Pin mapping giữa ESP32-S3, MPU6050 và motor driver.
-   Firmware ESP32-S3 cho cảm biến, encoder, PID, PWM và fail-safe.
-   Chương trình Raspberry Pi cho camera, OpenCV và tính sai lệch.
-   Serial protocol và chương trình tích hợp.
-   Bộ test và log để hiệu chỉnh PID, FPS và latency.

------------------------------------------------------------------------

## 13. Kết luận kiến trúc

Kiến trúc phát triển hiện tại là **PC simulator + camera view + map
top-view + OpenCV/DL tùy chọn + A* + Pure Pursuit + xe vi sai có encoder
và bốn cảm biến khoảng cách**. Raspberry Pi 5/ESP32-S3 là giai đoạn
triển khai phần cứng sau.

Ba bài toán cốt lõi:

1.  **Perception:** nhận biết đường đi/môi trường bằng camera.
2.  **Control:** điều chỉnh tốc độ và hướng dựa trên phản hồi cảm biến.
3.  **Integration:** phối hợp hai bộ xử lý với giao tiếp ổn định, độ trễ
    phù hợp và cơ chế an toàn.

Nguyên tắc triển khai: **xây dựng và kiểm thử từng subsystem độc lập
trước, sau đó mới tích hợp.** Không nên đồng thời phát triển Vision nâng
cao, PID và điều hướng tự hành khi phần điều khiển động cơ cơ bản chưa
ổn định.
