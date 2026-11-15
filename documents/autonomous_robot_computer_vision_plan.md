# Autonomous Robot -- Computer Vision Development Plan

> **Mục đích:** Tổng hợp kiến trúc dự án xe tự hành, phân công công việc
> giữa AI và con người, cùng quyết định phát triển Computer Vision trên
> PC trước khi triển khai lên Raspberry Pi 5.
>
> **Trạng thái:** Tài liệu kế hoạch và thiết kế ban đầu. Những thông số
> chưa được kiểm tra trên phần cứng được ghi rõ là giả định/đề xuất,
> không phải kết quả thực nghiệm.

------------------------------------------------------------------------

## 1. Tóm tắt điều hành

Mục tiêu trước mắt là xây môi trường mô phỏng 3D và hệ thống Computer
Vision trên PC. Xe mục tiêu là xe vi sai có encoder, bốn cảm biến khoảng
cách xung quanh, camera gắn trên gimbal có thể thay đổi góc/độ cao. Hệ
thống phần cứng mục tiêu về sau gồm:

-   **Raspberry Pi 5 (4GB RAM):** máy tính trung tâm, xử lý Computer
    Vision và điều phối hệ thống.
-   **Raspberry Pi Camera:** thu nhận hình ảnh.
-   **ESP32-S3:** điều khiển thời gian thực, đọc cảm biến và điều khiển
    động cơ.
-   **MPU6050:** IMU 6 trục, gồm accelerometer và gyroscope.
-   **Motor Driver:** đã có nhưng chưa xác định model.
-   **Động cơ, encoder, cơ cấu vi sai, range sensor và gimbal:** các loại
    chức năng đã xác định; thông số/model vật lý còn cần chốt.

Theo phạm vi hiện tại, quyết định phát triển là:

**Dựng và kiểm thử simulator 3D cùng Computer Vision trên PC trước; sau
đó mới chuyển pipeline sang Raspberry Pi 5/camera thật và tích hợp
ESP32-S3.**

Định hướng thuật toán:

**OpenCV-first, Deep-Learning-optional.**

Ưu tiên xử lý ảnh truyền thống cho Image Processing, Line Following và
Lane Detection. YOLO không phải thành phần bắt buộc; chỉ cân nhắc khi dự
án cần Object Detection/Classfication mà phương pháp nhẹ hơn không đáp
ứng.

Mục tiêu gần hạn hợp lý là hoàn thiện nền tảng **Autonomous Lane
Following** trước, đồng thời thiết kế kiến trúc có thể mở rộng sang phát
hiện và tránh vật cản.

------------------------------------------------------------------------

## 2. Mục tiêu và phạm vi

### 2.1 Mục tiêu hệ thống

Ba bài toán cốt lõi:

1.  **Perception:** nhận biết đường đi và môi trường qua camera.
2.  **Control:** điều chỉnh tốc độ và hướng dựa trên sai lệch/feedback.
3.  **Integration:** phối hợp Raspberry Pi và ESP32 ổn định, độ trễ
    thấp, có cơ chế an toàn.

### 2.2 Phạm vi phát triển hiện tại

Trong giai đoạn chưa truy cập được Pi 5:

-   Phát triển thuật toán trên PC.
-   Dùng ảnh, video và webcam làm đầu vào.
-   Viết test, công cụ debug và benchmark.
-   Tách thuật toán khỏi phần cứng camera.
-   Chuẩn bị hướng dẫn deployment lên Pi 5.

Chưa coi các kết quả chạy trên PC là bằng chứng hệ thống đã hoạt động
trên Pi 5.

------------------------------------------------------------------------

## 3. Kiến trúc phần cứng tổng thể

``` text
Raspberry Pi Camera
        |
        v
Raspberry Pi 5
High-level processing
- Image acquisition
- Image preprocessing
- Line / lane detection
- Calculate lane-position error
- Optional object detection
- Generate target speed / steering
        |
        | USB Serial / UART
        v
ESP32-S3
Real-time control
- Read MPU6050
- Read encoder (if available)
- Run control loop / PID
- Generate PWM
- Control motor direction and speed
- Watchdog and safe-stop behavior
        |
        v
Motor Driver
        |
        v
DC Motors / Steering
```

### 3.1 Phân chia trách nhiệm

-   **Raspberry Pi 5:** quyết định xe nên đi như thế nào.
-   **ESP32-S3:** thực thi lệnh điều khiển ổn định theo chu kỳ thời gian
    thực.

Linux trên Pi 5 không phải hard real-time OS. Vì vậy, không nên giao
toàn bộ vòng điều khiển động cơ có yêu cầu thời gian cố định cho Pi.
ESP32-S3 phù hợp hơn với PWM, đọc cảm biến và control loop định kỳ.

### 3.2 Thông tin phần cứng còn thiếu

  Hạng mục                                 Trạng thái
  ---------------------------------------- -----------------------------------------------------
  Raspberry Pi 5 4GB                       Đã có
  Raspberry Pi Camera                      Đã có
  ESP32-S3                                 Đã có
  MPU6050                                  Đã có
  Motor Driver                             Đã có, chưa rõ model
  Loại động cơ                             Xe vi sai; thông số động cơ chưa rõ
  Điện áp/dòng định mức và stall current   Chưa xác định
  Cơ cấu lái                               Xe vi sai
  Encoder                                  Có; thông số encoder chưa rõ
  Cảm biến khoảng cách                     Có bố trí bốn hướng; model/tầm đo chưa rõ
  Camera/gimbal                            Camera đổi góc/độ cao trên gimbal
  Môi trường simulator                    Cần dựng từ blueprint top view
  Pin và nguồn cấp                         Chưa xác định

Các thông tin này phải được xác minh trước khi thiết kế mạch và điều
khiển động cơ thực tế.

------------------------------------------------------------------------

## 4. Chiến lược phát triển Computer Vision trên PC

### 4.1 Ba môi trường

  -----------------------------------------------------------------------
  Môi trường              Thiết bị/nguồn ảnh      Mục đích
  ----------------------- ----------------------- -----------------------
  Development             PC                      Viết code, thiết kế
                                                  thuật toán

  Simulation & Testing    PC + simulator 3D       Kiểm thử perception,
                                                  planner, controller

  Deployment              Raspberry Pi 5 + camera Kiểm tra hiệu năng và
                          thật                    hành vi thực tế
  -----------------------------------------------------------------------

### 4.2 Nguyên tắc kiến trúc quan trọng

Thuật toán Computer Vision không được phụ thuộc trực tiếp vào loại
camera hoặc nguồn ảnh.

Tạo một interface chung, ví dụ:

``` python
class FrameSource:
    def read(self):
        raise NotImplementedError

    def release(self):
        raise NotImplementedError
```

Các adapter triển khai:

-   `WebcamSource`: webcam PC.
-   `VideoFileSource`: video có sẵn.
-   `SimulatorCameraSource`: camera ảo trong môi trường 3D.
-   `PiCameraSource`: Raspberry Pi Camera, dùng khi deployment trên Pi.
-   `WebcamSource` và `VideoFileSource`: kiểm thử bổ sung trên PC.

Nhờ đó, cùng một pipeline xử lý ảnh có thể nhận frame từ nhiều nguồn mà
không phải viết lại thuật toán.

### 4.3 Mô phỏng và giao diện quan sát

Mục tiêu phát triển hiện tại là chạy trên PC với môi trường mô phỏng do dự án xây dựng. Khi chạy, giao diện cần cho phép quan sát đồng thời:

- **Camera view:** frame camera ảo hoặc camera thật, kèm overlay đường/vạch được phát hiện, tâm làn, sai lệch, điểm Pure Pursuit đang nhắm tới và trạng thái phát hiện.
- **Map view (top view):** blueprint môi trường, vị trí/hướng xe, cửa vào/đích, vật cản, đường toàn cục do planner tạo và đoạn đường xe đã đi.
- **Sensor/status view:** khoảng cách trước/sau/trái/phải, encoder bánh trái/phải, goal hiện tại, trạng thái lập kế hoạch và trạng thái camera/gimbal.

Goal ban đầu là các **cửa (door)** được đặt tại tọa độ có thể cấu hình. Người dùng chọn cửa đích; planner tạo lộ trình từ điểm xuất phát tới điểm dừng trước cửa. Cần khai báo hướng tiếp cận và khoảng dừng an toàn để xe không cố đi xuyên qua cửa.

Phân biệt hai lớp đường hiển thị:

1. **Đường toàn cục:** waypoint/path trong tọa độ bản đồ, hiển thị trên top view. A* có thể lập đường trên occupancy grid.
2. **Đường cục bộ trong ảnh:** vạch/làn camera phát hiện và đoạn path dự kiến phía trước xe. Pure Pursuit dùng path/waypoint để chọn điểm ngắm và tạo lệnh lái.

Nếu cần vẽ đường toàn cục trực tiếp lên ảnh camera, phải chiếu các điểm từ tọa độ bản đồ sang ảnh dựa trên pose xe, hiệu chuẩn camera và pose gimbal hiện tại. Khi gimbal thay đổi độ cao/góc, phép chiếu cần cập nhật; không nên vẽ một overlay cố định theo pixel. Trong giai đoạn đầu, camera view có thể chỉ hiển thị line/lane quan sát được cùng đoạn path cục bộ có thể chiếu tin cậy, còn toàn bộ lộ trình thể hiện trên top view.

Giao diện phải hỗ trợ nguồn frame thay thế được: camera mô phỏng, video/ảnh trên PC, webcam và về sau camera thật. Điều này giúp cùng pipeline Vision chạy được trong mô phỏng mà không phụ thuộc simulator hoặc loại camera.

------------------------------------------------------------------------

## 5. Lộ trình Computer Vision

Không triển khai tất cả cùng lúc. Hoàn thành từng module, có test và
tiêu chí nghiệm thu.

### CV-01 --- Image Acquisition & Preprocessing

**Mục tiêu:** đọc ảnh ổn định và chuẩn hóa frame đầu vào.

Công việc:

-   Đọc webcam.
-   Đọc video từ file.
-   Resize/crop.
-   Grayscale.
-   Gaussian Blur.
-   Thresholding.
-   Canny Edge Detection.
-   Region of Interest (ROI).
-   Perspective Transformation khi cần.
-   Hiển thị ảnh gốc và ảnh sau từng bước xử lý.

**Đầu ra:** pipeline đầu vào có thể debug và tái sử dụng.

### CV-02 --- Line Detection & Line Following

**Mục tiêu:** phát hiện vạch đường và tính sai lệch vị trí.

Pipeline tham khảo:

``` text
Frame
  -> Preprocessing
  -> ROI
  -> Threshold / Edge Detection
  -> Contour or line extraction
  -> Estimate line center
  -> Calculate normalized error
  -> Visualize and log
```

Ví dụ sai lệch chuẩn hóa:

\[ e_x = `\frac{x_{target} - W/2}{W/2}`{=tex} \]

Trong đó:

-   (W): chiều rộng ảnh.
-   (x\_{target}): vị trí tâm đường được ước lượng.
-   (e_x): sai lệch chuẩn hóa.

Quy ước dấu (trái/phải) phải được thống nhất trong cấu hình và kiểm thử.

Đầu ra dữ liệu minh họa:

``` json
{
  "line_detected": true,
  "error": 0.15,
  "confidence": 0.92,
  "steering": "right"
}
```

Các trường và giá trị trên chỉ là ví dụ, chưa phải giao thức đã triển
khai. `confidence` cần được định nghĩa rõ theo thuật toán; không nên giả
định rằng nó có cùng ý nghĩa với confidence của mô hình Deep Learning.

### CV-03 --- Lane Detection & Tracking

**Mục tiêu:** nhận diện biên làn, ước lượng tâm và hình học đường.

Kỹ thuật có thể sử dụng:

-   ROI.
-   Perspective Transform / Bird's-eye View.
-   Canny Edge Detection.
-   Hough Transform.
-   Polynomial fitting.
-   Lane center estimation.
-   Curvature estimation.
-   Temporal tracking qua nhiều frame.
-   Kalman Filter nếu có nhu cầu và mô hình phù hợp.

Không cần Deep Learning để bắt đầu module này.

### CV-04 --- Object Detection (tùy chọn)

**Mục tiêu:** nhận diện và phân loại các đối tượng như người đi bộ, xe,
xe đạp hoặc vật cản.

Có thể bắt đầu bằng các phương pháp OpenCV phù hợp với môi trường đơn
giản. Nếu yêu cầu nhận diện tổng quát hoặc phân loại nhiều lớp vượt quá
khả năng của phương pháp truyền thống, mới đánh giá YOLO hoặc mô hình
khác.

Object Detection là module riêng, không phải điều kiện tiên quyết để
hoàn thành Line Following/Lane Detection.

### CV-05 --- Control Interface

-   Chuẩn hóa đầu ra Vision.
-   Tạo cấu trúc dữ liệu cho lane error, trạng thái phát hiện và target
    speed/steering.
-   Tách logic điều khiển khỏi thuật toán nhận diện.
-   Chỉ tích hợp Serial với ESP32 sau khi giao thức được thiết kế và
    kiểm thử.

### CV-06 --- Simulation Visualization

**Mục tiêu:** quan sát trực quan perception, route planning và trạng thái xe khi chạy mô phỏng trên PC.

-   Dựng blueprint 3D có tỷ lệ tương đối; biểu diễn các luống, lối đi, vật cản và các cửa làm goal.
-   Hiển thị camera view và top view đồng thời.
-   Vẽ line/lane detection và local path lên camera view; vẽ global route, pose xe, goal và chướng ngại lên top view.
-   Hiển thị giá trị bốn cảm biến khoảng cách, encoder và goal đang chọn.
-   Cho phép pause/reset, chọn start/goal và chạy lại cùng kịch bản để so sánh thuật toán.
-   Ghi log thời gian, pose ground truth của simulator, odometry, perception, path và trạng thái sensor để debug.

Không dùng ground truth của simulator làm đầu vào cho thuật toán khi đánh giá. Ground truth chỉ dùng để vẽ/debug và tính sai số.

------------------------------------------------------------------------

## 6. YOLO và OpenCV truyền thống

### 6.1 YOLO là gì?

YOLO (You Only Look Once) là họ mô hình Deep Learning thường dùng cho
Object Detection. Kết quả có thể bao gồm:

-   Class: loại đối tượng.
-   Bounding box: vị trí đối tượng.
-   Confidence: độ tin cậy dự đoán.

YOLO có thể phát hiện nhiều loại đối tượng trong một frame, tùy vào
model và các lớp mà model được huấn luyện.

### 6.2 Ưu điểm của YOLO

-   Phát hiện nhiều đối tượng trong cùng frame.
-   Phân loại nhiều lớp đối tượng.
-   Có pretrained models để bắt đầu mà không phải tự huấn luyện từ đầu.
-   Có thể fine-tune bằng dữ liệu riêng khi cần.
-   Hệ sinh thái hỗ trợ export và triển khai trên nhiều runtime.
-   Hữu ích trong môi trường phức tạp khi các đặc trưng hình ảnh thủ
    công khó mô tả đầy đủ.

### 6.3 Hạn chế và chi phí

  -----------------------------------------------------------------------
  Vấn đề                              Giải thích
  ----------------------------------- -----------------------------------
  Model size                          Cần lưu file trọng số; kích thước
                                      phụ thuộc phiên bản và biến thể
                                      model

  Installation size                   Có thêm framework/runtime và
                                      dependencies

  Runtime memory                      Cần RAM để nạp model và xử lý
                                      inference

  Compute                             Tốn CPU hoặc accelerator; hiệu năng
                                      tùy model, input size và runtime

  Dataset                             Pretrained model không nhất thiết
                                      cần dataset riêng; custom class
                                      thường cần dữ liệu phù hợp

  Annotation                          Nếu fine-tune, cần gán nhãn và kiểm
                                      tra chất lượng dữ liệu

  Training/evaluation                 Cần chia train/validation/test,
                                      huấn luyện và đánh giá khi custom
                                      model

  Deployment                          Cần chọn định dạng và runtime phù
                                      hợp với thiết bị đích

  Debug                               Khó quan sát từng bước hơn pipeline
                                      xử lý ảnh truyền thống

  Latency                             Cần đo inference và end-to-end
                                      latency, không chỉ nhìn FPS danh
                                      nghĩa
  -----------------------------------------------------------------------

Không nên kết luận mọi YOLO đều quá nặng. Có nhiều kích thước model và
phương pháp tối ưu như ONNX, quantization hoặc runtime nhẹ hơn. Tuy
nhiên, các cách tối ưu này vẫn cần benchmark trên thiết bị thực.

### 6.4 So sánh định tính

  -----------------------------------------------------------------------
  Tiêu chí                OpenCV truyền thống     YOLO
  ----------------------- ----------------------- -----------------------
  Line detection đơn giản Rất phù hợp             Thường không cần

  Lane geometry           Phù hợp                 Không phải lựa chọn mặc
                                                  định

  Object detection nhiều  Hạn chế hơn             Thế mạnh
  lớp                                             

  Cần model weights       Không                   Có

  Cần training dataset    Không                   Không nếu pretrained đủ
                                                  dùng; có thể cần nếu
                                                  custom

  Dễ quan sát/debug       Thường dễ hơn           Phức tạp hơn

  Tài nguyên              Thường nhẹ hơn          Thường tốn tài nguyên
                                                  hơn

  Môi trường thay đổi     Có thể nhạy với ánh     Có thể thích nghi tốt
                          sáng/màu/nhiễu          nếu dữ liệu huấn luyện
                                                  phù hợp

  Deployment              Thường đơn giản         Cần chọn model/runtime
                                                  và tối ưu
  -----------------------------------------------------------------------

### 6.5 Quyết định hiện tại

**OpenCV-first, Deep-Learning-optional.**

-   Không dùng YOLO cho Line Following chỉ vì nó phổ biến.
-   Không đưa YOLO vào pipeline nếu chưa có yêu cầu Object Detection rõ
    ràng.
-   Chỉ đánh giá YOLO khi có use case, dữ liệu kiểm thử và tiêu chí hiệu
    năng cụ thể.
-   Nếu cần Deep Learning cho Lane Detection, có thể nghiên cứu Semantic
    Segmentation; không mặc định dùng Object Detection cho bài toán này.

------------------------------------------------------------------------

## 7. Kiến trúc Computer Vision đề xuất

``` text
                 FRAME SOURCE
          Webcam / Video / Pi Camera
                       |
                       v
              IMAGE ACQUISITION
                       |
                       v
                PREPROCESSING
                       |
             +---------+----------+
             |                    |
             v                    v
       LINE / LANE             OPTIONAL
        DETECTION          OBJECT DETECTION
             |               (e.g. YOLO)
             v                    |
       LANE GEOMETRY              v
       CENTER / ERROR       OBJECT INFORMATION
             |                    |
             +---------+----------+
                       |
                       v
                DECISION LAYER
                       |
                       v
              CONTROL INTERFACE
                       |
                 USB Serial/UART
                       |
                       v
                    ESP32-S3
```

Tách riêng perception, decision và control để dễ thay thuật toán mà
không phải viết lại toàn hệ thống.

------------------------------------------------------------------------

## 8. Cấu trúc repository trên PC

``` text
autonomous-robot-cv/
├── README.md
├── requirements.txt
├── pyproject.toml
├── config/
│   ├── camera.yaml
│   ├── vision.yaml
│   └── detection.yaml
├── data/
│   ├── images/
│   ├── videos/
│   └── test_datasets/
├── src/
│   ├── main.py
│   ├── acquisition/
│   │   ├── frame_source.py
│   │   ├── webcam.py
│   │   ├── video_file.py
│   │   └── picamera_source.py
│   ├── preprocessing/
│   │   ├── resize.py
│   │   ├── filtering.py
│   │   ├── threshold.py
│   │   └── perspective.py
│   ├── line_detection/
│   │   ├── detector.py
│   │   ├── roi.py
│   │   └── center_estimator.py
│   ├── lane_detection/
│   │   ├── lane_detector.py
│   │   ├── lane_tracker.py
│   │   └── curvature.py
│   ├── object_detection/
│   │   └── detector.py
│   ├── control_interface/
│   │   ├── steering_error.py
│   │   └── serial_interface.py
│   └── visualization/
│       ├── display.py
│       └── debug_view.py
├── tests/
│   ├── test_preprocessing.py
│   ├── test_line_detection.py
│   └── test_lane_detection.py
├── outputs/
│   ├── logs/
│   ├── results/
│   └── debug_images/
└── docs/
    ├── architecture.md
    ├── algorithms.md
    └── deployment-pi5.md
```

Đây là cấu trúc đề xuất; có thể điều chỉnh theo quy mô code thực tế.
Không cần tạo các module rỗng nếu chưa đến giai đoạn triển khai.

------------------------------------------------------------------------

## 9. Phân công công việc: AI và con người

### 9.1 AI có thể đảm nhiệm

-   Nghiên cứu thuật toán và tài liệu kỹ thuật.
-   Thiết kế kiến trúc phần mềm.
-   Tạo repository và cấu trúc module.
-   Viết Python/OpenCV code.
-   Viết unit tests và benchmark scripts.
-   Tạo công cụ visualization/debug.
-   Phân tích log, ảnh và video do người dùng cung cấp.
-   Đề xuất cải tiến thuật toán.
-   Viết tài liệu cài đặt và deployment.
-   Chuẩn bị adapter camera và giao tiếp serial.

### 9.2 Con người cần đảm nhiệm

-   Cung cấp PC/OS và thông tin môi trường phát triển.
-   Cung cấp ảnh/video đại diện cho môi trường chạy thực tế.
-   Kiểm tra webcam và camera.
-   Chạy code và xác nhận kết quả thực tế.
-   Cung cấp log, lỗi và kết quả benchmark.
-   Kiểm tra kết quả trên Pi 5 khi truy cập lại được.
-   Đấu nối phần cứng và xác nhận an toàn.
-   Xác nhận acceptance criteria trước khi đánh dấu hoàn thành.

### 9.3 Quy tắc quản lý trạng thái

Mỗi task dùng các trạng thái:

``` text
BACKLOG
   |
   v
READY
   |
   v
IN PROGRESS
   |
   v
TESTING
   |
   v
DONE
```

Chỉ chuyển sang `DONE` khi có bằng chứng kiểm thử. Việc AI viết xong
code không đồng nghĩa với việc chức năng đã chạy thành công trên thiết
bị.

------------------------------------------------------------------------

## 10. Acceptance Criteria trước khi triển khai Pi 5

  -----------------------------------------------------------------------
  Hạng mục                            Tiêu chí
  ----------------------------------- -----------------------------------
  Image acquisition                   Đọc được webcam và video file

  Frame interface                     Pipeline dùng được nhiều nguồn
                                      frame

  Preprocessing                       Các bước xử lý có thể cấu hình và
                                      quan sát

  Line detection                      Có kết quả trên bộ ảnh/video kiểm
                                      thử

  Center estimation                   Tính được vị trí tâm đường khi phát
                                      hiện thành công

  Error calculation                   Sai lệch chuẩn hóa, quy ước dấu rõ
                                      ràng

  Lane detection                      Xác định được biên/tâm làn trên bộ
                                      test đã chọn

  Visualization                       Hiển thị overlay và debug view

  Unit tests                          Có test cho các module chính

  Benchmark                           Có FPS và latency đo được trên PC

  Documentation                       Có hướng dẫn chạy và cấu hình

  Deployment guide                    Có hướng dẫn cài đặt/chuyển lên Pi
                                      5
  -----------------------------------------------------------------------

### Benchmark cần ghi nhận

-   FPS.
-   Frame processing time.
-   Preprocessing latency.
-   Detection latency.
-   End-to-end latency trong pipeline PC.
-   RAM consumption nếu có thể đo ổn định.

**Lưu ý:** FPS trên PC không đại diện cho FPS trên Raspberry Pi 5. Phải
benchmark lại trên Pi 5 với cùng input resolution, thuật toán và điều
kiện gần tương đương.

------------------------------------------------------------------------

## 11. Roadmap toàn dự án xe tự hành

Computer Vision trên PC là ưu tiên hiện tại, nhưng dự án tổng thể vẫn
gồm các giai đoạn sau:

### Phase 0 --- Hardware Validation

-   Xác định cơ cấu chuyển động.
-   Xác định model motor driver.
-   Xác định động cơ và thông số điện.
-   Xác định encoder.
-   Xác định pin/nguồn.
-   Hoàn thiện wiring diagram và power diagram.

### Phase 1 --- Motor Control

-   ESP32 điều khiển PWM.
-   Điều khiển chiều quay.
-   Kiểm tra từng động cơ.
-   Đọc encoder nếu có.
-   Kiểm tra điều khiển hai bánh hoặc servo.

### Phase 2 --- PID / Motion Control

-   Đọc và calibration MPU6050.
-   Xử lý gyro bias và nhiễu.
-   Speed PID nếu có encoder.
-   Steering/heading controller theo cơ cấu lái thực tế.
-   Điều chỉnh tham số và đánh giá độ ổn định.

### Phase 3 --- Computer Vision trên PC (ưu tiên hiện tại)

-   Image Acquisition.
-   Preprocessing.
-   Line Following.
-   Lane Detection.
-   Lane Tracking.
-   Curvature Estimation.
-   Object Detection nếu cần.
-   Test, visualization và benchmark.
-   Giao diện camera + top view, overlay đường đi và goal là cửa.

### Phase 4 --- Communication

-   Thiết kế Serial Protocol.
-   Pi gửi lệnh cho ESP32.
-   ESP32 gửi trạng thái về Pi.
-   Thêm packet framing, sequence number, checksum/CRC.
-   Timeout, watchdog và emergency stop.

### Phase 5 --- Deployment và System Integration

-   Cài đặt môi trường trên Pi 5.
-   Kết nối camera thật.
-   Kiểm tra pipeline trên Pi.
-   Kết nối ESP32.
-   Tích hợp Vision và control.
-   Đo end-to-end latency.
-   Kiểm tra mất kết nối và trạng thái an toàn.

### Phase 6 --- Advanced Autonomous Driving

-   Object Detection.
-   Obstacle Detection/Avoidance.
-   Sensor Fusion.
-   Path Planning.
-   Autonomous Decision Making.

Không chuyển sang giai đoạn nâng cao trước khi các subsystem cơ bản có
thể kiểm thử độc lập.

------------------------------------------------------------------------

## 12. Các điểm kỹ thuật cần lưu ý

### 12.1 MPU6050

MPU6050 có:

-   3 trục Accelerometer.
-   3 trục Gyroscope.

Cần:

1.  Kết nối I2C với ESP32-S3.
2.  Đọc dữ liệu thô.
3.  Calibration khi đứng yên.
4.  Ước lượng và xử lý gyro bias.
5.  Lọc nhiễu.
6.  Tính vận tốc góc.

MPU6050 không cung cấp yaw tuyệt đối. Tích phân gyro để tính yaw sẽ bị
drift; accelerometer không cung cấp tham chiếu yaw tuyệt đối.
Complementary Filter có thể hỗ trợ ước lượng góc nghiêng nhưng không tự
giải quyết yaw drift.

### 12.2 PID

Speed PID cần feedback tốc độ thực tế; encoder thường là giải pháp phù
hợp. Nếu không có encoder, không có phép đo tốc độ trực tiếp để thực
hiện Speed PID thông thường.

Heading/steering control phải phụ thuộc cơ cấu lái:

-   Differential Drive: điều chỉnh tốc độ trái/phải.
-   Motor + Servo: điều chỉnh góc servo.

Không dùng chung một công thức điều khiển khi chưa xác định cơ cấu lái.

### 12.3 Serial và an toàn

Giao tiếp Pi--ESP32 cần xem xét:

-   Packet framing.
-   Sequence number.
-   Checksum hoặc CRC.
-   Timeout.
-   Watchdog.
-   Emergency stop.

Khi mất kết nối với Pi, ESP32 phải đưa động cơ về trạng thái an toàn,
không giữ nguyên PWM cũ.

### 12.4 Nguồn và driver

Phải kiểm tra khả năng cấp dòng của driver, dòng khởi động và stall
current của động cơ. Không cấp nguồn động cơ trực tiếp từ GPIO hoặc chân
nguồn 5V của Raspberry Pi.

### 12.5 Tần số ban đầu

Các con số sau chỉ là mục tiêu thử nghiệm ban đầu, chưa phải kết quả đo:

  Thành phần            Tần số dự kiến
  ------------------- ----------------
  Computer Vision           15--30 FPS
  PID trên ESP32-S3             100 Hz
  Lệnh Pi → ESP32            20--50 Hz

Cần đo latency thực tế và điều chỉnh theo khả năng phần cứng, tốc độ xe
và yêu cầu điều khiển.

------------------------------------------------------------------------

## 13. Prompt khởi động Codex

Có thể dùng prompt sau để yêu cầu Codex bắt đầu xây dựng dự án Computer
Vision trên PC:

``` text
# PROJECT: AUTONOMOUS ROBOT COMPUTER VISION

## Objective
Develop a modular Computer Vision system for an autonomous mobile robot.

Development environment: PC.
Deployment target: Raspberry Pi 5 (4GB RAM).

Raspberry Pi 5 is currently inaccessible. All initial development and
testing must run on PC using webcam, image files, and video files.

## Architecture
- Raspberry Pi 5: high-level Computer Vision.
- ESP32-S3: real-time motor control.
- Raspberry Pi Camera: deployment image source.

## Strategy
Use an OpenCV-first, Deep-Learning-optional approach.

Do not introduce YOLO unless a concrete Object Detection requirement
justifies it. Do not start with model training.

Implement in this order:
1. Image acquisition and preprocessing.
2. Line detection and line following.
3. Lane detection and lane tracking.
4. Optional object detection.
5. Control interface.
6. Testing, benchmarking, and Pi deployment preparation.

Do not skip phases or implement the entire roadmap in one operation.

## Technical Requirements
- Python
- OpenCV
- NumPy
- Pytest
- YAML configuration

Separate image sources from vision algorithms.
Support webcam and video-file input first.
Prepare a separate Raspberry Pi Camera adapter for deployment.

Keep the core algorithms independent of camera hardware.

## Engineering Rules
For each module:
1. Explain its purpose.
2. Implement the code.
3. Add appropriate tests.
4. Document dependencies and configuration.
5. Provide run instructions.
6. Record known limitations.

Do not claim completion without test evidence.
Do not fabricate benchmark or test results.

Measure FPS, processing latency, and memory consumption where practical.
Keep Raspberry Pi 5 (4GB RAM) deployment constraints in mind.

## Deliverables
- Source code
- requirements.txt / project dependency configuration
- README.md
- Architecture documentation
- Algorithm documentation
- Unit tests
- Benchmark scripts
- Raspberry Pi deployment guide

## First Task
Inspect the current PC operating system and development environment.
Create the minimal project structure.
Implement Phase 1 only: image acquisition and preprocessing.

Stop after Phase 1 and report:
- Files created
- Dependencies
- How to run
- Tests performed
- Test results
- Remaining issues
- Acceptance criteria status
```

------------------------------------------------------------------------

## 14. Các quyết định đã thống nhất và câu hỏi còn mở

### Đã thống nhất

-   Phát triển Computer Vision trên PC trước.
-   Chuyển lên Raspberry Pi 5 để kiểm thử sau.
-   Tách nguồn ảnh khỏi thuật toán.
-   Ưu tiên OpenCV truyền thống.
-   Không bắt buộc sử dụng YOLO.
-   Chỉ thêm Deep Learning khi có use case cụ thể.
-   Phát triển theo module, có test và bằng chứng hoàn thành.
-   Không coi benchmark PC là benchmark Pi 5.

### Còn cần xác nhận

Xe vi sai, encoder, bốn cảm biến khoảng cách, camera gimbal, goal là cửa,
CV chạy trên PC và nhu cầu hiển thị camera view/top view đã được xác
nhận ở mức yêu cầu. Các thông tin cần thiết còn thiếu và thứ tự ưu tiên
được ghi trong [yêu cầu mô phỏng 3D và Computer Vision](yeu_cau_mo_phong_cv_3d.md).

------------------------------------------------------------------------

## 15. Kết luận

Định hướng kỹ thuật hiện tại:

**PC Development → OpenCV Testing → Raspberry Pi 5 Deployment → Hardware
Validation → System Integration.**

Không nên bắt đầu bằng một mô hình Deep Learning lớn khi bài toán trước
mắt chỉ là nhận diện đường và tính sai lệch điều khiển.

Hãy xây dựng một pipeline Computer Vision nhẹ, có thể giải thích, kiểm
thử và đo hiệu năng. Khi hệ thống cơ bản hoạt động ổn định, mới đánh giá
có cần YOLO hoặc các mô hình Deep Learning khác hay không.

**Nguyên tắc xuyên suốt:** AI có thể nghiên cứu, thiết kế, viết code và
phân tích dữ liệu; con người cần cung cấp môi trường kiểm thử, xác nhận
phần cứng và kiểm chứng kết quả thực tế.
