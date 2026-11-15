# Yêu cầu mô phỏng 3D và Computer Vision trên PC

> **Trạng thái:** Tài liệu yêu cầu được tổng hợp từ cuộc trao đổi ngày 2026-11-16. Đây là đặc tả ban đầu, chưa phải báo cáo triển khai hay kiểm thử.

> **Cập nhật quyết định:** CV/visualizer chạy trước; simulator chọn Webots; xe phải đi zigzag hết bốn luống rồi tới `out`. Roadblock cho phép đi vòng qua luống/lối khác và quay lại hoàn tất luống bị hoãn. Kịch bản mọi tuyến bị chặn nằm ngoài phạm vi. Các quyết định chi tiết và acceptance criteria hiện hành nằm trong [feature spec](../specs/001-field-navigation-simulator/spec.md).

## 1. Mục tiêu

Xây dựng trên PC một môi trường mô phỏng 3D có thể quan sát trực quan để phát triển và đánh giá Computer Vision, lập kế hoạch đường đi và điều khiển xe trước khi triển khai lên phần cứng thật.

Môi trường cần nhận frame từ camera mô phỏng; kiến trúc nên cho phép thay bằng video, webcam hoặc camera thật mà không viết lại thuật toán CV. Hướng xử lý ảnh là **OpenCV-first, Deep-Learning-optional**. Không mặc định cần YOLO; chỉ đưa mô hình học sâu vào khi một yêu cầu nhận diện cụ thể chứng minh được lợi ích.

## 2. Thiết kế xe và cảm biến đã nêu

- Xe dùng **cơ cấu vi sai**.
- Bánh xe có **encoder**, dùng để ước lượng quãng đường và odometry.
- Có **bốn cảm biến khoảng cách**, bố trí theo hướng trước/sau/trái/phải để phát hiện vật cản.
- Camera được gắn trên **gimbal/trụ**, có thể thay đổi góc nhìn và độ cao theo mô tả hiện tại.
- Raspberry Pi 5 và ESP32-S3 là phần cứng triển khai về sau; giai đoạn trước mắt phát triển và chạy simulator/CV trên PC.
- Thông số model và kích thước cụ thể của các linh kiện vẫn cần xác nhận.

## 3. Môi trường và bản đồ

Tài liệu hiện có hai hình tham khảo:

- [`topview_map_simulation.png`](topview_map_simulation.png): sơ đồ top view với khu vực hình chữ nhật, bốn luống, cửa/lối vào ở phía trên trái và cửa/lối ra ở phía dưới phải.
- [`decribe-autobike_function.png`](decribe-autobike_function.png): sơ đồ bố trí tương đối của xe, camera trên trụ và cảm biến hướng quanh xe.

Hai hình là bản phác thảo, chưa có kích thước hoặc tỉ lệ vật lý xác nhận. Cần dựng blueprint có đơn vị, tỉ lệ và vị trí các vật thể trước khi đánh giá khoảng cách và đường đi.

Vị trí start/đích đã được người dùng chỉ rõ trên hình top view: **start** là mũi tên `start` ở phía trái-trên; **đích ra** là mũi tên `out` ở phía phải-dưới. Không cần hỏi lại vị trí hai điểm này. Khi có một số kích thước chuẩn, dùng tỉ lệ hình để suy ra các kích thước còn thiếu và kiểm tra tính khả thi với kích thước xe/lối đi.

### Cấu hình PC phát triển

- GPU: NVIDIA GeForce RTX 5060, 16 GB VRAM (theo thông tin người dùng cung cấp).
- CPU: Intel Core i7; chuỗi model được cung cấp là “256K”, cần xác nhận lại model đầy đủ nếu cần tối ưu benchmark.
- RAM hệ thống và hệ điều hành chưa cung cấp.

Môi trường ban đầu cần thể hiện luống, lối xe chạy, biên khu vực, cửa và vật cản. Có thể bổ sung các khu vực/kịch bản khác sau khi mô hình cơ sở chạy được.

### Kích thước khởi đầu đề xuất (giả định, chưa phải số đo thật)

Dựa trên tỉ lệ pixel của hình top view (khu vực khoảng 670 × 521 px; luống rộng khoảng 60 px, khoảng cách giữa luống khoảng 100 px), có thể dựng bản đầu với bộ số tròn sau:

| Thành phần | Kích thước đề xuất |
|---|---:|
| Khu vực mô phỏng | 12.0 m × 10.5 m |
| Mỗi luống | rộng 1.05 m, dài 6.3 m |
| Lối đi giữa hai luống | khoảng 1.8 m thông thủy |
| Lề hai bên ngoài cùng | khoảng 1.1–1.25 m |
| Khoảng trống đầu và cuối luống | khoảng 2.1 m mỗi đầu |
| Bề rộng cửa start/out | 1.2 m |
| Xe giả định để kiểm tra lối đi | dài 0.65 m, rộng 0.45 m |

Các khoảng giữa luống trong hình tương ứng khoảng 1.8 m khi lấy bề rộng khu vực 12 m. Với xe giả định rộng 0.45 m, lối 1.8 m còn khoảng 0.675 m mỗi bên khi xe ở giữa. Khoảng quay 2.1 m được nới hơn tỷ lệ gốc để hỗ trợ quay đầu chữ U mượt; xe vi sai có thể xoay tại chỗ, nhưng khoảng trống này giúp planner/controller thử cả đường quay liên tục thay vì chỉ pivot.

Đây là **bộ số khởi tạo để dựng và chạy thử**, không khẳng định là kích thước tối ưu cho xe thật. Sau khi có kích thước xe và ít nhất một kích thước chuẩn của khu vực/luống, cần scale lại bản đồ, kiểm tra footprint xe khi quay, khoảng hở tới luống, và độ rộng cửa. Nếu kích thước xe lớn hơn giả định đáng kể, cần tăng lối đi/cửa và có thể giảm số luống hoặc tăng diện tích.

## 4. Goal và lập kế hoạch đường đi

- Goal ban đầu là các **cửa (door)** đặt tại tọa độ cấu hình được.
- Cho phép chọn cửa đích và hiển thị lộ trình từ vị trí xuất phát tới điểm dừng trước cửa.
- Mỗi cửa đích cần có điểm tiếp cận, hướng tiếp cận và khoảng dừng an toàn; xe không được lập đường đi xuyên qua cửa/tường.
- **A\*** dùng cho lập kế hoạch toàn cục trên occupancy grid hoặc đồ thị bản đồ.
- **Pure Pursuit** dùng để bám waypoint/path và phát lệnh lái cho xe vi sai.
- Bốn cảm biến khoảng cách phát hiện vật cản cục bộ. Khi roadblock chặn luống hiện tại, xe đi vòng qua lối/luống khác, quay lại hoàn tất luống bị hoãn rồi mới ra `out`. Test roadblock phải giữ ít nhất một tuyến an toàn hoàn chỉnh.

Line/lane geometry và A* giải quyết hai tầng khác nhau: CV ước lượng đường/biên có thể nhìn thấy; coverage mission quản lý thứ tự zigzag và tiến độ bốn luống; A* nối waypoint/tìm đường vòng; Pure Pursuit bám route.

## 5. Computer Vision và điều khiển

Pipeline khởi đầu đề xuất:

```text
Simulator camera / video / webcam
  -> frame acquisition
  -> ROI và tiền xử lý OpenCV
  -> line/lane geometry
  -> tâm đường, heading và confidence/status
  -> đối chiếu với route cục bộ
  -> Pure Pursuit / lệnh chuyển động
```

Các kỹ thuật có thể thử theo thứ tự: ROI, grayscale hoặc không gian màu phù hợp, threshold, contour/connected components; sau đó mới thêm perspective transform, Canny, Hough/polynomial fitting và temporal tracking nếu kịch bản yêu cầu.

Encoder hai bánh có thể dùng để cập nhật odometry cho xe vi sai. Để xác định chuyển động từ encoder cần biết đường kính bánh, khoảng cách hai bánh, số xung/vòng và quy ước đếm xung. Odometry sẽ tích lũy sai số; simulator ground truth chỉ dùng để hiển thị/debug và tính sai số, không được đưa làm đầu vào thuật toán khi đánh giá.

## 6. Yêu cầu hiển thị trên màn hình

Giao diện cần tối thiểu hai view đồng thời:

### Camera view

- Hiển thị frame live từ camera mô phỏng khi chạy simulator.
- Vẽ line/lane phát hiện, tâm đường, sai lệch và trạng thái phát hiện.
- Vẽ điểm ngắm Pure Pursuit và phần path cục bộ phía trước khi phép chiếu có cơ sở.
- Hiển thị thông tin camera/gimbal cần để hiểu ảnh đang được tạo từ góc nhìn nào.

### Map view / top view

- Hiển thị blueprint, vị trí và hướng xe, cửa xuất phát/đích, vật cản.
- Vẽ toàn bộ global route tới cửa đích, đoạn đã đi và waypoint/điểm ngắm hiện tại.
- Có thể hiển thị vùng đo hoặc tia của bốn cảm biến khoảng cách.

### Sensor/status panel

- Khoảng cách trước/sau/trái/phải.
- Encoder hoặc odometry trái/phải.
- Goal đang chọn, trạng thái planner, trạng thái line/lane và chế độ xe.
- Các nút chạy, pause, reset và chọn lại start/goal/kịch bản là mong muốn cho vòng lặp debug.

Đường global route nên luôn thể hiện trên top view. Muốn vẽ route bản đồ chồng chính xác lên camera image thì phải chiếu từ tọa độ bản đồ sang ảnh theo pose xe, calibration camera và pose gimbal hiện tại. Khi gimbal thay đổi góc/độ cao, phép chiếu phải cập nhật. Bản đầu có thể chỉ vẽ line/lane quan sát được và path cục bộ lên camera view, đồng thời vẫn vẽ route đầy đủ trên top view.

## 7. Kiến trúc simulator đề xuất

Tách thành các module độc lập:

1. **World/blueprint:** hình học môi trường, cửa, luống, vật cản và occupancy map.
2. **Vehicle model:** xe vi sai, tốc độ bánh, encoder và odometry.
3. **Sensor model:** camera/gimbal và bốn range sensor.
4. **Perception:** adapter frame source và thuật toán OpenCV/DL tùy chọn.
5. **Planning/control:** A*, Pure Pursuit và chính sách phản ứng với vật cản.
6. **Visualization/logging:** camera view, top view, overlay, trạng thái và log.

Webots đã được chọn làm simulator vì có mô hình robot/sensor và controller phù hợp. Godot không còn là phương án đang cân nhắc trong phạm vi MVP.

## 8. Thông tin còn cần để bắt đầu

### Cần có cho bản simulator đầu tiên

1. **Một hoặc vài kích thước chuẩn để lấy tỉ lệ:** ví dụ chiều rộng khu vực, chiều dài một luống, hoặc khoảng cách giữa hai mốc trên bản vẽ. Từ đó sẽ ước lượng kích thước blueprint còn lại theo tỉ lệ pixel và rà soát lối đi.
2. **Kích thước xe:** chiều dài/rộng, khoảng cách hai bánh chủ động, đường kính bánh và giới hạn tốc độ/quay dự kiến.
3. **Kịch bản đầu tiên:** xe xuất phát ở đâu, đi qua những luống nào, đến cửa nào; có cần bám line/luống hay chỉ đi theo route A*?
4. **Hình học chính xác:** một kích thước thực làm mốc, kích thước xe, khoảng cách hai bánh và đường kính bánh để thay giả định.
5. **Benchmark có thể lặp lại:** hệ điều hành/RAM và model CPU đầy đủ; cấu hình hiện có ghi CPU là “i7 256K”.

### Có thể bổ sung sau, nhưng cần trước khi mô phỏng sát phần cứng

6. **Encoder:** CPR/PPR, đếm một kênh hay quadrature, vị trí gắn encoder và tỉ số truyền.
7. **Range sensor:** công nghệ (siêu âm/IR/ToF), tầm đo, góc mở, độ trễ/nhiễu, chiều cao và vị trí gắn chính xác.
8. **Camera/gimbal:** camera model hoặc thông số tương đương, resolution/FOV, vị trí tương đối với thân xe, khoảng pitch/yaw/độ cao và cách điều khiển gimbal.
9. **Mức realism:** chỉ cần hình học và ray sensor hay cần nhiễu, ánh sáng thay đổi, bóng, motion blur, rung và vật cản động.
10. **Tiêu chí đánh giá:** sai số bám line, sai số tới goal, tỉ lệ hoàn thành route, số va chạm, FPS và độ trễ mục tiêu.

## 9. Lộ trình đề xuất

1. Làm CV workbench và overlay trên camera/video trước.
2. Dựng Webots field/xe/sensor/camera sau khi visualizer chạy.
3. Chạy baseline zigzag đủ bốn luống, sau đó tới `out`.
4. Thêm roadblock tĩnh có tuyến tránh hoàn chỉnh; xe đi vòng và quay lại hoàn tất luống bị hoãn.
5. Đo tiêu chí đánh giá; sau đó mới cân nhắc DL hoặc chuyển sang Pi/camera thật.

## 10. Giới hạn hiện tại

- Chưa có kích thước thật của blueprint, xe và sensor.
- Chưa chốt engine mô phỏng, giao diện, format route hay cách nhập blueprint.
- Chưa có benchmark hoặc kết quả chạy simulator; các mức hiệu năng chưa được xác nhận.
- Kết quả trong mô phỏng không thay thế kiểm thử camera, động cơ và an toàn trên xe thật.
