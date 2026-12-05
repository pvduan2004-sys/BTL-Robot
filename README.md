# BTL Robot — UR5e Intelligent Bin Picking: 3D Digital Twin Tương Tác & Trình Mô Phỏng PolyScope

![UR5e Intelligent Bin Picking 3D Digital Twin](example1-sim3D/viewer3d/showcase/hero_digital_twin.png)

Hệ thống **3D Digital Twin WebGL / Three.js 60 FPS & Trình Mô Phỏng PolyScope SCADA** chạy trực tiếp trên trình duyệt ([`example1-sim3D/viewer3d`](example1-sim3D/viewer3d/index.html)), được xây dựng trên nền tảng pipeline **UR5e Intelligent Bin Picking** của MATLAB® / Simulink® nhằm nhận dạng, gắp và phân loại 4 loại khớp nối ống PVC (**I · L · T · X**) bằng đầu kẹp chân không **Robotiq EPick**.

| Động Học UR5e, Bảng Denavit-Hartenberg (D-H) & Biểu Đồ TOPP-RA | Trạm Robot Công Nghiệp & Tủ Điều Khiển PLC Mô Phỏng |
| :---: | :---: |
| ![Động học UR5e, Bảng D-H, Ma trận T0^TCP & Biểu đồ vận tốc TOPP-RA](example1-sim3D/viewer3d/showcase/analytics_kinematics.png) | ![Trạm robot công nghiệp với tủ điện PLC đóng/mở và tháp đèn cảnh báo 3 màu](example1-sim3D/viewer3d/showcase/plc_cabinet_open.png) |

### Tính Năng Nổi Bật

- **Đồng Bộ Quỹ Đạo Chuẩn MATLAB (Chế độ `AUTO`):** Phát lại chính xác quỹ đạo khớp thực tế xuất từ bài toán **IK + CHOMP + TOPP-RA** (giới hạn vận tốc 2.42 rad/s) trong MATLAB® / Simulink® với sai số vị trí TCP chỉ **0.08 mm**; hỗ trợ tua thanh thời gian (timeline scrubbing), điều chỉnh tốc độ mô phỏng, hiển thị vệt quỹ đạo TCP và ghi video WebM.
- **Giám Sát Thị Giác Máy Tính Pose Mask R-CNN 6-DoF Thời Gian Thực:** Luồng camera RGB-D từ trên cao với các lớp hiển thị bật/tắt linh hoạt (**Raw RGB**, **Instance Mask**, **6-DoF Pose Overlay** và hình chóp vùng quét **3D Scan FOV**), đi kèm bảng kiểm kê trực tiếp toàn bộ 8 chi tiết ống PVC (`I`, `L`, `T`, `X`).
- **Tay Cầm Lập Trình UR PolyScope Teach Pendant (Chế độ `MANUAL`):** Thanh trượt điều khiển động học thuận **FK Jog** 6 khớp cùng nút bước ±5°, **Bộ giải động học nghịch 6-DoF theo tọa độ Descartes sử dụng Damped Least Squares (DLS)**, bảng tham số **Denavit-Hartenberg (D-H)** cập nhật trực tiếp, ma trận biến đổi thuần nhất **$T_0^{TCP}$** thời gian thực, **Giám sát Khả năng thao tác & Điểm kỳ dị (Manipulability & Singularity Monitor)** ($w(q)$, $\kappa(J)$), và ghi **Teach Waypoint** hỗ trợ xuất tệp `.script` (**URScript**) / `.json`.
- **Trạm Robot Công Nghiệp & Mô Hình Phần Cứng PLC:** Buồng làm việc UR5e có hàng rào bảo vệ an toàn tích hợp **Tủ Điều Khiển PLC** có hoạt ảnh (cửa mở xoay cùng thanh DIN-rail chứa PLC và bộ khuếch đại servo bên trong), **Đèn tháp 3 màu** (Xanh lá / Vàng hổ phách / Đỏ), đèn LED trạng thái **DI/DO** chuẩn Profinet, cùng **6 góc nhìn camera cài sẵn** (*Overview, Bin, OK Table, Top, PLC, NG Tray*).
- **Khóa Liên Động An Toàn & Tiêm Lỗi (Safety Interlocks & Fault Injection):** Mô phỏng đầy đủ nút cấp nguồn **Servo Power**, chốt dừng khẩn cấp **E-Stop**, cơ chế phân luồng **Loại bỏ phế phẩm NG (NG Part Reject)**, và tiêm lỗi **Sụt áp suất chân không Robotiq EPick** đi kèm nhật ký sự kiện **SCADA** và các chỉ số hiệu suất thiết bị **OEE** theo thời gian thực.

### Khởi Chạy Nhanh (3D Digital Twin & Tài Liệu Đồ Án)

- **Windows (khởi chạy 1 chạm):** Chạy [`example1-sim3D/openViewer3D.bat`](example1-sim3D/openViewer3D.bat)
- **Máy chủ cục bộ đa nền tảng (Cross-platform local server):**
  ```bash
  cd example1-sim3D
  python -m http.server 8765
  ```
  Sau đó mở địa chỉ **<http://127.0.0.1:8765/viewer3d/index.html>** bằng trình duyệt Chrome hoặc Edge.
- **Tài liệu kỹ thuật & Hướng dẫn chạy MATLAB® / Simulink®:**
  - Hướng dẫn cài đặt, chạy các kịch bản mô phỏng & khắc phục sự cố: [`example1-sim3D/README.md`](example1-sim3D/README.md)
  - Báo cáo đồ án đầy đủ (Word): [`example1-sim3D/BaoCao_Intelligent_Bin_Picking_UR5e.docx`](example1-sim3D/BaoCao_Intelligent_Bin_Picking_UR5e.docx)

---

# Giải Pháp Intelligent Bin Picking với Simulink®

Trong lĩnh vực kỹ thuật robot, *bin picking* (nhặt chi tiết từ thùng chứa) là quá trình sử dụng tay máy để lấy các vật thể nằm bên trong thùng. *Intelligent bin picking* (nhặt chi tiết thông minh) nâng cao quy trình này nhờ mức độ tự chủ vượt trội, cho phép hệ thống nhận thức vật thể, nhận dạng và phân loại chính xác từng chi tiết, sau đó hoạch định quỹ đạo chuyển động không va chạm để gắp và đặt chi tiết vào đúng vị trí đích theo chủng loại. Quá trình này kết hợp cảm biến, thị giác máy tính và các thuật toán học máy để phát hiện và định vị đối tượng trong môi trường bán cấu trúc (semi-structured environment) — nơi các chi tiết được đặt trong một vùng không gian xác định, không sắp thẳng hàng và không chồng lấn lên nhau — giúp robot gắp chính xác từng chi tiết cụ thể. Trong hệ thống nhặt chi tiết thông minh này, mục tiêu đặt ra là nhận dạng, phân loại và sắp xếp bốn hình dạng khớp nối ống PVC khác nhau (`I`, `L`, `T`, `X`).

Hãy khám phá bộ giải pháp chuyên biệt về *Intelligent Bin Picking* với Simulink®. Bộ ví dụ này tập trung chuyên sâu vào bài toán nhặt chi tiết thông minh sử dụng robot cộng tác Universal Robots trong môi trường mô phỏng 3D chân thực. Mỗi ví dụ phân tích kỹ lưỡng cách các công nghệ như học sâu (deep learning), thị giác máy tính và hoạch định chuyển động tự động giải quyết những thách thức của bài toán *bin picking* trong môi trường bán cấu trúc, qua đó minh họa cách tích hợp đa công nghệ nhằm nâng cao hiệu suất và tính thông minh cho hệ thống gắp đặt công nghiệp.

## Dự Án Nền Tảng MATLAB® / Simulink® (`example1-sim3D`)

### [Intelligent Bin Picking với Simulink® 3D Animation™ (`example1-sim3D`)](example1-sim3D/README.md)

**Phiên bản yêu cầu:** MATLAB® R2024a trở lên

Dự án này triển khai hệ thống *Intelligent Bin Picking* cho bài toán phân bố khớp nối ống PVC bán ngẫu nhiên (các dạng `I`, `L`, `T`, `X`) bằng robot cộng tác **Universal Robots UR5e** kết hợp đầu kẹp chân không **Robotiq EPick**, bao gồm hoạch định tác vụ (**Stateflow®**), nhận dạng tư thế 6 bậc tự do **Pose Mask R-CNN 6-DoF**, hoạch định quỹ đạo tránh va chạm **CHOMP**, tạo quỹ đạo tối ưu theo thời gian **TOPP-RA**, mô phỏng 3D gọn nhẹ trên MATLAB ([`runBinPickingLight3D.m`](example1-sim3D/runBinPickingLight3D.m)) và hệ thống **3D Digital Twin** tương tác trên nền WebGL ([`viewer3d/`](example1-sim3D/viewer3d/index.html)).

## Giấy Phép

Bản quyền sử dụng được cung cấp tại [`example1-sim3D/license.txt`](example1-sim3D/license.txt).

Copyright 2024 The MathWorks, Inc. (Dự án gốc) · Mở rộng với UR5e 3D Digital Twin, Trình mô phỏng PolyScope, bộ chạy Light3D và báo cáo kỹ thuật.
