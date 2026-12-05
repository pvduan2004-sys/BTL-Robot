# Intelligent Bin Picking với Simulink® 3D Animation™ cho Phân Bố Vật Thể Bán Ngẫu Nhiên bằng Simulink&reg;

[![Xem trên MATLAB File Exchange](https://www.mathworks.com/matlabcentral/images/matlab-file-exchange.svg)](https://www.mathworks.com/matlabcentral/fileexchange/128699-intelligent-bin-picking-with-simulink-for-ur5e-cobot)

## Khởi Chạy Nhanh & Tài Liệu Đồ Án (BTL Robot — UR5e Intelligent Bin Picking)

Thư mục `example1-sim3D` đi kèm 3 script khởi chạy nhanh trên Windows và tệp báo cáo kỹ thuật đồ án hoàn chỉnh:

| Tệp / Công Cụ | Chức Năng & Môi Trường Thực Thi | Ghi Chú |
| :--- | :--- | :--- |
| [`openViewer3D.bat`](openViewer3D.bat) | Khởi chạy máy chủ HTTP cục bộ (`python -m http.server 8765 --bind 127.0.0.1`) và mở giao diện **3D Digital Twin WebGL / Three.js 60 FPS & Trình mô phỏng PolyScope SCADA** tại [`viewer3d/index.html`](viewer3d/index.html) | Không yêu cầu mở MATLAB® |
| [`openLight3D.bat`](openLight3D.bat) | Tự động nhận diện MATLAB® (R2025a / R2024b / R2024a) và thực thi mô phỏng 3D gọn nhẹ `runBinPickingLight3D` ([`runBinPickingLight3D.m`](runBinPickingLight3D.m)) | Không cần Unreal Engine / GPU rời |
| [`openMATLAB_CPU.bat`](openMATLAB_CPU.bat) | Mở MATLAB® và chạy cấu hình chế độ CPU (`prepareAndRunCPU(true)`) cho mô hình Simulink® `IntelligentBinPicking.slx` | Phù hợp cho máy chạy thuần CPU |
| [`BaoCao_Intelligent_Bin_Picking_UR5e.docx`](BaoCao_Intelligent_Bin_Picking_UR5e.docx) | Báo cáo kỹ thuật đồ án **BTL Robot — UR5e Intelligent Bin Picking** (động học UR5e, Pose Mask R-CNN 6-DoF, CHOMP, TOPP-RA, Digital Twin & SCADA) | Tài liệu Word đầy đủ |

---

## Tổng Quan Hệ Thống

Trong kỹ thuật robot, *bin picking* là quá trình sử dụng tay máy để nhặt các vật thể nằm trong thùng chứa. *Intelligent bin picking* (nhặt chi tiết thông minh) là phiên bản nâng cao của quy trình này với mức độ tự chủ vượt trội: hệ thống có khả năng nhận thức các chi tiết, nhận dạng và phân loại chính xác, sau đó hoạch định quỹ đạo không va chạm để gắp và sắp xếp chi tiết theo đúng chủng loại.

Đầu tiên, vị trí và hướng (pose) của các vật thể nằm trong thùng được xác định từ ảnh camera thông qua mạng học sâu huấn luyện sẵn **Pose Mask R-CNN** từ **Computer Vision Toolbox&trade;**. Tư thế 6-DoF tính được sau đó truyền làm đầu vào cho thuật toán hoạch định chuyển động được thiết kế bằng [bộ hoạch định manipulatorCHOMP](https://www.mathworks.com/help/robotics/ref/manipulatorchomp.html), giúp lập đường đi tránh va chạm và sinh quỹ đạo cho robot cộng tác gắp vật thể từ thùng chứa đến vị trí đặt.
Thông qua [Robotics System Toolbox&trade; Support Package for Universal Robots UR Series Manipulators](https://www.mathworks.com/matlabcentral/fileexchange/117530-robotics-system-toolboxtm-support-package-for-universal-robots-ur-series-manipulators), bạn có thể triển khai mô hình robot cộng tác Universal Robots trong môi trường 3D và truyền quỹ đạo đã tạo để robot thực hiện gắp và đặt chi tiết tại vị trí đích. Ví dụ này trình bày giải pháp trên nền tảng "Simulink 3D Animation" cho hai ví dụ tiêu biểu: [Simulink Based Intelligent Bin Picking Using Universal Robots UR5e for PVC Fittings](https://in.mathworks.com/help/robotics/urseries/ug/simulink-intelligent-bin-pick-pvc-ur5e-example.html) và [Perform 6-DoF Pose Estimation for Bin Picking Using Deep Learning](https://in.mathworks.com/help/vision/ug/example-PoseEstimationForBinPickingUsingDeepLearningExample.html).

Dự án này minh họa việc tích hợp mạng **Pose Mask R-CNN** huấn luyện sẵn cho bài toán phát hiện vật thể với môi trường 3D của Simulink&reg; nhằm mô phỏng hệ thống phân bố khớp nối ống PVC bán cấu trúc. Bằng cách tận dụng khối **Simulation 3D Actor** và mô hình [Pose Mask R-CNN 6-DoF Object Pose Estimation](https://in.mathworks.com/matlabcentral/fileexchange/155869-computer-vision-toolbox-model-for-pose-mask-r-cnn-6-dof-object-pose-estimation) thuộc **Computer Vision Toolbox&trade;**, bạn có thể mô phỏng một môi trường 3D chân thực và phát hiện vật thể trực tiếp trong không gian 3D mà không cần các nền tảng mô phỏng bên ngoài như Gazebo. Sự tích hợp này hỗ trợ lặp thiết kế nhanh chóng và kiểm thử thuận tiện ngay trong môi trường ảo quen thuộc của Simulink.

![Minh họa hệ thống UR5e Intelligent Bin Picking](IBPExample.gif)

### Sản Phẩm MathWorks Yêu Cầu (https://www.mathworks.com)

Yêu cầu **MATLAB&reg;** phiên bản **R2024a** trở lên cùng các sản phẩm sau:
- [MATLAB&reg;](https://www.mathworks.com/products/matlab.html)
- [Simulink&reg;](https://in.mathworks.com/products/simulink.html)
- [MATLAB Coder&trade;](https://www.mathworks.com/products/matlab-coder.html)
- [Parallel Computing Toolbox&trade;](https://in.mathworks.com/products/parallel-computing.html)
- [Stateflow&reg;](https://in.mathworks.com/products/stateflow.html)
- [Robotics System Toolbox&trade;](https://www.mathworks.com/products/robotics.html)
- [Simulink 3D Animation&trade;](https://in.mathworks.com/products/3d-animation.html)
- [Computer Vision Toolbox&trade;](https://www.mathworks.com/products/computer-vision.html)
- [Computer Vision Toolbox Model for Pose Mask R-CNN 6-DoF Object Pose Estimation](https://in.mathworks.com/matlabcentral/fileexchange/155869-computer-vision-toolbox-model-for-pose-mask-r-cnn-6-dof-object-pose-estimation)
- [Image Processing Toolbox&trade;](https://www.mathworks.com/products/image.html)
- [Deep Learning Toolbox&trade;](https://www.mathworks.com/products/deep-learning.html)
- [Optimization Toolbox&trade;](https://www.mathworks.com/products/optimization.html)
- [Statistics and Machine Learning Toolbox&trade;](https://www.mathworks.com/products/statistics.html)
- [Robotics System Toolbox Support Package for Universal Robots UR Series Manipulators](https://www.mathworks.com/matlabcentral/fileexchange/117530-robotics-system-toolbox-support-package-for-universal-robots-ur-series-manipulators)

## Cài Đặt

Hướng dẫn cài đặt môi trường:

1. **Cài đặt MATLAB®:** Truy cập [trang hướng dẫn cài đặt](https://in.mathworks.com/help/install/) để bắt đầu quá trình cài đặt MATLAB. Đảm bảo toàn bộ các sản phẩm nêu trong mục **Sản Phẩm MathWorks Yêu Cầu** ở trên đều đã được cài đặt.
2. **Cài đặt gói hỗ trợ phần cứng (Support Package):** Để cài đặt *Robotics System Toolbox Support Package for Universal Robots UR Series Manipulators*, làm theo các bước tại [hướng dẫn cài đặt hỗ trợ phần cứng tay máy](https://in.mathworks.com/help/supportpkg/urseries/ug/install-support-for-manipulator-hardware.html).
3. **Cài đặt mạng Pose Mask R-CNN 6-DoF Pose Estimation:** Cài đặt *Computer Vision Toolbox Model for Pose Mask R-CNN 6-DoF Object Pose Estimation* từ **Add-On Explorer**.

Để biết thêm thông tin về quản lý và cài đặt add-on, xem [Get and Manage Add-Ons](https://in.mathworks.com/help/matlab/matlab_env/get-add-ons.html). Lưu ý rằng *Computer Vision Toolbox Model for Pose Mask R-CNN 6-DoF Object Pose Estimation* yêu cầu **Deep Learning Toolbox&trade;** và **Image Processing Toolbox&trade;**.

## Bắt Đầu Với Ví Dụ Bin Picking

Mở dự án để bắt đầu chạy ví dụ *bin picking*. Sau đó, điều hướng tới thư mục `SimulinkModel` và mở tệp `IntelligentBinPicking.slx`.

```matlab
>> open('IntelligentBinPickingExampleWithSimulink.prj');
>> open_system('SimulinkModel/IntelligentBinPicking.slx');
```

Sau khi bắt đầu chạy mô phỏng mô hình, mở cửa sổ **Diagnostic Viewer** (nhấp vào **"View Diagnostics"**) để theo dõi thông tin chi tiết về các thao tác robot đang thực hiện.<br>

## Tăng Tốc Hoạch Định Chuyển Động với MEX

Bạn có thể giảm đáng kể thời gian tính toán của thuật toán hoạch định chuyển động bằng cách biên dịch hàm **MEX**. Việc sinh hàm MEX thông qua sinh mã C/C++ giúp rút ngắn thời gian tính toán và qua đó giảm tổng thời gian chu kỳ gắp – đặt (pick-and-place cycle time).<br><br>
Để xem hướng dẫn chi tiết cách tạo hàm MEX cho bộ hoạch định dựa trên thuật toán `manipulatorRRT`, tham khảo ví dụ [Generate Code for Manipulator Motion Planning in Perceived Environment](https://mathworks.com/help/robotics/ug/generate-code-for-manipulator-motion-planning-in-perceived-environment.html).<br><br>
Để tìm hiểu thêm về cách sinh hàm MEX nhằm tăng tốc thực thi chương trình MATLAB, xem ví dụ [Accelerate MATLAB Algorithm by Generating MEX Function](https://mathworks.com/help/coder/gs/generating-mex-functions-from-matlab-code-at-the-command-line.html).<br><br>

**Bước 1:** Tạo tệp MEX cho hàm `exampleHelperCHOMPMotionPlanner`.
```matlab
>> generateMEXForPlanner
```
**Bước 2:** Tích chọn tùy chọn `Enable MEX` trong khối `MotionPlannerCHOMP` nằm bên trong subsystem `Motion Planner`.<br>

<img src="https://github.com/Aditya-Innovacious/intelligent-bin-picking-example-with-simulink/assets/167069380/f15188e1-5c1d-4466-9ab3-f2b9cacf6ba9" width="600"><br>

## Ví Dụ Tham Khảo

Để tìm hiểu cách tạo cảnh 3D cho môi trường mô phỏng, xem [Simulation 3D Scene Configuration](https://in.mathworks.com/help/driving/ref/simulation3dsceneconfiguration.html).

Để tìm hiểu sâu hơn về mạng **Pose Mask R-CNN**, xem [Perform 6-DoF Pose Estimation for Bin Picking Using Deep Learning](https://in.mathworks.com/help/vision/ug/example-PoseEstimationForBinPickingUsingDeepLearningExample.html).

## Yêu Cầu và Giới Hạn của Môi Trường Mô Phỏng Unreal Engine

Môi trường Unreal đã được kiểm thử với các thông số cấu hình dưới đây. Để đạt hiệu năng tối ưu khi chạy mô phỏng 3D đầy đủ, hãy đảm bảo hệ thống của bạn đáp ứng các yêu cầu phần cứng và phần mềm tương ứng (hoặc sử dụng [`openLight3D.bat`](openLight3D.bat) / [`openViewer3D.bat`](openViewer3D.bat) nếu máy không có GPU rời).

Để xem danh sách đầy đủ các yêu cầu và giới hạn, tham khảo tài liệu [Unreal Engine Simulation Environment Requirements and Limitations](https://in.mathworks.com/help/sl3d/unreal-engine-simulation-environment-requirements-and-limitations.html#responsive_offcanvas).

### Cấu Hình GPU Đã Kiểm Thử

Ví dụ đã được kiểm thử trên các cấu hình GPU sau:

#### Windows
```plaintext
GPU configuration:

  Name: 'NVIDIA GeForce RTX 3080'
  Index: 1
  ComputeCapability: '8.6'
  SupportsDouble: 1
  GraphicsDriverVersion: '551.23'
  DriverModel: 'WDDM'
  ToolkitVersion: 12.2000
  MaxThreadsPerBlock: 1024
  MaxShmemPerBlock: 49152 (49.15 KB)
  MaxThreadBlockSize: [1024 1024 64]
  MaxGridSize: [2.1475e+09 65535 65535]
  SIMDWidth: 32
  TotalMemory: 10736893952 (10.74 GB)
  AvailableMemory: 9427219968 (9.43 GB)
  CachePolicy: 'balanced'
  MultiprocessorCount: 68
  ClockRateKHz: 1725000
  ComputeMode: 'Default'
  GPUOverlapsTransfers: 1
  KernelExecutionTimeout: 1
  CanMapHostMemory: 1
  DeviceSupported: 1
  DeviceAvailable: 1
  DeviceSelected: 1
```

#### Debian® 11
```plaintext
GPU configuration:

  Name: 'NVIDIA TITAN Xp'
  Index: 1
  ComputeCapability: '6.1'
  SupportsDouble: 1
  GraphicsDriverVersion: '555.42.02'
  DriverModel: 'N/A'
  ToolkitVersion: 12.2000
  MaxThreadsPerBlock: 1024
  MaxShmemPerBlock: 49152 (49.15 KB)
  MaxThreadBlockSize: [1024 1024 64]
  MaxGridSize: [2.1475e+09 65535 65535]
  SIMDWidth: 32
  TotalMemory: 12774408192 (12.77 GB)
  AvailableMemory: 7546579440 (7.55 GB)
  CachePolicy: 'balanced'
  MultiprocessorCount: 30
  ClockRateKHz: 1582000
  ComputeMode: 'Default'
  GPUOverlapsTransfers: 1
  KernelExecutionTimeout: 1
  CanMapHostMemory: 1
  DeviceSupported: 1
  DeviceAvailable: 1
  DeviceSelected: 1
```

## Giấy Phép & Bảo Mật

Thông tin bản quyền được lưu trong tệp [`license.txt`](license.txt) của kho mã nguồn. Chính sách báo cáo lỗ hổng bảo mật xem tại [`SECURITY.md`](SECURITY.md).

## Khắc Phục Sự Cố

#### Sự cố: Biên dịch hàm MEX gặp lỗi: `Error(s) encountered while building simulation target MEX-file for model 'IntelligentBinPicking'.`

**Giải pháp:** Đảm bảo trình biên dịch MEX mặc định cho cả ngôn ngữ C và C++ cùng một loại (ví dụ: `MinGW64 Compiler (C)` và `MinGW64 Compiler (C++)`). Để kiểm tra trình biên dịch MEX mặc định cho C và C++, hãy chạy lần lượt hai lệnh `mex -setup c` và `mex -setup cpp` trong MATLAB. MATLAB sẽ hiển thị thông tin về trình biên dịch mặc định của từng ngôn ngữ. Nếu hai loại trình biên dịch khác nhau, hãy nhấp vào liên kết trình biên dịch trong thông báo hiển thị để đồng bộ hóa cả hai về cùng một loại.

#### Sự cố: Các khớp của robot di chuyển tới vị trí không mong muốn nhiều lần trong quá trình mô phỏng.

**Giải pháp:** Thay đổi cấu hình để gửi các điểm quỹ đạo (trajectory waypoints) với tần suất giảm xuống. Thực hiện một trong hai cách sau:
- Sau khi mở mô hình `IntelligentBinPicking.slx`, chạy hai lệnh sau trong cửa sổ lệnh MATLAB để gán giá trị mới cho các tham số tương ứng:
```matlab
>> graspRegionTranslation = [0.0140, 0.0140, 0.0260];
>> downSampleForTrajectoryWaypoints = 10;
```
- Mở tệp khởi tạo `~\example1-sim3D\Initialize\initRobotModelParam.m` ([`Initialize/initRobotModelParam.m`](Initialize/initRobotModelParam.m)), sau đó chỉnh sửa hai tham số `graspRegionTranslation` và `downSampleForTrajectoryWaypoints` theo đúng giá trị như cách thứ nhất.

#### Sự cố: Xuất hiện cảnh báo `"Known issues with graphic driver"` kèm đề nghị nâng cấp trình điều khiển đồ họa (GPU driver).

**Giải pháp:** Tốt nhất bạn nên nâng cấp driver đồ họa lên phiên bản mới nhất. Tuy nhiên, nếu chưa muốn nâng cấp driver, hãy mở khối `IntelligentBinPicking/Object Detector/PoseMaskRCNNModel` trong mô hình Simulink và đặt giá trị của tham số `ExecutionEnvironment` thành `cpu` (hoặc khởi chạy nhanh bằng [`openMATLAB_CPU.bat`](openMATLAB_CPU.bat)).

## Hỗ Trợ Cộng Đồng

Bạn có thể đăng câu hỏi trao đổi trên trang [MATLAB Central](https://in.mathworks.com/matlabcentral/fileexchange/117530-robotics-system-toolboxtm-support-package-for-universal-robots-ur-series-manipulators) của gói hỗ trợ phần cứng, hoặc đặt câu hỏi trực tiếp tại diễn đàn [MATLAB Answers](https://www.mathworks.com/matlabcentral/answers/index).

Copyright 2024 The MathWorks, Inc.
