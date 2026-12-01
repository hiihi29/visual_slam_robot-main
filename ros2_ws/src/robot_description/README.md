# Robot description

Mô hình dùng hình học tách từ `file in/Robot_hoanchinh.stl`; các STL riêng được
đo và ghi nhận trong `config/mesh_measurements.json`. File gốc không bị sửa.

## Chạy trong container duy nhất

Từ thư mục gốc dự án:

```bash
docker compose exec dev bash
colcon build --symlink-install --packages-select robot_description
source /ros2_ws/install/setup.bash
ros2 launch robot_description display.launch.py
```

RViz hiển thị visual theo STL; GUI có hai thanh `left_wheel_joint` và
`right_wheel_joint`. Vạch vàng trên mỗi bánh giúp thấy bánh đang quay. Cả hai
joint quay quanh +Y; góc dương tương ứng robot lăn về +X. Kéo từng thanh độc lập
để kiểm tra. Bật TF để xem camera frames; đổi `Visual Enabled` / `Collision
Enabled` trong RobotModel để so sánh visual với collision.

Không mở GUI: `ros2 launch robot_description display.launch.py gui:=false rviz:=false`.
Launch này không tạo `map`, `odom` hay chạy Gazebo.

## Đơn vị, trục và kích thước

STL đầu vào dùng mm. Mesh sinh ra đã chuyển sang **mét**, quay đúng trục và
đưa về gốc từng link, nên URDF dùng scale 1 (không nhân thêm 0.001).

Hướng trước được chọn về phía camera và caster. Phép quay từ CAD sang ROS là
`X_ros=-X_cad`, `Y_ros=Z_cad`, `Z_ros=Y_cad`, kèm dịch về tâm trục hai bánh;
đây là phép quay thuận tay phải, không phản chiếu hình học. Toàn bộ robot dùng
X tiến, Y trái, **Z lên**. `base_link` nằm ở trung điểm trục hai bánh;
`base_footprint` nằm trên mặt đất ngay bên dưới.

| Thông số đo từ STL tổng | Giá trị |
| --- | --- |
| Bao ngoài X × Y × Z | 389.954 × 387.660 × 175.802 mm |
| Đường kính / bề rộng lốp chủ động | 65 / 27 mm |
| Khoảng cách tâm hai bánh | 273 mm |
| Caster | Bi cầu Ø30 mm; tâm X=195 mm trước trục bánh |
| Tâm vỏ D435i so với base_link | (212.5, 0, 130.801) mm |
| Vỏ D435i, X × Y × Z | 25 × 90 × 25.002 mm |

Caster là cụm bi cầu cố định vào thân; không thêm khớp đánh lái giả. Collision
tiếp đất là sphere. Hình học thân được giản lược thành hộp/trụ để chừa khoảng
trống cho bánh. Các collision là xấp xỉ phục vụ bước mô phỏng tiếp theo.

## Khối lượng và quán tính

STL không có vật liệu hoặc mass properties. Giá trị mặc định thân **4 kg**, mỗi
bánh **0.12 kg**, caster **0.08 kg**, giá camera **0.06 kg** là **ước lượng**.
D435i dùng khối lượng danh định **0.075 kg** từ datasheet, chưa phải cân thực tế.
Tổng mặc định 4.455 kg. Quán tính được tính theo hộp hoặc trụ đồng nhất từ kích
thước và khối lượng; COM thân cũng là ước lượng. Cần cân và hiệu chỉnh trước khi
đánh giá động lực học hoặc điều khiển trên robot thật.

Thay trực tiếp bằng launch arguments, ví dụ:

```bash
ros2 launch robot_description display.launch.py chassis_mass:=3.2 wheel_mass:=0.15
```

Các tham số `wheel_radius`, `wheel_width`, `wheel_track`, `caster_radius` có thể
chỉnh trong xacro/launch. Các STL và vị trí lắp thân/camera vẫn mô tả CAD hiện tại;
nếu đổi thiết kế cơ khí cần đo và xuất mesh lại.

## Cây TF camera

```text
base_footprint
└── base_link
    ├── left_wheel_link
    ├── right_wheel_link
    ├── caster_link
    └── camera_mount_link
        └── camera_body_link
            └── camera_link
                ├── camera_depth_frame  → camera_depth_optical_frame
                ├── camera_color_frame  → camera_color_optical_frame
                ├── camera_infra1_frame → camera_infra1_optical_frame
                ├── camera_infra2_frame → camera_infra2_optical_frame
                ├── camera_accel_frame  → camera_accel_optical_frame
                └── camera_gyro_frame   → camera_gyro_optical_frame
```

Optical frames theo REP-103: Z hướng nhìn, X phải, Y xuống. Các frame thân và
camera không có hậu tố optical vẫn dùng Z lên. Vị trí cảm biến nội bộ dùng
**nominal extrinsics** theo mô hình RealSense, không thay thế calibration của
camera thật. `camera_link` là gốc depth danh định, không phải tâm vỏ camera.
Khi driver thật cung cấp TF đã hiệu chuẩn, đặt
`publish_camera_optical_frames:=false` để tránh hai nguồn phát cùng các TF này.
Đối chiếu tên frame với cấu hình driver ở bước bringup.

Nguồn thông số:

- [REP-103](https://github.com/ros-infrastructure/rep/blob/master/rep-0103.rst)
- [D435 nominal frame offsets](https://github.com/realsenseai/realsense-ros/blob/ros2-master/realsense2_description/urdf/_d435.urdf.xacro)
- [D435i IMU offsets](https://github.com/realsenseai/realsense-ros/blob/ros2-master/realsense2_description/urdf/_d435i_imu_modules.urdf.xacro)
- [D400 datasheet, mechanical dimensions](https://www.realsenseai.com/wp-content/uploads/2025/09/Intel-RealSense-D400-Series-Datasheet-October-2025.pdf)

## Tái tạo và kiểm tra

Chạy trên máy, tại thư mục dự án:

```bash
python3 ros2_ws/tools/prepare_robot_meshes.py
```

Script chỉ dùng thư viện chuẩn, tách các thành phần liên thông, ghi nhận SHA-256
nguồn và sinh mesh local cho sáu visual. Report lưu vị trí và cách phân nhóm.
Các STL riêng là chi tiết ở hệ tọa độ riêng; mô hình tổng là nguồn vị trí lắp.

Chạy trong container sau khi build và source workspace:

```bash
colcon test --packages-select robot_description --event-handlers console_direct+
colcon test-result --verbose
xacro /ros2_ws/install/robot_description/share/robot_description/urdf/robot.urdf.xacro > /tmp/robot.urdf
check_urdf /tmp/robot.urdf
```

Test kiểm tra cây TF, hướng optical, trục quay bánh, tiếp đất, đơn vị/kích thước
assembly, ma trận quán tính và collision primitives.
