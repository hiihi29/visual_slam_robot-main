# Visual SLAM robot

ROS 2 Humble + Gazebo Fortress trong **một container** `visual_slam_dev`.
Mô phỏng robot vi sai với D435i RGB-D căn theo ảnh màu, IMU tích hợp trong
camera và wheel odometry từ bánh xe. RTAB-Map có hai chế độ lập bản đồ để
đối chiếu nguồn odometry. Nav2 chưa được tích hợp.
Ground truth tắt mặc định; chỉ bật `ground_truth:=true` khi đánh giá. TF mô phỏng
chỉ có một nguồn cho mỗi cạnh và các node vận hành dùng `use_sim_time=true`.

Trên máy, tại thư mục dự án:

```bash
docker compose build
docker compose up -d
docker compose exec dev bash
```

Trong container:

```bash
colcon build --symlink-install --packages-up-to robot_bringup
source /ros2_ws/install/setup.bash
ros2 launch robot_bringup sim.launch.py teleop:=true
```

Phòng chuẩn bị cho VO, có họa tiết bốn hướng và đồ vật thấp:

```bash
ros2 launch robot_bringup sim.launch.py scene:=mapping teleop:=true
```

Ảnh kiểm tra phòng: `data/results/mapping_scene/mapping_views.png`;
mặt bằng/lối đi: `mapping_layout.png` cùng thư mục. Đây mới là môi trường
chuẩn bị VO, chưa khởi chạy VO/RTAB-Map.

Lệnh trên mở Gazebo, RViz (robot + RGB + aligned depth) và cửa sổ bàn phím.
`i` tiến, `,` lùi, `j/l` quay, `k` dừng. Bỏ `teleop:=true` nếu chưa cần lái.
Ctrl+C tại terminal launch hoặc đóng Gazebo để dừng. Trên máy dùng
`docker compose stop dev` để dừng container.

## Mapping với IMU D435i và wheel odometry

Build lại image nếu đang dùng container cũ để cài `robot_localization`.
Sau khi build và source workspace, chạy trong container:

```bash
ros2 launch robot_bringup sim_mapping.launch.py mode:=mapping_wheel_imu teleop:=true
```

EKF kết hợp vận tốc do bánh xe đo với gyro D435i để phát
`/odometry/filtered`. RTAB-Map dùng TF từ EKF tại timestamp ảnh và lưu
database ở `/data/maps/wheel_imu_mapping.db`. Chọn `mode:=mapping` để
lập bản đồ với odometry RGB-D hoặc `mode:=vo` để kiểm tra riêng VO.

Xem [cấu hình và cách kiểm tra IMU + wheel odometry](ros2_ws/src/robot_bringup/README.md#mapping-với-imu-d435i-và-wheel-odometry).

Chỉ xem mô hình: `ros2 launch robot_bringup display.launch.py`; không chạy nó
đồng thời với simulation. Các launch vận hành không tự chạy kiểm tra hay script
đo khoảng cách/chuyển động.

Test tự động trong container (tự bật/tắt mô phỏng ở chế độ mặc định và có ground
truth; kiểm tra GID của TF và đồng bộ RGB-D/CameraInfo):

```bash
colcon test --packages-select robot_gazebo --return-code-on-test-failure
colcon test-result --test-result-base build/robot_gazebo --verbose
```

Sơ đồ: `data/results/architecture/robot_architecture.png` (kèm SVG). Tạo lại:
`python3 /ros2_ws/tools/export_architecture.py` trong container.
Nguồn sơ đồ nằm trong `ros2_ws/tools/`; ảnh và báo cáo sinh ra được gitignore.

RTAB-Map đã cài trong container hiện có và khai báo trong Dockerfile (ROS
wrappers 0.23.13, core 0.23.14 ở lần kiểm tra).
Kiểm tra lại giao diện cài đặt bằng `python3 /ros2_ws/tools/inspect_rtabmap.py`
trong container; báo cáo tại `data/results/rtabmap_environment/`. Tham số và
remap đã đối chiếu được ghi trong tài liệu bringup bên dưới.

Xem [bringup](ros2_ws/src/robot_bringup/README.md),
[camera/mô phỏng](ros2_ws/src/robot_gazebo/README.md),
[mô hình robot](ros2_ws/src/robot_description/README.md).
