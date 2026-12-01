# Gazebo Fortress + D435i RGB-D

Mô phỏng robot vi sai và camera D435i RGB-D. IMU tích hợp trong D435i bật
mặc định và có thể tắt bằng `imu:=false`. Dữ liệu gia tốc và gyro đi qua
bridge riêng tới `/imu/data_raw`.

## Lệnh vận hành

Trên máy, tại thư mục dự án:

```bash
docker compose up -d
docker compose exec dev bash
```

Trong container:

```bash
colcon build --symlink-install --packages-up-to robot_bringup
source /ros2_ws/install/setup.bash
ros2 launch robot_bringup sim.launch.py
```

Mặc định mở Gazebo và RViz có hai khung ảnh `RGB camera`, `Aligned depth (metres)`.
Không có display wheel odometry trail. Robot lấy joint_states từ physics, không
chạy GUI thanh kéo hoặc robot_state_publisher thứ hai.
Thêm `teleop:=true` để mở cửa sổ lái trong cùng container; `i` tiến, `,` lùi,
`j/l` quay, `k` dừng. Không nhấn phím 0.5 s thì teleop gửi dừng.
Ctrl+C ở terminal launch hoặc đóng Gazebo để dừng simulation.

Các tùy chọn:

```bash
# Giảm số pixel nếu software rendering chậm
ros2 launch robot_bringup sim.launch.py camera_width:=320 camera_height:=240

# Không mở giao diện; Sensors vẫn render ảnh ngoài màn hình qua X11 hiện có
ros2 launch robot_bringup sim.launch.py gui:=false rviz:=false

# Quay về chỉ chạy robot, không bật sensor/bridge RGB-D
ros2 launch robot_bringup sim.launch.py rgbd:=false

# Góc nghiêng camera: radian, pitch dương nhìn chúc xuống
ros2 launch robot_bringup sim.launch.py camera_pitch:=0.1
```

Các argument khác: `camera_rate` (mặc định 10 Hz theo sim time), `camera_hfov`
(1.2112585 rad, xấp xỉ 69.4°), `x`, `y`, `yaw`, `world`, `publish_odom_tf`,
`ground_truth` (mặc định false, chỉ dùng đánh giá).
Tốc độ ảnh thực và real-time factor phụ thuộc CPU/GPU; số Hz đặt là mức tối đa,
không bảo đảm số frame theo đồng hồ thực.

## Phòng chuẩn bị cho VO

World riêng `worlds/indoor_mapping.sdf`, phòng 6 × 6 m, robot xuất phát tại
`(0,0)`, nhìn +X. World `indoor_slam.sdf` và bảng kiểm tra ảnh cũ được giữ nguyên.
Sau khi build/source workspace, chạy qua bringup:

```bash
ros2 launch robot_bringup sim.launch.py scene:=mapping teleop:=true
```

Bốn tường có texture riêng, hình và nhãn không lặp theo một ô lát. Kệ sách có
sách ở tầng sát sàn; tủ có ngăn kéo, chân bàn có vạch, ghế và thùng có chi tiết
thấp. Tất cả model/texture đều nằm trong package, không tải tài nguyên mạng.
Giữa phòng trống; vạch màu đánh dấu chỗ xuất phát. Đường vòng gợi ý nối các điểm
`(0,0) → (1.2,0) → (1.2,1.2) → (-1.2,1.2) → (-1.2,-1.2) → (1.2,-1.2) → (1.2,0) → (0,0)`.
Khoảng cách tâm đường tới collision gần nhất là 0.55 m; kiểm tra bảo thủ với
bán kính bao robot 0.30 m. Đây là đường gợi ý lái tay, không phải bộ điều hướng.

Để nghiệm thu ảnh ở nhiều hướng, chạy simulation mới spawn, **không bật teleop**:

```bash
# Terminal 1
ros2 launch robot_bringup sim.launch.py scene:=mapping
# Terminal 2, trong cùng container và đã source workspace
python3 /ros2_ws/tools/check_mapping_views.py
```

Script chủ động quay chậm robot một vòng, dừng để chụp tại tám hướng cách nhau
khoảng 45°, rồi gửi lệnh dừng. Không có script kiểm tra trong launch vận hành.
Wheel odometry chỉ dùng chọn hướng chụp, không có VO/SLAM nhận dữ liệu này.

Kết quả trên máy nằm trong `data/results/mapping_scene/`:

- `mapping_views.png`: ảnh ghép RGB/depth của tám hướng; depth dùng thang cố định
  0.15–6 m, đen là không hợp lệ. Đây là cách tô màu của ảnh xuất, khác RViz.
- `mapping_layout.png`: mặt bằng collision và lối đi gợi ý.
- `view_00_rgb.png`…`view_07_rgb.png`, các ảnh `_depth.png`: từng hướng chụp.
- `view_00.npz`…`view_07.npz`: RGB, depth float32 theo mét, K, timestamp, frame_id.
- `scene_check.json`: số điểm ORB, số điểm có depth hợp lệ, tỷ lệ depth hợp lệ,
  timestamp/frame và khoảng trống của đường đi.

Tiêu chí cảnh: mỗi hướng có ít nhất 80 điểm ORB, 60 điểm có depth hợp lệ, 65%
pixel depth hợp lệ, đủ bốn topic RGB/depth/CameraInfo đồng bộ chính xác. Đây là
kiểm tra hình ảnh và hình học cảnh; chưa đánh giá tracking VO hoặc khép vòng.
Hiện mới chụp quanh vị trí trung tâm, chưa nghiệm thu toàn bộ đường đi khi lái.

Nguồn tạo tài nguyên: `ros2_ws/tools/generate_mapping_world.py` (Pillow, seed cố
định). Có thể tạo lại bằng `python3 /ros2_ws/tools/generate_mapping_world.py`.

## Vị trí và hệ trục

Vị trí cơ khí giữ theo STL. Vỏ D435i rộng 90 mm, cao/sâu khoảng 25 mm; camera
nhìn về +X robot, mặc định nằm ngang. Với pitch=0:

| Frame so với base_footprint trên sàn | X, Y, Z (m) |
| --- | --- |
| Tâm vỏ camera_body_link | 0.2125, 0, 0.16330085 |
| Gốc depth danh định camera_link | 0.2207, 0.0175, 0.16330085 |
| Gốc color/cảm biến RGB-D | 0.2207, 0.0325, 0.16330085 |

Robot/body frames: X tiến, Y trái, Z lên. Optical: **Z hướng nhìn, X phải, Y
xuống**. Camera Gazebo vốn nhìn theo +X nên sensor pose không xoay sang optical;
TF của ROS thực hiện phép xoay đó. Sensor đặt ở gốc **color**, không ở tâm vỏ
hay gốc depth danh định, để mô tả đúng đầu ra depth đã căn theo color.

## Topic cho RGB-D SLAM

| Topic | Type / nội dung |
| --- | --- |
| `/camera/color/image_raw` | Image, `rgb8` |
| `/camera/color/camera_info` | CameraInfo cho ảnh màu |
| `/camera/aligned_depth_to_color/image_raw` | Image, `32FC1`, đơn vị **mét** |
| `/camera/aligned_depth_to_color/camera_info` | Cùng intrinsics với ảnh màu |

Cả bốn dùng `frame_id=camera_color_optical_frame` và timestamp mô phỏng. Node
`/camera_bridge` chỉ bridge một chiều Gazebo → ROS, không ghi lại timestamp bằng
wall time. `robot_state_publisher`, bridge và RViz đều dùng `use_sim_time=true`.

Một native `rgbd_camera` dùng chung phép chiếu và lần render cho RGB/depth, nên
depth là ảnh **đã đăng ký theo color** ngay từ đầu; không đổi tên depth chưa căn
chỉnh để giả làm aligned depth, và không cần một node đăng ký ảnh riêng.
Hai camera_info topic được tạo từ cùng calibration của native sensor.

Đây là mô hình pinhole RGB-D lý tưởng theo hình học D435i, không phải giả lập
đầy đủ stereo IR, nhiễu/độ chính xác của phần cứng hoặc driver RealSense thật.
Giới hạn hiển thị màu 0.10–6 m, depth hợp lệ 0.15–6 m.

Các topic chuyển động mặc định có `/cmd_vel`, `/clock`, `/joint_states`,
`/wheel/odometry`, `/tf`, `/tf_static`. Odometry/TF
phục vụ Gazebo–RViz; wheel odometry không được thêm lại vào danh sách display.

## Hợp đồng thời gian, TF và ground truth

Các node vận hành simulation (`robot_state_publisher`, `gazebo_bridge`,
`camera_bridge`, `diff_drive_tf_bridge`, RViz và teleop nếu bật) đều đặt
`use_sim_time=true`. `ground_truth_bridge` khi bật cũng dùng sim time.
Bridge giữ timestamp từ Gazebo, không ghi đè bằng wall time. Chế độ display
URDF độc lập không dùng `/clock` vì không chạy simulation.

| TF | Nguồn duy nhất |
| --- | --- |
| `odom → base_footprint` | Plugin DiffDrive → `diff_drive_tf_bridge` |
| `base_link → left/right_wheel_link` | robot_state_publisher nhận joint_states từ Gazebo |
| Các TF lắp cố định và optical | robot_state_publisher trên `/tf_static` |

DiffDrive khai báo sẵn `frame_id=odom`, `child_frame_id=base_footprint`, không
có tiền tố model. Topic Gazebo dành riêng cho TF này là
`/model/visual_slam_robot/odom_tf`; không bridge topic pose chung của model hay
PosePublisher vào `/tf`. Model hiện không có plugin PosePublisher.

`diff_drive_tf_bridge` (tên cũ `odom_tf_bridge`) là executable **parameter_bridge
của ros_gz_bridge**, thực sự chuyển Gazebo Pose_V sang ROS TFMessage, không phải
node ROS relay hay remapper tên frame. Chỉ đặt frame_id trong plugin không loại
bỏ nhu cầu chuyển giao thức. Bridge riêng giúp tắt đúng nguồn này bằng
`publish_odom_tf:=false` khi VO/EKF sở hữu odom → base_footprint.

**Ground truth tắt mặc định:** không tạo plugin OdometryPublisher và không chạy
ground_truth_bridge. Chỉ khi gọi `ground_truth:=true` mới xuất
`/ground_truth/odometry` với frame `world`, dùng để đánh giá. TF và covariance
gốc của plugin này nằm ở topic Gazebo riêng và không có route vào ROS `/tf`.

Khi triển khai RTAB-Map/VO: dùng sim time, khai báo rõ nguồn odometry ước lượng;
không remap ground truth thành odom, không dùng nó để seed/correct pose hoặc TF
đầu vào SLAM. Nếu VO phát odom → base_footprint thì phải tắt TF DiffDrive.
RTAB-Map hiện chưa được triển khai nên chưa có đầu vào SLAM nào được nối.

## Kiểm tra ảnh và khoảng cách

World có bảng ô vuông viền tím ở X=1.2 m, trước robot. Các ô là visual phẳng
cùng độ sâu; không dùng model/texture tải từ mạng. Mở hai khung ảnh trong RViz:
mép bảng phải khớp trên RGB và depth. Khi tiến gần, bảng lớn hơn và depth giảm.
Depth 32FC1 tính theo mét. Khung depth trong RViz dùng `Normalize Range=false`,
`Min Value=0.15`, `Max Value=3`: gần tối, xa sáng; ngoài 3 m hoặc `+Inf` hiển thị
trắng. Giá trị `Inf` là pixel không có khoảng cách hợp lệ, không phải vật ở một
khoảng cách hữu hạn. Không bật tự chuẩn hóa min/max trên ảnh chứa `Inf`, vì
RViz Humble có thể làm toàn ảnh gần đen. Các giới hạn này **chỉ đổi cách xem**;
topic depth vẫn giữ nguyên 32FC1 theo mét, dải đo và các pixel không hợp lệ để
SLAM xử lý đúng. Đọc pixel hoặc dùng script dưới để đo số liệu.

Test tự động được đăng ký với CTest; chạy bằng lệnh sau trong container
(sau khi build và source workspace). Không có test trong launch vận hành:

```bash
colcon test --packages-select robot_description robot_gazebo --return-code-on-test-failure
colcon test-result --verbose
```

`test/test_sim_contract.launch.py` tự khởi động Gazebo server và các node ROS,
kiểm tra rồi tắt chúng, lần lượt ở hai chế độ: mặc định và `ground_truth:=true`.
Cả hai giữ `publish_odom_tf=true`, để phát hiện TF bị trùng khi bật ground truth.
Không mở GUI/RViz, không phát cmd_vel; vẫn dùng X11 của container để render RGB-D.
Test dùng ROS_DOMAIN_ID và IGN_PARTITION riêng, chạy tuần tự trong container hiện có.
Helper C++ được biên dịch khi `colcon build` với `BUILD_TESTING=ON` (mặc định).

Mỗi chế độ kiểm tra GID thực của từng cạnh TF (đúng một writer, đúng node),
use_sim_time, clock, frame odometry, ground truth chỉ có publisher khi được bật
và không đưa `world` vào TF. Test cũng thu độc lập bốn luồng RGB/depth/CameraInfo:
ít nhất tám bộ ảnh, timestamp tăng, độ lệch RGB–depth bằng **0 ns**, CameraInfo
cùng timestamp với ảnh tương ứng, cùng `camera_color_optical_frame`, độ phân giải
và calibration K/P/R/D. Trong khoảng quan sát chung không được thiếu bộ ảnh.
Các frame chưa đủ bộ ở đầu/cuối do thời điểm discovery/kết thúc được loại khỏi
khoảng so sánh. Tiêu chí đồng bộ chính xác áp dụng cho native sensor mô phỏng;
camera thật cần đo lại trước khi chọn cách đồng bộ.

Báo cáo riêng: `data/results/tf/launch_default.json` và `launch_ground_truth.json`.
Mục `tf_publisher_gids` lưu GID; `camera_sync` lưu số bộ ảnh, độ lệch, frame,
độ phân giải và ma trận camera. Báo cáo cũ được xóa khi bắt đầu mỗi chế độ.

Phép thử sau cần chạy simulation với **`ground_truth:=true`**, robot vừa spawn
tại gốc, camera mặc định, bảng phía trước và không có teleop. Ground truth chỉ
được script kiểm tra đọc để đối chiếu chuyển động. Script kiểm tra
frame/calibration/timestamp/mép ảnh, rồi chủ
động cho robot tiến khoảng 10 cm, đo depth giảm và gửi dừng khi thoát:

```bash
python3 /ros2_ws/tools/check_rgbd_camera.py
```

Kết quả trên máy: `data/results/rgbd/camera_check.json`, `rgbd_alignment.png`,
`before.npz`, `after.npz` (đã gitignore). NPZ lưu RGB, depth theo mét và K để
kiểm tra lại. Nếu thay đổi camera_rate/resolution/góc lắp hoặc world, hiệu chỉnh
tiêu chí kiểm tra tương ứng. Script hiện kiểm tra profile mặc định 640×480, 10 Hz.

Kiểm tra thời gian và nguồn phát TF mà không điều khiển robot:

```bash
# Simulation mặc định, có mở RViz
python3 /ros2_ws/tools/check_sim_time_tf.py --expect-rviz

# Nếu đang chạy ground_truth:=true publish_odom_tf:=false rviz:=false
python3 /ros2_ws/tools/check_sim_time_tf.py --ground-truth --no-odom-tf
```

Audit đọc use_sim_time qua service, kiểm tra timestamp ảnh/TF theo clock,
frame_id, nguồn joint_states và số publisher của từng cạnh TF. Helper C++ dùng
RMW publisher GID để phân biệt writer thật (Humble rclpy không đưa MessageInfo
vào callback). Script tự biên dịch helper vào build/ khi gọi thủ công; không
helper nào chạy trong bringup. Audit cũng kiểm tra bốn luồng camera như launch test.
JSON kết quả lưu dưới `data/results/tf/`.

Tham khảo: [native RGB-D sensor Fortress](https://github.com/gazebosim/gz-sensors/blob/ign-sensors6/src/RgbdCameraSensor.cc),
[ROS–Gazebo bridge Humble](https://github.com/gazebosim/ros_gz/tree/humble/ros_gz_bridge).
