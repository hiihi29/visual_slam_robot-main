# Robot bringup

Tất cả lệnh vận hành đi qua gói này. Bringup chỉ ghép node/plugin của các gói
chuyên trách, không tự gọi test hay script di chuyển để đo đạc.

| Launch | Thành phần |
| --- | --- |
| `display.launch.py` | Chỉ URDF, robot_state_publisher, thanh kéo bánh, RViz |
| `sim.launch.py` | Gazebo/world, spawn robot, state publisher, motion + camera bridges, RViz |
| `sim.launch.py teleop:=true` | Thêm cửa sổ lái bàn phím trong cùng container |
| `sim.launch.py scene:=mapping teleop:=true` | Phòng có họa tiết và đồ vật thấp để chuẩn bị thử VO; chưa chạy SLAM |
| `rviz.launch.py` | Chỉ mở lại RViz của simulation |
| `teleop.launch.py` | Chỉ mở cửa sổ lái |

Chọn **display hoặc sim**, không mở cả hai cùng lúc. Simulation lấy góc bánh
thực từ Gazebo, chỉ có một robot_state_publisher và một nguồn joint_states.

Trong container, build/source lần đầu:

```bash
colcon build --symlink-install --packages-up-to robot_bringup
source /ros2_ws/install/setup.bash
ros2 launch robot_bringup sim.launch.py
```

RGB-D mặc định bật. `rgbd:=false` tắt sensor và camera bridge;
`gui:=false rviz:=false` tắt giao diện. Các tùy chọn camera và phép kiểm tra thủ
công được mô tả trong [robot_gazebo](../robot_gazebo/README.md).
`scene` mặc định là `camera_test`, giữ world kiểm tra camera cũ. `scene:=mapping`
chọn `indoor_mapping.sdf`; vẫn có thể truyền `world:=/đường/dẫn/world.sdf` riêng.

Simulation dùng `use_sim_time=true` cho mọi node vận hành. TF odom mặc định chỉ
từ DiffDrive qua `diff_drive_tf_bridge` và có thể tắt bằng
`publish_odom_tf:=false`. Ground truth mặc định **tắt**; `ground_truth:=true`
chỉ mở dữ liệu đánh giá, không bridge ground truth vào `/tf`.
Các launch SLAM tương lai phải dùng sim time, chọn rõ odometry ước lượng và
không dùng ground truth làm đầu vào định vị. Xem hợp đồng TF trong robot_gazebo.

`sim.launch.py` bật IMU D435i mặc định. Dùng `imu:=false` để tắt.
Các chế độ lập bản đồ chạy qua `sim_mapping.launch.py`.

## Mapping với IMU D435i và wheel odometry

```bash
ros2 launch robot_bringup sim_mapping.launch.py mode:=mapping_wheel_imu teleop:=true
```

- Gazebo phát gyro và gia tốc D435i ở 100 Hz thời gian mô phỏng trên
  `/imu/data_raw`, frame `camera_gyro_frame`. IMU dùng chung tư thế lắp với
  camera, kể cả khi đặt `camera_pitch`. Nhiễu và bias là giả lập.
- DiffDrive phát `/wheel/odometry` ở 50 Hz từ chuyển động khớp bánh. Node
  chuẩn hóa gắn covariance cho vận tốc bánh trên `/wheel/twist` và IMU
  trên `/imu/data`. Covariance bánh là giá trị khởi điểm để hiệu chỉnh.
- EKF của `robot_localization` dùng vận tốc tiến, ràng buộc vận tốc ngang
  gần 0, tốc độ quay từ bánh và gyro. TF xoay gyro từ hệ camera về hệ thân.
  EKF tích phân trong mặt phẳng, phát `/odometry/filtered` và sở hữu
  `odom → base_footprint`. Gia tốc vẫn có trên topic IMU để kiểm tra.
- RTAB-Map dùng ảnh RGB-D đồng bộ chính xác và tra TF odometry tại thời điểm
  ảnh. Nó sở hữu `map → odom`. Ground truth mặc định tắt và có thể bật
  bằng `ground_truth:=true` để đo sai số. Các thuật toán định vị độc lập
  với ground truth.
- Database mặc định là `/data/maps/wheel_imu_mapping.db`. Dùng
  `database_path:=/data/maps/ten_lan_chay.db` để tách từng lần thử.

Kiểm tra bằng các lệnh dưới đây trong container khi launch đang chạy.
Lái tiến, quay và dừng để theo dõi `linear.x`, `angular.z` và bản đồ trong RViz.

```bash
ros2 topic hz /imu/data_raw
ros2 topic echo /wheel/odometry --once
ros2 topic echo /odometry/filtered --once
ros2 run tf2_ros tf2_echo base_footprint camera_gyro_frame --ros-args -p use_sim_time:=true
ros2 run tf2_ros tf2_echo map base_footprint --ros-args -p use_sim_time:=true
```

`mode:=mapping` và `mode:=vo` tiếp tục dùng RGB-D VO làm nguồn odometry.
Trong `mapping_wheel_imu`, IMU luôn bật để cấp dữ liệu cho EKF.

## Ghi chép kiểm tra RTAB-Map trước khi tích hợp

Đã cài vào container hiện có và bổ sung Dockerfile: `rtabmap_odom`,
`rtabmap_slam`, `rtabmap_launch`, `rtabmap_viz` cùng các phụ thuộc.
Snapshot kiểm tra ngày 2026-11-27: ROS wrappers **0.23.13**, core RTAB-Map
**0.23.14**. Các số bản dựng Debian đầy đủ được lưu trong báo cáo.
Dockerfile chọn gói Humble từ APT; sau khi rebuild có thể chạy lại công cụ để
ghi nhận phiên bản và giao diện thực tế được cài.

Trong container, kiểm tra gói/node:

```bash
ros2 pkg prefix rtabmap_launch
ros2 pkg executables rtabmap_odom
ros2 pkg executables rtabmap_slam
python3 /ros2_ws/tools/inspect_rtabmap.py
```

Lệnh cuối mở **từng node riêng** trên ROS domain/namespace cách ly, không có
Gazebo hoặc dữ liệu camera; đặt `publish_tf=false`, database tạm trong `/tmp`,
đọc parameter services và graph DDS rồi dừng node. Kết quả PASS xác nhận gói,
tham số và remap, **chưa xác nhận tracking VO hoặc lập bản đồ**. Probe không
được gọi từ launch vận hành và không tạo cấu hình/launch SLAM ở bước chuẩn bị.

Kết quả trên máy: `data/results/rtabmap_environment/`:

- `environment_check.json`: trạng thái, phiên bản, số tham số và SHA256 launch đã cài.
- `package_versions.txt`: phiên bản Debian đầy đủ của các gói RTAB-Map.
- `rgbd_odometry.parameters.json`, `rtabmap.parameters.json`: tên, kiểu, giá trị
  tham số thực tế trong probe; publishers, subscribers và remap đã xác nhận.
- `launch_arguments.txt`, `installed_rtabmap.launch.py`: giao diện launch và bản
  sao launch file từ chính gói Humble đã cài.
- Hai file `.log`: log khởi động/dừng node phục vụ đối chiếu.

Hai snapshot có **392** và **510** tham số. Giá trị đã override để probe được ghi
rõ; đây không phải toàn bộ giá trị mặc định hoặc file cấu hình mapping sẵn chạy.

Giao diện node đã xác nhận, dùng để viết cấu hình ở bước tiếp theo:

| Tham số node | Kiểu | Ý nghĩa / lưu ý |
| --- | --- | --- |
| `frame_id` | string | Dự kiến chọn `base_footprint`, nối tới camera bằng TF mô hình |
| `odom_frame_id` trên VO | string | Chọn `odom` cho frame odometry |
| `odom_frame_id` trên RTAB-Map | string | Mặc định rỗng để nhận odometry qua topic; không sao chép máy móc giá trị từ VO |
| `publish_tf` | bool | VO: odom → thân robot; RTAB-Map: map → odom. Probe đặt false ở cả hai |
| `use_sim_time` | bool | true khi chạy với Gazebo |
| `approx_sync` | bool | Hai node trực tiếp mặc định true; dự kiến false cho bộ ảnh mô phỏng đồng bộ chính xác |
| `topic_queue_size`, `sync_queue_size` | integer | Đều tồn tại ở cả hai node; chưa chỉnh trong bước chuẩn bị |
| `qos`, `qos_camera_info` | integer | Có ở cả hai; riêng VO dùng `qos` cho ảnh, **không có** `qos_image` |
| `qos_image`, `qos_odom` | integer | Có ở RTAB-Map |
| `subscribe_depth`, `subscribe_rgbd` | bool | RTAB-Map nhận RGB+depth rời; VO có `subscribe_rgbd`, không có `subscribe_depth` |
| `database_path` | string | Chỉ ở RTAB-Map; dự kiến lưu database chính vào `/data/maps/` |
| `Mem/IncrementalMemory` | string | Tham số lõi của RTAB-Map, mặc định `"true"` |
| `Grid/Sensor` | string | Bản cài có tham số này, giá trị mặc định `"1"`; không khai báo `Grid/FromDepth` |
| `Reg/Force3DoF` | string | Có ở cả hai; mặc định `"false"`, chưa quyết định ép chuyển động phẳng |
| `Odom/Strategy`, `Odom/ResetCountdown` | string | Thuộc VO; không đặt nhầm vào node RTAB-Map |

Các tham số lõi dạng `Odom/*`, `Vis/*`, `Grid/*`, `Mem/*`, `Reg/*` trong snapshot
được khai báo kiểu **string**; các tham số ROS như `publish_tf` là bool thực.

Remap raw RGB-D đã xác nhận trên DDS ở namespace probe cách ly; khi tích hợp
sẽ trỏ vào các topic camera thực của dự án:

| Topic tương đối của node | Topic dự kiến của dự án | Chiều |
| --- | --- | --- |
| `rgb/image` | `/camera/color/image_raw` | Đầu vào cả VO và RTAB-Map |
| `depth/image` | `/camera/aligned_depth_to_color/image_raw` | Đầu vào cả hai |
| `rgb/camera_info` | `/camera/color/camera_info` | Đầu vào cả hai; không cần CameraInfo depth riêng trong nhánh raw RGB-D này |
| `odom` | `/vo/odom` | VO phát, RTAB-Map nhận `nav_msgs/msg/Odometry` |
| `odom_info` | `/vo/odom_info` | VO phát `rtabmap_msgs/msg/OdomInfo`; RTAB-Map chỉ nhận khi bật `subscribe_odom_info` |

RTAB-Map khai báo publisher tương đối `map` kiểu `nav_msgs/msg/OccupancyGrid`
và `cloud_map` kiểu `sensor_msgs/msg/PointCloud2`; chưa có dữ liệu bản đồ ở probe.
Một số subscriber phụ như IMU có thể được node khai báo mặc định trong namespace
probe; không có sensor, bridge hoặc nguồn dữ liệu IMU nào được bổ sung.

Phân biệt **launch argument** của `rtabmap_launch/rtabmap.launch.py` với tham số node:

| Launch argument | Tác động |
| --- | --- |
| `frame_id` | Frame thân dùng chung |
| `odom_topic` | Topic odometry; dự kiến `/vo/odom` |
| `vo_frame_id` | Chuyển thành `odom_frame_id` của VO; phải đặt rõ `odom` vì mặc định lấy từ `odom_topic` |
| `odom_frame_id` | Chuyển cho RTAB-Map; nếu đặt, launch mô tả dùng TF lấy odometry thay vì topic |
| `publish_tf_odom` / `publish_tf_map` | Chuyển thành `publish_tf` ở hai node khác nhau |
| `rgb_topic`, `depth_topic`, `camera_info_topic` | Ba đầu vào camera |
| `visual_odometry` | Bật node VO |
| `approx_sync` | Launch mặc định false, khác mặc định true khi chạy trực tiếp hai node |
| `qos_image` | Launch chuyển thành `qos` cho VO; không phải tên tham số ảnh trực tiếp của VO |

Trước khi cấp dữ liệu thật: tắt TF DiffDrive bằng `publish_odom_tf:=false` ở
simulation, chốt VO sở hữu odom → base_footprint và giữ ground truth ngoài đầu
vào SLAM. Đây là phần tích hợp tiếp theo, chưa được bật trong bước chuẩn bị này.

## Đo trước khi chuyển sang robot thật

Chế độ `mapping_wheel_imu` mặc định dùng camera 15 FPS và IMU D435i 100 Hz
theo thời gian mô phỏng. Trong container, dùng công cụ ghi phiên lái tay để
đánh giá trên một lượt có cả đi thẳng, quay tại chỗ và quay về điểm xuất phát.

```bash
python3 /ros2_ws/tools/run_manual_trajectory.py /data/results/d435i_ekf_run01 \
  --mode mapping_wheel_imu --camera-rate 15
```

Khi chạy xong, dừng robot, chờ khoảng hai giây rồi tạo file
`/data/results/d435i_ekf_run01/STOP` từ terminal thứ hai. Công cụ ghi rosbag,
lưu cấu hình EKF đã chạy và xuất `trajectory_metrics.json`,
`trajectory_samples.csv`, `trajectory_accuracy.png`. So sánh wheel odometry,
EKF và quỹ đạo RTAB-Map với ground truth trên cùng timestamp, căn một lần ở
pose đầu. Báo cáo có RMSE vị trí, sai số cuối, sai số chuyển động tương đối sau
một giây, tỷ lệ mẫu ghép được và tần số camera/IMU ghi nhận. Để đối chiếu
mapping bằng VO, chạy lại với `--mode mapping --camera-rate 15` và thư mục mới.

Thử mỗi tuyến nhiều lần trước khi chọn covariance. Giữ lại cả kết quả đi
thẳng lẫn quay tại chỗ. Khi chuyển sang phần cứng, dùng timestamp, extrinsic
và covariance đo được từ D435i và encoder thật. Có thể truyền YAML riêng bằng
`ekf_config:=/duong/dan/wheel_imu_ekf.yaml` hoặc `--ekf-config` khi ghi một phiên
mô phỏng. Node gán covariance trong mô phỏng dùng các thông số giả lập.

### So sánh VO và EKF trên cùng chuỗi lệnh

Trong container đã build và source workspace, chạy lần lượt hai chế độ ở
15 FPS. Dùng tên mới cho mỗi lượt. Chế độ tự lái chỉ dùng Gazebo với ROS domain
và Gazebo partition riêng, chạy hình vuông ở giữa phòng và tự kết thúc.

```bash
python3 /ros2_ws/tools/run_manual_trajectory.py /data/results/compare_vo01 \
  --mode mapping --camera-rate 15 --scripted
python3 /ros2_ws/tools/run_manual_trajectory.py /data/results/compare_ekf01 \
  --mode mapping_wheel_imu --camera-rate 15 --scripted
```

Mỗi lượt ghi sai số quỹ đạo theo ground truth. Lượt VO đo VO và RTAB-Map.
Lượt EKF đo wheel odometry, EKF và RTAB-Map. `map_metrics.json` và
`occupancy.pgm` mô tả lưới đã lưu, gồm kích thước, phân giải, ô trống, ô vật
cản và ô chưa biết. Tỷ lệ ô đã biết tính theo hình chữ nhật của từng bản đồ.
Để đánh giá độ chính xác hình học, cần đăng ký hai bản đồ vào cùng hệ tọa độ
và đối chiếu với mặt bằng tham chiếu.

### Mapping với VO + wheel odometry + IMU D435i

```bash
ros2 launch robot_bringup sim_mapping.launch.py mode:=mapping_vo_wheel_imu teleop:=true
```

- RGB-D VO phát `/vo/odom` và `/vo/odom_info`. Node đầu vào chỉ chuyển các
  mẫu vận tốc hợp lệ sang `/vo/twist`, giữ timestamp của ảnh. Bộ lọc kết hợp
  vận tốc tiến và tốc độ quay VO với wheel odometry và gyro. Khi VO mất tracking,
  EKF tiếp tục nhận wheel odometry và IMU.
- EKF phát `/odometry/filtered` và là nguồn duy nhất cho `odom → base_footprint`.
  RTAB-Map đọc odometry từ TF tại timestamp ảnh, phát `map → odom` và
  `/rtabmap/map`. Database mặc định là `/data/maps/vo_wheel_imu_mapping.db`.
- Cấu hình mặc định dùng camera 15 FPS, IMU 100 Hz. Covariance và cửa sổ
  xử lý mẫu VO đến trễ là giá trị khởi điểm cho mô phỏng.

Đo trên cùng chuỗi lệnh với hai cấu hình trước:

```bash
python3 /ros2_ws/tools/run_manual_trajectory.py /data/results/compare_all01 \
  --mode mapping_vo_wheel_imu --camera-rate 15 --scripted
```

Bag ghi VO thô, trạng thái tracking, `/vo/twist` đã lọc và odometry EKF.
Báo cáo ghi số lượng và tần số mẫu visual twist đưa tới EKF. EKF còn có thể
loại mẫu vượt ngưỡng sai lệch. Xem sai số của quỹ đạo hợp nhất và bản đồ trước
khi quyết định giữ bộ tham số này cho robot thật.

### Thử cấu hình RTAB-Map cho phòng phẳng

`rtabmap_profile:=indoor_2d` giới hạn đăng ký bản đồ ở x, y và yaw, siết
ngưỡng loại khép vòng không nhất quán và thử tạo occupancy grid 2D bằng ray
tracing. Tách sàn bằng ngưỡng độ cao 2 cm trong mô phỏng phẳng. Chiều cao
vật cản 45 cm, khoảng cách depth 0,15–4 m và kích thước ô 5 cm là cấu hình
thử nghiệm cho phòng mẫu. Dùng database mới khi đổi profile để tạo lại
toàn bộ lưới ở cấu hình mới.

```bash
python3 /ros2_ws/tools/run_manual_trajectory.py /data/results/compare_all_2d01 \
  --mode mapping_vo_wheel_imu --camera-rate 15 --scripted --rtabmap-profile indoor_2d
```

So `map_metrics.json` với lượt baseline cùng tuyến. Phần
`indoor_mapping_reference` chấm trên vùng cố định theo các khối va chạm
SDF trong dải cao 2–45 cm. Báo cáo có độ phủ, precision, recall, IoU và diện
tích vật cản bị đánh dấu trống. Overlay PPM dùng màu đỏ cho ô vật cản bị đánh
dấu trống, cam cho vật cản ảo và xanh cho ô chưa biết. Lượt Gazebo mặc định
giả định map và world trùng tại điểm xuất phát. Dùng `--world-from-map X Y YAW`
khi chạy lại bộ chấm ngoại tuyến với biến đổi đã đo độc lập.

Chỉ chọn profile mới sau khi so sánh cả vật cản bị bỏ sót, vật cản ảo,
độ phủ và sai số quỹ đạo. Ngưỡng chiều cao phải được đo lại theo hình học
robot và sàn trước khi chuyển sang phần cứng.
