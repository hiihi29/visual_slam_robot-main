# RGB-D VO và RTAB-Map

Các node dùng từ gói RTAB-Map Humble đã cài: ROS wrappers 0.23.13, core 0.23.14.
Package này chỉ chứa cấu hình/launch/RViz; không tự viết thuật toán odometry.

## Khởi chạy qua bringup

Sau khi build/source workspace, trong container duy nhất `visual_slam_dev`:

```bash
# Nghiệm thu VO: Gazebo + RGB-D + VO + RViz; ground truth mặc định bật.
ros2 launch robot_bringup sim_mapping.launch.py mode:=vo teleop:=true

# Mapping: thêm RTAB-Map; ground truth mặc định tắt.
ros2 launch robot_bringup sim_mapping.launch.py mode:=mapping teleop:=true
```

Chỉ chạy một phiên mô phỏng. `gui:=false rviz:=false` dùng cho kiểm tra không
mở cửa sổ. Launch vận hành không tự lái hoặc chạy script kiểm tra. Ctrl+C dừng
phiên; RTAB-Map lưu database khi thoát bình thường. Mặc định database là
`/data/maps/first_mapping.db`; đổi `database_path:=/data/maps/ten_lan_chay.db`
để bắt đầu một lần thử riêng. Không tự xóa database đã tồn tại.

`mode:=vo` không tạo node RTAB-Map hoặc frame map; RViz chọn Fixed Frame `odom`.
`mode:=mapping` chọn Fixed Frame `map`. Hai file RViz có ảnh màu, depth theo mét
và VO; file mapping thêm Map và Path. Không có display wheel odometry.

Đã kiểm tra RViz hiển thị được map, robot và hai ảnh. Trong môi trường
Humble/Mesa hiện tại, Map có thể in lỗi shader ở thông điệp đầu dù vẫn vẽ được
([RViz #463](https://github.com/ros2/rviz/issues/463)). Khi đóng mapping RViz,
chọn Discard nếu xuất hiện hộp lưu cấu hình; launch có thể phải gửi SIGTERM nếu
RViz còn chờ hộp thoại. Lần kiểm tra cuối của chế độ VO thoát sạch bằng Ctrl+C.

Chế độ `mapping_wheel_imu` dùng odometry từ EKF thay cho VO. RTAB-Map tra
`odom → base_footprint` từ TF tại timestamp camera, giữ đồng bộ RGB-D chính xác
và tắt subscription `odom_info`. Xem [cách chạy và kiểm tra](../robot_bringup/README.md#mapping-với-imu-d435i-và-wheel-odometry).

## Dữ liệu, frame và quyền phát TF cho các chế độ VO

| Node | Cấu hình | Đầu vào / đầu ra |
| --- | --- | --- |
| `/vo/rgbd_odometry` | frame_id=`base_footprint`, odom_frame_id=`odom`, publish_tf=true | RGB, aligned depth, color CameraInfo → `/vo/odom`, `/vo/odom_info` |
| `/rtabmap/rtabmap` | frame_id=`base_footprint`, map_frame_id=`map`, odom_frame_id=`""`, publish_tf=true | Cùng bộ RGB-D + `/vo/odom` + `/vo/odom_info` → `/rtabmap/map`, `/rtabmap/cloud_map`, `/rtabmap/mapPath` |
| `robot_state_publisher` | use_sim_time=true | URDF + joint_states → các cạnh khớp và lắp cố định |

Ba đầu vào camera là `/camera/color/image_raw`,
`/camera/aligned_depth_to_color/image_raw`, `/camera/color/camera_info`.
`odom → /vo/odom` là **remap topic**. Quyền phát TF được đặt riêng bằng
`publish_tf`. Header odometry dùng `odom` / `base_footprint`.

| Cạnh TF | Nguồn duy nhất |
| --- | --- |
| `map → odom` | RTAB-Map, chỉ trong mode mapping |
| `odom → base_footprint` | rgbd_odometry |
| `base_footprint → base_link → camera → optical` và khớp bánh | robot_state_publisher |

Bringup bắt buộc tắt bridge TF DiffDrive bằng `publish_odom_tf=false`, đồng thời
bật RGB-D. Nhánh `sim.launch.py` cũ không có VO vẫn dùng TF DiffDrive như trước.
VO và RTAB-Map dùng exact sync, reliable QoS và `use_sim_time=true`.

Wheel odometry và ground truth không có trong subscriptions hoặc TF guess của
hai thuật toán. Ground truth chỉ được bật để ghi/đánh giá; không có `world`
trong TF. IMU của D435i chỉ được đưa vào bộ lọc EKF trong chế độ `mapping_wheel_imu`.

Khi VO mất tracking, `publish_null_when_lost=true` cho phép tiếp tục phát thông
điệp odometry không hợp lệ. Không dùng riêng Hz/topic presence để kết luận VO
còn tốt. `map → odom` có thể vẫn được phát lại với hiệu chỉnh cũ; cần kiểm tra
`OdomInfo.lost`, pose/covariance và tuổi của odom → thân robot.

## Nghiệm thu TF và đồng bộ

Kiểm tra nhanh khi sim đang chạy:

```bash
ros2 run tf2_ros tf2_echo base_footprint camera_color_optical_frame --ros-args -p use_sim_time:=true
# Nếu mode:=vo, ground truth bật mặc định:
python3 /ros2_ws/tools/check_sim_time_tf.py --mode vo --ground-truth
# Nếu mode:=mapping, ground truth tắt mặc định:
python3 /ros2_ws/tools/check_sim_time_tf.py --mode mapping --expect-rviz
```

`tf2_echo` kiểm tra nhanh cây frame. Audit truy vấn camera → thân tại timestamp
của ảnh và các chuỗi động odom/map → camera tại timestamp ảnh VO đã xử lý. Nó
kiểm tra GID thực từng cạnh, frame, use_sim_time, timestamp, remap, input độc lập
với wheel/ground truth và pose VO hợp lệ. Mapping phải nhận được OccupancyGrid.

Launch test chạy riêng qua `colcon test`, lần lượt VO + ground truth, mapping
không ground truth và mapping có ground truth. Các test đều đứng yên, database
tạm; không chạy bài chuyển động khi gọi launch vận hành.

```bash
colcon test --executor sequential --packages-select robot_description robot_gazebo robot_bringup --return-code-on-test-failure
colcon test-result --verbose
```

Báo cáo: `data/results/tf/launch_vo_ground_truth.json`, `launch_mapping.json`,
`launch_mapping_ground_truth.json`. Hai báo cáo `launch_default.json`,
`launch_ground_truth.json` vẫn kiểm tra chế độ mô phỏng cũ.

## Nghiệm thu VO bằng chuyển động

Phiên mô phỏng mới, mode VO, robot ở gốc, **không bật teleop**:

```bash
# Terminal 1
ros2 launch robot_bringup sim_mapping.launch.py mode:=vo
# Terminal 2 trong cùng container, đã source workspace
python3 /ros2_ws/tools/evaluate_vo_motion.py
```

Script chỉ chạy khi gọi rõ ràng và chủ động phát cmd_vel. Bài thử gồm đứng yên,
tiến khoảng 1 m, quay tại chỗ khoảng một góc vuông, rồi tiến/rẽ theo cung/tiến
và dừng. Lệnh theo thời gian mô phỏng, không dùng ground truth làm phản hồi
điều khiển. Hướng quay thực có thể khác góc đặt do động học/contact; VO được so
với chuyển động thực từ ground truth, không so máy móc với góc lệnh.

Đánh giá frame **base_footprint**, không lấy quỹ đạo camera lệch tâm làm chuyển
động thân. Ground truth được nội suy theo timestamp VO; chỉ căn một SE(3) ở
pose đầu, không fit tỷ lệ hoặc căn lại toàn tuyến. Dữ liệu sau warmup được dùng
để tính thống kê, dữ liệu thô vẫn giữ cả phần khởi động và pose không hợp lệ.

Tiêu chí đã đặt cho tuyến ngắn: ít nhất 98% pose hợp lệ, không mất tracking sau
warmup, RMSE vị trí ≤10 cm / cực đại ≤20 cm, RMSE yaw ≤5° / cực đại ≤10°,
quay tại chỗ sai số dịch chuyển thân ≤8 cm và góc quay ≤5°. Độ trễ P95 ≤250 ms
mô phỏng, tăng median cuối/đầu ≤100 ms, slope ≤1 ms mỗi giây mô phỏng và ước
lượng ít nhất 90% số khung camera. Đây là ngưỡng của bài nghiệm thu, không phải
cam kết độ chính xác phần cứng hoặc chỉ tiêu RTAB-Map công bố.

Kết quả tại `data/results/vo_motion/`:

- `vo_motion.png`: quỹ đạo, sai số, tracking/inlier và độ trễ.
- `summary.json`: tiêu chí và số liệu từng giai đoạn.
- `vo.csv`, `ground_truth.csv`, `odom_info.csv`, `image_stamps.csv`: dữ liệu thô.
- `commands.csv`, `phases.json`: lệnh và mốc thời gian của các đoạn thử.
- `aligned_trajectory.csv`: dữ liệu sau nội suy/căn mốc để vẽ và tính sai số.
- `tf_preflight.json`: kiểm tra TF/đầu vào trước chuyển động.
- `analysis.log`: kết quả phân tích lại CSV mới nhất; `experiment.log` giữ log
  thu dữ liệu ban đầu, bao gồm lỗi xuất JSON đã sửa sau khi kết thúc chuyển động.

CSV lưu các trường pose/tracking cần cho phép đo, không phải toàn bộ ROS message.
Bài thử này không ghi rosbag ảnh; có thể tính lại số liệu từ CSV nhưng không
chạy lại thuật toán VO trên chính luồng ảnh đã qua bằng các CSV này.

`processing_wall_ms` lấy từ OdomInfo, tính bằng giờ thực. `latency_sim_ms` là
clock mô phỏng tại callback trừ timestamp ảnh/VO; gồm xử lý, truyền và lịch
callback, không phải phép đo riêng thời gian thuật toán. Hai loại thời gian
không được đánh đồng. Bài thử đã ghi nhận một khung bị bỏ; tỷ lệ khung ước lượng
và đồ thị độ trễ giữ nguyên hiện tượng này.

Phân tích lại CSV mà không tạo node hoặc phát lệnh:

```bash
python3 /ros2_ws/tools/evaluate_vo_motion.py --analyze-only
```

Lần nghiệm thu đầu khoảng 69 s mô phỏng: PASS, 688 pose hợp lệ, không mất
tracking; RMSE vị trí 3.12 cm, cực đại 7.39 cm, RMSE yaw 0.62°. Độ trễ P95
75 ms mô phỏng; processing P95 khoảng 18 ms thực; ước lượng 99.85% số khung.
Phiên đo chuyển động dùng `gui:=false rviz:=false`; sensor vẫn render ảnh.
RViz được kiểm tra riêng khi đứng yên. Tải giao diện có thể thay đổi độ trễ.
Kết quả chỉ cho một tuyến ngắn trong phòng nhiều đặc trưng, chưa nghiệm thu
vòng khép kín, điều kiện thiếu texture hoặc độ ổn định trong thời gian dài.

## Baseline theo quãng đường và rosbag tham chiếu

Lượt CSV đầu có tuyến đặt danh định 2.593 m, quãng đường ground truth đo được
**2.595 m**, không phải một phép thử 30–60 m. RMSE 3.12 cm được tính sau đúng
một phép căn mốc đầu `A = T_gt(0) × inverse(T_vo(0))`; không dùng Umeyama,
không fit tỷ lệ hoặc fit toàn quỹ đạo. Sai số tích lũy sau đó vẫn được giữ.

`summary.json` hiện ghi quãng đường danh định, quãng đường planar/3D từ ground
truth, miền tọa độ đã đi, ma trận căn mốc, sai số cuối và RPE theo đoạn 1/5/10 m.
RPE dùng biến đổi chuyển động tương đối giữa hai đầu đoạn, chuẩn hóa sai số
translation theo quãng đường GT của đoạn đó. Giá trị là **phần trăm m/m**,
không gọi RMSE chia quãng đường là drift. Các đoạn chồng lấp với bước 1 m;
`relative_pose_error.csv` giữ từng đoạn để đối chiếu. `drift_by_distance.png`
vẽ sai số theo quãng đường GT, bổ sung cho đồ thị theo thời gian.

Công cụ sau tự mở mô phỏng và recorder trong **container hiện có**, không cần
mở một phiên Gazebo khác trước đó:

```bash
python3 /ros2_ws/tools/run_vo_reference.py --profile short
python3 /ros2_ws/tools/run_vo_reference.py --profile long
```

Chạy từng lệnh riêng, không chạy đồng thời. Profile short giữ tuyến nghiệm thu
cũ. Profile long có năm vòng quanh ô vuông cạnh 1.6 m và đoạn đi/về tâm, tổng
đặt danh định 33.6 m; đường thực được đo từ GT. Đây là nhiều vòng trong phòng
6 × 6 m, không phải hành lang dài hay 30 m không gian mới. Controller đi theo
waypoint bằng **VO**, không dùng GT, wheel odometry hoặc RTAB-Map. Nó dừng nếu
VO báo mất bám hoặc dữ liệu cũ. Không được lấy việc quỹ đạo VO quay về điểm đặt
làm bằng chứng khép vòng: chưa có RTAB-Map sửa drift trong profile này.

Profile long dùng tốc độ tối đa 0.12 m/s, 0.24 rad/s. Các ngưỡng tracking,
độ trễ và tỷ lệ khung giữ nguyên. Ngưỡng độ chính xác riêng cho baseline dài
là mean translation RPE-5m ≤5%, cùng điều kiện thực sự đi ≥30 m; không dùng
ngưỡng RMSE tuyệt đối 10 cm của tuyến ngắn để che hoặc kết luận về tuyến dài.
Đây là tiêu chí nghiệm thu nội bộ, không phải chuẩn đánh giá phổ quát.

Mỗi lượt tạo thư mục riêng có timestamp:

- `data/results/vo_short_...` hoặc `vo_long_...`: CSV, đồ thị, kết quả PASS/FAIL,
  manifest và snapshot cấu hình/mã bộ đo/phiên bản đã dùng.
- `data/bags/vo_short_...` hoặc `vo_long_...`: rosbag SQLite3 nén zstd lossless.

Bag có RGB, aligned depth, hai CameraInfo, `/clock`, `/tf`, `/tf_static`, VO,
OdomInfo, ground truth và cmd_vel. Recorder khởi động sau preflight và trước
warmup/chuyển động; bag bao phủ phần đánh giá, không chứa toàn bộ lịch sử VO
trước preflight. Lượt CSV đầu không ghi ảnh nên không thể tạo lại rosbag ảnh
của chính lượt cũ. Các bag mới có báo cáo riêng; lượt FAIL được giữ nguyên.

Kiểm tra payload nén, timestamp, đủ bộ ảnh và TF tĩnh:

```bash
python3 /ros2_ws/tools/validate_vo_bag.py /data/bags/TEN_BAG --output /data/results/TEN_LUOT/bag_validation.json
python3 /ros2_ws/tools/check_vo_bag_replay.py /data/bags/TEN_BAG --results /data/results/TEN_LUOT
```

Lệnh thứ hai kiểm tra ngắn với một VO mới trên ROS domain riêng, không mở
Gazebo. Nó chỉ phát camera + TF tĩnh và để bag player tạo clock; không phát
GT, cmd_vel, VO tham chiếu hoặc TF động cũ. Đây là kiểm tra bag dùng được,
chưa phải phép so sánh độ chính xác toàn tuyến khi replay.

Khi so tham số sau này, chạy lại **cả cấu hình baseline và cấu hình mới** trên
cùng bag, từ trạng thái VO mới giống nhau và cùng khoảng đánh giá. Không so
trực tiếp thời gian xử lý từ replay với lần live khi khác tốc độ phát/tải máy.
Ví dụ phát đúng các đầu vào, không trộn clock hoặc TF cũ vào pipeline:

```bash
ros2 launch robot_slam vo_slam.launch.py mode:=vo use_sim_time:=true
# Terminal khác, cùng ROS domain; không chạy Gazebo
ros2 bag play /data/bags/TEN_BAG --clock --topics /camera/color/image_raw /camera/aligned_depth_to_color/image_raw /camera/color/camera_info /camera/aligned_depth_to_color/camera_info /tf_static
```

Các profile này chưa nghiệm thu tường trống, camera nhìn xuống sàn, tốc độ quay
cao hoặc môi trường khác phòng nhiều họa tiết. Khi sang mapping thật, chạy lại
`check_sim_time_tf.py --mode mapping --expect-rviz` sau khi đã nhận Map và TF
map → odom; ba launch test VO/mapping đang kiểm tra điều đó tự động.

Kết quả bổ sung ngày 2026-11-27 (giữ cả PASS và FAIL):

| Lượt | Quãng đường GT | RMSE vị trí | Kết quả |
| --- | --- | --- | --- |
| `vo_motion` CSV đầu | 2.595 m | 3.12 cm | PASS short; không có rosbag ảnh |
| `vo_short_20261127T112133Z` | 2.595 m | 4.25 cm | FAIL short: dịch chuyển thân khi quay khoảng 10 cm, vượt ngưỡng 8 cm |
| `vo_long_20261127T112404Z` | 32.879 m | 42.19 cm | PASS theo tiêu chí long đã nêu, không có nghĩa đạt RMSE ≤10 cm |

Lượt dài: 470.82 s mô phỏng, 0 lần mất tracking, sai số cuối 59.88 cm
(1.82% quãng đường tại pose cuối). Mean translation RPE-5m 2.50%, P95 4.33%.
Độ trễ P95 104 ms mô phỏng; tỷ lệ khung ước lượng 99.98%. Sai số tích lũy rõ,
không được suy rộng mức RMSE 3 cm của lượt đầu sang vài chục mét.

Bag dài trong `data/bags/vo_long_20261127T112404Z/`, khoảng 546 MiB, có 4,774
bộ RGB/depth/hai CameraInfo đồng bộ trong khoảng quan sát chung. Toàn bộ message
đã được đọc/giải nén, kiểm tra timestamp, TF tĩnh và hash file. Kiểm tra replay
ngắn với VO mới PASS, chỉ phát camera + TF tĩnh; không phát VO, GT hoặc TF động
tham chiếu. Chưa đánh giá lại accuracy toàn tuyến bằng replay.

`data/results/vo_benchmark_index.json` là mục lục các lượt và bag. Mỗi thư mục
có `summary_live.json` từ log thu và `summary.json` phân tích mới nhất;
`analysis_source.py` cùng SHA256 ghi đúng mã phân tích đã dùng. Test
`robot_slam/test/test_vo_metrics.py` dùng sai số tỷ lệ biết trước 2%, kèm một
frame xoay/tịnh tiến khác, để xác nhận căn mốc đầu không xóa drift và RPE tính
đúng đơn vị. Tất cả lượt đo vẫn dùng VO sáu bậc tự do mặc định; chưa tinh chỉnh
tham số để làm các lượt FAIL thành PASS.
