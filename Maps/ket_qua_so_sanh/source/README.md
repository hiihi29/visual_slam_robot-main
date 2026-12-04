# Dựng và kiểm tra bản đồ RGB-D + IMU ngoại tuyến

Chạy trên bag D435i có RGB, depth, CameraInfo, `/tf_static` và
`/camera/imu/validated`. Cần image Docker `visual_slam_robot:humble` của dự án,
RTAB-Map core, `robot_localization`, OpenCV contrib, NumPy, SciPy, Pillow và
Matplotlib. Không ghi lại vào bag gốc.

```bash
source /opt/ros/humble/setup.bash
mkdir -p /workspace/results/experiment
OPENBLAS_NUM_THREADS=1 python3 /workspace/xulyanh/rgbd_imu_mapping/prepare.py \
  /workspace/scan_20261203T024114Z/scan_20261203T024114Z_0.db3 \
  /workspace/results/experiment --stride 2
OPENBLAS_NUM_THREADS=1 python3 /workspace/xulyanh/rgbd_imu_mapping/compare.py \
  /workspace/results/experiment
```

Thêm `--resume` vào lệnh cuối để tiếp tục sau gián đoạn. Các database dở dang
được chuyển vào thư mục `interrupted_*`; không ghép tiếp vào graph dở dang.
Không chạy hai orchestrator trên cùng một thư mục. Mỗi thí nghiệm dùng thư mục
mới, không trộn kết quả từ lượt thu khác.

## Cấu hình so sánh

1. VO RGB-D F2M: optical flow, 2.000 đặc trưng, local map 4.000 đặc trưng.
2. Cùng VO, hợp nhất vận tốc VO và yaw-rate gyro bằng EKF `robot_localization`.
3. Cùng EKF, thêm gia tốc thân ax/ay sau trừ specific force trung vị lúc đứng yên.
4. VO nhận dự đoán quay gyro **trước khi đăng ký ảnh**, tích phân hình thang theo
   timestamp và dùng vận tốc tịnh tiến hợp lệ gần nhất làm guess tịnh tiến.
5. Cùng VO có gyro, đổi riêng tham số loop closure để kiểm tra tác dụng tinh chỉnh.
6. Thêm Visual+ICP và tinh chỉnh cạnh lân cận bằng depth; voxel ICP 4 cm,
   khoảng cách correspondence tối đa 12 cm, tỷ lệ tương ứng tối thiểu 20%,
   giới hạn correction 25 cm và 0,2 rad. Đây là thí nghiệm thêm, không thuộc
   đối chứng chỉ thay nguồn cảm biến.
7. Áp dụng cùng bộ tham số visual loop theo không gian lên quỹ đạo EKF + gyro,
   để kiểm tra tinh chỉnh trên nguồn quỹ đạo được chọn ở lượt đầu.

Gyro ở bước VO là prior chuyển động hỗ trợ đăng ký ảnh, chưa phải VIO tối ưu
chặt hoặc IMU preintegration factor. Gia tốc ở EKF được hợp nhất trực tiếp thành
state gia tốc, không biến thành một phép đo vận tốc bằng tích phân hai lần.

Chuẩn bị căn thẳng trọng lực từ 3 giây đầu; phải vượt kiểm tra đứng yên của IMU.
EKF còn kiểm tra vận tốc/displacement VO trước khi hiệu chuẩn bias. Các phép đo
gyro giữ covariance ghi trong bag. Gia tốc có covariance tính từ đoạn đứng yên,
với sàn độ lệch chuẩn 0,15 m/s² để tránh tin quá mức vào dữ liệu chưa hiệu chuẩn.
Mô hình này giả định robot chuyển động trên mặt phẳng với độ nghiêng gần cố định.
Không tự gán chiều cao lắp camera.

Sau 5 khung mất bám, VO khởi tạo local map mới tại pose hợp lệ gần nhất. Cấu hình
có gyro cập nhật yaw của pose khởi tạo bằng gyro trong khoảng mất bám. Chuyển động
tịnh tiến trong khoảng mất bám chưa được đo lại. CSV ghi `reset`; frame khởi tạo
có covariance vận tốc lớn. Cạnh graph đi qua reset hoặc khoảng cách thời gian
trên 0,6 giây được tăng covariance để loop closure có thể sửa đoạn này. Không
ép quỹ đạo đóng tại điểm bắt đầu.

Bốn graph đối chứng dùng giao các frame VO hợp lệ, cùng quy tắc `id % 3 == 1`,
hiệu chuẩn và tham số. Covariance cạnh thông thường 0,001 m² và 0,0001 rad²;
cạnh qua reset/gap tăng lên 0,05 m² và 0,02 rad². Đây là xấp xỉ covariance graph,
không phải covariance đầy đủ suy ra từ EKF. Graph tinh chỉnh là thí nghiệm thêm:
`LoopThr=0.15`, `MinInliers=35`, `MinInliersDistribution=0.015`,
`Iterations=500`, `OptimizeMaxError=2.5`, `Optimizer/Iterations=50`, thêm kiểm
tra lân cận theo không gian với tối đa 3 path neighbors. Riêng lượt Visual+ICP
thử thêm lân cận theo thời gian với 5 path neighbors. Không hạ ngưỡng chỉ để tăng số loop.

## Kiểm tra và đầu ra

Ước lượng mặt sàn từ depth normals gần phương trọng lực, trên các khung trải khắp
bản ghi. Chỉ dùng nếu cụm cao độ chiếm trên 50% ứng viên, MAD dưới 8 mm và được
hỗ trợ ở ít nhất 20 khung mẫu. Khi đạt điều kiện, loại point cloud và depth kiểm
tra thấp hơn sàn trên 8 cm cho mọi cấu hình. Chiều cao không được gán trước.
Lưu `floor_estimate.json` và giữ nguyên bản xuất thô `ban_do_cloud.ply`. Occupancy
2D vẫn là output RTAB-Map, không áp dụng bộ lọc point cloud này.

`quality.py` giữ riêng ảnh camera ngoài tập keyframe, chia luân phiên thành tập
chọn cấu hình và tập báo cáo. Dùng pose graph nội suy (không nội suy qua gap
keyframe trên 1,5 giây), tái chiếu point cloud bằng z-buffer ở 160×120 pixel.
Phủ surfel 3×3 pixel bằng giao tia với mảnh mặt phẳng theo normal, có giới hạn
bán kính 4,5 cm + 0,001 z². Không sao chép depth nhỏ nhất sang pixel bên cạnh:
cách đó gây sai lệch lớn ở sàn nhìn xiên. RMSE chặn tại 15 cm; pixel depth thực có
đo nhưng map không dự đoán được chịu phạt 15 cm. Chỉ số có thể bị ảnh hưởng bởi
độ phân giải voxel, che khuất và vật chuyển động; không phải ground truth.

`loop_audit.json` kiểm tra từng link loop bằng độ khớp depth hai chiều và phần dư
pose tối ưu. Đánh dấu nghi vấn nếu overlap trong 10 cm dưới 25%, RMSE chặn trên
10,5 cm, phần dư tịnh tiến trên 15 cm hoặc góc trên 5°. Đây là cờ để xem lại,
không tự xóa link vì hai góc nhìn có thể chỉ chồng lấp một phần.

Lọc đa góc yêu cầu ít nhất 2 góc nhìn hỗ trợ, kiểm tra mâu thuẫn không gian trống
và trung bình voxel 2,5 cm. Chỉ thay bản đồ cuối nếu tốt hơn trên tập chọn; nếu
không, vẫn lưu point cloud lọc để kiểm tra riêng. Không bổ sung bề mặt chưa quan sát.

- `bao_cao.html`: báo cáo cục bộ, bảng so sánh và ảnh.
- `evaluation.json`: số liệu, đoạn nghi vấn, mất bám, reset, giới hạn đánh giá.
- `*/depth_quality.csv`: độ khớp từng thời điểm kiểm tra.
- `*/loop_audit.json`: các link loop và cờ nghi vấn.
- `*/rtabmap.db`: ảnh, depth và graph để tối ưu lại.
- `*/ban_do_3d.ply`: point cloud đầy đủ, đơn vị mét.
- `*/xem_3d.html`: viewer WebGL độc lập, không tải thư viện từ mạng.
- `*/ban_do.pgm`, `*/ban_do.yaml`, `*/ban_do_2d.png`: occupancy 2D xuất từ RTAB-Map.
- `ban_do_tot_nhat/`: bản đồ được chọn, metadata chỉ rõ graph nguồn.
- `source/`, log, calibration và CSV: dữ liệu để tái lập kết quả.
- `COMPLETE`: chỉ được tạo khi toàn bộ xử lý và kiểm tra kết thúc thành công.

Không dùng khoảng cách đầu–cuối để gọi là sai số vì chưa biết bản ghi có quay lại
đúng điểm đầu hay không. Ảnh giữ riêng vẫn gần ảnh ghép theo thời gian, nên kiểm
tra này đo tính nhất quán của reconstruction, không chứng minh độ chính xác tuyệt đối.
