# Offline RGB-D VO + gyro EKF experiment

Processes the recorded real-camera bag without modifying its contents. Requires
the project's ROS 2 Humble image, RTAB-Map core development files, OpenCV contrib,
`robot_localization`, NumPy, SciPy, Matplotlib and Pillow.

1. `prepare.py BAG_DB3 OUTPUT`: pairs RGB and depth within 25 ms, projects depth
   into RGB with recorded intrinsics/extrinsics and OpenCV depth dilation; saves
   all paired 15 Hz frames and rotates gyro into `camera_link`.
2. Build `offline.cpp` with CMake, then `offline vo OUTPUT`: RTAB-Map F2M visual
   odometry, optical-flow correspondence, 2000 features, no gyro input, planar
   motion, auto-recovery after 5 lost frames. CSV retains validity and covariance.
3. `fuse.py OUTPUT`: runs the real ROS `robot_localization/ekf_node`, feeding VO
   body velocities and gyro yaw rate in timestamp order under stepped simulated
   time. It fuses neither acceleration, absolute orientation nor wheel odometry.
   A constant yaw gyro bias is estimated from the first 3 seconds only when VO
   speed, yaw rate and displacement and gyro stability pass stationarity checks.
   Use `--no-bias-correction` to run the uncorrected control.
   The original gyro covariance is retained; VO velocity covariance uses relative
   pose covariance divided by dt squared with explicit floors. Initializing/reset
   frames have high covariance, so they do not supply a confident zero velocity.
4. Use new, empty database paths for each variant:
   `offline map OUTPUT OUTPUT/vo.csv OUTPUT/vo_only/rtabmap.db` and
   `offline map OUTPUT OUTPUT/ekf.csv OUTPUT/ekf/rtabmap.db`.
   Both graphs use the same valid frames (stride 3), calibration, parameters and
   fixed relative-pose covariance. Visual loop registration uses feature matching.
5. Export each database with `rtabmap-export --cloud --poses --map --opt 2
   --voxel 0.03 --decimation 4 --min_range 0.22 --max_range 4 --output ban_do
   --output_dir VARIANT_DIR VARIANT_DIR/rtabmap.db`.
6. `evaluate.py OUTPUT` compares the variants and generates PNGs and standalone
   HTML viewers. It uses the sibling pre-existing `ban_do_rtabmap/xem_3d.html` as
   the viewer template, replacing its embedded point data.

The depth check compares matching image pairs separated by about one second,
using nearest-neighbor distances capped at 15 cm and overlap below that cap.
Visual loop residuals are evaluated against a shared set of accepted constraints
before graph optimization. Neither metric is ground-truth accuracy. Start/end
distance is descriptive; the recording is not assumed to finish at its start.

The frame is `camera_link`; no unrecorded camera mounting height is invented.
Planar motion is assumed, the stationary gyro bias is calibrated once, and the
EKF is a first measured trial rather than a full sensor-noise calibration. The old map has different
processing, so the new VO-only map is the controlled baseline. Pilot outputs
document unsuccessful initial settings and are not the final map.
