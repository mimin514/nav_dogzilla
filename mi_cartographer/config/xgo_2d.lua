-- xgo_2d.lua - Cartographer 2D config tối ưu cho Yahboom S2 + MS200 (indoor)

include "map_builder.lua"
include "trajectory_builder.lua"

------------------------------------------------------------------
-- Dùng Trajectory Builder 2D (chỉ LiDAR)
------------------------------------------------------------------
MAP_BUILDER.use_trajectory_builder_2d = true
-- Pi4/Pi5: 3 thread nền là vừa
MAP_BUILDER.num_background_threads = 3

------------------------------------------------------------------
-- OPTIONS CHÍNH
------------------------------------------------------------------
options = {
  map_builder = MAP_BUILDER,
  trajectory_builder = TRAJECTORY_BUILDER,

  ----------------------------------------------------------------
  -- FRAME CONFIG
  ----------------------------------------------------------------
  -- Thế giới (map đứng yên)
  map_frame = "map",

  -- Frame robot để Cartographer bám theo
  tracking_frame = "base_link",

  -- Frame Cartographer publish ra TF (map -> published_frame)
  published_frame = "base_link",

  -- Frame odom nội bộ do Cartographer tạo
  odom_frame = "odom",

  -- Cho phép Cartographer tự tạo tf map->odom
  provide_odom_frame = true,

  -- Không cần project 3D -> 2D
  publish_frame_projected_to_2d = false,

  ----------------------------------------------------------------
  -- INPUT (chỉ dùng LiDAR, không odom, không GPS/landmark)
  ----------------------------------------------------------------
  use_odometry  = false,
  use_nav_sat   = false,
  use_landmarks = false,

  num_laser_scans              = 1,
  num_multi_echo_laser_scans   = 0,
  num_subdivisions_per_laser_scan = 1,
  num_point_clouds             = 0,

  ----------------------------------------------------------------
  -- THỜI GIAN PUBLISH
  ----------------------------------------------------------------
  lookup_transform_timeout_sec  = 0.2,
  submap_publish_period_sec     = 0.5,
  pose_publish_period_sec       = 5e-3,
  trajectory_publish_period_sec = 0.5,

  rangefinder_sampling_ratio      = 1.0,
  odometry_sampling_ratio         = 1.0,
  fixed_frame_pose_sampling_ratio = 1.0,
  imu_sampling_ratio              = 1.0,
  landmarks_sampling_ratio        = 1.0,
}

------------------------------------------------------------------
-- THAM SỐ CHO TRAJECTORY_BUILDER_2D (MS200 indoor)
------------------------------------------------------------------
local tb = TRAJECTORY_BUILDER_2D

------------------------------------------------------------------
-- LIDAR RANGE
-- MS200: 0.03 ~ 12m -> indoor dùng 0.12 ~ 8m để giảm nhiễu xa
------------------------------------------------------------------
tb.min_range = 0.12
tb.max_range = 6.0
tb.missing_data_ray_length = 8.0

-- Không dùng IMU (IMU chưa căn chuẩn dễ làm map xoay/trôi)
tb.use_imu_data = false

-- Mỗi vòng scan (360°) xử lý riêng, phản ứng nhanh & ổn định
tb.num_accumulated_range_data = 1

------------------------------------------------------------------
-- VOXEL FILTER
------------------------------------------------------------------
tb.voxel_filter_size = 0.025

tb.adaptive_voxel_filter.max_length     = 0.5
tb.adaptive_voxel_filter.min_num_points = 200
tb.adaptive_voxel_filter.max_range      = 8.0

------------------------------------------------------------------
-- MOTION FILTER (bỏ bớt scan khi robot ít di chuyển)
-- ĐÃ SIẾT LẠI để khi xoay nhanh vẫn giữ nhiều scan hơn
------------------------------------------------------------------
tb.motion_filter.max_time_seconds    = 0.5      -- update pose thường hơn
tb.motion_filter.max_distance_meters = 0.03     -- nhạy hơn với di chuyển nhỏ
tb.motion_filter.max_angle_radians   = math.rad(0.3)  -- giữ lại nhiều scan khi quay

------------------------------------------------------------------
-- CERES SCAN MATCHER (align scan với submap)
-- MS200: 0.8° @10Hz, 450 points/scan -> đặt weight vừa phải để tránh kéo map xoay
------------------------------------------------------------------
tb.ceres_scan_matcher.occupied_space_weight = 2.0
tb.ceres_scan_matcher.translation_weight    = 8.0
tb.ceres_scan_matcher.rotation_weight       = 4.0   -- tăng nhẹ so với trước để chống xoay bậy

------------------------------------------------------------------
-- SUBMAP CONFIG
-- MS200 mật độ điểm thấp hơn LiDAR xịn -> submap nhỏ để giảm méo khi lỗi
------------------------------------------------------------------
tb.submaps.grid_options_2d.resolution = 0.05  -- 5 cm/cell
tb.submaps.num_range_data = 90               -- ~7s dữ liệu ở 10Hz (nhỏ hơn 90)

tb.submaps.range_data_inserter
  .probability_grid_range_data_inserter.insert_free_space = true

------------------------------------------------------------------
-- POSE GRAPH (LOOP CLOSURE / GLOBAL OPTIMIZATION)
------------------------------------------------------------------
POSE_GRAPH.optimization_problem.huber_scale = 1e1

-- Tối ưu sau mỗi 80 nodes (đủ mượt, không quá nặng Pi)
POSE_GRAPH.optimize_every_n_nodes = 80

-- Ngưỡng score để chấp nhận constraint (cao hơn -> ít loop closure bậy)
POSE_GRAPH.constraint_builder.min_score                     = 0.55
POSE_GRAPH.constraint_builder.global_localization_min_score = 0.60

return options
