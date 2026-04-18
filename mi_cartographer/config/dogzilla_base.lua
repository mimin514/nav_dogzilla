-- dogzilla_default.lua - Cartographer 2D config baseline cho Dogzilla + MS200 (indoor)

include "map_builder.lua"
include "trajectory_builder.lua"

------------------------------------------------------------------
-- Dùng Trajectory Builder 2D (chỉ LiDAR)
------------------------------------------------------------------
MAP_BUILDER.use_trajectory_builder_2d = true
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
  map_frame = "map",
  tracking_frame = "base_link",
  published_frame = "base_link",
  odom_frame = "odom",

  provide_odom_frame = true,
  publish_frame_projected_to_2d = false,

  ----------------------------------------------------------------
  -- INPUT
  ----------------------------------------------------------------
  use_odometry  = true,
  use_nav_sat   = false,
  use_landmarks = false,

  num_laser_scans = 1,
  num_multi_echo_laser_scans = 0,
  num_subdivisions_per_laser_scan = 1,
  num_point_clouds = 0,

  ----------------------------------------------------------------
  -- THỜI GIAN PUBLISH
  ----------------------------------------------------------------
  lookup_transform_timeout_sec = 0.2,
  submap_publish_period_sec = 0.5,
  pose_publish_period_sec = 5e-3,
  trajectory_publish_period_sec = 0.5,

  rangefinder_sampling_ratio = 1.0,
  odometry_sampling_ratio = 1.0,
  fixed_frame_pose_sampling_ratio = 1.0,
  imu_sampling_ratio = 1.0,
  landmarks_sampling_ratio = 1.0,
}

------------------------------------------------------------------
-- TRAJECTORY_BUILDER_2D
------------------------------------------------------------------
local tb = TRAJECTORY_BUILDER_2D

------------------------------------------------------------------
-- LIDAR RANGE
------------------------------------------------------------------
tb.min_range = 0.12
tb.max_range = 6.0
tb.missing_data_ray_length = 8.0

-- Giữ giống baseline Yahboom: không dùng IMU nếu chưa calibrate tốt
tb.use_imu_data = false

-- Mỗi scan xử lý riêng
tb.num_accumulated_range_data = 1

------------------------------------------------------------------
-- VOXEL FILTER
------------------------------------------------------------------
tb.voxel_filter_size = 0.025

tb.adaptive_voxel_filter.max_length = 0.5
tb.adaptive_voxel_filter.min_num_points = 200
tb.adaptive_voxel_filter.max_range = 8.0

------------------------------------------------------------------
-- MOTION FILTER
------------------------------------------------------------------
tb.motion_filter.max_time_seconds = 0.2
tb.motion_filter.max_distance_meters = 0.02
tb.motion_filter.max_angle_radians = math.rad(0.1)

------------------------------------------------------------------
-- CERES SCAN MATCHER
------------------------------------------------------------------
tb.ceres_scan_matcher.occupied_space_weight = 2.0
tb.ceres_scan_matcher.translation_weight = 10.0
tb.ceres_scan_matcher.rotation_weight = 8.0

------------------------------------------------------------------
-- SUBMAP CONFIG
------------------------------------------------------------------
tb.submaps.grid_options_2d.resolution = 0.04
tb.submaps.num_range_data = 50

tb.submaps.range_data_inserter
  .probability_grid_range_data_inserter.insert_free_space = true

------------------------------------------------------------------
-- POSE GRAPH
------------------------------------------------------------------
POSE_GRAPH.optimization_problem.huber_scale = 1e1
POSE_GRAPH.optimize_every_n_nodes = 80
POSE_GRAPH.constraint_builder.min_score = 0.55
POSE_GRAPH.constraint_builder.global_localization_min_score = 0.60

return options
