include "map_builder.lua"
include "trajectory_builder.lua"

MAP_BUILDER.use_trajectory_builder_2d = true
MAP_BUILDER.num_background_threads = 3

options = {
  map_builder = MAP_BUILDER,
  trajectory_builder = TRAJECTORY_BUILDER,

  map_frame = "map",
  tracking_frame = "base_link",
  published_frame = "base_link",
  odom_frame = "odom",

  provide_odom_frame = true,
  publish_frame_projected_to_2d = false,

  -- Keep Cartographer independent from cmd_vel-integrated odom.
  use_odometry = false,
  use_nav_sat = false,
  use_landmarks = false,

  num_laser_scans = 1,
  num_multi_echo_laser_scans = 0,
  num_subdivisions_per_laser_scan = 1,
  num_point_clouds = 0,

  lookup_transform_timeout_sec = 0.2,
  submap_publish_period_sec = 0.4,
  pose_publish_period_sec = 5e-3,
  trajectory_publish_period_sec = 0.3,

  rangefinder_sampling_ratio = 1.0,
  odometry_sampling_ratio = 1.0,
  fixed_frame_pose_sampling_ratio = 1.0,
  imu_sampling_ratio = 1.0,
  landmarks_sampling_ratio = 1.0,
}

local tb = TRAJECTORY_BUILDER_2D

tb.min_range = 0.12
tb.max_range = 3.8
tb.missing_data_ray_length = 4.8
tb.use_imu_data = false

-- Process each MS200 revolution directly to reduce lag.
tb.num_accumulated_range_data = 1
tb.use_online_correlative_scan_matching = true
tb.real_time_correlative_scan_matcher.linear_search_window = 0.06
tb.real_time_correlative_scan_matcher.angular_search_window = math.rad(8.0)
tb.real_time_correlative_scan_matcher.translation_delta_cost_weight = 0.15
tb.real_time_correlative_scan_matcher.rotation_delta_cost_weight = 0.15

tb.voxel_filter_size = 0.025
tb.adaptive_voxel_filter.max_length = 0.45
tb.adaptive_voxel_filter.min_num_points = 180
tb.adaptive_voxel_filter.max_range = 8.0

-- Keep more scans while the robot is moving or rotating.
tb.motion_filter.max_time_seconds = 0.2
tb.motion_filter.max_distance_meters = 0.015
tb.motion_filter.max_angle_radians = math.rad(0.08)

-- Use scan matching conservatively so walls are less likely to fold around the robot.
tb.ceres_scan_matcher.occupied_space_weight = 5.0
tb.ceres_scan_matcher.translation_weight = 5.0
tb.ceres_scan_matcher.rotation_weight = 10.0

tb.submaps.grid_options_2d.resolution = 0.03
tb.submaps.num_range_data = 40

tb.submaps.range_data_inserter
  .probability_grid_range_data_inserter.insert_free_space = true

POSE_GRAPH.optimization_problem.huber_scale = 1e1
POSE_GRAPH.optimize_every_n_nodes = 60
POSE_GRAPH.constraint_builder.min_score = 0.67
POSE_GRAPH.constraint_builder.global_localization_min_score = 0.72

return options

