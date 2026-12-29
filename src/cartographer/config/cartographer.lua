include "map_builder.lua"
include "trajectory_builder.lua"

options = {
  map_builder = MAP_BUILDER,
  trajectory_builder = TRAJECTORY_BUILDER,

  -- TF: map -> odom comes from here, odom -> base_footprint from bringup's drive node.
  map_frame = "map",
  -- The frame the tested settings used. With use_imu_data off it only moves the tracked point a few cm.
  tracking_frame = "imu_link",
  published_frame = "odom",
  odom_frame = "odom",
  provide_odom_frame = false,
  publish_frame_projected_to_2d = true,

  use_odometry = true,
  use_nav_sat = false,
  use_landmarks = false,
  num_laser_scans = 1,
  num_multi_echo_laser_scans = 0,
  num_subdivisions_per_laser_scan = 1,
  num_point_clouds = 0,

  lookup_transform_timeout_sec = 0.2,
  submap_publish_period_sec = 0.5,
  pose_publish_period_sec = 0.02,
  trajectory_publish_period_sec = 0.1,

  rangefinder_sampling_ratio = 1.,
  odometry_sampling_ratio = 1.,
  fixed_frame_pose_sampling_ratio = 1.,
  imu_sampling_ratio = 1.,
  landmarks_sampling_ratio = 1.,
}

MAP_BUILDER.use_trajectory_builder_2d = true

-- 3.5 m keeps the CPU load low on the Pi. Raise it for rooms larger than that.
TRAJECTORY_BUILDER_2D.min_range = 0.12
TRAJECTORY_BUILDER_2D.max_range = 3.5
TRAJECTORY_BUILDER_2D.missing_data_ray_length = 3.
TRAJECTORY_BUILDER_2D.use_imu_data = false

-- The wheels slip when turning, so search around the odometry's guess.
TRAJECTORY_BUILDER_2D.use_online_correlative_scan_matching = true

-- Values below: T3_S30_W10, which passed the 31-minute live test on the Pi
-- (waffle_mpx/carto_bench, 2026-12-24): RMS 19.9 mm, busiest minute 15.1 % CPU.

-- Add a scan after even a tiny turn: the wheels slip most when turning.
TRAJECTORY_BUILDER_2D.motion_filter.max_angle_radians = math.rad(0.1)

-- Narrow live search around the odometry guess; fewer points kept per scan.
TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.linear_search_window = 0.05
TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.angular_search_window = math.rad(10.)
TRAJECTORY_BUILDER_2D.adaptive_voxel_filter.min_num_points = 100

-- CPU grows with driving time because of the loop closure search. Trimming old submaps
-- keeps it flat (last 5 min vs 6-10 min: 1.02x), so sampling can stay at 0.3.
POSE_GRAPH.constraint_builder.sampling_ratio = 0.3
TRAJECTORY_BUILDER_2D.submaps.num_range_data = 120
POSE_GRAPH.overlapping_submaps_trimmer_2d = {
  fresh_submaps_count = 3,
  min_covered_area = 0.5,
  min_added_submaps_count = 5,
}

-- The arena's rooms look alike, 2.2 m apart. The default 7 m search matched one room to the
-- other and doubled the walls. Keep this below that spacing, but above the expected drift.
POSE_GRAPH.constraint_builder.fast_correlative_scan_matcher.linear_search_window = 1.

POSE_GRAPH.constraint_builder.min_score = 0.65
POSE_GRAPH.constraint_builder.global_localization_min_score = 0.7

-- Trust the scans over the wheels for rotation (the default is 1e5).
POSE_GRAPH.optimization_problem.odometry_rotation_weight = 1e4

return options
