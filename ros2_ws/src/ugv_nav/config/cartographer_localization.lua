-- Copyright 2016 The Cartographer Authors
--
-- Licensed under the Apache License, Version 2.0 (the "License");
-- you may not use this file except in compliance with the License.
-- You may obtain a copy of the License at
--
--      http://www.apache.org/licenses/LICENSE-2.0
--
-- Unless required by applicable law or agreed to in writing, software
-- distributed under the License is distributed on an "AS IS" BASIS,
-- WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
-- See the License for the specific language governing permissions and
-- limitations under the License.

include "map_builder.lua"
include "trajectory_builder.lua"

options = {
  map_builder = MAP_BUILDER,
  trajectory_builder = TRAJECTORY_BUILDER,
  map_frame = "map",
  tracking_frame = "base_footprint",
  -- odom_interface owns odom -> base_footprint from wheel odometry.
  -- Cartographer publishes only map -> odom.
  published_frame = "odom",
  odom_frame = "odom",
  provide_odom_frame = false,
  publish_frame_projected_to_2d = true,
  -- Compose the localized pose and the odom TF at the same measurement time.
  use_pose_extrapolator = false,
  publish_tracked_pose = true,
  use_odometry = true,
  use_nav_sat = false,
  use_landmarks = false,
  num_laser_scans = 1,
  num_multi_echo_laser_scans = 0,
  -- LD06 scans clockwise in ~100 ms. Keep the driver's first-ray stamp
  -- and positive time_increment. The RF2O offset does not apply here.
  num_subdivisions_per_laser_scan = 4,
  num_point_clouds = 0,
  lookup_transform_timeout_sec = 0.2,
  submap_publish_period_sec = 0.3,
  pose_publish_period_sec = 0.02,
  trajectory_publish_period_sec = 0.1,
  rangefinder_sampling_ratio = 1.,
  odometry_sampling_ratio = 1.,
  fixed_frame_pose_sampling_ratio = 1.,
  imu_sampling_ratio = 1.,
  landmarks_sampling_ratio = 1.,
}

MAP_BUILDER.use_trajectory_builder_2d = true
-- A new LD06 sweep starts before the last odometry sample of the previous
-- trajectory. Keep ordering checks within each trajectory on reinitialization.
MAP_BUILDER.collate_by_trajectory = true
-- Interleave odometry with scan subdivisions, matching once per revolution.
TRAJECTORY_BUILDER_2D.num_accumulated_range_data = options.num_subdivisions_per_laser_scan
TRAJECTORY_BUILDER_2D.use_imu_data = false
TRAJECTORY_BUILDER_2D.use_online_correlative_scan_matching = true

-- Keep yaw constraints conservative during skid-steer pivots.
POSE_GRAPH.optimization_problem.odometry_rotation_weight = 1e3
-- Share the six Jetson CPU cores with odometry and sensor processing.
POSE_GRAPH.optimization_problem.ceres_solver_options.num_threads = 2

-- Match recent scans to the frozen graph. Never rewrite the loaded state.
TRAJECTORY_BUILDER.pure_localization_trimmer = { max_submaps_to_keep = 3 }
TRAJECTORY_BUILDER_2D.motion_filter.max_time_seconds = 0.5
TRAJECTORY_BUILDER_2D.motion_filter.max_distance_meters = 0.1
POSE_GRAPH.optimize_every_n_nodes = 10

return options
