# groundgrid

ROS 2 Humble / pure-Eigen port of **GroundGrid** (Steinke et al., *IEEE RA-L* 2024, [`dcmlr/groundgrid`](https://github.com/dcmlr/groundgrid), BSD-3-Clause), adapted for Livox Mid-360 + Point-LIO in `guganav`.

## Dataflow

- **Inputs**:
  - `scan_topic` (`sensor_msgs/msg/PointCloud2`, default `registered_scan`; reality uses raw `livox/lidar/pointcloud`, simulation uses raw `livox/lidar`, transformed via exact-timestamp TF2 sync)
  - `lidar_odometry` (`nav_msgs/msg/Odometry`, fallback sensor origin for `odom`-frame inputs)
- **Outputs**:
  - `terrain_map` (`sensor_msgs/msg/PointCloud2`, `odom` frame, non-ground obstacles clipped at `ceiling_clearance`)
  - `terrain_returns_current` (`sensor_msgs/msg/PointCloud2`, `odom` frame, 720-azimuth farthest returns with `intensity = 0` for costmap raytrace clearing)
  - `groundgrid/ground_cloud` (published on demand when subscribed)
  - `groundgrid/segmented_cloud` (`sensor_msgs/msg/PointCloud2` RGB8: green ground + red non-ground obstacles up to `vis_max_obstacle_height`, published on demand)
  - `groundgrid/elevation_grid` (`nav_msgs/msg/OccupancyGrid` ground confidence visualization, published on demand)
  - `groundgrid/elevation_mesh` (`visualization_msgs/msg/Marker` `TRIANGLE_LIST` 3D hillshaded elevation surface, published on demand)
  - `groundgrid/self_filter_box` (`visualization_msgs/msg/MarkerArray` translucent 3D self-filter box + wireframe + center dot in `self_filter_frame`, published on demand)

## 3D Self-Filter Box (Gimbal / Chassis Frame)

Instead of a large symmetric blind sphere around the off-center LiDAR, enable the 3D self-filter box in a shaft-centered frame (`gimbal_yaw_odom` on reality, `chassis` on simulation) and tune it live in RViz2 while subscribing to `groundgrid/self_filter_box`:

```bash
ros2 param set /groundgrid self_filter_box_center "[0.0, 0.0, 0.10]"
ros2 param set /groundgrid self_filter_box_size "[0.56, 0.56, 0.42]"
ros2 param set /groundgrid self_filter_box_enable true
```

## Key Adaptations from Upstream `dcmlr/groundgrid`

1. Replaced `grid_map` wrapper dependency with pure `Eigen::MatrixXf` `RollingGridMap` (zero extra ROS packages).
2. Removed function-local `static` matrix references and unlocked multi-thread write races in `insertCloud`.
3. Parameterized grid scale and blind radius (`12 m @ 0.15 m`, `min_distance = 0.35 m`) for ground robots instead of 120 m / 3.46 m automotive defaults.
4. Switched input type from Velodyne `PointXYZIR` (`ring`) to `pcl::PointXYZI` + short frame ring buffer (`accumulate_frames` / `obstacle_frames`) for 50 Hz Mid-360 non-repetitive scans.
5. Fixed `maxGroundHeight` initialization (`std::numeric_limits<float>::lowest()` instead of `min()`) for negative-`z` downhill terrains, and anchored spiral interpolation center to `lidar_z - lidar_height_above_ground`.

## A/B Switch in Launch

Pass `terrain_backend:=groundgrid` to `simulation_launch.py` or `reality_launch.py` (default stays `terrain_analysis`).
