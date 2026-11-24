# carla-ros-bridge

ROS 2 (Humble) bridge between CARLA 0.9.16 and ROS, trimmed down for the
CARLA SNU Taxi project.

Derived from [carla-simulator/ros-bridge](https://github.com/carla-simulator/ros-bridge)
@ `e9063d9` (0.9.13, MIT). See `LICENSE`; `CHANGELOG.md` is the upstream history.

## Packages

| Package | Purpose |
| --- | --- |
| `carla_ros_bridge` | the bridge node (`ros2 run carla_ros_bridge bridge`) |
| `carla_spawn_objects` | spawns the ego vehicle and its (pseudo) sensors from a JSON file |
| `carla_common` | CARLA <-> ROS transform helpers |
| `ros_compatibility` | ROS 1/2 compatibility layer, NumPy 2 shim |

Message definitions live in the companion `ros-carla-msgs` repository (`carla_msgs`).

## Changes vs upstream

- Removed packages: `carla_ackermann_control`, `carla_ackermann_msgs`, `carla_ad_agent`,
  `carla_ad_demo`, `carla_manual_control`, `carla_ros_scenario_runner(_types)`,
  `carla_twist_to_control`, `carla_walker_agent`, `carla_waypoint_publisher`,
  `carla_waypoint_types`, `pcl_recorder`, `rqt_carla_control`, `rviz_carla_plugin`,
  plus docs, docker, packaging and CI files. `carla_msgs` is no longer a submodule.
- CARLA 0.9.16: `CARLA_VERSION` bumped, the strict Python-module version check is
  replaced by logging client/server versions, and an already-loaded town is not
  reloaded.
- `sensor.pseudo.markers` draws a reduced environment label set (no roads, road lines,
  sidewalks, bridges, rail tracks or traffic lights; adds `Other`, `Static`, `Dynamic`).
- `sensor.pseudo.wheel_odom`: per-wheel encoder rates and steer angles synthesized
  from ground-truth vehicle motion (ideal rolling, no slip), published as
  `carla_msgs/CarlaWheelOdometry`.
- `sensor.pseudo.speedometer` publishes a stamped `carla_msgs/CarlaSpeedometer`
  instead of `std_msgs/Float32`.
- Rear-wheel steering: `CarlaEgoVehicleControl.rear_steer` is forwarded to CARLA.
- Synchronous mode:
  - `synchronous_mode_max_real_time_factor` (default 1.0, 0 = unlimited) caps
    simulated time over wall time;
  - `world.tick()` is retried on transient server timeouts instead of ending the
    tick thread.
- Shutdown restores the world's original `synchronous_mode` / `fixed_delta_seconds`,
  and `destroy()` is safe when initialization did not complete.
- IMU orientation is yaw-only, taken from the compass.
- Sensor TFs are published relative to the parent actor in both sync and async mode.
- LiDAR clouds are packed straight from the raw buffer with NumPy (`point_cloud.py`).
- NumPy 2 shim (`ros_compatibility.numpy_compat`) for `transforms3d` and other code
  that still expects removed NumPy 1.x aliases.
- The `/carla/weather_control` subscriber is removed (weather stays as the map sets it).

## Use in the SNU Taxi stack

`snu_taxi_bringup` launches `carla_ros_bridge/bridge` in synchronous mode
(`use_sim_time`, `register_all_sensors`, `synchronous_mode_max_real_time_factor`) and
`carla_spawn_objects` with the ego definition from `snu_taxi_bringup/config`. The ego
carries GNSS, IMU, `tf`, `odom`, `wheel_odom` and `control` pseudo sensors; the
`objects` / `markers` pseudo sensors provide `/carla/objects`, which the stack uses as
ground-truth perception. LiDARs and cameras are not spawned by default
(`spawn_lidar:=true` re-enables the LiDARs, published per sensor as `PointCloud2`).

Build:

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select \
  carla_msgs carla_common ros_compatibility carla_ros_bridge carla_spawn_objects
```

The CARLA 0.9.16 Python API (`carla` module) must be importable at runtime.
