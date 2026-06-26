# Multi-Sensor Robotics Data Pipeline with ROS2

This workspace contains a ROS2 data pipeline for ingesting, preprocessing, synchronizing, and monitoring simulated camera, LiDAR, and IMU streams.

## Packages

- `multi_sensor_interfaces`: custom message definitions for sensor health and pipeline status.
- `multi_sensor_pipeline`: C++ and Python ROS2 nodes, launch files, configuration, and tests.

## Nodes

- `sensor_preprocessor_node`: filters and down-samples incoming image and point cloud streams, normalizes timestamps, and republishes processed data.
- `sensor_synchronizer_node`: aligns camera, LiDAR, and IMU messages within a configurable tolerance and publishes pipeline status.
- `sensor_lifecycle_monitor_node`: monitors sensor health heartbeats and reports degraded or recovered states.
- `synthetic_sensor_publisher`: publishes simulated sensor streams for local testing.

## Build

From the workspace root:

```bash
colcon build --symlink-install
source install/setup.bash
```

On Windows with PowerShell:

```powershell
colcon build --symlink-install
.\install\setup.ps1
```

## Run

```bash
ros2 launch multi_sensor_pipeline pipeline.launch.py
```

To run with simulated data:

```bash
ros2 launch multi_sensor_pipeline pipeline.launch.py use_simulated_sensors:=true
```

## Test

```bash
colcon test --event-handlers console_direct+
colcon test-result --verbose
```

