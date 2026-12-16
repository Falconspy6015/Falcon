# Falcon

ROS 2 Jazzy UAV/UGV project with PX4 SITL, MAVROS, Gazebo, and PPO policies.

## Layout

- `src/uav_ppo/` — UAV PPO waypoint generation, PX4/Gazebo launch files, and MAVROS setpoint control.
- `src/ugv_ppo/` — Mecanum UGV PPO + A* navigation, robot description, and Gazebo worlds.
- `gazebo_uav_pose.py` — bridges the `f450_0` pose from Gazebo `/world/default/pose/info` to `/gazebo/uav/pose` (`PoseStamped`, frame `map`).
- `obstacle_detector_publisher.py` — clusters `/f450/rgbd/points` with DBSCAN and publishes `/nearest_obstacle_point_map` and `/nearest_obstacle_radius`.

Every directory has a short README describing its files.

## Build

```bash
colcon build --packages-select uav_ppo ugv_ppo
source install/setup.bash
```

## Run

```bash
# UGV simulation
ros2 launch ugv_ppo ugv_gazebo.launch.py

# UAV simulation (older configurable launch)
ros2 launch uav_ppo uav_ugv_deploy_legacy.launch.py \
  sim_dir:="$PWD/..." \
  px4_dir:="$HOME/PX4-Autopilot" \
  python_executable:="$(which python3)"

# Standalone root helpers (not installed by colcon)
python3 gazebo_uav_pose.py
python3 obstacle_detector_publisher.py

# MAVROS SITL
ros2 launch mavros px4.launch fcu_url:=udp://:14540@127.0.0.1:14580
```

MAVROS needs the GeographicLib geoid dataset installed.

## Status

- `uav_ppo/launch/uav_ugv_deploy.launch.py` uses hardcoded paths and does not launch PPO inference, training, MAVROS, or the setpoint node.
- The live Gazebo training path is experimental and has not been verified end to end.
- The dashboard and 2D zero-shot training path have been removed; training uses the Gazebo environment only.
- The root helper scripts are standalone and require Gazebo Transport Python bindings and `scikit-learn`.
