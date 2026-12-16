# Falcon

ROS 2 Jazzy UAV/UGV project with PX4 SITL, MAVROS, Gazebo, and PPO policies.

## Layout

- `src/uav_ppo/` — UAV PPO waypoint generation, PX4/Gazebo launch files, MAVROS setpoint control, Gazebo pose bridging, and obstacle detection.
- `src/ugv_ppo/` — Mecanum UGV PPO + A* navigation, robot description, and Gazebo worlds.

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

# UAV pose bridge and obstacle detector
ros2 run uav_ppo gazebo_uav_pose
ros2 run uav_ppo obstacle_detector_publisher

# MAVROS SITL
ros2 launch mavros px4.launch fcu_url:=udp://:14540@127.0.0.1:14580
```

MAVROS needs the GeographicLib geoid dataset installed.

## Status

- `uav_ppo/launch/uav_ugv_deploy.launch.py` uses hardcoded paths and does not launch PPO inference, training, MAVROS, or the setpoint node.
- The live Gazebo training path is experimental and has not been verified end to end.
- The dashboard and 2D zero-shot training path have been removed; training uses the Gazebo environment only.
- The pose bridge and obstacle detector require Gazebo Transport Python bindings and `scikit-learn`.
