# Falcon

ROS 2 Jazzy UAV/UGV project with PX4 SITL, MAVROS, Gazebo, and PPO policies.

## Packages

- `src/uav_ppo/` — UAV PPO waypoint generation, PX4/Gazebo launch files, and MAVROS setpoint control.
- `src/ugv_ppo/` — Mecanum UGV PPO + A* navigation, robot description, and Gazebo worlds.

Every directory has a short README describing its files.

## Build

```bash
colcon build --packages-select uav_ppo ugv_ppo
source install/setup.bash
```

## Launch

```bash
# UGV simulation
ros2 launch ugv_ppo ugv_gazebo.launch.py

# UAV simulation (older configurable launch)
ros2 launch uav_ppo uav_ugv_deploy_legacy.launch.py \
  sim_dir:="$PWD/..." \
  px4_dir:="$HOME/PX4-Autopilot" \
  python_executable:="$(which python3)"
```

## Status

- The current `uav_ppo/launch/uav_ugv_deploy.launch.py` uses hardcoded paths and does not launch PPO inference, training, MAVROS, or the setpoint node.
- The live Gazebo training path is experimental and has not been verified end to end. It is not a completed flight or training workflow.
- The live dashboard and 2D zero-shot training path have been removed; training uses the Gazebo environment only.
