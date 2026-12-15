# UAV–UGV Control

ROS 2 Jazzy package for PPO-based UAV waypoint generation and MAVROS setpoint control around a UGV.

## Current status

The deployment launch has been smoke-tested on Ubuntu 24.04 / ROS 2 Jazzy with the `dhav` Conda environment and PX4 SITL:

- `uav_ugv_deploy.launch.py` starts PX4 SITL/Gazebo, spawns the local cube URDF, and starts PPO inference.
- PX4/Gazebo startup succeeds, the cube entity is created, and the PPO archive loads.
- PPO publishes `/waypoints` at about 10 Hz.
- QGroundControl and MAVROS can be run separately from the deployment launch.
- A best-effort QoS fix for the PPO velocity subscription is in source. Rebuild and restart before treating it as verified; the previous installed node logged an incompatible reliability warning.

**This is not yet an end-to-end autonomous flight.** The launch does not start MAVROS, the Gazebo-to-ROS pose bridge, or `setpoints_node`. The cube is a stationary physics prop, and inference currently has no live obstacle input.

## Run the current smoke setup

Use the workspace root for the build and launch commands:

```bash
source /opt/ros/jazzy/setup.bash
conda activate dhav
cd ~/Desktop/uav_ugv_control
colcon build --packages-select uav_ugv_control
source install/setup.bash

ros2 launch uav_ugv_control uav_ugv_deploy.launch.py \
  sim_dir:="$PWD/uav_ugv_control/sim_assets" \
  px4_dir:="$HOME/PX4-Autopilot" \
  python_executable:="$CONDA_PREFIX/bin/python"
```

The launch starts PX4 in a separate terminal. To attach a Gazebo GUI to a headless server, run `gz sim -g` in another terminal. Start QGroundControl separately if you want a GCS connection.

MAVROS is also a separate process in the current setup. With PX4 SITL running, start it in another terminal:

```bash
source /opt/ros/jazzy/setup.bash
ros2 launch mavros px4.launch fcu_url:=udp://:14540@127.0.0.1:14580
```

MAVROS needs the GeographicLib geoid dataset installed. The MAVROS setpoint controller can request OFFBOARD mode and arm the simulated vehicle, so do not start it until the input topics are live and its safety behavior has been reviewed.

## Major work still needed

Collaborators: Aarush, Anshu, Sarwajit, and Vishvaa. Please claim a workstream below before changing shared launch or control behavior.

### 1. Bridge Gazebo state into ROS

The launch spawns the cube but does not bridge its pose to `/model/cube/pose`, which PPO subscribes to. Determine the Gazebo pose topic and message type for the spawned entity, then add a bridge or adapter that publishes the expected ROS message continuously. Confirm the pose changes when the simulated object moves.

### 2. Bring up MAVROS and the setpoint controller coherently

The current launch starts PX4, cube spawning, and PPO only. It does not start MAVROS or `setpoints_node`. Add an explicit bringup path for MAVROS and the controller, with clear launch arguments and a safe default that does not arm unexpectedly. Add the missing runtime dependencies to `package.xml`, including `mavros_msgs` and the message/launch packages used by the nodes.

### 3. Make the UGV move

`sim_assets/urdf/cube.urdf` is a simple 1 m, 10 kg cube without wheels, a drive plugin, or a trajectory controller. Replace or extend it with a controllable UGV (or a clearly defined moving test model) so policy evaluation has a moving reference.

### 4. Feed real obstacle observations to inference

The training environment generates obstacles, but `ppo_inference_node.py` currently uses a fixed far-away obstacle sentinel. Add a simulator obstacle input and make the deployed observation match the training observation in units, frames, and ordering. Validate the trained policy against repeatable trajectories before using it for control.

### 5. Add control safety and state checks

Before enabling OFFBOARD/arming, handle empty or stale waypoints, missing state/pose feedback, and MAVROS service failures. Make arming opt-in, add a clear abort/hold behavior, and verify that the coordinate frame used by MAVROS, Gazebo, PPO, and the setpoint node is consistent.

### 6. Finish packaging and repeatable verification

- `setup.py` installs launch files and model archives, but not `sim_assets`; make the URDF available from an installed package or document that source-tree `sim_dir` is required.
- Declare runtime dependencies in `package.xml` (including `mavros_msgs`; currently only `rclpy` and `ament_index_python` are declared).
- Add a Conda/environment lock file for the Python dependencies used by training and inference.
- Existing tests are lint checks. Add tests for observation construction, model loading, waypoint output, bridge inputs, and SITL integration.

## Code map

- `uav_ugv_control/ppo_inference_node.py`: converts UAV/UGV state to PPO observations and publishes `/waypoints`.
- `uav_ugv_control/setpoints_node.py`: streams MAVROS local-position setpoints and requests OFFBOARD/arming.
- `uav_ugv_control/uav_ugv_env.py`: Gymnasium training/evaluation environment.
- `uav_ugv_control/train_ppo.py`, `evaluate_ppo.py`: model training and evaluation.
- `launch/uav_ugv_deploy.launch.py`: current PX4/Gazebo/cube/PPO smoke launch.
- `launch/uav_ugv_deploy_legacy.launch.py`: older custom-world launch path.
- `uav_ugv_control/sim_assets/urdf/cube.urdf`: temporary cube stand-in.
