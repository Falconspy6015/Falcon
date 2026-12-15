# UAV–UGV Control

ROS 2 Jazzy package for PPO-based UAV waypoint generation and MAVROS setpoint control around a UGV.

## Current status

The deployment launch has been smoke-tested on Ubuntu 24.04 / ROS 2 Jazzy with the `dhav` Conda environment and PX4 SITL:

- `uav_ugv_deploy.launch.py` starts PX4 SITL/Gazebo, spawns the local cube URDF, obstacles and starts PPO inference.
- PX4/Gazebo startup succeeds, the cube and obstacle entities are   created, and the PPO archive loads.
- PPO publishes `/waypoints` at about 10 Hz.
- QGroundControl and MAVROS can be run separately from the deployment launch.
- A best-effort QoS fix for the PPO velocity subscription is in source. Rebuild and restart before treating it as verified; the previous installed node logged an incompatible reliability warning.
- Gazebo pose bridging (`gazebo_uav_pose.py`) subscribes to `/world/default/pose/info` via `gz.transport13` and publishes `f450_0` pose on `/gazebo/uav/pose` (`geometry_msgs/PoseStamped`, frame `map`).
- Point-cloud obstacle detection (`obstacle_detector_publisher.py`) consumes `/f450/rgbd/points` and `/gazebo/uav/pose`, transforms points from camera frame to `base_link` and `map`, filters ground points (`z > 0.15`), voxel-downsamples (`0.05 m`), clusters with `DBSCAN` (`eps=0.25`, `min_samples=10`), fits a sphere via least squares, and publishes `/nearest_obstacle_point_map` and `/nearest_obstacle_radius`.
- Continued PPO training (`gazebo_train.py` + `gazebo_training_env.py`) uses `GazeboTrainingEnv` and `GazeboMetricsCallback` with `Stable-Baselines3` (`PPO.load` on `ppo_random_obstacles_trajectory.zip`, saving `ppo_gazebo_trained` and logging TensorBoard metrics)[cite: 3, 4].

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

The launch spawns the UGV and obstacles, and UGV velocity is driven via ros2 run ros_gz_bridge parameter_bridge /model/cube/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist &, but it still does not bridge the UGV pose to /model/cube/pose (or /model/ros/cube/pose), which PPO subscribes to. Determine the Gazebo pose topic and message type for the spawned entity, then add a bridge or adapter that publishes the expected ROS message continuously. Confirm the pose changes when the simulated object moves under /model/cube/cmd_vel.

While gazebo_uav_pose.py bridges f450_0 from /world/default/pose/info to /gazebo/uav/pose
, GazeboROSNode in gazebo_training_env.py still subscribes to /model/ros/cube/pose for UGV position and /mavros/local_position/velocity_local (BEST_EFFORT) for UAV velocity
. Confirm UGV pose bridging and topic alignment across nodes

### 2. Bring up MAVROS and the setpoint controller coherently

The current launch starts PX4, cube spawning, and PPO only. It does not start MAVROS or `setpoints_node`. Add an explicit bringup path for MAVROS and the controller, with clear launch arguments and a safe default that does not arm unexpectedly. Add the missing runtime dependencies to `package.xml`, including `mavros_msgs` and the message/launch packages used by the nodes.

### 3. UGV model and trajectory control
The launch spawns the UGV (using sim_assets/urdf/cube.urdf) and obstacles, and velocity commands can already be sent via /model/cube/cmd_vel through ros_gz_bridge. Continue developing the UGV model/controller and repeatable motion profiles/trajectories so both training (gazebo_train.py / gazebo_training_env.py) and policy evaluation have reliable, repeatable target motion.

### 4. Feed real obstacle observations to inference
obstacle_detector_publisher.py publishes /nearest_obstacle_point_map (PointStamped in map) and /nearest_obstacle_radius (Float32) from /f450/rgbd/points
, and gazebo_training_env.py filters and averages those readings in get_state() (1.5 s freshness window, 2.0 m position jump threshold, 0.5 m radius jump threshold) to construct the 9-element observation (relative_pos / 10.0, uav_vel / max_speed, obstacle_vector / 10.0)
. Ensure ppo_inference_node.py uses these same live obstacle topics, coordinate frames, staleness/filtering rules, and observation scaling rather than a fixed far-away obstacle sentinel, and validate the trained policy across repeatable trajectories before using it for control.

### 5. Add control safety and state checks

Before enabling OFFBOARD mode or arming, guard against empty or stale waypoints, missing UAV/UGV/obstacle state or pose feedback, and MAVROS service failures. Make arming opt-in, implement clear abort/hold behavior, and verify coordinate-frame consistency across MAVROS, Gazebo, the obstacle detector, PPO, and the setpoint node. In gazebo_training_env.py, avoidance (avoidance_distance = 2.7 m, min_separation = 1.55 m) and post-avoidance recovery (post_avoidance_steps = 3 / in_recovery, action_alpha = 0.25, alpha_pos = 0.35, and rear-clearance path guarding using last_valid_obstacle_abs) are being tuned against turn momentum and step timing intervals (self.dt = 0.1, while actual step/policy intervals can run slower in Gazebo)
. Continue validating rear-arc clearance and loop timing before enabling autonomous flight.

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
- `gazebo_uav_pose.py`: subscribes to Gazebo /world/default/pose/info via gz.transport13 and publishes /gazebo/uav/pose (PoseStamped in map) for f450_0.
- `obstacle_detector_publisher.py`: clusters /f450/rgbd/points with DBSCAN, fits a sphere in map coordinates, and publishes /nearest_obstacle_point_map and /nearest_obstacle_radius
- `gazebo_training_env.py`: GazeboROSNode and GazeboTrainingEnv Gymnasium environment with takeoff stabilization (takeoff_once), outlier-filtered obstacle buffering (get_state), avoidance/post-avoidance waypoint shaping, and reward calculation.
- `gazebo_train.py`: runs continued PPO training on GazeboTrainingEnv with GazeboMetricsCallback, forward-pass timing, and model saving.
- `launch/uav_ugv_deploy.launch.py`: current PX4/Gazebo/cube/PPO smoke launch.
- `launch/uav_ugv_deploy_legacy.launch.py`: older custom-world launch path.
- `uav_ugv_control/sim_assets/urdf/cube.urdf`: temporary cube stand-in.
