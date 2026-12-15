# UAV–UGV Control

ROS 2 Jazzy project for UAV waypoint generation, PX4 SITL, MAVROS setpoint control, and PPO experiments with a ground vehicle (UGV).

## Project status

The repository now contains two different pieces of work:

- An earlier PX4/Gazebo deployment path that was smoke-tested at commit `419675a` on Ubuntu 24.04 / ROS 2 Jazzy. That version started PX4 SITL, spawned the cube model, loaded PPO inference, and published `/waypoints`. This was a component smoke test, not autonomous flight.
- A newer live Gazebo training experiment added in commits `d9d96bd` and `4489340`. It adds a Gazebo Gymnasium environment and a training entry point, plus a revised launch file. **The current `master` launch and training integration have not been verified end to end.**

The current launch file differs from the earlier tested launch: it hardcodes `~/ros2_ws/src/cube_sim`, `~/PX4-Autopilot`, and `/home/aarush/rl_env/bin/python`; asks PX4 to run `gz_f450`; spawns a cube and three static sphere obstacles; and does not launch PPO inference, the training node, MAVROS, or the setpoint controller. It also constructs a Gazebo bridge node without adding it to the returned `LaunchDescription`, so that bridge does not run. The older launch arguments (`sim_dir`, `px4_dir`, `python_executable`) are no longer accepted by this version.

The live training environment is experimental. It expects ROS topics that the current launch does not provide, does not reset the simulator between episodes, and keeps running indefinitely (`terminated` and `truncated` remain false). Do not treat it as a completed training or flight workflow yet.

## Current code map

- `launch/uav_ugv_deploy.launch.py`: current PX4/Gazebo launch variant; spawns the cube and static obstacles.
- `uav_ugv_control/gazebo_training_env.py`: Gymnasium-style environment and ROS/Gazebo topic handling for live training.
- `uav_ugv_control/gazebo_train.py`: Stable-Baselines3 PPO training loop for the live environment.
- `uav_ugv_control/ppo_inference_node.py`: loads a PPO model, builds observations, and publishes `/waypoints`.
- `uav_ugv_control/setpoints_node.py`: streams MAVROS local-position setpoints and requests OFFBOARD/arming.
- `uav_ugv_control/uav_ugv_env.py`, `train_ppo.py`, `evaluate_ppo.py`: earlier Gymnasium training/evaluation path.
- `uav_ugv_control/sim_assets/urdf/cube.urdf`: simple cube stand-in; it is not a wheeled or controllable UGV.
- `launch/uav_ugv_deploy_legacy.launch.py`: older custom-world launch path.

## Major work available

Aarush, Anshu, Sarwajit, and Vishvaa: please claim a workstream in an issue or team discussion before changing shared launch/control behavior. Each item below can be tackled independently.

### 1. Restore configurable, reproducible launch arguments

Replace the hardcoded machine-specific paths with launch arguments for the PX4 checkout, simulation assets, Python executable, and model. Check that the selected PX4 target and Gazebo model exist in the documented PX4 version. Keep training opt-in so launching the simulator cannot unexpectedly start a long run. Document the actual launch command only after validating it from a clean terminal.

### 2. Finish Gazebo-to-ROS topic wiring

The training environment subscribes to:

- UGV pose: `/model/ros/cube/pose` (`geometry_msgs/PoseStamped`)
- UAV pose: `/gazebo/uav/pose` (`geometry_msgs/PoseStamped`)
- UAV velocity: `/mavros/local_position/velocity_local` (`geometry_msgs/TwistStamped`)
- Nearest obstacle point: `/nearest_obstacle_point_map` (`geometry_msgs/PointStamped`)
- Nearest obstacle radius: `/nearest_obstacle_radius` (`std_msgs/Float32`)

It publishes waypoints on `waypoints` (`geometry_msgs/PoseArray`). Confirm Gazebo's actual topic names and message types for the spawned entities, add the required bridges/adapters, and ensure the current launch actually includes them. The launch-created obstacles are static spheres; there is no obstacle detector publishing the nearest-obstacle topics yet. Align names, coordinate frames, units, and QoS across the environment, bridge, and consumers.

### 3. Make the training node installable and configurable

`gazebo_train.py` is not registered as a console script in `setup.py`, and the launch's training node is commented out of the `LaunchDescription`. The training script imports `gazebo_training_env` as a top-level module, while the project uses the `uav_ugv_control` package. Fix the package import and register a `gazebo_train` entry point. Replace hardcoded model and log paths with parameters or command-line options. Declare required ROS and Python runtime dependencies and include required assets in installation/package instructions.

### 4. Define episode reset and training behavior

`GazeboTrainingEnv.reset()` resets environment bookkeeping but does not reset or reposition Gazebo/PX4. Specify a repeatable reset protocol, handle stale/missing sensor data and simulator restarts, and define episode termination/truncation conditions. Check that observations and rewards are finite and match the intended policy inputs. Record reproducible training settings and evaluate saved checkpoints on fixed scenarios before using them for inference.

### 5. Integrate MAVROS and control safely

The current launch does not start MAVROS or `setpoints_node`. Bring them up as explicit, independently switchable launch options. The setpoint node can request OFFBOARD and arm; add clear preconditions, stale-input handling, and an opt-in arming path. Verify the reference frames and waypoint contract from PPO through MAVROS before flight-control testing.

### 6. Turn the cube into a useful UGV test model

The current cube URDF is a stationary physics prop with no wheels, drive plugin, or trajectory controller. Add a controllable UGV or define a repeatable moving-reference source, then verify its pose is bridged into ROS and followed by the UAV policy.

### 7. Add repeatable verification

Existing automated checks are primarily lint checks. Add focused checks for observation/reward calculation, topic contracts, model loading, waypoint publication, launch arguments, reset behavior, and a documented SITL smoke procedure. Rebuild the ROS package after source changes; an already installed node may still run stale code.

## Previously tested baseline

At commit `419675a`, the following command was used from the workspace root with ROS 2 Jazzy and the `dhav` Conda environment. It documents the earlier configurable launch, **not the current hardcoded launch on `master`**:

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

In that baseline, PX4/Gazebo startup, cube spawning, PPO archive loading, and `/waypoints` publication were observed. It did not demonstrate autonomous flight. MAVROS, a live Gazebo pose/obstacle bridge, and `setpoints_node` were separate or missing. To attach a GUI to a headless Gazebo server, `gz sim -g` was used in another terminal. QGroundControl was also run separately.

MAVROS SITL connection used:

```bash
source /opt/ros/jazzy/setup.bash
ros2 launch mavros px4.launch fcu_url:=udp://:14540@127.0.0.1:14580
```

MAVROS requires the GeographicLib geoid dataset. The earlier machine reported a dataset installation error, so confirm that installation before relying on global-position features.
