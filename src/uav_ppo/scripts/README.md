# Scripts

ROS 2 nodes and PPO environments for the UAV package.

## Nodes

- `ppo_inference_node.py` — loads a PPO model and publishes predicted waypoints on `/waypoints`.
- `ppo_inference_node_legacy.py` — older inference variant using different Gazebo/MAVROS topics.
- `setpoints_node.py` — streams `/waypoints` to MAVROS and requests OFFBOARD mode and arming.
- `paths.py` — resolves the package share directory and model archive paths.

## Environments and training

- `uav_ugv_env.py` — local Gymnasium simulation of UAV/UGV obstacle avoidance.
- `train_ppo.py` — trains PPO on `uav_ugv_env.py` and saves archives to `models/`.
- `evaluate_ppo.py` — runs a saved policy and plots trajectories.
- `gazebo_training_env.py` — Gymnasium environment wired to live ROS/Gazebo topics.
- `gazebo_train.py` — PPO training loop for the live Gazebo environment. Not registered as a console script.

## Other

- `sim_assets/urdf/cube.urdf` — simple cube stand-in for the UGV.
- `__init__.py` — marks the Python package.

## Companion root scripts

These live in the repository root and are not installed as package entry points:

- `gazebo_uav_pose.py` — publishes `/gazebo/uav/pose` from Gazebo `/world/default/pose/info`.
- `obstacle_detector_publisher.py` — publishes `/nearest_obstacle_point_map` and `/nearest_obstacle_radius` from `/f450/rgbd/points`.
