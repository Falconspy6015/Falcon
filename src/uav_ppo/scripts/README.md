# ROS 2 Control Nodes

This directory contains the ROS 2 control nodes and PPO training utilities.

- `ppo_inference_node.py`: predicts UAV waypoints and publishes `/waypoints`.
- `ppo_inference_node_legacy.py`: alternate PPO inference implementation.
- `setpoints_node.py`: streams waypoints and requests OFFBOARD mode and arming.
- `uav_ugv_env.py`: Gymnasium simulation environment used for PPO training and evaluation.
- `train_ppo.py`: trains PPO policies and saves archives to the repository's `models/` directory.
- `evaluate_ppo.py`: evaluates the trajectory model and plots a sample episode.
- `__init__.py`: marks the Python package.

Run training or evaluation from the repository root with `python -m uav_ugv_control.train_ppo` or `python -m uav_ugv_control.evaluate_ppo`.
