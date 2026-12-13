# ROS 2 Control Nodes

This directory contains the Python nodes for PPO waypoint generation and MAVROS control.

- `ppo_inference_node.py`: predicts UAV waypoints and publishes `/waypoints`.
- `ppo_inference_node_legacy.py`: alternate PPO inference implementation.
- `setpoints_node.py`: streams waypoints and requests OFFBOARD mode and arming.
- `__init__.py`: marks the Python package.
