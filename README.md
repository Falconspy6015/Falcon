# UAV–UGV Control

ROS 2 Python package for UAV control around a moving UGV. It combines PPO waypoint inference with MAVROS setpoint streaming.

- `uav_ugv_control/`: node implementations.
- `launch/`: simulation and deployment launch files.
- `models/`: trained PPO model archives.
- `resource/`: ament package index marker.
- `test/`: package lint tests.
- `.gitignore`: excludes generated Python, ROS 2 build, and editor files.

Train and evaluate policies from the repository root with `python -m uav_ugv_control.train_ppo` and `python -m uav_ugv_control.evaluate_ppo`. Training saves model archives in `models/`.

Build with `colcon build --packages-select uav_ugv_control`; source the workspace before running the package.
