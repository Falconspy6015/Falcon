# Scripts

Navigation, training, and evaluation code for the UGV.

- `direct_env.py` — Gymnasium environment where PPO controls `/cmd_vel` directly; reads lidar and odometry, uses A* sub-goals, and resets the robot pose in Gazebo.
- `astar_planner.py` — grid A* planner that produces sub-goals for the reactive policy.
- `train_ppo.py` — PPO training entry point with checkpointing.
- `test_ppo.py` — loads `PPO_Mecanum_best.zip` and runs evaluation episodes.
- `odom_tf_broadcaster.py` — broadcasts the `odom -> base_link` transform from `/odom`.
- `__init__.py` — marks the Python package.
