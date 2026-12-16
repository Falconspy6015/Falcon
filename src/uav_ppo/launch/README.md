# Launch

ROS 2 launch files for the UAV/UGV Gazebo setup.

- `uav_ugv_deploy.launch.py` — current launch. Starts PX4 SITL (`gz_f450`), spawns the cube UGV and three static sphere obstacles. Uses hardcoded paths; the bridge and training node are defined but not launched.
- `uav_ugv_deploy_legacy.launch.py` — older configurable launch with `sim_dir`, `px4_dir`, `python_executable`, and `model_path` arguments.
