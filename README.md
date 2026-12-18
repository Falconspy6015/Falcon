# Falcon

ROS 2 Jazzy UAV/UGV project with PX4 SITL, MAVROS, Gazebo, PPO policies, and a local web mission-control dashboard.

## Repository Layout

- `dashboard.py` — Local web dashboard (`http://127.0.0.1:8080`) to launch, stop, monitor logs, filter by sequence/category, edit config, and record screen videos.
- `dashboard_config.json` — Service definitions, environment-variable defaults, and sequence/category presets for the dashboard.
- `record.sh` — Toggle script using `ffmpeg` (`x11grab`) to record the screen to `~/Videos/Screencasts/`.
- `src/uav_ppo/` — UAV PPO waypoint generation, PX4/Gazebo launch files, MAVROS setpoint control, Gazebo pose bridging, and obstacle detection.
- `src/ugv_ppo/` — Mecanum UGV PPO + A* navigation, robot description, and Gazebo worlds.

Every package/subdirectory also has its own README describing its files.

## Prerequisites & Environment Variables

External tools (not committed to git) are configured via environment variables with sensible defaults in `dashboard_config.json`:

| Variable | Default | Description |
|---|---|---|
| `ROS_DISTRO` | `jazzy` | ROS 2 distribution (`/opt/ros/$ROS_DISTRO/setup.bash`) |
| `PX4_DIR` | `~/PX4-Autopilot` | Path to PX4-Autopilot repo |
| `QGC_PATH` | `~/Downloads/QGroundControl-x86_64.AppImage` | Path to QGroundControl AppImage |
| `CONDA_SH` | `~/miniconda3/etc/profile.d/conda.sh` | Path to Conda init script |
| `CONDA_ENV` | `dhav` | Conda environment with PyTorch / RL dependencies |
| `FCU_URL` | `udp://:14540@127.0.0.1:14580` | MAVROS FCU connection URL |

MAVROS also requires the GeographicLib geoid dataset installed, and `gazebo_uav_pose` / `obstacle_detector_publisher` require Gazebo Transport Python bindings (`gz.transport13`) and `scikit-learn`.

## Build

```bash
source /opt/ros/${ROS_DISTRO:-jazzy}/setup.bash
colcon build --packages-select uav_ppo ugv_ppo
source install/setup.bash
```

## Run with the Dashboard (Recommended)

```bash
python3 dashboard.py
```

Open **http://127.0.0.1:8080** in your browser:
- **Filter Tabs**: `All`, `Inference (UAV + UGV)`, `Pure UGV (Test/Train)`, `Pure UAV (Test/Train)`, `Launch Files`, `Node Files`.
- **Run Sequence / Stop All**: Start all services in the selected sequence in order, or stop all (including detached `px4`/`gz sim`/`mavros`/`QGroundControl` processes).
- **Edit Config / Reload Config**: Edit service commands, delays, environments, and category membership from the UI.
- **Start Record / Recordings**: Toggle screen recording via `record.sh` and play back `.mp4` recordings in the browser.
