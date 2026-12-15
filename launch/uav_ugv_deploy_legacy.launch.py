import os
import sys

from ament_index_python.packages import get_package_share_directory, PackageNotFoundError
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node


def _get_package_share_or_default(package_name: str, fallback: str) -> str:
    try:
        return get_package_share_directory(package_name)
    except PackageNotFoundError:
        return fallback


def generate_launch_description():
    default_sim_dir = _get_package_share_or_default(
        'cube_sim',
        os.environ.get('CUBE_SIM_DIR', ''),
    )
    default_control_dir = _get_package_share_or_default(
        'uav_ugv_control',
        os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
    )
    default_model_path = os.path.join(
        default_control_dir, 'models', 'ppo_random_obstacles_trajectory.zip'
    )
    default_px4_dir = os.environ.get('PX4_DIR', os.path.expanduser('~/PX4-Autopilot'))

    sim_dir = LaunchConfiguration('sim_dir')
    px4_dir = LaunchConfiguration('px4_dir')
    python_executable = LaunchConfiguration('python_executable')
    model_path = LaunchConfiguration('model_path')

    world_path = PathJoinSubstitution([sim_dir, 'worlds', 'cube_world.sdf'])
    urdf_path = PathJoinSubstitution([sim_dir, 'urdf', 'cube.urdf'])

    declare_sim_dir = DeclareLaunchArgument(
        'sim_dir',
        default_value=default_sim_dir,
        description='Path to cube_sim package share directory.',
    )
    declare_px4_dir = DeclareLaunchArgument(
        'px4_dir',
        default_value=default_px4_dir,
        description='Path to PX4-Autopilot directory (or set PX4_DIR).',
    )
    declare_python_executable = DeclareLaunchArgument(
        'python_executable',
        default_value=sys.executable,
        description='Python interpreter used to run ppo_inference_node.',
    )
    declare_model_path = DeclareLaunchArgument(
        'model_path',
        default_value=default_model_path,
        description='Path to trained PPO model archive.',
    )

    # Set Gazebo resource path to include cube_sim and PX4 models
    set_gz_env = SetEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value=[sim_dir, ':', px4_dir, '/Tools/simulation/gz/models'],
    )

    # 1. Start Gazebo with cube_world
    gz_sim = ExecuteProcess(
        cmd=['gz', 'sim', '-r', world_path],
        output='screen',
    )

    # 2. Spawn the cube UGV into Gazebo
    spawn_ugv = ExecuteProcess(
        cmd=[
            'ros2', 'run', 'ros_gz_sim', 'create',
            '-world', 'cube_world',
            '-file', urdf_path,
            '-name', 'cube',
            '-x', '0', '-y', '0', '-z', '1',
        ],
        output='screen',
    )

    # 3. Start PX4 SITL instance in a separate interactive terminal window
    px4_sitl = ExecuteProcess(
        cmd=[
            'gnome-terminal', '--', 'bash', '-c',
            ['cd "', px4_dir, '" && make px4_sitl gz_x500; exec bash'],
        ],
        output='screen',
    )

    # 4. Run the PPO Inference Node
    ppo_node = Node(
        package='uav_ugv_control',
        executable='ppo_inference',
        name='ppo_inference_node',
        prefix=python_executable,
        parameters=[{'model_path': model_path}],
        output='screen',
    )

    return LaunchDescription([
        declare_sim_dir,
        declare_px4_dir,
        declare_python_executable,
        declare_model_path,
        set_gz_env,
        gz_sim,
        spawn_ugv,
        px4_sitl,
        ppo_node,
    ])
