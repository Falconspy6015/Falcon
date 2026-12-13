import os
from launch import LaunchDescription
from launch.actions import ExecuteProcess, SetEnvironmentVariable
from launch_ros.actions import Node

def generate_launch_description():
    sim_dir = os.path.expanduser('~/ros2_ws/src/cube_sim')
    world_path = os.path.join(sim_dir, 'worlds', 'cube_world.sdf')
    urdf_path = os.path.join(sim_dir, 'urdf', 'cube.urdf')

    # Path to your local PX4-Autopilot directory (adjust if installed elsewhere, e.g. ~/PX4-Autopilot)
    px4_dir = os.path.expanduser('~/PX4-Autopilot')

    # Set Gazebo resource path to include your cube_sim and PX4 models
    set_gz_env = SetEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value=f"{sim_dir}:{px4_dir}/Tools/simulation/gz/models"
    )

    # 1. Start Gazebo with your world (PX4 SITL can spin up Gazebo, or you can launch it like this)
    gz_sim = ExecuteProcess(
        cmd=['gz', 'sim', '-r', world_path],
        output='screen'
    )

    # 2. Spawn the cube UGV into Gazebo
    spawn_ugv = ExecuteProcess(
        cmd=[
            'ros2', 'run', 'ros_gz_sim', 'create',
            '-world', 'cube_world',
            '-file', urdf_path,
            '-name', 'cube',
            '-x', '0', '-y', '0', '-z', '1'
        ],
        output='screen'
    )

    # 3. Start PX4 SITL instance with a quadcopter (e.g., x500)
    # PX4 uses make to initialize SITL with Gazebo Sim
    
    # 3. Start PX4 SITL instance in a separate interactive terminal window
    px4_sitl = ExecuteProcess(
        cmd=[
            'gnome-terminal', '--', 'bash', '-c',
            f'cd {px4_dir} && make px4_sitl gz_x500; exec bash'
        ],
        output='screen'
    )

    # 4. Run the PPO Inference Node
    ppo_node = Node(
        package='uav_ugv_control',
        executable='ppo_inference',
        name='ppo_inference_node',
        prefix='/home/aarush/rl_env/bin/python',
        output='screen'
    )

    return LaunchDescription([
        set_gz_env,
        gz_sim,
        spawn_ugv,
        px4_sitl,
        ppo_node
    ])
