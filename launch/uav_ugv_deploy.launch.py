import os
from launch import LaunchDescription
from launch.actions import ExecuteProcess, SetEnvironmentVariable
from launch_ros.actions import Node

def generate_launch_description():
    sim_dir = os.path.expanduser('~/ros2_ws/src/cube_sim')
    urdf_path = os.path.join(sim_dir, 'urdf', 'cube.urdf')
    px4_dir = os.path.expanduser('~/PX4-Autopilot')

    # Set Gazebo resource path to include your cube_sim so it finds meshes/URDFs
    set_gz_env = SetEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value=f"{sim_dir}:{px4_dir}/Tools/simulation/gz/models"
    )

    # 1. Start PX4 SITL instance (opens in an interactive terminal so you have pxh> access)
    px4_sitl = ExecuteProcess(
        cmd=[
            'gnome-terminal', '--', 'bash', '-c',
            f'cd {px4_dir} && make px4_sitl gz_x500; exec bash'
        ],
        output='screen'
    )

    # 2. Spawn the cube UGV into the default PX4 Gazebo world
    spawn_ugv = ExecuteProcess(
        cmd=[
            'ros2', 'run', 'ros_gz_sim', 'create',
            '-world', 'default',
            '-file', urdf_path,
            '-name', 'cube',
            '-x', '0', '-y', '2', '-z', '0.5'  # Offset slightly so it doesn't spawn inside the drone
        ],
        output='screen'
    )

    # 3. Run the PPO Inference Node using your virtual environment Python executable
    ppo_node = Node(
        package='uav_ugv_control',
        executable='ppo_inference',
        name='ppo_inference_node',
        prefix='/home/aarush/rl_env/bin/python',
        output='screen'
    )
    
    Node(
    package='ros_gz_bridge',
    executable='parameter_bridge',
    arguments=['/world/default/model/cube/pose@geometry_msgs/msg/PoseStamped[ignition.msgs.Pose'],
    output='screen'
)

    return LaunchDescription([
        set_gz_env,
        px4_sitl,
        spawn_ugv,
        ppo_node
    ])
