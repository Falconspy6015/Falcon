import json
import os
from launch import LaunchDescription
from launch.actions import ExecuteProcess, SetEnvironmentVariable
from launch_ros.actions import Node

def generate_launch_description():
    sim_dir = os.path.expanduser('~/ros2_ws/src/cube_sim')
    urdf_path = os.path.join(sim_dir, 'urdf', 'cube.urdf')
    obstacle_urdf = os.path.join(sim_dir, 'urdf', 'obstacle.urdf')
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
            f'cd {px4_dir} && make px4_sitl gz_f450; exec bash'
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

    obstacle_positions = [
        ('obstacle_1', '4', '2', '1.5'),
        ('obstacle_2', '-3', '5', '1.5'),
        ('obstacle_3', '1', '-3', '1.5'),
    ]
    
    spawn_obstacles=[]
    

    for name, x, y, z in obstacle_positions:
        sdf = (
    f'<sdf version="1.9">'
    f'<model name="{name}">'
    f'<static>true</static>'

    f'<link name="link">'
    f'<visual name="visual">'
    f'<geometry><sphere><radius>0.75</radius></sphere></geometry>'
    f'<material>'
    f'<ambient>1 0 0 1</ambient>'
    f'<diffuse>1 0 0 1</diffuse>'
    f'</material>'
    f'</visual>'

    f'<collision name="collision">'
    f'<geometry><sphere><radius>0.75</radius></sphere></geometry>'
    f'</collision>'
    f'</link>'

    f'<plugin name="gz::sim::systems::PosePublisher" '
    f'filename="gz-sim-pose-publisher-system">'
    f'<publish_model_pose>true</publish_model_pose>'
    f'<publish_link_pose>false</publish_link_pose>'
    f'<use_pose_vector_msg>false</use_pose_vector_msg>'
    f'<publish_nested_model_pose>true</publish_nested_model_pose>'
    f'<update_rate>50</update_rate>'
    f'</plugin>'

    f'</model>'
    f'</sdf>'
)

        
        request = (
            f'sdf: {json.dumps(sdf)} '
            f'pose: {{position: {{x: {x}, y: {y}, z: {z}}}}} '
            f'name: "{name}"'
        )

        spawn_obstacles.append(
            ExecuteProcess(
                cmd=[
                    'gz', 'service',
                    '-s', '/world/default/create',
                    '--reqtype', 'gz.msgs.EntityFactory',
                    '--reptype', 'gz.msgs.Boolean',
                    '--timeout', '5000',
                    '--req', request,
                ],
                output='screen'
            )
        )

    # 3. Run the PPO Inference Node using your virtual environment Python executable
    '''
    ppo_node = Node(
        package='uav_ugv_control',
        executable='ppo_inference',
        name='ppo_inference_node',
        prefix='/home/aarush/rl_env/bin/python',
        output='screen'
    )
    '''
    gazebo_training_node = Node(
    package='uav_ugv_control',
    executable='gazebo_train',
    name='gazebo_training_node',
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
        *spawn_obstacles
        #gazebo_training_node
        #ppo_node
    ])
