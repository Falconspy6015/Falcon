import json
import os
import sys
from launch import LaunchDescription
from launch.actions import ExecuteProcess, SetEnvironmentVariable, DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch.substitutions import Command
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    ugv_ppo_dir = get_package_share_directory('ugv_ppo')
    model_path = os.path.join(ugv_ppo_dir, 'urdf', 'mogi_bot_mecanum.urdf')
    px4_dir = os.path.expanduser('~/PX4-Autopilot')

    # Set Gazebo resource path to include ugv_ppo and PX4 models
    set_gz_env = SetEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value=f"{os.path.dirname(ugv_ppo_dir)}:{os.path.join(ugv_ppo_dir, 'world')}:{px4_dir}/Tools/simulation/gz/models"
    )

    launch_px4_arg = DeclareLaunchArgument(
        'launch_px4',
        default_value='true',
        description='Whether to launch PX4 SITL in a separate gnome-terminal'
    )

    # 1. Start PX4 SITL instance headless (opens in an interactive terminal so you have pxh> access)
    px4_sitl = ExecuteProcess(
        condition=IfCondition(LaunchConfiguration('launch_px4')),
        cmd=[
            'gnome-terminal', '--', 'bash', '-c',
            f'cd {px4_dir} && PX4_GZ_WORLD=default PX4_GZ_MODEL_POSE="0,0,0.2,0,0,0" HEADLESS=1 make px4_sitl gz_f450; exec bash'
        ],
        output='screen'
    )

    # Bridge UGV topics and Gazebo world services (required by ugv_ppo scripts)
    ugv_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        output='screen',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '/cmd_vel@geometry_msgs/msg/Twist@gz.msgs.Twist',
            '/odom@nav_msgs/msg/Odometry@gz.msgs.Odometry',
            '/scan@sensor_msgs/msg/LaserScan@gz.msgs.LaserScan',
            '/world/default/control@ros_gz_interfaces/srv/ControlWorld',
            '/world/default/set_pose@ros_gz_interfaces/srv/SetEntityPose',
            '/world/default/model/my_robot/pose@geometry_msgs/msg/PoseStamped[gz.msgs.Pose',
            '/model/my_robot/odometry_with_covariance@nav_msgs/msg/Odometry[gz.msgs.OdometryWithCovariance',
        ],
    )

    # Bridge the F450's downward-facing RGB-D camera into ROS 2.
    f450_rgbd_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='f450_rgbd_bridge',
        output='screen',
        arguments=[
            '/f450/rgbd/image@sensor_msgs/msg/Image[gz.msgs.Image',
            '/f450/rgbd/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
            '/f450/rgbd/depth_image@sensor_msgs/msg/Image[gz.msgs.Image',
        ],
    )

    # 2. Publish mecanum UGV robot_description and spawn it into the Gazebo world
    ugv_rsp = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': Command(['xacro ', model_path]), 'use_sim_time': True}],
        remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')],
    )

    spawn_ugv = Node(
        package='ros_gz_sim',
        executable='create',
        output='screen',
        arguments=['-world', 'default', '-name', 'my_robot', '-topic', 'robot_description', '-x', '0', '-y', '2', '-z', '0.5', '-Y', '0'],
        parameters=[{'use_sim_time': True}],
    )

    spawn_goal_marker = Node(
        package='ros_gz_sim',
        executable='create',
        output='screen',
        arguments=[
            '-world', 'default', '-name', 'goal_marker', '-string',
            '<sdf version="1.6"><model name="goal_marker"><static>true</static><link name="link"><visual name="visual"><geometry><cylinder><radius>0.2</radius><length>0.05</length></cylinder></geometry><material><ambient>0 1 0 0.8</ambient><diffuse>0 1 0 0.8</diffuse></material></visual></link></model></sdf>',
            '-x', '1', '-y', '0', '-z', '0.03'
        ],
        parameters=[{'use_sim_time': True}],
    )

    spawn_subgoal_marker = Node(
        package='ros_gz_sim',
        executable='create',
        output='screen',
        arguments=[
            '-world', 'default', '-name', 'subgoal_marker', '-string',
            '<sdf version="1.6"><model name="subgoal_marker"><static>true</static><link name="link"><visual name="visual"><geometry><cylinder><radius>0.14</radius><length>0.05</length></cylinder></geometry><material><ambient>0 0.4 1 0.8</ambient><diffuse>0 0.4 1 0.8</diffuse></material></visual></link></model></sdf>',
            '-x', '1', '-y', '0', '-z', '0.03'
        ],
        parameters=[{'use_sim_time': True}],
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
        package='uav_ppo',
        executable='ppo_inference',
        name='ppo_inference_node',
        prefix=os.environ.get('RL_PYTHON', sys.executable),
        output='screen'
    )
    '''
    gazebo_training_node = Node(
    package='uav_ppo',
    executable='gazebo_train',
    name='gazebo_training_node',
    prefix=os.environ.get('RL_PYTHON', sys.executable),
    output='screen'
    )
    
    Node(
    package='ros_gz_bridge',
    executable='parameter_bridge',
    arguments=['/world/default/model/cube/pose@geometry_msgs/msg/PoseStamped[ignition.msgs.Pose'],
    output='screen'
)

    return LaunchDescription([
        launch_px4_arg,
        set_gz_env,
        px4_sitl,
        ugv_bridge,
        f450_rgbd_bridge,
        ugv_rsp,
        spawn_ugv,
        spawn_goal_marker,
        spawn_subgoal_marker,
        *spawn_obstacles
        #gazebo_training_node
        #ppo_node
    ])
