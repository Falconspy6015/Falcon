import os
from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    ugv_ppo = get_package_share_directory('ugv_ppo')
    world = os.path.join(ugv_ppo, 'world', 'world.sdf')
    model = os.path.join(ugv_ppo, 'urdf', 'mogi_bot_mecanum.urdf')
    gz = get_package_share_directory('ros_gz_sim')
    return LaunchDescription([
        AppendEnvironmentVariable(
            name='GZ_SIM_RESOURCE_PATH',
            value=os.path.dirname(ugv_ppo),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(gz, 'launch', 'gz_sim.launch.py')),
            launch_arguments={'gz_args': world + ' -r', 'on_exit_shutdown': 'true'}.items()),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             output='screen', parameters=[{'robot_description': Command(['xacro ', model]), 'use_sim_time': True}],
             remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')]),
        Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
             arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
                        '/cmd_vel@geometry_msgs/msg/Twist@gz.msgs.Twist',
                        '/odom@nav_msgs/msg/Odometry@gz.msgs.Odometry',
                        '/scan@sensor_msgs/msg/LaserScan@gz.msgs.LaserScan',
                        '/world/default/control@ros_gz_interfaces/srv/ControlWorld',
                        '/world/default/set_pose@ros_gz_interfaces/srv/SetEntityPose']),
        Node(package='ros_gz_sim', executable='create', output='screen',
             arguments=['-name', 'my_robot', '-topic', 'robot_description', '-x', '1', '-y', '1', '-z', '0.5', '-Y', '0'],
             parameters=[{'use_sim_time': True}]),
        Node(package='ros_gz_sim', executable='create', output='screen',
             arguments=['-name', 'goal_marker', '-string',
                        '<sdf version="1.6"><model name="goal_marker"><static>true</static><link name="link"><visual name="visual"><geometry><cylinder><radius>0.2</radius><length>0.05</length></cylinder></geometry><material><ambient>0 1 0 0.8</ambient><diffuse>0 1 0 0.8</diffuse></material></visual></link></model></sdf>',
                        '-x', '1', '-y', '0', '-z', '0.03'],
             parameters=[{'use_sim_time': True}]),
        Node(package='ros_gz_sim', executable='create', output='screen',
             arguments=['-name', 'subgoal_marker', '-string',
                        '<sdf version="1.6"><model name="subgoal_marker"><static>true</static><link name="link"><visual name="visual"><geometry><cylinder><radius>0.14</radius><length>0.05</length></cylinder></geometry><material><ambient>0 0.4 1 0.8</ambient><diffuse>0 0.4 1 0.8</diffuse></material></visual></link></model></sdf>',
                        '-x', '1', '-y', '0', '-z', '0.03'],
             parameters=[{'use_sim_time': True}]),
    ])
