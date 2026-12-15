#!/usr/bin/env python3
import os
import sys
import rclpy
from rclpy.node import Node
import numpy as np
from geometry_msgs.msg import PoseStamped, TwistStamped, Pose , PoseArray
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from stable_baselines3 import PPO

from .paths import resolve_model_path


class PPOInferenceNode(Node):
    def __init__(self):
        super().__init__('ppo_inference_node')

        self.declare_parameter('model_path', '')
        param_model_path = self.get_parameter('model_path').get_parameter_value().string_value
        model_path = str(resolve_model_path(param_model_path or None))
        if os.path.exists(model_path):
            self.model = PPO.load(model_path, force_reset=True)
            self.get_logger().info(f"Loaded PPO model from {model_path}")
        else:
            self.get_logger().error(f"Model not found at {model_path}!")
            
        # Environment matching parameters
        self.max_speed = 3.0
        self.offset_limits = np.array([5.0, 5.0, 3.0])

        # State storage
        self.ugv_pos = np.zeros(3)
        self.uav_pos = np.zeros(3)
        self.uav_vel = np.zeros(3)
        
        # Dummy obstacle list for now (empty or matching your training setup)
        self.obstacles = np.array([[999.0, 999.0, 999.0]]) # Far away if no obstacles

        # Subscribers
        # 1. UGV Position from Gazebo topic
        self.ugv_sub = self.create_subscription(
            PoseStamped,  # Or appropriate bridge message type for /world/cube_world/dynamic_pose/info
            '/world/cube_world/dynamic_pose/info',
            self.ugv_callback,
            10
        )

        pose_qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=10)
        self.uav_pose_sub = self.create_subscription(
            PoseStamped,
            '/mavros/local_position/pose',
            self.uav_pose_callback,
            pose_qos
        )

        # 3. UAV Velocity from MAVROS
        self.uav_vel_sub = self.create_subscription(
            TwistStamped,
            '/mavros/local_position/velocity',
            self.uav_vel_callback,
            10
        )

        # Publisher for UAV Waypoints / Local Setpoints
        self.waypoints_pub = self.create_publisher(
            PoseArray,
            'waypoints',
            10
        )

        # Control Loop Timer (10 Hz, matching dt=0.1s from training env)
        self.timer = self.create_timer(0.1, self.control_loop)

    def ugv_callback(self, msg):
        # Extract UGV position (Modify attributes based on the exact message type of dynamic_pose/info)
        self.ugv_pos[0] = msg.pose.position.x
        self.ugv_pos[1] = msg.pose.position.y
        self.ugv_pos[2] = msg.pose.position.z

    def uav_pose_callback(self, msg):
        self.uav_pos[0] = msg.pose.position.x
        self.uav_pos[1] = msg.pose.position.y
        self.uav_pos[2] = msg.pose.position.z

    def uav_vel_callback(self, msg):
        self.uav_vel[0] = msg.twist.linear.x
        self.uav_vel[1] = msg.twist.linear.y
        self.uav_vel[2] = msg.twist.linear.z

    def compute_observation(self):
        # Replicates _get_obs() from UAVUGVEnv
        relative_pos = self.uav_pos - self.ugv_pos

        vectors = self.obstacles - self.uav_pos
        distances = np.linalg.norm(vectors, axis=1)
        nearest_vector = vectors[np.argmin(distances)]

        obs = np.concatenate([
            relative_pos / 10.0,
            self.uav_vel / self.max_speed,
            nearest_vector / 10.0,
        ])
        return np.clip(obs, -1.0, 1.0).astype(np.float32)

    def control_loop(self):
        if not hasattr(self, 'model'):
            return

        # 1. Get state space vector
        obs = self.compute_observation()

        # 2. Predict action using PPO model (deterministic=True for evaluation)
        action, _ = self.model.predict(obs, deterministic=True)

        # 3. Map action to waypoint offsets (matching environment logic)
        offset = action * self.offset_limits
        waypoint = self.ugv_pos + offset

        pose_array_msg = PoseArray()
        pose_array_msg.header.stamp = self.get_clock().now().to_msg()
        pose_array_msg.header.frame_id = 'map'

        target_pose = Pose()
        target_pose.position.x = float(waypoint[0])
        target_pose.position.y = float(waypoint[1])
        target_pose.position.z = float(waypoint[2])
        target_pose.orientation.w = 1.0

        pose_array_msg.poses.append(target_pose)
        self.waypoints_pub.publish(pose_array_msg)

def main(args=None):
    rclpy.init(args=args)
    node = PPOInferenceNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
