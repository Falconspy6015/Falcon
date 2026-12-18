#!/usr/bin/env python3
import os
import sys
import rclpy
from rclpy.node import Node
import numpy as np
from geometry_msgs.msg import PoseStamped, TwistStamped, Pose, PoseArray
from nav_msgs.msg import Odometry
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
            
        # Environment matching parameters (from your training environment)
        self.dt = 0.1
        self.max_speed = 3.0
        self.offset_limits = np.array([5.0, 5.0, 3.0])

        # State storage matching the training setup
        self.ugv_pos = np.zeros(3)
        self.uav_pos = np.zeros(3)
        self.uav_vel = np.zeros(3)
        self.prev_action = np.zeros(3, dtype=np.float32)
        
        # Match obstacles or keep them clear if using dynamic environment
        self.obstacles = np.array([[999.0, 999.0, 999.0]]) # Default far away

        # Subscribers
        self.ugv_sub = self.create_subscription(
            Odometry,
            '/model/my_robot/odometry_with_covariance',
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

        self.uav_vel_sub = self.create_subscription(
            TwistStamped,
            '/mavros/local_position/velocity_local',
            self.uav_vel_callback,
            pose_qos
        )

        # Publisher for waypoints
        self.waypoints_pub = self.create_publisher(
            PoseArray,
            'waypoints',
            10
        )

        # Control Loop Timer (10 Hz, perfectly matching training dt=0.1s)
        self.timer = self.create_timer(self.dt, self.control_loop)

    def ugv_callback(self, msg):
        self.ugv_pos[0] = msg.pose.pose.position.x
        self.ugv_pos[1] = msg.pose.pose.position.y
        self.ugv_pos[2] = msg.pose.pose.position.z
        self.get_logger().info(
          f"UGV Position Received -> x: {self.ugv_pos[0]:.3f}, y: {self.ugv_pos[1]:.3f}, z: {self.ugv_pos[2]:.3f}",
          throttle_duration_sec=1.0
    )

    def uav_pose_callback(self, msg):
        self.uav_pos[0] = msg.pose.position.x
        self.uav_pos[1] = msg.pose.position.y
        self.uav_pos[2] = msg.pose.position.z

    def uav_vel_callback(self, msg):
        self.uav_vel[0] = msg.twist.linear.x
        self.uav_vel[1] = msg.twist.linear.y
        self.uav_vel[2] = msg.twist.linear.z

    def compute_observation(self):
        # Exact reproduction of _get_obs() from your environment script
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

        # 1. Get observation vector
        obs = self.compute_observation()

        # 2. Predict action and clip
        action, _ = self.model.predict(obs, deterministic=True)
        action = action/10
        action = np.clip(action, -1.0, 1.0)

        # 3. Smooth the action BEFORE calculating the waypoint
        # Higher smoothing factor (e.g., 0.85 old + 0.15 new) forces gradual motion
        smoothed_action = 0.85 * self.prev_action + 0.15 * action
        self.prev_action = smoothed_action

        # 4. Calculate target using the smoothed action
        offset = smoothed_action * self.offset_limits
        raw_waypoint = self.ugv_pos + offset
        raw_waypoint[2] = self.ugv_pos[2] + 3.0 + (smoothed_action[2] * 1.0)

        # 5. Apply a low-pass filter to the final waypoint position coordinates
        if not hasattr(self, 'smoothed_waypoint') or self.smoothed_waypoint is None:
            self.smoothed_waypoint = raw_waypoint
        else:
            # Blend current target with previous target for butter-smooth trajectory streaming
            alpha_pos = 0.2  # Lower means smoother/slower changes; increase to 0.4 if it lags too much
            self.smoothed_waypoint = alpha_pos * raw_waypoint + (1.0 - alpha_pos) * self.smoothed_waypoint

        # Publish target as a PoseArray waypoint
        pose_array_msg = PoseArray()
        pose_array_msg.header.stamp = self.get_clock().now().to_msg()
        pose_array_msg.header.frame_id = 'map'

        target_pose = Pose()
        target_pose.position.x = float(self.smoothed_waypoint[0])
        target_pose.position.y = float(self.smoothed_waypoint[1])
        target_pose.position.z = float(self.smoothed_waypoint[2])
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
