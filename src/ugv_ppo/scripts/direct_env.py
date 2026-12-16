#!/usr/bin/env python3
import math
import random
import time

import gymnasium as gym
from gymnasium import spaces
import numpy as np
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, TransformStamped, Twist
from nav_msgs.msg import Odometry
from ros_gz_interfaces.msg import Entity
from ros_gz_interfaces.srv import SetEntityPose
from scipy.spatial.transform import Rotation as R
from sensor_msgs.msg import LaserScan
from tf2_ros import TransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray

from scripts.astar_planner import GridAStarPlanner


GOAL_REACHED_DIST = 0.40
COLLISION_DIST = 0.50
TIME_DELTA = 0.1


def check_pos(x: float, y: float) -> bool:
    obstacles = [
        (-3.8, -6.2, 6.2, 3.8), (-1.3, -2.7, 4.7, -0.2), (-0.3, -4.2, 2.7, 1.3),
        (-0.8, -4.2, -2.3, -4.2), (-1.3, -3.7, -0.8, -2.7), (4.2, 0.8, -1.8, -3.2),
        (4, 2.5, 0.7, -3.2), (6.2, 3.8, -3.3, -4.2), (4.2, 1.3, 3.7, 1.5), (-3.0, -7.2, 0.5, -1.5)
    ]
    if any(x1 > x > x2 and y1 > y > y2 for x1, x2, y1, y2 in obstacles) or not (-4.5 <= x <= 4.5 and -4.5 <= y <= 4.5):
        return False
    return True


class MecanumDirectEnv(gym.Env, Node):
    """Lightweight Gymnasium environment where PPO directly controls mecanum /cmd_vel."""

    metadata = {"render_modes": []}

    def __init__(
        self,
        environment_dim: int = 20,
        max_steps: int = 500,
        max_linear_vel: float = 0.6,
        max_angular_vel: float = 1.0,
    ):
        gym.Env.__init__(self)
        Node.__init__(self, "mecanum_direct_env")

        self.environment_dim = environment_dim
        self.max_steps = max_steps
        self.max_linear_vel = max_linear_vel
        self.max_angular_vel = max_angular_vel

        self.max_distance = 3.5
        self.scan_data = np.ones(self.environment_dim, dtype=np.float32) * self.max_distance
        self.full_scan = np.ones(360, dtype=np.float32) * self.max_distance
        self.odom_x = 0.0
        self.odom_y = 0.0
        self.odom_yaw = 0.0

        self.goal_x = 1.0
        self.goal_y = 0.0
        self.goal_is_fixed = False
        self.step_count = 0
        self.prev_distance = 0.0
        self.prev_action = np.zeros(3, dtype=np.float32)

        # Action: normalized (vx, vy, omega) in [-1, 1]
        self.action_space = spaces.Box(low=-1.0, high=1.0, shape=(3,), dtype=np.float32)
        # Observation: 20 laser bins + [dist_to_goal, cos(angle), sin(angle), robot_yaw]
        self.observation_space = spaces.Box(
            low=-np.inf, high=np.inf, shape=(self.environment_dim + 4,), dtype=np.float32
        )

        self.vel_pub = self.create_publisher(Twist, "/cmd_vel", 1)
        self.goal_marker_pub = self.create_publisher(MarkerArray, "goal_point", 3)
        self.subgoal_marker_pub = self.create_publisher(MarkerArray, "subgoal_point", 3)
        self.tf_broadcaster = TransformBroadcaster(self)
        self.scan_sub = self.create_subscription(LaserScan, "/scan", self._scan_callback, 10)
        self.odom_sub = self.create_subscription(Odometry, "/odom", self._odom_callback, 10)
        self.goal_sub = self.create_subscription(PoseStamped, "/goal_pose", self._goal_callback, 10)
        self.set_entity_state = self.create_client(SetEntityPose, "/world/default/set_pose")
        self.astar = GridAStarPlanner()

    def _goal_callback(self, msg: PoseStamped):
        self.goal_x = float(msg.pose.position.x)
        self.goal_y = float(msg.pose.position.y)
        self.goal_is_fixed = True
        self.get_logger().info(f"New RViz goal: ({self.goal_x:.2f}, {self.goal_y:.2f})")

    def _scan_callback(self, scan: LaserScan):
        ranges = np.nan_to_num(scan.ranges, nan=self.max_distance, posinf=self.max_distance)
        self.full_scan = np.clip(ranges, 1e-6, self.max_distance).astype(np.float32)
        mod = max(1, len(ranges) // self.environment_dim)
        sampled = [min(self.max_distance, float(ranges[i])) for i in range(0, len(ranges), mod)]
        self.scan_data = np.maximum(np.array(sampled[: self.environment_dim], dtype=np.float32), 1e-6)

    def _odom_callback(self, msg: Odometry):
        self.odom_x = msg.pose.pose.position.x
        self.odom_y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        self.odom_yaw = R.from_quat([q.x, q.y, q.z, q.w]).as_euler("xyz")[2]

        t = TransformStamped()
        t.header.stamp = msg.header.stamp
        t.header.frame_id = "odom"
        t.child_frame_id = "base_link"
        t.transform.translation.x = msg.pose.pose.position.x
        t.transform.translation.y = msg.pose.pose.position.y
        t.transform.translation.z = msg.pose.pose.position.z
        t.transform.rotation = q
        self.tf_broadcaster.sendTransform(t)

    def _get_obs(self) -> np.ndarray:
        sub_x, sub_y = self.astar.get_subgoal(self.odom_x, self.odom_y, self.goal_x, self.goal_y)
        self._publish_subgoal_marker(sub_x, sub_y)
        dx = sub_x - self.odom_x
        dy = sub_y - self.odom_y
        dist = math.hypot(dx, dy)
        angle_to_goal = math.atan2(dy, dx) - self.odom_yaw
        angle_to_goal = math.atan2(math.sin(angle_to_goal), math.cos(angle_to_goal))
        norm_scan = self.scan_data / self.max_distance
        robot_state = np.array(
            [min(dist / 10.0, 1.0), math.cos(angle_to_goal), math.sin(angle_to_goal), self.odom_yaw / math.pi],
            dtype=np.float32,
        )
        return np.concatenate([norm_scan, robot_state]).astype(np.float32)

    def _publish_goal_marker(self):
        marker_array = MarkerArray()
        marker = Marker()
        marker.header.frame_id = "odom"
        marker.type = Marker.CYLINDER
        marker.action = Marker.ADD
        marker.scale.x = 0.25
        marker.scale.y = 0.25
        marker.scale.z = 0.1
        marker.color.a = 1.0
        marker.color.g = 1.0
        marker.pose.position.x = self.goal_x
        marker.pose.position.y = self.goal_y
        marker.pose.orientation.w = 1.0
        marker_array.markers.append(marker)
        self.goal_marker_pub.publish(marker_array)

        if self.set_entity_state.service_is_ready():
            req = SetEntityPose.Request()
            req.entity = Entity(name="goal_marker", type=Entity.MODEL)
            req.pose.position.x = float(self.goal_x)
            req.pose.position.y = float(self.goal_y)
            req.pose.position.z = 0.03
            req.pose.orientation.w = 1.0
            self.set_entity_state.call_async(req)

    def _publish_subgoal_marker(self, sx: float, sy: float):
        marker_array = MarkerArray()
        marker = Marker()
        marker.header.frame_id = "odom"
        marker.type = Marker.CYLINDER
        marker.action = Marker.ADD
        marker.scale.x = 0.18
        marker.scale.y = 0.18
        marker.scale.z = 0.1
        marker.color.a = 1.0
        marker.color.b = 1.0
        marker.pose.position.x = float(sx)
        marker.pose.position.y = float(sy)
        marker.pose.orientation.w = 1.0
        marker_array.markers.append(marker)
        self.subgoal_marker_pub.publish(marker_array)

        if self.set_entity_state.service_is_ready():
            req = SetEntityPose.Request()
            req.entity = Entity(name="subgoal_marker", type=Entity.MODEL)
            req.pose.position.x = float(sx)
            req.pose.position.y = float(sy)
            req.pose.position.z = 0.03
            req.pose.orientation.w = 1.0
            self.set_entity_state.call_async(req)

    def step(self, action):
        self.step_count += 1
        cmd = Twist()
        cmd.linear.x = float(np.clip(action[0], -1.0, 1.0)) * self.max_linear_vel
        cmd.linear.y = float(np.clip(action[1], -1.0, 1.0)) * self.max_linear_vel
        dist_to_goal = math.hypot(self.goal_x - self.odom_x, self.goal_y - self.odom_y)
        angular_scale = 0.0 if dist_to_goal < 0.8 else self.max_angular_vel
        cmd.angular.z = float(np.clip(action[2], -1.0, 1.0)) * angular_scale
        self.vel_pub.publish(cmd)

        time.sleep(TIME_DELTA)

        obs = self._get_obs()
        dist = math.hypot(self.goal_x - self.odom_x, self.goal_y - self.odom_y)
        min_scan = float(np.min(self.full_scan))
        collision = min_scan < COLLISION_DIST
        reached = dist < GOAL_REACHED_DIST

        progress = self.prev_distance - dist
        self.prev_distance = dist

        # Smoothness & obstacle-avoidance shaping
        action_arr = np.clip(np.array(action, dtype=np.float32), -1.0, 1.0)
        smooth_penalty = 0.05 * float(np.sum((action_arr - self.prev_action) ** 2))
        self.prev_action = action_arr
        obs_penalty = 0.3 * (0.8 - min_scan) if min_scan < 0.8 else 0.0
        heading_bonus = 0.1 * float(obs[self.environment_dim + 1])  # cos(angle_to_goal)

        reward = progress * 10.0 + heading_bonus - smooth_penalty - obs_penalty - 0.05
        if reached:
            reward += 100.0
            self.vel_pub.publish(Twist())
        elif collision:
            reward -= 100.0
            self.vel_pub.publish(Twist())

        terminated = reached or collision
        truncated = self.step_count >= self.max_steps
        if truncated:
            self.vel_pub.publish(Twist())

        info = {"goal_reached": reached, "collision": collision, "distance": dist}
        return obs, float(reward), terminated, truncated, info

    def _reset_robot_pose(self, x: float, y: float, yaw: float):
        if not self.set_entity_state.wait_for_service(timeout_sec=1.0):
            return
        req = SetEntityPose.Request()
        req.entity = Entity(name="my_robot", type=Entity.MODEL)
        req.pose.position.x = float(x)
        req.pose.position.y = float(y)
        req.pose.position.z = 0.2
        quat = R.from_euler("xyz", [0.0, 0.0, yaw]).as_quat()
        req.pose.orientation.x = float(quat[0])
        req.pose.orientation.y = float(quat[1])
        req.pose.orientation.z = float(quat[2])
        req.pose.orientation.w = float(quat[3])
        self.set_entity_state.call_async(req)

    def reset(self, *, seed=None, options=None):
        super().reset(seed=seed)
        self.vel_pub.publish(Twist())
        self.step_count = 0
        self.prev_action = np.zeros(3, dtype=np.float32)

        rx, ry = 1.0, 1.0
        for _ in range(50):
            tx, ty = random.uniform(-4.0, 4.0), random.uniform(-4.0, 4.0)
            if check_pos(tx, ty):
                rx, ry = tx, ty
                break
        self._reset_robot_pose(rx, ry, random.uniform(-math.pi, math.pi))

        if not self.goal_is_fixed:
            for _ in range(50):
                gx, gy = random.uniform(-4.0, 4.0), random.uniform(-4.0, 4.0)
                if check_pos(gx, gy) and math.hypot(gx - rx, gy - ry) > 1.5:
                    self.goal_x, self.goal_y = gx, gy
                    break

        time.sleep(0.3)
        self.astar.reset_path()
        self._publish_goal_marker()
        obs = self._get_obs()
        self.prev_distance = math.hypot(self.goal_x - self.odom_x, self.goal_y - self.odom_y)
        return obs, {}
