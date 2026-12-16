#!/usr/bin/env python3
import os
import sys
import threading
import time

import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from stable_baselines3 import PPO

from scripts.direct_env import MecanumDirectEnv


class PPOTester(Node):
    def __init__(self):
        super().__init__("ppo_tester")
        self.declare_parameter("file_name", "PPO_Mecanum_best")
        self.declare_parameter("model_path", "")
        self.declare_parameter("num_goals", 10)
        self.declare_parameter("max_ep", 500)
        self.declare_parameter("environment_dim", 20)
        self.declare_parameter("waypoint_radius", 1.5)
        self.declare_parameter("waypoint_timeout", 6.0)

        self.file_name = self.get_parameter("file_name").value
        self.model_path = self.get_parameter("model_path").value
        self.num_goals = self.get_parameter("num_goals").value
        self.max_ep = self.get_parameter("max_ep").value
        self.environment_dim = self.get_parameter("environment_dim").value
        self.waypoint_radius = self.get_parameter("waypoint_radius").value
        self.waypoint_timeout = self.get_parameter("waypoint_timeout").value

    def resolve_model_file(self) -> str:
        candidates = []
        if self.model_path:
            candidates.append(os.path.join(self.model_path, f"{self.file_name}.zip"))
            candidates.append(os.path.join(self.model_path, self.file_name))
        pkg_share = get_package_share_directory("ugv_ppo")
        candidates.extend([
            os.path.expanduser(f"~/Project_PathBlazers-real_bot/src/bots/models/{self.file_name}.zip"),
            os.path.join(pkg_share, "models", f"{self.file_name}.zip"),
        ])
        for path in candidates:
            if os.path.exists(path):
                return path
        raise FileNotFoundError(f"Could not find PPO model '{self.file_name}' in {candidates}")


def main(args=None):
    rclpy.init(args=args)
    tester = PPOTester()

    env = MecanumDirectEnv(
        environment_dim=tester.environment_dim,
        max_steps=tester.max_ep,
    )

    executor = MultiThreadedExecutor()
    executor.add_node(env)
    executor.add_node(tester)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    time.sleep(2.0)

    try:
        model_file = tester.resolve_model_file()
        tester.get_logger().info(f"Loading PPO model: {model_file}")
        model = PPO.load(model_file, env=env)
    except Exception as exc:
        tester.get_logger().error(f"Failed to load PPO model: {exc}")
        sys.exit(1)

    goals_reached = 0
    collisions = 0
    timeouts = 0

    for goal_idx in range(1, tester.num_goals + 1):
        obs, _ = env.reset()
        done = False
        while not done and rclpy.ok():
            action, _ = model.predict(obs, deterministic=True)
            obs, _, terminated, truncated, info = env.step(action)
            done = terminated or truncated

        if info.get("goal_reached"):
            goals_reached += 1
            tester.get_logger().info(f"Goal {goal_idx}/{tester.num_goals}: REACHED")
        elif info.get("collision"):
            collisions += 1
            tester.get_logger().info(f"Goal {goal_idx}/{tester.num_goals}: COLLISION")
        else:
            timeouts += 1
            tester.get_logger().info(f"Goal {goal_idx}/{tester.num_goals}: TIMEOUT")

    tester.get_logger().info(
        f"Test complete | Reached: {goals_reached}, Collisions: {collisions}, Timeouts: {timeouts}"
    )

    env.destroy_node()
    tester.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
