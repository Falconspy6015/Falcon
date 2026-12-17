#!/usr/bin/env python3
import os
import threading
import time

import rclpy
from rclpy.executors import MultiThreadedExecutor
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from stable_baselines3 import PPO
from stable_baselines3.common.callbacks import CheckpointCallback

from scripts.direct_env import MecanumDirectEnv


class PPOTrainer(Node):
    def __init__(self):
        super().__init__("ppo_trainer")
        self.declare_parameter("total_timesteps", 100000)
        self.declare_parameter("file_name", "PPO_Mecanum")
        self.declare_parameter("environment_dim", 20)
        self.declare_parameter("waypoint_radius", 1.5)
        self.declare_parameter("waypoint_timeout", 6.0)
        self.declare_parameter("resume_from", "")
        self.declare_parameter(
            "save_dir",
            os.path.join(get_package_share_directory("ugv_ppo"), "models"),
        )

        self.total_timesteps = self.get_parameter("total_timesteps").value
        self.file_name = self.get_parameter("file_name").value
        self.environment_dim = self.get_parameter("environment_dim").value
        self.waypoint_radius = self.get_parameter("waypoint_radius").value
        self.waypoint_timeout = self.get_parameter("waypoint_timeout").value
        self.resume_from = self.get_parameter("resume_from").value
        self.save_dir = self.get_parameter("save_dir").value
        os.makedirs(self.save_dir, exist_ok=True)


def main(args=None):
    rclpy.init(args=args)
    trainer = PPOTrainer()

    env = MecanumDirectEnv(environment_dim=trainer.environment_dim)
    executor = MultiThreadedExecutor()
    executor.add_node(env)
    executor.add_node(trainer)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()
    time.sleep(2.0)

    checkpoint_cb = CheckpointCallback(
        save_freq=5000,
        save_path=trainer.save_dir,
        name_prefix=trainer.file_name,
    )

    if trainer.resume_from:
        resume_path = trainer.resume_from
        if not os.path.isabs(resume_path):
            resume_path = os.path.join(trainer.save_dir, resume_path)
        trainer.get_logger().info(f"Resuming PPO training from: {resume_path}")
        model = PPO.load(resume_path, env=env)
        reset_timesteps = False
    else:
        model = PPO(
            "MlpPolicy",
            env,
            verbose=1,
            learning_rate=3e-4,
            n_steps=2048,
            batch_size=64,
            n_epochs=10,
            gamma=0.99,
            gae_lambda=0.95,
            clip_range=0.2,
            ent_coef=0.01,
            policy_kwargs=dict(log_std_init=-1.0, net_arch=[128, 128]),
        )
        reset_timesteps = True

    callbacks = [checkpoint_cb]

    trainer.get_logger().info(f"Starting SB3 PPO training for {trainer.total_timesteps} steps...")
    try:
        model.learn(
            total_timesteps=trainer.total_timesteps,
            callback=callbacks,
            reset_num_timesteps=reset_timesteps,
        )
    except KeyboardInterrupt:
        trainer.get_logger().info("Training interrupted (Ctrl+C), saving latest model...")

    final_path = os.path.join(trainer.save_dir, f"{trainer.file_name}_best")
    model.save(final_path)
    trainer.get_logger().info(f"Saved PPO model to {final_path}.zip")

    env.destroy_node()
    trainer.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
