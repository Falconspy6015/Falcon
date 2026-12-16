#!/usr/bin/env python3
import os
import threading
import time

import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from stable_baselines3 import PPO
from stable_baselines3.common.callbacks import CheckpointCallback

from scripts.dashboard import LiveTrainingDashboard
from scripts.direct_env import MecanumDirectEnv
from scripts.sim2d_env import Simple2DMecanumEnv


class PPOTrainer(Node):
    def __init__(self):
        super().__init__("ppo_trainer")
        self.declare_parameter("total_timesteps", 100000)
        self.declare_parameter("file_name", "PPO_Mecanum")
        self.declare_parameter("environment_dim", 20)
        self.declare_parameter("waypoint_radius", 1.5)
        self.declare_parameter("waypoint_timeout", 6.0)
        self.declare_parameter("use_sim2d", True)
        self.declare_parameter("dashboard", True)
        self.declare_parameter("resume_from", "")
        self.declare_parameter("save_dir", os.path.expanduser("~/Project_PathBlazers-real_bot/src/bots/models"))

        self.total_timesteps = self.get_parameter("total_timesteps").value
        self.file_name = self.get_parameter("file_name").value
        self.environment_dim = self.get_parameter("environment_dim").value
        self.waypoint_radius = self.get_parameter("waypoint_radius").value
        self.waypoint_timeout = self.get_parameter("waypoint_timeout").value
        self.use_sim2d = self.get_parameter("use_sim2d").value
        self.dashboard = self.get_parameter("dashboard").value
        self.resume_from = self.get_parameter("resume_from").value
        self.save_dir = self.get_parameter("save_dir").value
        os.makedirs(self.save_dir, exist_ok=True)


def main(args=None):
    rclpy.init(args=args)
    trainer = PPOTrainer()

    if trainer.use_sim2d:
        trainer.get_logger().info("Using fast 2D kinematic simulator (no Gazebo required for training).")
        env = Simple2DMecanumEnv(environment_dim=trainer.environment_dim)
    else:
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
    if trainer.dashboard and trainer.use_sim2d:
        callbacks.append(LiveTrainingDashboard(update_freq=25))

    trainer.get_logger().info(f"Starting SB3 PPO training for {trainer.total_timesteps} steps...")
    model.learn(
        total_timesteps=trainer.total_timesteps,
        callback=callbacks,
        reset_num_timesteps=reset_timesteps,
    )

    final_path = os.path.join(trainer.save_dir, f"{trainer.file_name}_best")
    model.save(final_path)
    trainer.get_logger().info(f"Saved PPO model to {final_path}.zip")

    if not trainer.use_sim2d:
        env.destroy_node()
    trainer.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
