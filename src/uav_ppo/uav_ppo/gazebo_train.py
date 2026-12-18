#!/usr/bin/env python3

import os
import rclpy

from stable_baselines3 import PPO
from gazebo_training_env import GazeboTrainingEnv

import numpy as np
from stable_baselines3.common.callbacks import BaseCallback
import time

class GazeboMetricsCallback(BaseCallback):

    def __init__(self, log_every=100, verbose=0):
        super().__init__(verbose)
        self.log_every = log_every
        self.last_step_time = None

    def _on_step(self):
        now = time.monotonic()
        if self.last_step_time is not None:
            interval = now - self.last_step_time
            
            if self.n_calls % 10 == 0:
                print(f"SB3 rollout interval: {interval:.4f}s")
        self.last_step_time = now
        rewards = self.locals.get("rewards", [])
        infos = self.locals.get("infos", [])

        if len(rewards) > 0:
            self.logger.record(
                "gazebo/step_reward",
                float(np.mean(rewards))
            )

        if len(infos) > 0:
            info = infos[0]

            if "tracking_error" in info:
                self.logger.record(
                    "gazebo/tracking_error",
                    info["tracking_error"]
                )

            if "nearest_obstacle" in info:
                self.logger.record(
                    "gazebo/nearest_obstacle",
                    info["nearest_obstacle"]
                )

            if "collision" in info:
                self.logger.record(
                    "gazebo/collision",
                    float(info["collision"])
                )

        if self.n_calls % self.log_every == 0:
            self.logger.dump(self.num_timesteps)

        return True


def main(args=None):

    rclpy.init(args=args)

    env = GazeboTrainingEnv()

    from ament_index_python.packages import get_package_share_directory
    uav_ppo_models = os.path.join(get_package_share_directory('uav_ppo'), 'models')

    model_path = os.path.join(uav_ppo_models, 'ppo_random_obstacles_trajectory.zip')

    model = PPO.load(
        model_path,
        env=env,
        device='cpu',
        tensorboard_log='./logs/'
    )
    
    original_forward = model.policy.forward
    
    def timed_forward(*args, **kwargs):
        t0 = time.monotonic()
        result = original_forward(*args, **kwargs)
        elapsed = time.monotonic() - t0
        
        if elapsed > 0.01:
            print(f"Policy forward: {elapsed:.4f}s")
            
        return result
        
    model.policy.forward = timed_forward

    print("Starting continued PPO training using Gazebo...")

    try:
        model.learn(
            total_timesteps=1000000,
            reset_num_timesteps=False,
            tb_log_name="PPO_Gazebo",
            callback=GazeboMetricsCallback(log_every=100)
        )

    except KeyboardInterrupt:
        print("Training interrupted.")

    finally:
        model.save(
            os.path.join(uav_ppo_models, 'ppo_gazebo_trained')
        )

        env.close()

        rclpy.shutdown()


if __name__ == '__main__':
    main()
