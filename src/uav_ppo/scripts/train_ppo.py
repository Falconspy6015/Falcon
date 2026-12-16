
import argparse
from pathlib import Path

from stable_baselines3 import PPO
from stable_baselines3.common.env_checker import check_env

from .paths import get_package_dir
from .uav_ugv_env import UAVUGVEnv


def parse_args():
    """Parse CLI arguments for PPO training."""
    package_dir = get_package_dir()
    parser = argparse.ArgumentParser(description='Train PPO policy for UAV-UGV control.')
    parser.add_argument(
        '--model-dir',
        type=Path,
        default=package_dir / 'models',
        help='Directory to save trained model archives.',
    )
    parser.add_argument(
        '--log-dir',
        type=Path,
        default=package_dir / 'logs',
        help='Directory for TensorBoard logs.',
    )
    return parser.parse_args()


def main():
    args = parse_args()
    model_dir = args.model_dir.expanduser().resolve()
    log_dir = args.log_dir.expanduser().resolve()
    model_dir.mkdir(parents=True, exist_ok=True)
    env = UAVUGVEnv()
    env.randomize_trajectory = False

    # Check that the environment follows the Gymnasium API.
    check_env(env)

    model = PPO(
        policy="MlpPolicy",
        env=env,
        learning_rate=3e-4,
        n_steps=1024,
        batch_size=64,
        gamma=0.99,
        verbose=1,
        tensorboard_log=str(log_dir),
        seed=42,
    )

    model.learn(total_timesteps=200_000)
    model.save(str(model_dir / "ppo_random_obstacles"))

    env.randomize_trajectory = True
    model.learn(
        total_timesteps=300_000,
        reset_num_timesteps=False,
    )
    model.save(str(model_dir / "ppo_random_obstacles_trajectory"))
    env.close()
    print("Training complete. Model saved.")


if __name__ == "__main__":
    main()
