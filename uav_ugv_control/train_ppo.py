
from pathlib import Path

from stable_baselines3 import PPO
from stable_baselines3.common.env_checker import check_env

from .uav_ugv_env import UAVUGVEnv

ROOT_DIR = Path(__file__).resolve().parents[1]
MODEL_DIR = ROOT_DIR / "models"


def main():
    MODEL_DIR.mkdir(parents=True, exist_ok=True)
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
        tensorboard_log=str(ROOT_DIR / "logs"),
        seed=42,
    )

    model.learn(total_timesteps=200_000)
    model.save(str(MODEL_DIR / "ppo_random_obstacles"))

    env.randomize_trajectory = True
    model.learn(
        total_timesteps=300_000,
        reset_num_timesteps=False,
    )
    model.save(str(MODEL_DIR / "ppo_random_obstacles_trajectory"))
    env.close()
    print("Training complete. Model saved.")


if __name__ == "__main__":
    main()
