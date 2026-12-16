import argparse

import matplotlib.pyplot as plt
import numpy as np
from stable_baselines3 import PPO

from .paths import resolve_model_path
from .uav_ugv_env import UAVUGVEnv

N_EPISODES = 50


def parse_args():
    """Parse CLI arguments for PPO evaluation."""
    parser = argparse.ArgumentParser(description='Evaluate a trained PPO policy.')
    parser.add_argument(
        '--model-path',
        default=None,
        help='Optional path to model archive; defaults to ament_index share/models.',
    )
    parser.add_argument(
        '--episodes',
        type=int,
        default=N_EPISODES,
        help='Number of evaluation episodes.',
    )
    return parser.parse_args()


def main():
    args = parse_args()
    model_path = resolve_model_path(args.model_path)
    env = UAVUGVEnv()
    env.randomize_trajectory = True
    model = PPO.load(str(model_path))

    results = []
    example = None

    for episode in range(args.episodes):
        obs, _ = env.reset(seed=1000 + episode)
        obstacles = env.obstacles.copy()

        uav_path = []
        ugv_path = []
        tracking_errors = []
        obstacle_distances = []

        total_reward = 0.0
        terminated = False
        truncated = False
        collision = False

        while not (terminated or truncated):
            action, _ = model.predict(obs, deterministic=True)
            obs, reward, terminated, truncated, info = env.step(action)

            uav_path.append(env.uav_pos.copy())
            ugv_path.append(env.ugv_pos.copy())
            tracking_errors.append(info["tracking_error"])
            obstacle_distances.append(info["nearest_obstacle"])
            total_reward += float(reward)
            collision = collision or info["collision"]

        result = {
            "reward": total_reward,
            "mean_error": np.mean(tracking_errors),
            "max_error": np.max(tracking_errors),
            "min_distance": np.min(obstacle_distances),
            "collision": collision,
            "steps": len(tracking_errors),
        }
        results.append(result)

        print(
            f"Episode {episode + 1:02d}: "
            f"Reward={total_reward:.2f}, "
            f"Mean error={result['mean_error']:.2f} m, "
            f"Min distance={result['min_distance']:.2f} m, "
            f"Collision={collision}, "
            f"Steps={len(tracking_errors)}"
        )

        if episode == 0:
            example = {
                "uav": np.array(uav_path),
                "ugv": np.array(ugv_path),
                "obstacles": obstacles,
            }

    collision_rate = 100 * np.mean([r["collision"] for r in results])
    completion_rate = 100 * np.mean([
        r["steps"] == env.max_steps for r in results
    ])
    mean_reward = np.mean([r["reward"] for r in results])
    mean_tracking_error = np.mean([r["mean_error"] for r in results])
    worst_tracking_error = np.max([r["max_error"] for r in results])
    minimum_obstacle_distance = np.min([r["min_distance"] for r in results])

    print("\n========== EVALUATION SUMMARY ==========")
    print(f"Episodes evaluated: {args.episodes}")
    print(f"Collision rate: {collision_rate:.1f}%")
    print(f"Episode completion rate: {completion_rate:.1f}%")
    print(f"Mean episode reward: {mean_reward:.2f}")
    print(f"Mean tracking error: {mean_tracking_error:.2f} m")
    print(f"Worst episode maximum tracking error: {worst_tracking_error:.2f} m")
    print(
        "Minimum obstacle distance across all episodes: "
        f"{minimum_obstacle_distance:.2f} m"
    )

    plt.figure(figsize=(9, 6))
    plt.plot(example["uav"][:, 0], example["uav"][:, 1], label="UAV")
    plt.plot(example["ugv"][:, 0], example["ugv"][:, 1], label="UGV")
    plt.scatter(
        example["obstacles"][:, 0],
        example["obstacles"][:, 1],
        marker="x",
        s=80,
        label="Obstacles",
    )
    plt.xlabel("X (m)")
    plt.ylabel("Y (m)")
    plt.axis("equal")
    plt.grid(True)
    plt.legend()
    plt.title("PPO Evaluation: Randomized Environment")
    plt.show()
    env.close()


if __name__ == "__main__":
    main()
