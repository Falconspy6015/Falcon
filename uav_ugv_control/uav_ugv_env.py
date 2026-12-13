
import gymnasium as gym
import numpy as np
from gymnasium import spaces


class UAVUGVEnv(gym.Env):
    """Simplified 3D UAV coordination environment."""

    def __init__(self):
        super().__init__()

        self.dt = 0.1
        self.max_steps = 400
        self.max_speed = 3.0

        # PPO outputs normalized waypoint offsets.
        self.offset_limits = np.array([5.0, 5.0, 3.0])

        # Reward weights
        self.w1 = 1.0  # Goal tracking
        self.w2 = 2.0  # Obstacle safety
        self.w3 = 0.1  # Action smoothness
        self.w4 = 0.01 # Energy consumption

        self.d_safe = 3.0  # Desired minimum obstacle distance (m)
        self.prev_action = np.zeros(3, dtype=np.float32)

        # Observation:
        # UAV position relative to UGV: 3
        # UAV velocity: 3
        # Vector to nearest obstacle: 3
        self.observation_space = spaces.Box(
            low=-1.0,
            high=1.0,
            shape=(9,),
            dtype=np.float32
        )

        self.action_space = spaces.Box(
            low=-1.0,
            high=1.0,
            shape=(3,),
            dtype=np.float32
        )

        # Spherical obstacles: [x, y, z].
        '''
        self.obstacles = np.array([
            [4.0, 4.0, 2.0],
            [9.0, 3.0, 2.0],
            [14.0, 0.0, 2.0],
        ])
        '''
        self.num_obstacles = 3
        self.obstacle_radius = 1.5
        self.obstacles = np.zeros((self.num_obstacles, 3))

        # False for stage 1; True for stage 2
        self.randomize_trajectory = False

        # UGV trajectory parameters
        self.ugv_speed_x = 0.5
        self.ugv_y_amp = 2.0
        self.ugv_y_freq = 0.15
        self.ugv_y_phase = 0.0

        self.obstacle_radius = 1.5
        self.uav_pos = np.zeros(3)
        self.uav_vel = np.zeros(3)
        self.ugv_pos = np.zeros(3)
        self.steps = 0

    def _generate_obstacles(self):
        # Select times along the UGV trajectory.
        times = np.sort(
            self.np_random.uniform(5.0, 32.0, self.num_obstacles)
        )

        obstacles = []

        for t in times:
            # Nominal UGV position at this time
            x = self.ugv_speed_x * t
            y = self.ugv_y_amp * np.sin(
                self.ugv_y_freq * t + self.ugv_y_phase
            )

            # Place obstacle to either side of the nominal path.
            side = self.np_random.choice([-1.0, 1.0])
            offset = self.np_random.uniform(2.0, 2.7)

            obstacles.append([
                x,
                y + side * offset,
                2.0
            ])

        self.obstacles = np.array(obstacles, dtype=np.float64)

    def _get_obs(self):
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

    def reset(self, seed=None, options=None):
        super().reset(seed=seed)

        if self.randomize_trajectory:
            self.ugv_speed_x = self.np_random.uniform(0.4, 0.6)
            self.ugv_y_amp = self.np_random.uniform(1.0, 2.0)
            self.ugv_y_freq = self.np_random.uniform(0.08, 0.18)
            self.ugv_y_phase = self.np_random.uniform(-np.pi, np.pi)
        else:
            self.ugv_speed_x = 0.5
            self.ugv_y_amp = 2.0
            self.ugv_y_freq = 0.15
            self.ugv_y_phase = 0.0

        self._generate_obstacles()

        self.steps = 0
        self.ugv_pos = np.array([0.0, 0.0, 0.0])
        self.uav_pos = np.array([0.0, 0.0, 3.0])
        self.uav_vel = np.zeros(3)
        self.prev_action = np.zeros(3, dtype=np.float32)
        return self._get_obs(), {}

    def step(self, action):
        self.steps += 1

        action = np.clip(action, -1.0, 1.0)

        # Move the UGV along a curved ground path.
        t = self.steps * self.dt
        self.ugv_pos = np.array([
            self.ugv_speed_x* t,
            self.ugv_y_amp * np.sin(self.ugv_y_freq * t + self.ugv_y_phase),
            0.0,
        ])

        # Convert PPO action to a waypoint relative to the UGV.
        offset = action * self.offset_limits
        waypoint = self.ugv_pos + offset

        # Simplified waypoint-following dynamics.
        displacement = waypoint - self.uav_pos
        distance = np.linalg.norm(displacement)

        if distance > 1e-6:
            desired_velocity = (
                displacement / distance
            ) * min(self.max_speed, distance / self.dt)
        else:
            desired_velocity = np.zeros(3)

        self.uav_vel = (
            0.8 * self.uav_vel
            + 0.2 * desired_velocity
        )

        self.uav_pos += self.uav_vel * self.dt

        # Desired UAV position: directly above the UGV.
        desired_pos = self.ugv_pos + np.array([0.0, 0.0, 3.0])
        tracking_error = np.linalg.norm(
            self.uav_pos - desired_pos
        )

        distances = np.linalg.norm(
            self.obstacles - self.uav_pos, axis=1
        )
        nearest_distance = np.min(distances)

        collision = nearest_distance <= self.obstacle_radius

        # Target point: 3 m above the UGV
        desired_pos = self.ugv_pos + np.array([0.0, 0.0, 3.0])

        # 1. Goal reward: negative distance to target
        R_goal = -np.linalg.norm(self.uav_pos - desired_pos)

        # 2. Safety reward: penalize being too close to obstacles
        distances = np.linalg.norm(self.obstacles - self.uav_pos, axis=1)
        d_obs = np.min(distances)

        R_safe = -max(0.0, self.d_safe - d_obs)

        # 3. Smoothness reward: penalize action changes
        R_smooth = -np.linalg.norm(action - self.prev_action)

        # 4. Energy reward: penalize large actions
        R_energy = -np.linalg.norm(action) ** 2

        # Total weighted reward
        reward = (
            self.w1 * R_goal
            + self.w2 * R_safe
            + self.w3 * R_smooth
            + self.w4 * R_energy
        )

        # Save action for the next timestep
        self.prev_action = action.copy()

        # Collision and episode termination
        collision = d_obs <= self.obstacle_radius
        if collision:
            reward -= 100.0

        terminated = bool(collision)

        truncated = self.steps >= self.max_steps

        info = {
            "tracking_error": float(tracking_error),
            "nearest_obstacle": float(nearest_distance),
            "collision": bool(collision),
        }

        return self._get_obs(), float(reward), terminated, truncated, info
