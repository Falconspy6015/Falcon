#!/usr/bin/env python3

'''
        position = np.array([
                msg.pose.position.x,
                msg.pose.position.y,
                msg.pose.position.z
            ])
            
            
        if np.allclose(position, 0.0):
            self.get_logger().warning(
                f'Obstacle {idx+1} received ZERO position!'
        )
        with self.lock:
            self.obstacles[idx] = position
            self.obstacle_received[idx] = True
'''

import gymnasium as gym
import numpy as np
import rclpy
import threading
import time
import os
from std_msgs.msg import Float32

from gymnasium import spaces
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

from geometry_msgs.msg import PoseStamped, TwistStamped, Pose, PoseArray , PointStamped
from nav_msgs.msg import Odometry


class GazeboROSNode(Node):

    def __init__(self):
        super().__init__('gazebo_training_node')

        self.lock = threading.Condition()

        self.ugv_pos = np.zeros(3)
        self.uav_pos = np.zeros(3)
        self.uav_vel = np.zeros(3)

        #self.obstacles = np.zeros((3, 3))
        #self.obstacle_received = np.zeros(3, dtype=bool)
        self.nearest_obstacle_map = np.zeros(3)
        self.obstacle_received = False

        self.uav_pose_count = 0

        self.ugv_sub = self.create_subscription(
            Odometry,
            '/model/my_robot/odometry_with_covariance',
            self.ugv_callback,
            10
        )

        pose_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )
        '''

        self.uav_pose_sub = self.create_subscription(self
            PoseStamped,
            '/mavros/local_position/pose',
            self.uav_pose_callback,
            pose_qos
        )
        '''
        
        self.uav_pose_sub = self.create_subscription(
        PoseStamped,
        '/gazebo/uav/pose',
        self.uav_pose_callback,
        10
    )

        self.uav_vel_sub = self.create_subscription(
            TwistStamped,
            '/mavros/local_position/velocity_local',
            self.uav_vel_callback,
            pose_qos
        )

        self.obstacle_subs = []
        '''

        for i in range(3):
            sub = self.create_subscription(
                PoseStamped,
                f'/model/ros/obstacle_{i+1}/pose',
                lambda msg, idx=i: self.obstacle_callback(msg, idx),
                10
            )
        
            self.obstacle_subs.append(sub)
           '''
        self.obstacle_sub = self.create_subscription(
        PointStamped,
        '/nearest_obstacle_point_map',
        self.obstacle_callback,
        10
    )
        self.nearest_obstacle_radius = 0.0
        self.radius_sub = self.create_subscription(
    Float32,
    '/nearest_obstacle_radius',
    self.radius_callback,
    10
)

        self.waypoints_pub = self.create_publisher(
            PoseArray,
            'waypoints',
            10
        )
        
        self.last_uav_pose_time = None
        self.ugv_pose_received = False
        self.last_obstacle_time = None
        self.last_obstacle_radius_time = None
        
        self.obs_buffer = []
        self.radius_buffer = []
        self.filtered_obstacle_abs = np.zeros(3)
        self.filtered_obstacle_radius = 0.0
        self.has_filtered_obstacle=False
        

    def ugv_callback(self, msg):
        with self.lock:
            self.ugv_pos = np.array([
                msg.pose.pose.position.x,
                msg.pose.pose.position.y,
                msg.pose.pose.position.z
            ])
            self.ugv_pose_received = True

    def uav_pose_callback(self, msg):
        with self.lock:
            self.uav_pos = np.array([
                msg.pose.position.x,
                msg.pose.position.y,
                msg.pose.position.z
            ])

            self.uav_pose_count += 1
            self.lock.notify_all()
            self.last_uav_pose_time = time.monotonic()

    def uav_vel_callback(self, msg):
        with self.lock:
            self.uav_vel = np.array([
                msg.twist.linear.x,
                msg.twist.linear.y,
                msg.twist.linear.z
            ])

    def obstacle_callback(self, msg):
    
        vector = np.array([
        msg.point.x,
        msg.point.y,
        msg.point.z
    ])
    
        with self.lock:
            self.nearest_obstacle_map = vector
            self.obs_buffer.append(vector)
            self.obstacle_received = True
            self.last_obstacle_time = time.monotonic()
        
        self.get_logger().info(
        f'OBSTACLE CALLBACK: {vector}'
    )
    
    def radius_callback(self, msg):
        with self.lock:
            self.nearest_obstacle_radius = float(msg.data)
            self.radius_buffer.append(float(msg.data))
            self.last_obstacle_radius_time = time.monotonic()

    def publish_waypoint(self, waypoint):

        msg = PoseArray()

        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'

        pose = Pose()

        pose.position.x = float(waypoint[0])
        pose.position.y = float(waypoint[1])
        pose.position.z = float(waypoint[2])

        pose.orientation.w = 1.0

        msg.poses.append(pose)

        self.waypoints_pub.publish(msg)
        


class GazeboTrainingEnv(gym.Env):

    def __init__(self):

        super().__init__()

        self.dt = 0.1
        self.max_speed = 3.0

        self.offset_limits = np.array([5.0, 5.0, 3.0])

        self.w1 = 1.0
        self.w2 = 0.5
        self.w3 = 0.1
        self.w4 = 0.01
        self.w5 = 1.0

        self.d_safe = 2.25
        self.obstacle_radius = 0.75

        self.prev_action = np.zeros(3, dtype=np.float32)

        self.action_space = spaces.Box(
            low=-1.0,
            high=1.0,
            shape=(3,),
            dtype=np.float32
        )

        self.observation_space = spaces.Box(
            low=-1.0,
            high=1.0,
            shape=(9,),
            dtype=np.float32
        )

        # Create the ROS2 communication node.
        self.node = GazeboROSNode()

        self.executor = MultiThreadedExecutor()
        self.executor.add_node(self.node)

        self.spin_thread = threading.Thread(
            target=self.executor.spin,
            daemon=True
        )

        self.spin_thread.start()

        self.smoothed_waypoint = None
        
        self.takeoff_once()

        self.steps = 0

        self.node.get_logger().info(
            'Gazebo training environment initialized.'
        )
        self.was_avoiding = False
        self.post_avoidance_steps = 0
    
    '''def _consume_filtered_obstacle(self):
        with self.node.lock:
            now = time.monotonic()
            obs_age = (
            now - self.node.last_obstacle_time
            if self.node.last_obstacle_time is not None
            else float("inf")
        )
            radius_age = (
            now - self.node.last_obstacle_radius_time
            if self.node.last_obstacle_radius_time is not None
            else float("inf")
        )
            obstacle_fresh = (obs_age < 1.5) and (radius_age < 1.5)

            if not obstacle_fresh:
                self.node.obs_buffer.clear()
                self.node.radius_buffer.clear()
                self.node.filtered_obstacle_map = np.zeros(3)
                self.node.filtered_obstacle_radius = 0.0
            else:
                if len(self.node.obs_buffer) > 0:
                    self.node.filtered_obstacle_map = np.mean(
                    np.asarray(self.node.obs_buffer, dtype=np.float64),
                    axis=0
                )
                    self.node.obs_buffer.clear()
                elif self.node.obstacle_received:
                # No new callback during this step; hold the previous filtered estimate
                    pass

                if len(self.node.radius_buffer) > 0:
                    self.node.filtered_obstacle_radius = float(
                    np.mean(np.asarray(self.node.radius_buffer, dtype=np.float64))
                )
                    self.node.radius_buffer.clear()

            return (
            self.node.filtered_obstacle_map.copy(),
            self.node.filtered_obstacle_radius,
            obstacle_fresh,
            obs_age,
            radius_age,
        )'''

    def _filter_buffer_with_outliers(self, buffer, current_val, is_valid_val, max_jump, is_vector=False):
        if len(buffer) == 0:
            return current_val

        arr = np.asarray(buffer, dtype=np.float64)
        buffer.clear()

        # Filter out invalid values first (e.g., non-positive radius)
        if not is_vector:
            valid_mask = np.array([is_valid_val(x) for x in arr], dtype=bool)
            if not np.any(valid_mask):
                return current_val
            arr = arr[valid_mask]

        if not self.has_filtered_obstacle:
            return np.mean(arr, axis=0) if is_vector else float(np.mean(arr))

        if is_vector:
            dists = np.linalg.norm(arr - current_val, axis=1)
        else:
            dists = np.abs(arr - current_val)

        inliers = arr[dists <= max_jump]
        if len(inliers) > 0:
            return np.mean(inliers, axis=0) if is_vector else float(np.mean(inliers))

        # If all readings in this batch jumped far, accept only if at least 2 agree
        # (handles genuine switches to a closer obstacle without single-frame spikes)
        if len(arr) >= 2:
            return np.mean(arr, axis=0) if is_vector else float(np.mean(arr))

        return current_val
        
    def takeoff_once(self):

        self.node.get_logger().info("Waiting for UAV and UGV feedback...")

        # Wait until position feedback is available.
        start_time = time.monotonic()

        while True:

            with self.node.lock:
                ready = (
                self.node.uav_pose_count > 0
                and self.node.ugv_pose_received
            )

                uav_pos = self.node.uav_pos.copy()
                ugv_pos = self.node.ugv_pos.copy()

            if ready:
                break

            if time.monotonic() - start_time > 20.0:
                raise RuntimeError("UAV or UGV position feedback timeout.")

            time.sleep(0.05)

    # Hold the initial UGV horizontal position.
        target_waypoint = np.array([
        ugv_pos[0],
        ugv_pos[1],
        ugv_pos[2] + 3.0
        ])

        self.node.get_logger().info(
        f"Takeoff waypoint: {target_waypoint}"
        )

        stable_since = None
        start_time = time.monotonic()

        while True:

            with self.node.lock:
                uav_pos = self.node.uav_pos.copy()
                uav_vel = self.node.uav_vel.copy()

            # Keep publishing the same takeoff waypoint.
            self.node.publish_waypoint(target_waypoint)
            
            print(
    f"TAKEOFF TARGET: "
    f"{target_waypoint}"
)
            print(f"UAV POSITION: {uav_pos}")

            altitude_error = abs(uav_pos[2] - target_waypoint[2])
            vertical_speed = abs(uav_vel[2])

            # Check whether altitude is reached and stabilized.
            if altitude_error < 0.2 and vertical_speed < 0.2:

                if stable_since is None:
                    stable_since = time.monotonic()

                elif time.monotonic() - stable_since >= 1.0:
                    break

            else:
                stable_since = None

            if time.monotonic() - start_time > 45.0:
                raise RuntimeError("UAV takeoff timed out.")

            time.sleep(self.dt)

        self.node.get_logger().info(
            "Takeoff complete. Starting PPO training."
        )

    def get_state(self):
        max_pos_jump = 2.0
        max_radius_jump = 0.5	
        with self.node.lock:
            now = time.monotonic()
            obs_age = (
                now - self.node.last_obstacle_time
                if self.node.last_obstacle_time is not None
                else float("inf")
            )
            radius_age = (
                now - self.node.last_obstacle_radius_time
                if self.node.last_obstacle_radius_time is not None
                else float("inf")
            )
            obstacle_fresh = (obs_age < 1.5) and (radius_age < 1.5)
            if not obstacle_fresh:
                self.node.obs_buffer.clear()
                self.node.radius_buffer.clear()
                self.node.filtered_obstacle_abs = np.zeros(3 , dtype = np.float64)
                self.node.filtered_obstacle_radius = 0.0
                self.node.has_filtered_obstacle = False
            else:
                had_prev = self.node.has_filtered_obstacle
                prev_pos = self.node.filtered_obstacle_abs.copy()
                prev_rad = self.node.filtered_obstacle_radius
                if len(self.node.obs_buffer) > 0:
                    arr = np.asarray(self.node.obs_buffer, dtype=np.float64)
                    self.node.obs_buffer.clear()
                    if not had_prev:
                        self.node.filtered_obstacle_abs = np.mean(arr, axis=0)
                    else:
                        dists = np.linalg.norm(arr - prev_pos, axis=1)
                        inliers = arr[dists <= max_pos_jump]
                        if len(inliers) > 0:
                            self.node.filtered_obstacle_abs = np.mean(inliers, axis=0)
                        elif len(arr) >= 2:
                            self.node.filtered_obstacle_abs = np.mean(arr, axis=0)
                    self.node.has_filtered_obstacle = True
                if len(self.node.radius_buffer) > 0:
                    r_arr = np.asarray(self.node.radius_buffer, dtype=np.float64)
                    self.node.radius_buffer.clear()
                    r_arr = r_arr[(r_arr > 0.05) & (r_arr < 5.0)]
                    if len(r_arr) > 0:
                        if not had_prev or prev_rad <= 0.0:
                            self.node.filtered_obstacle_radius = float(np.mean(r_arr))
                        else:
                            r_diffs = np.abs(r_arr - prev_rad)
                            r_inliers = r_arr[r_diffs <= max_radius_jump]
                            if len(r_inliers) > 0:
                                self.node.filtered_obstacle_radius = float(np.mean(r_inliers))
                            elif len(r_arr) >= 2:
                                self.node.filtered_obstacle_radius = float(np.mean(r_arr))
            nearest_obstacle_radius = self.node.filtered_obstacle_radius

            return (
                self.node.uav_pos.copy(),
                self.node.uav_vel.copy(),
                self.node.ugv_pos.copy(),
                #self.node.obstacles.copy(),
                #self.node.obstacle_received.copy()
                self.node.filtered_obstacle_abs.copy(),
                #self.node.obstacle_received
                nearest_obstacle_radius,
                obstacle_fresh,
                obs_age,
                radius_age
                
            )

    def _get_obs(self):

        #uav_pos, uav_vel, ugv_pos, obstacles, _ = self.get_state()
        uav_pos, uav_vel, ugv_pos, nearest_obstacle_map, _ , _ , _ , _= self.get_state()

        relative_pos = uav_pos - ugv_pos

        #vectors = obstacles - uav_pos

        #distances = np.linalg.norm(vectors, axis=1)

        #nearest_vector = vectors[np.argmin(distances)]
        obstacle_vector = nearest_obstacle_map	 - uav_pos

        obs = np.concatenate([
            relative_pos / 10.0,
            uav_vel / self.max_speed,
            obstacle_vector / 10.0
        ])

        return np.clip(obs, -1.0, 1.0).astype(np.float32)

    def reset(self, seed=None, options=None):

        super().reset(seed=seed)

        # Reset training variables only.
        # Gazebo and the UAV are NOT reset.
        self.previous_tracking_error = None
        self.prev_action = np.zeros(3, dtype=np.float32)
        self.smoothed_waypoint = None
        self.was_avoiding = False
        self.post_avoidance_steps = 0
        self.steps = 0

        start_time = time.time()

        while True:

            _, _, _, _, _,received , _ , _ = self.get_state()

            #if np.all(received):
            if received:
                break

            if time.time() - start_time > 15.0:
                raise RuntimeError(
                   # 'Did not receive all three obstacle positions.'
                   'Did not receive nearest obstacle vector.'
                )

            time.sleep(0.05)

        return self._get_obs(), {}

    def step(self, action):
    
        step_entry_time = time.monotonic()
        self.steps += 1

        # Preserve the original PPO action.
        action = np.clip(
            np.asarray(action, dtype=np.float32),
            -1.0,
            1.0
        )

        previous_action = self.prev_action.copy()

        # Match the existing inference node's action processing.
        scaled_action = action / 10.0

        smoothed_action = (
            0.90 * self.prev_action
            + 0.10 * scaled_action
        )

        # Construct waypoint relative to UGV.
        #uav_pos, uav_vel, ugv_pos, obstacles, _ = self.get_state()
        uav_pos, uav_vel, ugv_pos, nearest_obstacle_map, nearest_obstacle_radius , obstacle_fresh ,obs_age , radius_age= self.get_state()
        
        #nearest_obstacle = obstacles[np.argmin(
        #np.linalg.norm(obstacles - uav_pos, axis=1)
    #)]
           
        # Convert the relative obstacle vector into an absolute map position.
        nearest_obstacle = nearest_obstacle_map
        
        print(
    f"Detected obstacle: {nearest_obstacle} | "
    f"Radius: {nearest_obstacle_radius:.3f} m | "
    f"UGV position: {ugv_pos} | "
    f"Distance from UGV: "
    f"{np.linalg.norm(nearest_obstacle - ugv_pos):.3f} m"
)
        
        obstacle_vector = nearest_obstacle.copy() - uav_pos
        obstacle_position = nearest_obstacle
        if not obstacle_fresh:
            print(
                f"Obstacle stale -> obs_age: {obs_age:.3f}s | "
                f"radius_age: {radius_age:.3f}s"
            )
        
        #obstacle_distance = np.linalg.norm(obstacle_vector)
        relative_velocity = -uav_vel
        horizontal_distance = np.linalg.norm(obstacle_vector[:2]) 
        closing_speed = np.dot(
        obstacle_vector[:2],
        uav_vel[:2]
    ) / (horizontal_distance + 1e-6)
        print("UAV velocity:", uav_vel)
        print("Closing speed:", closing_speed)
        safety_margin = 2
        avoidance_distance = 2.7
        r = obstacle_vector[:2]
        v = uav_vel[:2]
        t_closest = np.dot(r, v) / (np.dot(v, v) + 1e-6)
        if t_closest > 0:
            closest_distance = np.linalg.norm(r - v * t_closest)
        else:
            closest_distance = horizontal_distance
            
            
        avoidance_active = bool(obstacle_fresh and horizontal_distance < avoidance_distance)

        if avoidance_active:
            self.was_avoiding = True
            self.post_avoidance_steps = 0
        elif self.was_avoiding:
            # Just exited avoidance: allow a 3-step recovery window
            self.was_avoiding = False
            self.post_avoidance_steps = 3

        in_recovery = self.post_avoidance_steps > 0
        if in_recovery:
            self.post_avoidance_steps -= 1

            # Faster action blend right after exiting avoidance so UGV-ward commands aren't bottlenecked
        action_alpha = 0.25 if in_recovery else 0.10
        smoothed_action = (
            (1.0 - action_alpha) * self.prev_action
            + action_alpha * scaled_action
        )

        offset = smoothed_action * self.offset_limits

        raw_waypoint = ugv_pos + offset

        raw_waypoint[2] = (
            ugv_pos[2] + 3.0 + smoothed_action[2]
        )
        
        waypoint_before_avoidance = raw_waypoint.copy()
        
            
        if obstacle_fresh and horizontal_distance < avoidance_distance:
            direction = -obstacle_vector[:2] / (horizontal_distance + 1e-6)
            strength = avoidance_distance - horizontal_distance
            raw_waypoint[:2] += direction * strength
            waypoint_vector = raw_waypoint[:2] - obstacle_position[:2]
            waypoint_distance = np.linalg.norm(waypoint_vector)
            min_separation = 1.55
            if waypoint_distance < min_separation:
                waypoint_direction = waypoint_vector / (waypoint_distance + 1e-6)
                raw_waypoint[:2] = (
                obstacle_position[:2]
                + min_separation * waypoint_direction
                
            )
       
        if obstacle_fresh:
            self.last_valid_obstacle_abs = nearest_obstacle.copy()

        if in_recovery and self.last_valid_obstacle_abs is not None:
            min_separation = 1.55
            rear_clearance = min_separation + 0.15
            p_uav = uav_pos[:2]
            p_wp = raw_waypoint[:2]
            p_obs = self.last_valid_obstacle_abs[:2]

            seg = p_wp - p_uav
            seg_len_sq = float(np.dot(seg, seg))
            if seg_len_sq > 1e-6:
                t = float(np.clip(np.dot(p_obs - p_uav, seg) / seg_len_sq, 0.0, 1.0))
                closest_pt = p_uav + t * seg
                to_wp_from_obs = p_wp - p_obs
                dist_obs_to_wp = float(np.linalg.norm(to_wp_from_obs))

                if float(np.linalg.norm(p_obs - closest_pt)) < rear_clearance or dist_obs_to_wp < rear_clearance:
                    if dist_obs_to_wp > 1e-4:
                        push_dir = to_wp_from_obs / dist_obs_to_wp
                    else:
                        away_dir = p_obs - p_uav
                        away_norm = float(np.linalg.norm(away_dir)) + 1e-6
                        away_unit = away_dir / away_norm
                        perp = np.array([-away_unit[1], away_unit[0]])
                        side_sign = 1.0 if np.dot(uav_vel[:2], perp) >= 0.0 else -1.0
                        push_dir = side_sign * perp

                    raw_waypoint[:2] = p_obs + rear_clearance * push_dir
            
        '''    
        obstacle_received = self.node.obstacle_received    
        if obstacle_received:
            offset = raw_waypoint - np.array([
        ugv_pos[0],
        ugv_pos[1],
        ugv_pos[2] + 3.0
    ])
    
            max_offset = np.array([1.0, 1.0, 0.5])
            offset = np.clip(offset, -max_offset, max_offset)
            raw_waypoint = np.array([
            ugv_pos[0],
            ugv_pos[1],
            ugv_pos[2] + 3.0
        ]) + offset
        '''
        
        print("Waypoint before avoidance:", waypoint_before_avoidance)
        print("Waypoint after avoidance:", raw_waypoint)
        print("Avoidance displacement:", raw_waypoint - waypoint_before_avoidance)
        print("Horizontal obstacle distance:", horizontal_distance)
        print("UAV position:", uav_pos)
        

        # Waypoint low-pass filter.
        if self.smoothed_waypoint is None:
            self.smoothed_waypoint = raw_waypoint.copy()

        else:
            if horizontal_distance < avoidance_distance and obstacle_fresh:
                self.smoothed_waypoint = raw_waypoint.copy()
            else:
                alpha_pos = 0.35 if in_recovery else 0.2

                self.smoothed_waypoint = (
                alpha_pos * raw_waypoint
                + (1.0 - alpha_pos) * self.smoothed_waypoint
            )

        # Publish waypoint.
        with self.node.lock:
            old_count = self.node.uav_pose_count
            
        step_start = time.monotonic()
        now = time.monotonic()
        if not hasattr(self, "last_publish_time"):
            self.last_publish_time = now
        print(f"Waypoint publish interval: {now - self.last_publish_time:.4f}s")
        self.last_publish_time = now
        
        print("Final published waypoint:", self.smoothed_waypoint)
        self.node.publish_waypoint(self.smoothed_waypoint)
        
        publish_time = time.monotonic()
        
        start_time = time.monotonic()

        # Wait for a fresh UAV position.
        with self.node.lock:

            updated = self.node.lock.wait_for(
                lambda: (self.node.uav_pose_count > old_count and time.monotonic() - start_time >= self.dt),
                timeout=2.0
            )
            
            step_end = time.monotonic()
            wait_end = time.monotonic()
            
            print(
                f"Publish: {publish_time-step_start:.4f}s | "
            f"Wait: {step_end-publish_time:.4f}s | "
            f"Total: {step_end-step_start:.4f}s",
            flush=True
            )
            
            print(
            f"Pre-publish computation: "
            f"{publish_time - step_entry_time:.4f}s"
        )

            if not updated:
                print("\nUAV POSE TIMEOUT")
                print("Previous count:", old_count)
                print("Current count:", self.node.uav_pose_count)
                print("Last callback time:", self.node.last_uav_pose_time)
                raise RuntimeError(
            'UAV position was not updated after publishing waypoint.'
        )
               

        # Obtain latest measurements.
        #uav_pos, uav_vel, ugv_pos, obstacles, obstacle_received = self.get_state()
        uav_pos, uav_vel, ugv_pos, nearest_obstacle_map, nearest_obstacle_radius , obstacle_fresh , obs_age, radius_age = self.get_state()
        nearest_obstacle = nearest_obstacle_map

        # Tracking error.
        desired_pos = ugv_pos + np.array([0.0, 0.0, 3.0])
        
        print(
    f"UAV: {uav_pos} | "
    f"UGV: {ugv_pos} | "
    f"Desired: {desired_pos} | "
    f"Tracking error: {np.linalg.norm(uav_pos - desired_pos):.3f}",
    flush=True)
    
        print(f"PID: {os.getpid()} | STEP: {self.steps}", flush=True)

        tracking_error = np.linalg.norm(
            uav_pos - desired_pos
        )

        # Obstacle distances.
        '''
        distances = np.linalg.norm(
            obstacles - uav_pos,
            axis=1
        )
        closest_idx = np.argmin(distances)
        d_obs = distances[closest_idx]
        
        horizontal_distance = np.linalg.norm(
        (obstacles - uav_pos)[:, :2],
        axis=1
    )'''
        if obstacle_fresh:
            obstacle_vector = nearest_obstacle - uav_pos
            d_obs = np.linalg.norm(obstacle_vector)
            horizontal_distance = np.linalg.norm(
        obstacle_vector[:2]
    )
            current_obstacle_radius = nearest_obstacle_radius
            r = obstacle_vector[:2]
            v = uav_vel[:2]
            t_closest = np.dot(r, v) / (np.dot(v, v) + 1e-6)
        
            if t_closest > 0:
                closest_distance = np.linalg.norm(r - v * t_closest)
            else:
                closest_distance = np.linalg.norm(r)
            
            closing_speed = np.dot(r, v) / (horizontal_distance + 1e-6)
        
            if self.steps % 10 == 0:
                print("\n========== OBSTACLE DEBUG ==========")
                print("UAV position:", uav_pos)      
                '''for i in range(3):
                print(
                f"Obstacle {i+1}: {obstacles[i]} | "
                f"Received: {obstacle_received[i]} | "
                f"Distance: {distances[i]:.3f} m")
                #print("Closest obstacle:", closest_idx + 1)'''
                print("Obstacle vector:", obstacle_vector)
                print("Nearest obstacle map position:", nearest_obstacle)
                print("Obstacle received:", obstacle_fresh)
                print("Centre distance:", d_obs)
                print("Detected sphere radius:", current_obstacle_radius)
                print("Surface clearance:", d_obs - current_obstacle_radius)
                print("Horizontal obstacle distances:", horizontal_distance)
                print("r: ",r)
                print("UAV velocity:", uav_vel)
                print("UAV speed:", np.linalg.norm(uav_vel[:2]))
                print("Time to closest approach:", max(0.0,t_closest))
                print("Predicted closest distance:", closest_distance)
                print(
                    f"Obstacle received: {obstacle_fresh} "
                    f"(obs_age={obs_age:.3f}s, radius_age={radius_age:.3f}s)"
                )

            collision = d_obs <= (current_obstacle_radius + 0.33)
            d_clearance = d_obs - current_obstacle_radius - 0.33
            R_safe = -max(
        0.0,
        self.d_safe - d_clearance
    )
        else:
            d_obs = float('inf')
            current_obstacle_radius = 0.0
            collision = False
            R_safe = 0.0

        # Original reward function.
        R_goal = -tracking_error

        R_smooth = -np.linalg.norm(
            scaled_action - previous_action
        )

        R_energy = -np.linalg.norm(action) ** 2
        
        R_progress = (
        self.previous_tracking_error - tracking_error
        if self.previous_tracking_error is not None
        else 0.0
        )

        self.previous_tracking_error = tracking_error

        reward = (
            self.w1 * R_goal
            + self.w2 * R_safe
            + self.w3 * R_smooth
            + self.w4 * R_energy
            + self.w5 * R_progress
        )

        if collision:
            reward -= 100.0

        self.prev_action = smoothed_action.copy()

        obs = self._get_obs()

        info = {
            'tracking_error': float(tracking_error),
            'nearest_obstacle': float(d_obs),
            'collision': bool(collision)
        }

        # Continuous simulation: no automatic episode termination.
        terminated = False
        truncated = False
        
        print(f"Obstacle distance: {d_obs:.3f}")
        print("PPO observation:", obs)
        print(f"Raw PPO action: {action}")
        print(f"Scaled action: {scaled_action}")
        print(f"Smoothed action: {smoothed_action}")
        print(f"Waypoint: {self.smoothed_waypoint}")
        print(f"Safety reward: {R_safe}")
        
        
        print(
    f"Goal: {self.w1 * R_goal:.3f}, "
    f"Safety: {self.w2 * R_safe:.3f}, "
    f"Smoothness: {self.w3 * R_smooth:.3f}, "
    f"Energy: {self.w4 * R_energy:.3f}, "
    f"Progress: {self.w5 * R_progress:.3f}"
)
        step_exit = time.monotonic()
        print(
    f"Step total: {step_exit-step_entry_time:.4f}s | "
    f"Wait: {wait_end-publish_time:.4f}s | "
    f"Post-wait: {step_exit-wait_end:.4f}s"
)

        return obs, float(reward), terminated, truncated, info

    def close(self):

        self.executor.shutdown()

        self.spin_thread.join(timeout=2.0)

        self.node.destroy_node()

