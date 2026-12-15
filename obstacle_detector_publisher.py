#!/usr/bin/env python3

import rclpy
import numpy as np
from sklearn.cluster import DBSCAN
import time
import threading

from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from geometry_msgs.msg import PointStamped, PoseStamped
from std_msgs.msg import Float32


class ObstacleDetector(Node):

    def __init__(self):
        super().__init__('obstacle_detector')

        self.uav_position = None
        self.uav_orientation = None

        self.pointcloud_subscription = self.create_subscription(
            PointCloud2,
            '/f450/rgbd/points',
            self.pointcloud_callback,
            10
        )

        self.pose_subscription = self.create_subscription(
            PoseStamped,
            '/gazebo/uav/pose',
            self.pose_callback,
            10
        )
        '''

        self.publisher_base = self.create_publisher(
            PointStamped,
            '/nearest_obstacle_point',
            10
        )

        self.publisher_map = self.create_publisher(
            PointStamped,
            '/nearest_obstacle_point_map',
            10
        )
        '''
        
        self.obstacle_map_pub = self.create_publisher(
            PointStamped,
            '/nearest_obstacle_point_map',
            10
        )
        
        self.radius_pub = self.create_publisher(
    Float32,
    '/nearest_obstacle_radius',
    10
)

        self.get_logger().info('Obstacle detector started')
        
        self.previous_cloud_stamp = None
        self.pose_lock = threading.Lock()
        self.last_valid_center = None
        self.last_valid_radius = None
        self.last_valid_time = None
        
    def publish_last_valid_if_recent(self, stamp, max_age=0.5):
        if (
            self.last_valid_center is None
            or self.last_valid_radius is None
            or self.last_valid_time is None
        ):
            return
        if (time.monotonic() - self.last_valid_time) > max_age:
            return

        center_msg = PointStamped()
        center_msg.header.stamp = stamp
        center_msg.header.frame_id = 'map'
        center_msg.point.x = float(self.last_valid_center[0])
        center_msg.point.y = float(self.last_valid_center[1])
        center_msg.point.z = float(self.last_valid_center[2])
        self.obstacle_map_pub.publish(center_msg)

        radius_msg = Float32()
        radius_msg.data = float(self.last_valid_radius)
        self.radius_pub.publish(radius_msg)

    def pose_callback(self, msg):

        p = msg.pose.position
        q = msg.pose.orientation

        pos = np.array(
            [p.x, p.y, p.z],
            dtype=np.float64
        )
        quat = np.array(
            [q.x, q.y, q.z, q.w],
            dtype=np.float64
        )
        with self.pose_lock:
            self.uav_position = pos
            self.uav_orientation = quat

    def rotate_vector(self, vector, quaternion):

        q = quaternion / np.linalg.norm(quaternion)

        q_vec = q[:3]
        q_w = q[3]

        rotated = vector + 2.0 * np.cross(
            q_vec,
            np.cross(q_vec, vector) + q_w * vector
        )

        return rotated
        
    def fit_sphere_least_squares(self, pts: np.ndarray, min_radius: float = 0.05, max_radius: float = 5.0):
        pts = np.asarray(pts, dtype=np.float64)
        if pts.ndim != 2 or pts.shape[0] == 0 or pts.shape[1] != 3:
            return np.zeros(3, dtype=np.float64), float(min_radius)
        finite_mask = np.isfinite(pts).all(axis=1)
        pts = pts[finite_mask]
        if len(pts) == 0:
            return np.zeros(3, dtype=np.float64), float(min_radius)
        fallback_center = np.mean(pts, axis=0)
        dists_from_mean = np.linalg.norm(pts - fallback_center, axis=1) if len(pts) > 0 else np.array([0.0])
        fallback_radius = float(np.median(dists_from_mean)) if len(pts) > 0 else 0.0
        fallback_radius = float(np.clip(np.median(dists_from_mean), min_radius, max_radius))
        # pts: (N, 3) float array in a single frame (e.g., cluster_points_map)
        if len(pts) < 6:
            return fallback_center, fallback_radius

        A = np.column_stack([
            2.0 * pts[:, 0],
            2.0 * pts[:, 1],
            2.0 * pts[:, 2],
            np.ones(len(pts), dtype=np.float64),
        ])
        b = np.sum(pts.astype(np.float64) ** 2, axis=1)
        
        try:
            sol, _, rank, _ = np.linalg.lstsq(A, b, rcond=None)
        except np.linalg.LinAlgError:
            return fallback_center, fallback_radius
            
        if rank < 4 or not np.all(np.isfinite(sol)):
            return fallback_center, fallback_radius
        center = sol[:3]
        r_sq = sol[3] + np.dot(center, center)

        if not np.all(np.isfinite(center)) or not np.isfinite(r_sq) or r_sq <= 1e-6:
            return fallback_center, fallback_radius
            
        radius = float(np.sqrt(r_sq))
        if not np.isfinite(radius) or not (min_radius <= radius <= max_radius):
            return fallback_center, fallback_radius

        return center, radius

    def pointcloud_callback(self, msg):
    
    
        start_time= time.perf_counter()
        t0 = time.perf_counter()
        points = point_cloud2.read_points(
            msg,
            field_names=('x', 'y', 'z'),
            skip_nans=True
        )
        
        current_stamp = (
    msg.header.stamp.sec +
    msg.header.stamp.nanosec * 1e-9
)

        if self.previous_cloud_stamp is not None:
            self.get_logger().info(
        f'Cloud interval: {current_stamp - self.previous_cloud_stamp:.4f}s'
    )
        self.previous_cloud_stamp = current_stamp

        points = np.column_stack((
    points['x'],
    points['y'],
    points['z']
)).astype(np.float32, copy=False)

        # Remove NaN and infinite values
        points = points[np.isfinite(points).all(axis=1)]
        
        t1 = time.perf_counter()

        if len(points) == 0:
            self.publish_last_valid_if_recent(msg.header.stamp)
            self.get_logger().warning('RETURN: Point cloud contains no valid points')
            return
            
        with self.pose_lock:
            if self.uav_position is None or self.uav_orientation is None:
                pos_ok = self.uav_position is not None
                ori_ok = self.uav_orientation is not None
                uav_pos = None
                uav_quat=None
            else:
                pos_ok = True
                ori_ok = True
                uav_pos = self.uav_position.copy()
                uav_quat = self.uav_orientation.copy()
                
        if not (pos_ok and ori_ok):
            self.get_logger().warning(
                f'RETURN: Missing UAV data | '
                f'Position: {pos_ok} | '
                f'Orientation: {ori_ok}'
            )
            return

        # ---------------------------------
        # 1. Camera -> base_link
        # ---------------------------------

        points_base = points + np.array([0.10, 0.0, 0.03] , dtype = np.float32)

        # Remove points too close to the camera
        distances = np.linalg.norm(points_base, axis=1)
        range_mask = (distances > 0.2) & (distances <= 8.0)
        points_base = points_base[range_mask]

        if len(points_base) == 0:
            self.publish_last_valid_if_recent(msg.header.stamp)
            self.get_logger().warning('RETURN: Point cloud contains no valid points')
            self.get_logger().warning(
        'RETURN: No points remaining after camera-distance filtering')
            return

        # ---------------------------------
        # 2. base_link -> map
        # ---------------------------------

        q = uav_quat / np.linalg.norm(uav_quat)

        q_vec = q[:3]
        q_w = q[3]

        points_map = points_base + 2.0 * np.cross(
            q_vec,
            np.cross(q_vec, points_base) + q_w * points_base
        )

        # Convert relative vectors into absolute map positions
        absolute_points_map = uav_pos + points_map

        # ---------------------------------
        # 3. Ground filtering
        # ---------------------------------

        ground_mask = absolute_points_map[:, 2] > 0.15

        points_base = points_base[ground_mask]
        points_map = points_map[ground_mask]
        
        t2 = time.perf_counter()

        if len(points_map) == 0:
            self.publish_last_valid_if_recent(msg.header.stamp)
            self.get_logger().warning('RETURN: Point cloud contains no valid points')
            self.get_logger().warning(
        'RETURN: No points remaining after ground filtering'
    )
            return
            
        self.get_logger().info(
    f'Points after ground filtering: {len(points_map)}'
)

        # ---------------------------------
        # 4. Voxel downsampling
        # ---------------------------------

        voxel_size = 0.05

        voxel_indices = np.floor(
            points_base / voxel_size
        ).astype(np.int32)

        unique_voxels, inverse = np.unique(
            voxel_indices,
            axis=0,
            return_inverse=True
        )

        voxel_count = len(unique_voxels)

        points_base_down = np.column_stack([
            np.bincount(inverse, weights=points_base[:, i],
                        minlength=voxel_count) /
            np.bincount(inverse, minlength=voxel_count)
            for i in range(3)
        ])
        
        
        self.get_logger().info(
    f'Points after downsampling: {len(points_base_down)}'
)
        t3 = time.perf_counter()

        # ---------------------------------
        # 5. Transform downsampled points
        # ---------------------------------

        points_map_down = points_base_down + 2.0 * np.cross(
            q_vec,
            np.cross(q_vec, points_base_down) + q_w * points_base_down
        )

        # ---------------------------------
        # 6. Cluster detection
        # ---------------------------------

        clustering = DBSCAN(
            eps=0.25,
            min_samples=10
        ).fit(points_base_down)
        
        t4 = time.perf_counter()
        

        labels = clustering.labels_
        
        

        # -1 represents noise
        valid_labels = labels[labels != -1]

        if len(valid_labels) == 0:
            self.publish_last_valid_if_recent(msg.header.stamp)
            self.get_logger().warning('RETURN: Point cloud contains no valid points')
            self.get_logger().warning(
        f'RETURN: DBSCAN found no valid clusters | '
        f'Input points: {len(points_base_down)} | '
        f'Noise points: {len(labels)}'
    )
            return

        # Find the nearest valid cluster
        nearest_cluster = None
        nearest_distance = float('inf')

        for label in np.unique(valid_labels):

            cluster_indices = np.where(labels == label)[0]

            cluster_points = points_map_down[cluster_indices]

            distances = np.linalg.norm(cluster_points, axis=1)

            cluster_nearest = np.min(distances)

            if cluster_nearest < nearest_distance:
                nearest_distance = cluster_nearest
                nearest_cluster = cluster_indices

        # ---------------------------------
        # 7. Select nearest point in cluster
        # ---------------------------------

        cluster_points_base = points_base_down[nearest_cluster]
        cluster_points_map = points_map_down[nearest_cluster]
        center_map, obstacle_radius = self.fit_sphere_least_squares(cluster_points_map)
        abs_center_map = uav_pos + np.asarray(center_map, dtype=np.float64)
        self.last_valid_center = abs_center_map.copy()
        self.last_valid_radius = float(obstacle_radius)
        self.last_valid_time = time.monotonic()
        
        distances_from_uav = np.linalg.norm(
    cluster_points_map,
    axis=1
)
        distances = np.linalg.norm(cluster_points_map, axis=1)

        nearest_idx = int(np.argmin(distances_from_uav))

        point_base =  cluster_points_base[nearest_idx]
        point_map = cluster_points_map[nearest_idx]
        
        t5 = time.perf_counter()

        nearest_distance = float(distances_from_uav[nearest_idx])	

        # ---------------------------------
        # 8. Publish base_link vector
        # ---------------------------------

        msg_base = PointStamped()

        msg_base.header.stamp = msg.header.stamp
        msg_base.header.frame_id = 'base_link'

        msg_base.point.x = float(point_base[0])
        msg_base.point.y = float(point_base[1])
        msg_base.point.z = float(point_base[2])

        #self.publisher_base.publish(msg_base)

        # ---------------------------------
        # 9. Publish map-relative vector
        # ---------------------------------

        msg_map = PointStamped()

        msg_map.header.stamp = msg.header.stamp
        msg_map.header.frame_id = 'map'

        msg_map.point.x = float(point_map[0])
        msg_map.point.y = float(point_map[1])
        msg_map.point.z = float(point_map[2])

        #self.publisher_map.publish(msg_map)
        
        # Publish sphere centre
        center_msg = PointStamped()
        center_msg.header.stamp = msg.header.stamp
        center_msg.header.frame_id = 'map'
        
        center_msg.point.x = float(abs_center_map[0])
        center_msg.point.y = float(abs_center_map[1])
        center_msg.point.z = float(abs_center_map[2])
        
        self.obstacle_map_pub.publish(center_msg)
        
        # Publish sphere radius
        radius_msg = Float32()
        radius_msg.data = float(obstacle_radius)
        
        self.radius_pub.publish(radius_msg)
        
        t6 = time.perf_counter()
        
        processing_time = time.perf_counter() - start_time

        self.get_logger().info(
            f'Point cloud processing time: {processing_time:.4f}s'
        )

        # ---------------------------------
        # 10. Logging
        # ---------------------------------

        self.get_logger().info(
            f'Clusters: {len(np.unique(valid_labels))} | '
            f'Nearest distance: {nearest_distance:.3f} m | '
            f'Sphere radius: {obstacle_radius:.3f} m | '
            f'AbsCenter : {abs_center_map}'
            f'Relative Center: {center_map} '
        )
        
        self.get_logger().info(
    f'\n========== PROCESSING TIME ==========\n'
    f'PointCloud2 reading + filtering: {t1-t0:.4f}s\n'
    f'Transformation + ground filtering: {t2-t1:.4f}s\n'
    f'Voxel downsampling: {t3-t2:.4f}s\n'
    f'DBSCAN clustering: {t4-t3:.4f}s\n'
    f'Nearest cluster selection: {t5-t4:.4f}s\n'
    f'Publishing: {t6-t5:.4f}s\n'
    f'TOTAL: {t6-t0:.4f}s'
)


def main(args=None):

    rclpy.init(args=args)

    node = ObstacleDetector()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
