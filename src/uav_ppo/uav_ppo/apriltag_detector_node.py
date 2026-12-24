#!/usr/bin/env python3

"""Detect the UGV's AprilTag from the F450 downward-facing camera."""

import math

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Bool


def _image_to_gray(msg):
    """Convert a common ROS image encoding to an OpenCV grayscale image."""
    encodings = {
        'mono8': (1, None),
        'rgb8': (3, cv2.COLOR_RGB2GRAY),
        'bgr8': (3, cv2.COLOR_BGR2GRAY),
        'rgba8': (4, cv2.COLOR_RGBA2GRAY),
        'bgra8': (4, cv2.COLOR_BGRA2GRAY),
    }
    if msg.encoding not in encodings:
        raise ValueError(f'Unsupported image encoding: {msg.encoding}')

    channels, conversion = encodings[msg.encoding]
    row_bytes = msg.width * channels
    if msg.step < row_bytes:
        raise ValueError('Image step is smaller than the encoded row width')

    raw = np.frombuffer(msg.data, dtype=np.uint8)
    required_bytes = msg.height * msg.step
    if raw.size < required_bytes:
        raise ValueError('Image data is shorter than height * step')

    rows = raw[:required_bytes].reshape(msg.height, msg.step)
    pixels = rows[:, :row_bytes]
    if channels == 1:
        return pixels.reshape(msg.height, msg.width)

    pixels = pixels.reshape(msg.height, msg.width, channels)
    return cv2.cvtColor(pixels, conversion)


def _rotation_to_quaternion(rotation):
    """Convert a 3x3 rotation matrix to an (x, y, z, w) quaternion."""
    trace = float(np.trace(rotation))
    if trace > 0.0:
        scale = math.sqrt(trace + 1.0) * 2.0
        w = 0.25 * scale
        x = (rotation[2, 1] - rotation[1, 2]) / scale
        y = (rotation[0, 2] - rotation[2, 0]) / scale
        z = (rotation[1, 0] - rotation[0, 1]) / scale
    elif rotation[0, 0] > rotation[1, 1] and rotation[0, 0] > rotation[2, 2]:
        scale = math.sqrt(1.0 + rotation[0, 0] - rotation[1, 1] - rotation[2, 2]) * 2.0
        w = (rotation[2, 1] - rotation[1, 2]) / scale
        x = 0.25 * scale
        y = (rotation[0, 1] + rotation[1, 0]) / scale
        z = (rotation[0, 2] + rotation[2, 0]) / scale
    elif rotation[1, 1] > rotation[2, 2]:
        scale = math.sqrt(1.0 + rotation[1, 1] - rotation[0, 0] - rotation[2, 2]) * 2.0
        w = (rotation[0, 2] - rotation[2, 0]) / scale
        x = (rotation[0, 1] + rotation[1, 0]) / scale
        y = 0.25 * scale
        z = (rotation[1, 2] + rotation[2, 1]) / scale
    else:
        scale = math.sqrt(1.0 + rotation[2, 2] - rotation[0, 0] - rotation[1, 1]) * 2.0
        w = (rotation[1, 0] - rotation[0, 1]) / scale
        x = (rotation[0, 2] + rotation[2, 0]) / scale
        y = (rotation[1, 2] + rotation[2, 1]) / scale
        z = 0.25 * scale

    quaternion = np.array([x, y, z, w], dtype=np.float64)
    return quaternion / np.linalg.norm(quaternion)


class AprilTagDetectorNode(Node):
    """Publish a detected AprilTag pose in the camera optical frame."""

    def __init__(self):
        super().__init__('apriltag_detector')

        self.declare_parameter('image_topic', '/f450/rgbd/image')
        self.declare_parameter('camera_info_topic', '/f450/rgbd/camera_info')
        self.declare_parameter('tag_id', 0)
        self.declare_parameter('tag_size_m', 0.16)
        self.declare_parameter('camera_optical_frame', 'f450_rgbd_optical_frame')
        self.declare_parameter('pose_topic', '/apriltag/pose_camera')
        self.declare_parameter('detected_topic', '/apriltag/detected')
        self.declare_parameter('debug_image_topic', '/apriltag/debug_image')

        self.image_topic = self.get_parameter('image_topic').value
        self.camera_info_topic = self.get_parameter('camera_info_topic').value
        self.tag_id = int(self.get_parameter('tag_id').value)
        self.tag_size = float(self.get_parameter('tag_size_m').value)
        self.camera_frame = self.get_parameter('camera_optical_frame').value

        if self.tag_size <= 0.0:
            raise ValueError('tag_size_m must be positive')

        self.camera_matrix = None
        self.distortion = None
        self.camera_info_dimensions = None

        self.dictionary = cv2.aruco.getPredefinedDictionary(
            cv2.aruco.DICT_APRILTAG_36h11
        )
        if hasattr(cv2.aruco, 'DetectorParameters'):
            self.detector_parameters = cv2.aruco.DetectorParameters()
        else:
            self.detector_parameters = cv2.aruco.DetectorParameters_create()

        self.aruco_detector = None
        if hasattr(cv2.aruco, 'ArucoDetector'):
            self.aruco_detector = cv2.aruco.ArucoDetector(
                self.dictionary,
                self.detector_parameters,
            )

        self.detected_pub = self.create_publisher(
            Bool,
            self.get_parameter('detected_topic').value,
            10,
        )
        self.pose_pub = self.create_publisher(
            PoseStamped,
            self.get_parameter('pose_topic').value,
            10,
        )
        self.debug_image_pub = self.create_publisher(
            Image,
            self.get_parameter('debug_image_topic').value,
            10,
        )

        self.camera_info_sub = self.create_subscription(
            CameraInfo,
            self.camera_info_topic,
            self._camera_info_callback,
            qos_profile_sensor_data,
        )
        self.image_sub = self.create_subscription(
            Image,
            self.image_topic,
            self._image_callback,
            qos_profile_sensor_data,
        )

        self.get_logger().info(
            f'Detecting AprilTag 36h11 ID {self.tag_id} from {self.image_topic}; '
            f'tag size {self.tag_size:.3f} m'
        )

    def _camera_info_callback(self, msg):
        matrix = np.asarray(msg.k, dtype=np.float64).reshape(3, 3)
        if matrix[0, 0] <= 0.0 or matrix[1, 1] <= 0.0:
            return

        self.camera_matrix = matrix
        self.distortion = (
            np.asarray(msg.d, dtype=np.float64) if msg.d else None
        )
        self.camera_info_dimensions = (msg.width, msg.height)

    def _scaled_camera_matrix(self, width, height):
        matrix = self.camera_matrix.copy()
        info_width, info_height = self.camera_info_dimensions
        if info_width > 0 and info_height > 0:
            scale_x = width / float(info_width)
            scale_y = height / float(info_height)
            matrix[0, :] *= scale_x
            matrix[1, :] *= scale_y
            matrix[2, 2] = 1.0
        return matrix

    def _detect(self, gray):
        if self.aruco_detector is not None:
            return self.aruco_detector.detectMarkers(gray)
        return cv2.aruco.detectMarkers(
            gray,
            self.dictionary,
            parameters=self.detector_parameters,
        )

    def _publish_detected(self, value):
        msg = Bool()
        msg.data = bool(value)
        self.detected_pub.publish(msg)

    def _publish_debug_image(self, source_msg, gray, corners=None, tag_ids=None):
        debug = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
        if corners is not None and tag_ids is not None:
            cv2.aruco.drawDetectedMarkers(debug, corners, tag_ids)

        output = Image()
        output.header = source_msg.header
        output.height, output.width = debug.shape[:2]
        output.encoding = 'bgr8'
        output.is_bigendian = 0
        output.step = output.width * 3
        output.data = debug.tobytes()
        self.debug_image_pub.publish(output)

    def _image_callback(self, msg):
        try:
            gray = _image_to_gray(msg)
        except (ValueError, cv2.error) as error:
            self._publish_detected(False)
            self.get_logger().warning(f'Could not decode camera image: {error}')
            return

        corners, ids, _ = self._detect(gray)
        if ids is None or self.camera_matrix is None:
            self._publish_detected(False)
            self._publish_debug_image(msg, gray)
            return

        flat_ids = ids.reshape(-1)
        candidates = [index for index, marker_id in enumerate(flat_ids)
                      if int(marker_id) == self.tag_id]
        if not candidates:
            self._publish_detected(False)
            self._publish_debug_image(msg, gray)
            return

        # If more than one matching tag is visible, use the largest image area.
        index = max(
            candidates,
            key=lambda candidate: abs(cv2.contourArea(corners[candidate][0])),
        )
        image_points = corners[index].reshape(4, 2).astype(np.float64)
        half_size = self.tag_size / 2.0
        object_points = np.array([
            [-half_size, half_size, 0.0],
            [half_size, half_size, 0.0],
            [half_size, -half_size, 0.0],
            [-half_size, -half_size, 0.0],
        ], dtype=np.float64)

        camera_matrix = self._scaled_camera_matrix(msg.width, msg.height)
        try:
            success, rotation_vector, translation_vector = cv2.solvePnP(
                object_points,
                image_points,
                camera_matrix,
                self.distortion,
                flags=cv2.SOLVEPNP_IPPE_SQUARE,
            )
        except cv2.error as error:
            self._publish_detected(False)
            self.get_logger().warning(f'AprilTag pose estimation failed: {error}')
            self._publish_debug_image(msg, gray)
            return

        translation = translation_vector.reshape(3)
        if not success or not np.isfinite(translation).all() or translation[2] <= 0.0:
            self._publish_detected(False)
            self._publish_debug_image(msg, gray)
            return

        rotation, _ = cv2.Rodrigues(rotation_vector)
        quaternion = _rotation_to_quaternion(rotation)

        pose_msg = PoseStamped()
        pose_msg.header = msg.header
        # solvePnP returns OpenCV optical coordinates: right, down, forward.
        pose_msg.header.frame_id = self.camera_frame
        pose_msg.pose.position.x = float(translation[0])
        pose_msg.pose.position.y = float(translation[1])
        pose_msg.pose.position.z = float(translation[2])
        pose_msg.pose.orientation.x = float(quaternion[0])
        pose_msg.pose.orientation.y = float(quaternion[1])
        pose_msg.pose.orientation.z = float(quaternion[2])
        pose_msg.pose.orientation.w = float(quaternion[3])

        self._publish_detected(True)
        self.pose_pub.publish(pose_msg)
        self._publish_debug_image(msg, gray, [corners[index]], ids[index:index + 1])


def main(args=None):
    rclpy.init(args=args)
    node = AprilTagDetectorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
