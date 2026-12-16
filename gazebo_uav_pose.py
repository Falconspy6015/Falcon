#!/usr/bin/env python3

import rclpy

from rclpy.node import Node
from geometry_msgs.msg import PoseStamped

from gz.transport13 import Node as GazeboNode
from gz.msgs10.pose_v_pb2 import Pose_V


class GazeboUAVPose(Node):

    def __init__(self):
        super().__init__('gazebo_uav_pose')

        self.publisher = self.create_publisher(
            PoseStamped,
            '/gazebo/uav/pose',
            10
        )

        # Gazebo Transport subscriber
        self.gz_node = GazeboNode()

        self.gz_topic = '/world/default/pose/info'

        subscribed = self.gz_node.subscribe(
            Pose_V,
            self.gz_topic,
            self.pose_callback
        )

        if not subscribed:
            self.get_logger().error(
                f'Failed to subscribe to {self.gz_topic}'
            )
        else:
            self.get_logger().info(
                f'Subscribed to {self.gz_topic}'
            )

    def pose_callback(self, msg):

        for pose in msg.pose:

            if pose.name == 'f450_0':

                ros_msg = PoseStamped()

                ros_msg.header.stamp = self.get_clock().now().to_msg()
                ros_msg.header.frame_id = 'map'

                ros_msg.pose.position.x = pose.position.x
                ros_msg.pose.position.y = pose.position.y
                ros_msg.pose.position.z = pose.position.z

                ros_msg.pose.orientation.x = pose.orientation.x
                ros_msg.pose.orientation.y = pose.orientation.y
                ros_msg.pose.orientation.z = pose.orientation.z
                ros_msg.pose.orientation.w = pose.orientation.w

                self.publisher.publish(ros_msg)

                return


def main(args=None):

    rclpy.init(args=args)

    node = GazeboUAVPose()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
