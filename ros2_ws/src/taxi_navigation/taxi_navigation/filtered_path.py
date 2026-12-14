import math
from collections import deque

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import PoseStamped


class FilteredPath(Node):

    def __init__(self):
        super().__init__('filtered_path')

        self.poses = deque(maxlen=2000)

        self.publisher = self.create_publisher(
            Path, '/odometry/filtered_path', 10
        )

        self.create_subscription(
            Odometry,
            '/odometry/filtered',
            self.odom_callback,
            qos_profile_sensor_data
        )

        self.create_timer(0.5, self.publish_path)

    def odom_callback(self, msg):
        if msg.header.frame_id != 'odom':
            return

        pose = PoseStamped()
        pose.header = msg.header
        pose.pose = msg.pose.pose

        if self.poses:
            previous = self.poses[-1].pose.position
            current = pose.pose.position

            if math.hypot(
                current.x - previous.x,
                current.y - previous.y
            ) < 0.02:
                return

        self.poses.append(pose)

    def publish_path(self):
        if not self.poses:
            return

        path = Path()
        path.header.frame_id = 'odom'
        path.header.stamp = self.get_clock().now().to_msg()
        path.poses = list(self.poses)

        self.publisher.publish(path)


def main(args=None):
    rclpy.init(args=args)
    node = FilteredPath()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()