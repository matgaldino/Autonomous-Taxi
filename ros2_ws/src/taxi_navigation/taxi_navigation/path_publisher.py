import math

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped

from taxi_navigation.route_planner import load_map, astar
from taxi_navigation.path_smoothing import smooth_path


class PathPublisher(Node):
    def __init__(self):
        super().__init__('path_publisher')

        self.declare_parameter('map_file', '')
        self.declare_parameter('start', 'embarque_a')
        self.declare_parameter('goal', 'destino_c')

        filename = self.get_parameter('map_file').value
        start = self.get_parameter('start').value
        goal = self.get_parameter('goal').value

        nodes, graph = load_map(filename)
        route = astar(nodes, graph, start, goal)
        points = smooth_path(
            [nodes[name] for name in route],
            corner_cut=2.4,
            spacing=0.1
        )

        self.path = Path()
        self.path.header.frame_id = 'odom'

        for i, (x, y) in enumerate(points):
            pose = PoseStamped()

            pose.pose.position.x = float(x)
            pose.pose.position.y = float(y)

            previous = points[max(i - 1, 0)]
            following = points[min(i + 1, len(points) - 1)]

            dx = following[0] - previous[0]
            dy = following[1] - previous[1]

            yaw = math.atan2(dy, dx)

            pose.pose.orientation.z = math.sin(yaw / 2)
            pose.pose.orientation.w = math.cos(yaw / 2)

            self.path.poses.append(pose)

        self.publisher = self.create_publisher(
            Path, '/navigation/plan', 10
        )

        self.create_timer(1.0, self.publish_path)

        self.get_logger().info(
            f'Route: {" -> ".join(route)}'
        )

    def publish_path(self):
        stamp = self.get_clock().now().to_msg()
        self.path.header.stamp = stamp

        for pose in self.path.poses:
            pose.header.stamp = stamp
            pose.header.frame_id = 'odom'

        self.publisher.publish(self.path)


def main(args=None):
    rclpy.init(args=args)
    node = PathPublisher()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()