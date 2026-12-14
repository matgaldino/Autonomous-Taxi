import math

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Path, Odometry
from geometry_msgs.msg import Twist


class PathFollower(Node):

    def __init__(self):
        super().__init__('path_follower')

        self.declare_parameter('lookahead', 0.5)
        self.declare_parameter('wheelbase', 0.257)
        self.declare_parameter('max_steering_angle', 0.45)
        self.declare_parameter('throttle', 0.30)
        self.declare_parameter('goal_tolerance', 0.15)

        self.lookahead = self.get_parameter('lookahead').value
        self.wheelbase = self.get_parameter('wheelbase').value
        self.max_steering = self.get_parameter('max_steering_angle').value
        self.throttle = self.get_parameter('throttle').value
        self.goal_tolerance = self.get_parameter('goal_tolerance').value

        self.points = []
        self.goal_reached = False
        self.pose = None
        self.last_odom = None

        self.create_subscription(
            Path, '/navigation/plan', self.path_callback, 10
        )

        # Separate test topic: does not control the real vehicle
        self.create_subscription(
            Odometry, '/navigation/test_odom', self.odom_callback, 10
        )

        self.publisher = self.create_publisher(
            Twist, '/navigation/cmd_vel', 10
        )

        self.create_timer(0.1, self.control_callback)

    def path_callback(self, msg):
        if msg.header.frame_id != 'odom':
            return

        new_points = [
            (pose.pose.position.x, pose.pose.position.y)
            for pose in msg.poses
        ]

        if new_points != self.points:
            self.points = new_points
            self.goal_reached = False

    def odom_callback(self, msg):
        if msg.header.frame_id != 'odom':
            return

        p = msg.pose.pose.position
        q = msg.pose.pose.orientation

        yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y**2 + q.z**2)
        )

        self.pose = (p.x, p.y, yaw)
        self.last_odom = self.get_clock().now()

    def find_target(self, x, y):
        # Find closest projection onto the path
        best_distance = math.inf
        best_progress = 0.0
        progress = 0.0

        for a, b in zip(self.points, self.points[1:]):
            dx = b[0] - a[0]
            dy = b[1] - a[1]
            length = math.hypot(dx, dy)

            if length < 1e-9:
                continue

            t = max(0.0, min(1.0,
                ((x - a[0]) * dx + (y - a[1]) * dy) / length**2
            ))

            px = a[0] + t * dx
            py = a[1] + t * dy

            distance = (x - px)**2 + (y - py)**2

            if distance < best_distance:
                best_distance = distance
                best_progress = progress + t * length

            progress += length

        # Select a point ahead along the path
        target_progress = best_progress + self.lookahead
        progress = 0.0

        for a, b in zip(self.points, self.points[1:]):
            length = math.dist(a, b)

            if length < 1e-9:
                continue

            if target_progress <= progress + length:
                t = (target_progress - progress) / length

                return (
                    a[0] + t * (b[0] - a[0]),
                    a[1] + t * (b[1] - a[1])
                )

            progress += length

        return self.points[-1]

    def control_callback(self):
        cmd = Twist()

        # Stop if path or odometry is unavailable
        if not self.points or self.pose is None:
            self.publisher.publish(cmd)
            return

        age = (
            self.get_clock().now() - self.last_odom
        ).nanoseconds / 1e9

        if age > 0.5:
            self.publisher.publish(cmd)
            return

        x, y, yaw = self.pose
        goal_x, goal_y = self.points[-1]

        if self.goal_reached:
            self.publisher.publish(cmd)
            return

        # Check if vehicle passed the goal
        passed_goal = False

        if len(self.points) >= 2:
            prev_x, prev_y = self.points[-2]

            dx = goal_x - prev_x
            dy = goal_y - prev_y

            passed_goal = (
                dx * dx + dy * dy > 1e-9
                and (x - goal_x) * dx + (y - goal_y) * dy >= 0
            )

        distance = math.hypot(goal_x - x, goal_y - y)

        if distance < self.goal_tolerance or passed_goal:
            self.goal_reached = True

            self.get_logger().info('Destination reached — stopping')

            self.publisher.publish(cmd)
            return

        tx, ty = self.find_target(x, y)

        dx = tx - x
        dy = ty - y

        # Target position in the vehicle coordinate frame
        local_x = math.cos(yaw) * dx + math.sin(yaw) * dy

        if local_x <= 0.0:
            self.goal_reached = True
            self.get_logger().warning('Target behind vehicle — stopping')
            self.publisher.publish(cmd)
            return
        local_y = -math.sin(yaw) * dx + math.cos(yaw) * dy

        distance_sq = max(dx**2 + dy**2, 1e-6)

        curvature = 2.0 * local_y / distance_sq
        steering_angle = math.atan(self.wheelbase * curvature)

        # Our STM32 bridge expects normalized steering commands
        steering = steering_angle / self.max_steering
        steering = max(-0.7, min(0.7, steering))

        # Reduce throttle during turns
        throttle = max(
            0.15,
            self.throttle * (1.0 - abs(steering))
        )

        # Slow down near the destination
        if distance < 1.5:
            throttle = min(throttle, 0.15)

        cmd.linear.x = throttle
        cmd.angular.z = steering

        self.publisher.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = PathFollower()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()