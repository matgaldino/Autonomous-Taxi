import time

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Twist
from sensor_msgs.msg import Joy
from std_srvs.srv import SetBool


class ControlMux(Node):
    def __init__(self):
        super().__init__('control_mux')

        self.autonomous = False
        self.deadman_pressed = False

        self.manual_cmd = Twist()
        self.auto_cmd = Twist()

        self.last_manual = None
        self.last_auto = None
        self.last_joy = None

        self.command_timeout = 0.3
        self.joy_timeout = 0.5

        self.publisher = self.create_publisher(
            Twist, '/cmd_vel', 10
        )

        self.create_subscription(
            Twist, '/manual/cmd_vel',
            self.manual_callback, 10
        )

        self.create_subscription(
            Twist, '/navigation/cmd_vel',
            self.auto_callback, 10
        )

        self.create_subscription(
            Joy, '/joy',
            self.joy_callback, 10
        )

        self.create_service(
            SetBool,
            '/navigation/set_autonomy',
            self.set_autonomy
        )

        self.create_timer(0.05, self.update)

        self.get_logger().info(
            'Control mux started — MANUAL mode'
        )

    def fresh(self, timestamp, timeout):
        return (
            timestamp is not None
            and time.monotonic() - timestamp <= timeout
        )

    def manual_callback(self, msg):
        self.manual_cmd = msg
        self.last_manual = time.monotonic()

    def auto_callback(self, msg):
        self.auto_cmd = msg
        self.last_auto = time.monotonic()

    def joy_callback(self, msg):
        if len(msg.buttons) <= 4:
            return

        self.last_joy = time.monotonic()
        self.deadman_pressed = bool(msg.buttons[4])

        if self.deadman_pressed and self.autonomous:
            self.autonomous = False
            self.last_manual = None
            self.publisher.publish(Twist())

            self.get_logger().warning(
                'Manual override — autonomy disabled'
            )

    def set_autonomy(self, request, response):
        if not request.data:
            self.autonomous = False
            self.publisher.publish(Twist())
            response.success = True
            response.message = 'Manual mode enabled'
            return response

        if not self.fresh(self.last_joy, self.joy_timeout):
            response.success = False
            response.message = 'Gamepad unavailable'
            return response

        if self.deadman_pressed:
            response.success = False
            response.message = 'Release deadman first'
            return response

        if not self.fresh(self.last_auto, self.command_timeout):
            response.success = False
            response.message = 'Autonomous commands unavailable'
            return response

        self.autonomous = True
        response.success = True
        response.message = 'Autonomous mode enabled'

        return response

    def update(self):
        joy_ok = self.fresh(self.last_joy, self.joy_timeout)

        if self.autonomous:
            auto_ok = self.fresh(
                self.last_auto, self.command_timeout
            )

            if not joy_ok or not auto_ok:
                self.autonomous = False
                self.last_manual = None
                self.publisher.publish(Twist())

                self.get_logger().warning(
                    'Autonomy disabled — communication timeout'
                )
                return

            cmd = self.auto_cmd

        elif (
            joy_ok
            and self.deadman_pressed
            and self.fresh(self.last_manual, self.command_timeout)
        ):
            cmd = self.manual_cmd

        else:
            cmd = Twist()

        self.publisher.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = ControlMux()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.publisher.publish(Twist())
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()