"""Vazy MQTT mission -> ROS 2 A* route, status, and optional *simulation* odometry.

This node owns /navigation/plan: do NOT run the static path_publisher alongside it.
In demo_mode the vehicle is simulated; the physical controller is not enabled.
"""

import json
import math
import os
import time

import yaml
import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import SetBool

from taxi_navigation.route_planner import astar, load_map
from taxi_navigation.path_smoothing import smooth_path


STAGES = ('to_pickup', 'at_pickup', 'to_destination', 'completed')


class RideManager(Node):
    def __init__(self):
        super().__init__('ride_manager')
        self.declare_parameter('map_file', '')
        self.declare_parameter('stops_file', '')
        self.declare_parameter('demo_mode', False)
        self.declare_parameter('enable_vehicle_motion', False)
        self.declare_parameter('demo_speed', 4.0)
        self.declare_parameter('goal_tolerance', 0.35)
        self.declare_parameter('pickup_wait', 1.0)
        self.declare_parameter('max_start_distance', 1.0)

        self.demo = bool(self.get_parameter('demo_mode').value)
        self.motion_enabled = bool(self.get_parameter('enable_vehicle_motion').value)
        self.speed = float(self.get_parameter('demo_speed').value)
        self.tolerance = float(self.get_parameter('goal_tolerance').value)
        self.pickup_wait = float(self.get_parameter('pickup_wait').value)
        self.max_start_distance = float(self.get_parameter('max_start_distance').value)
        if self.speed <= 0 or self.tolerance <= 0:
            raise ValueError('demo_speed and goal_tolerance must be positive')

        map_file = self.get_parameter('map_file').value
        stops_file = self.get_parameter('stops_file').value
        if not map_file or not stops_file:
            raise ValueError('Set map_file and stops_file ROS parameters')
        self.nodes, self.graph = load_map(map_file)
        with open(stops_file, encoding='utf-8') as f:
            config = yaml.safe_load(f)
        self.stops = config['stops']
        for stop_id, node_name in self.stops.items():
            if node_name not in self.nodes:
                raise ValueError(f'Stop {stop_id} references unknown map node {node_name}')

        self.plan_pub = self.create_publisher(Path, '/navigation/plan', 10)
        self.event_pub = self.create_publisher(String, '/vazy/events', 10)
        self.create_subscription(String, '/vazy/mission', self.on_mission, 10)
        self.create_subscription(Odometry, '/odometry/filtered', self.on_odom, 10)
        self.demo_pub = (self.create_publisher(Odometry, '/odometry/filtered', 10)
                         if self.demo else None)
        self.autonomy_client = (self.create_client(SetBool, '/navigation/set_autonomy')
                                if not self.demo else None)

        self.plan = Path()
        self.plan.header.frame_id = 'odom'
        self.path_points = []
        self.pose = None
        self.last_odom = 0.0
        self.ride_id = None
        self.status = None
        self.busy = False
        self.pending_ride = None
        self.origin_node = None
        self.destination_node = None
        self.target_node = None
        self.waiting_since = None
        self.last_status_sent = 0.0
        self._demo_index = 0
        self._demo_x = 0.0
        self._demo_y = 0.0
        self._demo_yaw = 0.0
        self._demo_actual_speed = 0.0
        self._demo_tick = time.monotonic()

        state_name = 'vazy_demo_last_ride.json' if self.demo else 'vazy_last_ride.json'
        self.state_file = os.path.expanduser('~/.ros/' + state_name)
        self.restore_state()

        if self.demo:
            first = next(iter(self.nodes.values()))
            self._demo_x, self._demo_y = map(float, first)
            self.pose = (self._demo_x, self._demo_y)
            self.last_odom = time.monotonic()
            self.create_timer(0.10, self.simulate_motion)
            self.get_logger().warning('DEMO MODE: only simulated odometry; no physical control')
        elif not self.motion_enabled:
            self.get_logger().warning('Vehicle motion DISABLED (enable_vehicle_motion=false)')

        self.create_timer(0.10, self.tick)
        self.create_timer(1.0, self.publish_plan)
        self.create_timer(5.0, self.repeat_status)
        self.get_logger().info(f'Ride manager ready with {len(self.stops)} stops')

    def restore_state(self):
        try:
            with open(self.state_file, encoding='utf-8') as f:
                saved = json.load(f)
            if saved.get('rideId') and saved.get('status') in STAGES:
                self.ride_id = saved['rideId']
                self.status = saved['status']
                self.busy = self.status != 'completed'
                # Intentionally do not restart an unfinished ride after a process restart.
                if self.busy:
                    self.get_logger().warning(
                        f'Interrupted ride {self.ride_id} restored; motion NOT resumed. '
                        'Manual reset needed before accepting a new ride.'
                    )
        except FileNotFoundError:
            pass
        except (ValueError, OSError, TypeError) as err:
            self.get_logger().warning(f'Could not restore ride: {err}')

    def save_state(self):
        os.makedirs(os.path.dirname(self.state_file), exist_ok=True)
        tmp = self.state_file + '.tmp'
        with open(tmp, 'w', encoding='utf-8') as f:
            json.dump({'rideId': self.ride_id, 'status': self.status}, f)
        os.replace(tmp, self.state_file)

    def emit_event(self, event_type, ride_id, **kwargs):
        payload = {'v': 1, 'type': event_type, 'rideId': ride_id,
                   'at': int(time.time() * 1000), **kwargs}
        self.event_pub.publish(String(data=json.dumps(payload)))
        self.get_logger().info(f'{ride_id}: {event_type} {kwargs}')

    def emit_status(self, stage):
        self.status = stage
        self.save_state()
        self.emit_event('status', self.ride_id, status=stage)
        self.last_status_sent = time.monotonic()

    def repeat_status(self):
        # Resends the last stage after MQTT reconnects (backend ignores duplicates).
        if self.ride_id and self.status:
            self.emit_event('status', self.ride_id, status=self.status)

    def on_mission(self, msg):
        try:
            data = json.loads(msg.data)
            if data.get('v') != 1:
                return
            ride = data['rideId']
            origin = data['originStopId']
            destination = data['destinationStopId']
            if not all(isinstance(s, str) and s for s in (ride, origin, destination)):
                return
        except (ValueError, TypeError, KeyError, AttributeError):
            self.get_logger().warning('Malformed mission ignored')
            return

        if ride == self.ride_id:
            self.emit_event('accepted', ride)
            if self.status:
                self.emit_event('status', ride, status=self.status)
            return
        if self.busy or self.pending_ride:
            self.emit_event('refused', ride, reason='busy')
            return
        if origin not in self.stops or destination not in self.stops:
            self.emit_event('refused', ride, reason='unknown_stop')
            return
        if self.pose is None or time.monotonic() - self.last_odom > 1.0:
            self.emit_event('refused', ride, reason='not_localized')
            return
        if not self.demo and not self.motion_enabled:
            self.emit_event('refused', ride, reason='manual_mode')
            return

        start = min(self.nodes, key=lambda n: math.dist(self.nodes[n], self.pose))
        if not self.demo and math.dist(self.nodes[start], self.pose) > self.max_start_distance:
            self.emit_event('refused', ride, reason='not_localized')
            return
        pickup, dropoff = self.stops[origin], self.stops[destination]
        try:
            astar(self.nodes, self.graph, start, pickup)
            astar(self.nodes, self.graph, pickup, dropoff)
        except ValueError:
            self.emit_event('refused', ride, reason='no_route')
            return

        mission = (ride, start, pickup, dropoff)
        if self.demo:
            self.start_ride(mission)
            return

        if not self.autonomy_client.service_is_ready():
            self.emit_event('refused', ride, reason='manual_mode')
            return
        self.pending_ride = mission
        request = SetBool.Request()
        request.data = True
        future = self.autonomy_client.call_async(request)
        future.add_done_callback(self.autonomy_response)

    def autonomy_response(self, future):
        mission = self.pending_ride
        self.pending_ride = None
        if mission is None:
            return
        try:
            response = future.result()
            if response is not None and response.success:
                self.start_ride(mission)
            else:
                self.emit_event('refused', mission[0], reason='manual_mode')
        except Exception as err:
            self.get_logger().error(f'Autonomy request failed: {err}')
            self.emit_event('refused', mission[0], reason='manual_mode')

    def start_ride(self, mission):
        ride, start, pickup, dropoff = mission
        self.ride_id = ride
        self.origin_node = pickup
        self.destination_node = dropoff
        self.busy = True
        self.emit_event('accepted', ride)
        self.emit_status('to_pickup')
        self.set_route(start, pickup)
        if start == pickup and math.dist(self.nodes[pickup], self.pose) <= self.tolerance:
            self.arrived()

    def set_route(self, start, target):
        route = astar(self.nodes, self.graph, start, target)
        if len(route) == 1:
            points = [self.nodes[route[0]]]
        else:
            points = smooth_path([self.nodes[name] for name in route],
                                 corner_cut=2.4, spacing=0.1)
        self.path_points = [(float(x), float(y)) for x, y in points]
        self._demo_index = 1 if len(self.path_points) > 1 else len(self.path_points)
        self.target_node = target
        self.plan = Path()
        self.plan.header.frame_id = 'odom'
        for i, (x, y) in enumerate(self.path_points):
            prev = self.path_points[max(i - 1, 0)]
            following = self.path_points[min(i + 1, len(self.path_points) - 1)]
            yaw = math.atan2(following[1] - prev[1], following[0] - prev[0])
            p = PoseStamped()
            p.pose.position.x = x
            p.pose.position.y = y
            p.pose.orientation.z = math.sin(yaw / 2)
            p.pose.orientation.w = math.cos(yaw / 2)
            self.plan.poses.append(p)
        self.publish_plan()
        self.get_logger().info(f'{self.ride_id}: route {" -> ".join(route)}')

    def clear_route(self):
        self.path_points = []
        self.plan = Path()
        self.plan.header.frame_id = 'odom'
        self.publish_plan()

    def publish_plan(self):
        stamp = self.get_clock().now().to_msg()
        self.plan.header.stamp = stamp
        for pose in self.plan.poses:
            pose.header.stamp = stamp
            pose.header.frame_id = 'odom'
        self.plan_pub.publish(self.plan)

    def on_odom(self, odom):
        if odom.header.frame_id and odom.header.frame_id != 'odom':
            return
        self.pose = (odom.pose.pose.position.x, odom.pose.pose.position.y)
        self.last_odom = time.monotonic()

    def tick(self):
        if not self.busy:
            return
        if self.status == 'at_pickup':
            if (self.waiting_since is not None
                    and time.monotonic() - self.waiting_since >= self.pickup_wait):
                self.waiting_since = None
                self.emit_status('to_destination')
                self.set_route(self.origin_node, self.destination_node)
                if (self.pose is not None and
                        math.dist(self.pose, self.nodes[self.destination_node]) <= self.tolerance):
                    self.arrived()
            return
        if self.pose is None or time.monotonic() - self.last_odom > 1.0:
            # Local controller retains its own odom watchdog; stop sending new routes.
            return
        if self.status in ('to_pickup', 'to_destination') and self.target_node:
            if math.dist(self.pose, self.nodes[self.target_node]) <= self.tolerance:
                self.arrived()

    def arrived(self):
        if not self.busy:
            return
        if self.status == 'to_pickup':
            self.clear_route()
            self.emit_status('at_pickup')
            self.waiting_since = time.monotonic()
        elif self.status == 'to_destination':
            self.clear_route()
            self.busy = False
            self.emit_status('completed')
            if not self.demo and self.autonomy_client.service_is_ready():
                request = SetBool.Request()
                request.data = False
                self.autonomy_client.call_async(request)

    def simulate_motion(self):
        now = time.monotonic()
        dt = min(now - self._demo_tick, 0.3)
        self._demo_tick = now
        distance_left = self.speed * dt if self.busy and self.path_points else 0.0
        self._demo_actual_speed = 0.0
        while distance_left > 0 and self._demo_index < len(self.path_points):
            target_x, target_y = self.path_points[self._demo_index]
            dx, dy = target_x - self._demo_x, target_y - self._demo_y
            distance = math.hypot(dx, dy)
            if distance < 1e-8:
                self._demo_index += 1
                continue
            step = min(distance, distance_left)
            self._demo_x += dx / distance * step
            self._demo_y += dy / distance * step
            self._demo_yaw = math.atan2(dy, dx)
            self._demo_actual_speed = self.speed
            distance_left -= step
            if distance - step < 1e-8:
                self._demo_index += 1

        msg = Odometry()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'odom'
        msg.child_frame_id = 'base_link'
        msg.pose.pose.position.x = self._demo_x
        msg.pose.pose.position.y = self._demo_y
        msg.pose.pose.orientation.z = math.sin(self._demo_yaw / 2)
        msg.pose.pose.orientation.w = math.cos(self._demo_yaw / 2)
        msg.twist.twist.linear.x = self._demo_actual_speed
        self.demo_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = RideManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.clear_route()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
