import json
import math
import os
import time

import paho.mqtt.client as mqtt
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import String


BASE = "vazy/v1/vehicles/vazy-1/"


class MqttBridge(Node):
    def __init__(self):
        super().__init__("mqtt_bridge")

        self.mission_pub = self.create_publisher(
            String, "/vazy/mission", 10
        )
        self.events_sub = self.create_subscription(
            String, "/vazy/events", self.on_event, 10
        )
        self.odom_sub = self.create_subscription(
            Odometry, "/odometry/filtered", self.on_odom, 10
        )

        self.last_odom = None

        self.client = mqtt.Client(
            mqtt.CallbackAPIVersion.VERSION2,
            client_id="vazy-1",
            clean_session=False,
            protocol=mqtt.MQTTv311,
        )

        self.client.username_pw_set(
            "vazy-1", os.environ["MQTT_PASSWORD"]
        )
        self.client.will_set(
            BASE + "presence",
            json.dumps({"v": 1, "state": "offline"}),
            qos=1,
            retain=True,
        )

        self.client.on_connect = self.on_connect
        self.client.on_message = self.on_message

        host = os.getenv("MQTT_HOST", "100.99.191.19")
        self.client.connect_async(host, 1883, keepalive=5)
        self.client.loop_start()

        self.create_timer(0.5, self.send_position)

    def publish_json(self, topic, data, qos=1, retain=False):
        self.client.publish(
            BASE + topic,
            json.dumps(data),
            qos=qos,
            retain=retain,
        )

    def on_connect(self, client, userdata, flags, reason_code, properties):
        if reason_code != 0:
            self.get_logger().error(f"MQTT: {reason_code}")
            return

        self.get_logger().info("MQTT conectado!")
        self.publish_json("presence", {"v": 1, "state": "online"}, retain=True)
        client.subscribe(BASE + "mission", qos=1)

    def on_message(self, client, userdata, message):
        try:
            data = json.loads(message.payload)
            if (
                data.get("v") != 1
                or not all(
                    isinstance(data.get(k), str) and data[k]
                    for k in ("rideId", "originStopId", "destinationStopId")
                )
                or type(data.get("at")) is not int
            ):
                raise ValueError("Missão inválida")

            self.get_logger().info(f"Missão recebida: {data['rideId']}")
            self.mission_pub.publish(String(data=json.dumps(data)))

        except (ValueError, TypeError, AttributeError) as error:
            self.get_logger().warning(f"Mensagem ignorada: {error}")

    def on_event(self, message):
        try:
            data = json.loads(message.data)
            self.publish_json("events", data)
        except (ValueError, TypeError):
            self.get_logger().warning("Evento ROS inválido")

    def on_odom(self, message):
        self.last_odom = message

    def send_position(self):
        if self.last_odom is None or not self.client.is_connected():
            return

        odom = self.last_odom
        p = odom.pose.pose.position
        q = odom.pose.pose.orientation
        v = odom.twist.twist.linear

        heading = math.atan2(
            2 * (q.w * q.z + q.x * q.y),
            1 - 2 * (q.y * q.y + q.z * q.z),
        )

        self.publish_json("position", {
            "v": 1,
            "x": p.x,
            "y": p.y,
            "heading": heading,
            "speed": math.hypot(v.x, v.y),
            "at": int(time.time() * 1000),
        }, qos=0)

    def close(self):
        if self.client.is_connected():
            info = self.client.publish(
                BASE + "presence",
                json.dumps({"v": 1, "state": "offline"}),
                qos=1,
                retain=True,
            )
            info.wait_for_publish(timeout=2)
        self.client.disconnect()
        self.client.loop_stop()


def main():
    rclpy.init()
    node = MqttBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()