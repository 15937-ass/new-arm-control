"""Provide the durable Pinocchio geometry model and SRDF over ROS."""
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String


class ModelPublisher(Node):
    def __init__(self):
        super().__init__("robot_models")
        self.publishers_by_topic = {}
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for topic in ("robot_description_with_collision", "robot_srdf_description"):
            model = self.declare_parameter(topic, "").value
            publisher = self.create_publisher(String, topic, qos)
            publisher.publish(String(data=model))
            self.publishers_by_topic[topic] = publisher


def main():
    rclpy.init()
    node = ModelPublisher()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
