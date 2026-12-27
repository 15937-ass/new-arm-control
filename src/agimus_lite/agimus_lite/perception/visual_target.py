"""Publish the last observed approach target through hand occlusion."""
import rclpy
from geometry_msgs.msg import TransformStamped
from std_msgs.msg import String
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from tf2_ros import Buffer, TransformBroadcaster, TransformException, TransformListener


class VisualTarget(Node):
    def __init__(self):
        super().__init__("visual_target")
        self.object_frame = self.declare_parameter("object_frame", "tless-obj_000031").value
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.broadcaster = TransformBroadcaster(self)
        self.last_observation = None
        self.tracking = True
        self.create_subscription(
            String, "/agimus_lite/pick_place/status", self.phase,
            QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.create_timer(0.04, self.publish_target)

    def phase(self, message):
        if message.data == "closing_gripper":
            self.tracking = False
        elif message.data == "waiting_for_detection":
            self.tracking = True

    def publish_target(self):
        now = self.get_clock().now()
        if self.tracking:
            try:
                observed = self.buffer.lookup_transform("support_link", self.object_frame, Time())
            except TransformException:
                observed = None
            if observed is not None:
                stamp = Time.from_msg(observed.header.stamp)
                if stamp.nanoseconds == 0 or now.nanoseconds - stamp.nanoseconds <= 500_000_000:
                    self.last_observation = observed.transform
        if self.last_observation is None:
            return
        target = TransformStamped()
        target.header.frame_id = "support_link"
        target.header.stamp = now.to_msg()
        target.child_frame_id = "current_object"
        target.transform = self.last_observation
        self.broadcaster.sendTransform(target)


def main():
    rclpy.init()
    node = VisualTarget()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
