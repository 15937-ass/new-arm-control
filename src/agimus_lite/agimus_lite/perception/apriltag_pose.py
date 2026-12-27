"""Convert calibrated camera detections into the HPP robot reference frame."""
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener


class AprilTagPose(Node):
    def __init__(self):
        super().__init__("apriltag_pose")
        self.reference = self.declare_parameter("reference_frame", "fer_link0").value
        self.object_frame = self.declare_parameter("object_frame", "tless-obj_000031").value
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.publisher = self.create_publisher(PoseStamped, "/object/detections", 5)
        self.timer = self.create_timer(0.02, self.publish_pose)

    def publish_pose(self):
        try:
            transform = self.buffer.lookup_transform(self.reference, self.object_frame, Time())
        except TransformException:
            return
        stamp = Time.from_msg(transform.header.stamp)
        now = self.get_clock().now()
        # Static comparison detections have a zero stamp.
        if stamp.nanoseconds and now.nanoseconds - stamp.nanoseconds > 500_000_000:
            return
        pose = PoseStamped(header=transform.header)
        if not stamp.nanoseconds:
            pose.header.stamp = now.to_msg()
        pose.pose.position.x = transform.transform.translation.x
        pose.pose.position.y = transform.transform.translation.y
        pose.pose.position.z = transform.transform.translation.z
        pose.pose.orientation = transform.transform.rotation
        self.publisher.publish(pose)


def main():
    rclpy.init()
    node = AprilTagPose()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
