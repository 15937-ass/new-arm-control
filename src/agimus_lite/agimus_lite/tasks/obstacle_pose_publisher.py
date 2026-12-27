import math

import rclpy
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from tf2_ros import TransformBroadcaster
from rclpy.exceptions import ParameterException
from geometry_msgs.msg import (
    Point,
    Quaternion,
    Vector3,
    Pose,
    Transform,
    TransformStamped,
)


class ObstaclePosePublisher(Node):
    def __init__(self):
        super().__init__("obstacle_pose_publisher")

        self.declare_parameter("arm_id", "fer")
        self.declare_parameter("position", [0.5, 0.0, 0.2])
        self.declare_parameter("orientation_xyzw", [1.0, 0.0, 0.0, 0.0])
        self.add_on_set_parameters_callback(self.validate_pose)
        self._tf_broadcaster = TransformBroadcaster(self)

        self._obstacle_pose_pub = self.create_publisher(Pose, "obstacle_capsule_0", 10)

        self._pose_publisher_timer = self.create_timer(
            0.1, self._pose_publisher_timer_cb
        )
        self._arm_id = self.get_parameter("arm_id").get_parameter_value().string_value
        self.get_logger().info("Node started.")

    def validate_pose(self, params):
        for parameter in params:
            size = {"position": 3, "orientation_xyzw": 4}.get(parameter.name)
            if size is None:
                continue
            value = parameter.value
            if len(value) != size or not all(math.isfinite(x) for x in value):
                return SetParametersResult(successful=False, reason=f"{parameter.name} needs {size} finite values")
            if size == 4 and math.hypot(*value) < 1e-8:
                return SetParametersResult(successful=False, reason="Quaternion norm must be nonzero")
        return SetParametersResult(successful=True)

    def _pose_publisher_timer_cb(self) -> None:
        x, y, z = self.get_parameter("position").value
        rotation = self.get_parameter("orientation_xyzw").value
        norm = math.hypot(*rotation)
        qx, qy, qz, qw = (value / norm for value in rotation)
        self._obstacle_pose_msg = Pose(
            position=Point(x=x, y=y, z=z), orientation=Quaternion(x=qx, y=qy, z=qz, w=qw),
        )
        self._obstacle_pose_pub.publish(self._obstacle_pose_msg)

        transform = TransformStamped()
        transform.header.stamp = self.get_clock().now().to_msg()
        transform.header.frame_id = self._arm_id + "_link0"
        transform.child_frame_id = "obstacle"
        transform.transform = Transform(
            translation=Vector3(
                x=self._obstacle_pose_msg.position.x,
                y=self._obstacle_pose_msg.position.y,
                z=self._obstacle_pose_msg.position.z,
            ),
            rotation=self._obstacle_pose_msg.orientation,
        )
        self._tf_broadcaster.sendTransform([transform])


def main(args=None):
    rclpy.init(args=args)
    try:
        obstacle_pose_publisher_node = ObstaclePosePublisher()
        rclpy.spin(obstacle_pose_publisher_node)
        obstacle_pose_publisher_node.destroy_node()
    except (KeyboardInterrupt, ParameterException):
        pass
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
