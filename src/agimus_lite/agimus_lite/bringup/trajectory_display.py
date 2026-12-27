"""Render MPC predictions, buffered references and observed motion in RViz."""
from collections import deque

import numpy as np
import pinocchio as pin
import rclpy
from agimus_controller.ocp_param_base import DTFactorsNSeq
from agimus_controller.trajectory import TrajectoryBuffer
from agimus_msgs.msg import MpcDebug, MpcInput
from geometry_msgs.msg import Point
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray


class TrajectoryDisplay(Node):
    def __init__(self):
        super().__init__("trajectory_display")
        arm = self.declare_parameter("arm_id", "fer").value
        self.joints = [f"{arm}_joint{i}" for i in range(1, 8)]
        self.base = f"{arm}_link0"
        self.tool = self.declare_parameter("tool_frame_id", f"{arm}_hand").value
        sequence = DTFactorsNSeq(
            factors=self.declare_parameter("dt_factors", [1]).value,
            n_steps=self.declare_parameter("dt_steps", [19]).value,
        )
        self.horizon_indexes = TrajectoryBuffer(sequence).horizon_indexes
        self.model = self.data = None
        self.refs = {}
        self.actual = deque(maxlen=300)
        self.prediction = None
        self.publisher = self.create_publisher(MarkerArray, "/agimus_lite/trajectories", 2)
        self.create_subscription(String, "/robot_description_with_collision", self.set_model,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(JointState, "/joint_states", self.read_joints, qos_profile_sensor_data)
        self.create_subscription(MpcDebug, "/mpc_debug", self.read_prediction, qos_profile_sensor_data)
        self.create_subscription(MpcInput, "/mpc_input", self.read_reference, qos_profile_sensor_data)
        self.create_timer(0.2, self.publish)

    def set_model(self, msg):
        full = pin.buildModelFromXML(msg.data)
        locked = [i for i in range(1, full.njoints) if full.names[i] not in self.joints]
        self.model = pin.buildReducedModel(full, locked, pin.neutral(full))
        self.data = self.model.createData()
        self.tool_id = self.model.getFrameId(self.tool)

    def point(self, positions):
        pin.framesForwardKinematics(self.model, self.data, np.asarray(positions))
        return Point(x=float(self.data.oMf[self.tool_id].translation[0]),
                     y=float(self.data.oMf[self.tool_id].translation[1]),
                     z=float(self.data.oMf[self.tool_id].translation[2]))

    def read_joints(self, msg):
        if self.model is None:
            return
        positions = dict(zip(msg.name, msg.position))
        if all(name in positions for name in self.joints):
            self.actual.append(self.point([positions[name] for name in self.joints]))

    def read_prediction(self, msg):
        self.prediction = msg

    def read_reference(self, msg):
        self.refs[msg.id] = msg
        if len(self.refs) > 1500:
            del self.refs[next(iter(self.refs))]

    def publish(self):
        if self.model is None or self.prediction is None:
            return
        prediction = self.prediction
        nq = self.model.nq
        states = np.asarray(prediction.states_predictions.data).reshape(-1, nq + self.model.nv)
        predicted = [self.point(row[:nq]) for row in states]
        references = []
        for offset in self.horizon_indexes:
            msg = self.refs.get(prediction.trajectory_point_id + offset)
            if msg is None:
                continue
            target = next((ee for ee in msg.ee_inputs if ee.frame_id == self.tool and any(ee.w_pose)), None)
            if target:
                references.append(target.pose.position)
            elif len(msg.q) == nq:
                references.append(self.point(msg.q))
        markers = []
        for index, (name, points, color) in enumerate((
            ("prediction", predicted, (0.16, 0.70, 1.0)),
            ("reference", references, (1.0, 0.56, 0.15)),
            ("actual", list(self.actual), (0.4, 0.9, 0.4)),
        )):
            marker = Marker(ns=name, id=index, type=Marker.LINE_STRIP, action=Marker.ADD)
            marker.header.frame_id = self.base
            marker.header.stamp = self.get_clock().now().to_msg()
            marker.pose.orientation.w = 1.0
            marker.scale.x = 0.005
            marker.color.r, marker.color.g, marker.color.b = color
            marker.color.a = 1.0
            marker.points = points
            markers.append(marker)
        self.publisher.publish(MarkerArray(markers=markers))


def main():
    rclpy.init()
    node = TrajectoryDisplay()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
