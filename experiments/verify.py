#!/usr/bin/env python3
"""Measure the original and Lite Gazebo experiments with the same ROS observer."""
import argparse
from collections import defaultdict
import json
import os
from pathlib import Path
import signal
import subprocess
import time

from agimus_controller.factory.robot_model import RobotModelParameters, RobotModels
from agimus_msgs.msg import MpcDebug, MpcInput
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import Pose, PoseStamped
from linear_feedback_controller_msgs.msg import Control, Sensor
import numpy as np
import pinocchio as pin
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_msgs.msg import TFMessage
from visualization_msgs.msg import MarkerArray

MODES = {
    "pd_plus": "agimus_demo_02_simple_pd_plus",
    "mpc": "agimus_demo_03_mpc_dummy_traj",
    "collision_avoidance": "agimus_demo_08_collision_avoidance",
    "pick_place": "agimus_demo_05_pick_and_place",
}
JOINTS = [f"fer_joint{i}" for i in range(1, 8)]


def seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def pose_array(pose):
    return np.array([pose.position.x, pose.position.y, pose.position.z,
                     pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w])


class Observer(Node):
    def __init__(self, mode, baseline):
        super().__init__("agimus_lite_experiment")
        self.mode = mode
        self.baseline = baseline
        self.clock = 0.0
        self.values = defaultdict(list)
        self.counts = defaultdict(int)
        self.start = None
        self.first_control = None
        self.q0 = None
        self.joints = None
        self.reference = None
        self.model = None
        self.robot_xml = self.env_xml = None
        self.obstacle_pose = None
        self.inputs = {}
        self.status = []
        self.truth = None
        self.truth_rotation = None
        self.ground_history = []
        self.last_distance = -1.0
        self.create_subscription(Clock, "/clock", self.on_clock, qos_profile_sensor_data)
        self.create_subscription(JointState, "/joint_states", self.on_joints, qos_profile_sensor_data)
        self.create_subscription(Sensor, "/sensor", self.on_sensor, qos_profile_sensor_data)
        self.create_subscription(Control, "/control", self.on_control, qos_profile_sensor_data)
        if mode == "pd_plus":
            self.create_subscription(JointState, "/pd_plus/reference", self.on_reference, qos_profile_sensor_data)
        else:
            self.create_subscription(Duration, "/ocp_solve_time", self.on_solve, qos_profile_sensor_data)
            self.create_subscription(MpcDebug, "/mpc_debug", self.on_debug, qos_profile_sensor_data)
            self.create_subscription(MpcInput, "/mpc_input", self.on_input, qos_profile_sensor_data)
        if mode in ("mpc", "collision_avoidance"):
            self.create_subscription(MarkerArray, "/agimus_lite/trajectories", self.on_markers, 10)
            qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.create_subscription(String, "/robot_description_with_collision", self.on_robot, qos)
        if mode == "collision_avoidance":
            self.create_subscription(String, "/environment_description", self.on_environment, qos)
            self.create_subscription(Pose, "/obstacle_capsule_0", self.on_obstacle, qos_profile_sensor_data)
        if mode == "pick_place":
            qos = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.create_subscription(String, "/agimus_lite/pick_place/status", self.on_status, qos)
            self.create_subscription(PoseStamped, "/object/detections", self.on_detection, qos_profile_sensor_data)
            self.create_subscription(TFMessage, "/agimus_lite/ground_truth", self.on_truth, qos_profile_sensor_data)
            self.trigger = self.create_client(Trigger, "/agimus_lite/pick_place/start")

    def on_markers(self, msg):
        curves = sum(len(marker.points) > 1 for marker in msg.markers)
        self.counts["rendered_curves"] = max(curves, self.counts["rendered_curves"])
        self.counts["marker_updates"] += 1

    def on_clock(self, msg):
        self.clock = seconds(msg.clock)

    def on_robot(self, msg):
        self.robot_xml = msg.data
        if self.mode == "mpc":
            full = pin.buildModelFromXML(msg.data)
            locked = [i for i in range(1, full.njoints) if full.names[i] not in JOINTS]
            self.mpc_model = pin.buildReducedModel(full, locked, pin.neutral(full))
            self.mpc_data = self.mpc_model.createData()
            self.mpc_tcp = self.mpc_model.getFrameId("fer_hand_tcp")

    def on_environment(self, msg):
        self.env_xml = msg.data

    def on_obstacle(self, msg):
        self.obstacle_pose = pin.XYZQUATToSE3(pose_array(msg))

    def on_joints(self, msg):
        positions = dict(zip(msg.name, msg.position))
        if all(joint in positions for joint in JOINTS):
            self.joints = np.array([positions[joint] for joint in JOINTS])
            if self.start is not None:
                self.values["positions_rad"].append(self.joints)
            if self.mode == "collision_avoidance" and self.model and self.start is not None:
                if self.clock - self.last_distance >= 0.1:
                    self.values["actual_distance_m"].append(self.distance(self.joints))
                    self.last_distance = self.clock

    def on_reference(self, msg):
        self.reference = msg

    def on_sensor(self, msg):
        if self.start is None:
            return
        state = msg.joint_state
        self.values["measured_effort_nm"].append(list(state.effort))
        if self.mode != "pd_plus" or self.first_control is None:
            return
        if self.baseline:
            # The unmodified Demo 02 does not publish q_ref. Use its first Control
            # sample as the zero-phase estimate and its initial state as q0.
            phase = 2 * np.pi / 4.0 * (self.clock - self.first_control)
            q_ref = self.q0 + 0.1 * (1 - np.cos(phase))
            dq_ref = np.full(7, 0.1 * 2 * np.pi / 4.0 * np.sin(phase))
        elif self.reference:
            q_ref = self.reference.position
            dq_ref = self.reference.velocity
        else:
            return
        self.values["q_error_rad"].append(np.asarray(state.position) - q_ref)
        self.values["dq_error_rad_s"].append(np.asarray(state.velocity) - dq_ref)

    def on_control(self, msg):
        if self.first_control is None:
            self.first_control = self.clock
            self.q0 = np.array(msg.initial_state.joint_state.position)
        if self.start is not None:
            self.values["feedforward_nm"].append(list(msg.feedforward.data))

    def on_solve(self, msg):
        if self.start is not None:
            self.values["solve_ms"].append(1000 * seconds(msg))

    def on_input(self, msg):
        self.inputs[msg.id] = msg
        if len(self.inputs) > 2000:
            del self.inputs[next(iter(self.inputs))]

    def distance(self, q):
        pin.updateGeometryPlacements(self.model.robot_model, self.pin_data,
                                     self.model.collision_model, self.geom_data, q)
        self.geom_data.oMg[self.obstacle_index] = self.obstacle_pose
        return pin.computeDistance(self.model.collision_model, self.geom_data, 0).min_distance

    def on_debug(self, msg):
        self.counts["mpc_debug"] += 1
        if self.start is None:
            return
        states = np.array(msg.states_predictions.data).reshape(-1, 14)
        self.counts["prediction_nodes"] = len(states)
        self.values["kkt_norm"].append(msg.kkt_norm)
        self.values["iterations"].append(msg.nb_iter)
        reference = self.inputs.get(msg.trajectory_point_id)
        if self.mode == "mpc" and reference is not None and len(reference.q) == 7:
            self.values["q_error_rad"].append(states[0, :7] - reference.q)
            self.values["dq_error_rad_s"].append(states[0, 7:] - reference.qdot)
            goal = next((ee for ee in reference.ee_inputs if ee.frame_id == "fer_hand_tcp"), None)
            if goal and hasattr(self, "mpc_model"):
                pin.framesForwardKinematics(self.mpc_model, self.mpc_data, states[0, :7])
                current = self.mpc_data.oMf[self.mpc_tcp].translation
                self.values["translation_error_m"].append(np.linalg.norm(current - pose_array(goal.pose)[:3]))
        if self.mode == "collision_avoidance" and self.model and reference and reference.ee_inputs:
            pin.framesForwardKinematics(self.model.robot_model, self.pin_data, states[0, :7])
            actual = self.pin_data.oMf[self.tool_index].translation
            target = pose_array(reference.ee_inputs[0].pose)[:3]
            self.values["translation_error_m"].append(np.linalg.norm(actual - target))
            if self.counts["mpc_debug"] % 5 == 0:
                self.values["prediction_min_m"].append(min(self.distance(row[:7]) for row in states))

    def on_status(self, msg):
        self.status.append({"state": msg.data, "sim_seconds": self.clock})

    def on_truth(self, msg):
        for transform in msg.transforms:
            if transform.child_frame_id.endswith("tagged_box"):
                self.truth = np.array([transform.transform.translation.x, transform.transform.translation.y,
                                       transform.transform.translation.z])
                r = transform.transform.rotation
                self.truth_rotation = np.array([r.x, r.y, r.z, r.w])
                self.ground_history.append((self.clock, self.truth.tolist()))

    def on_detection(self, msg):
        self.counts["vision_poses"] += 1
        if self.truth is not None and not any(item["state"] == "planned" for item in self.status):
            detection = pose_array(msg.pose)
            self.values["pose_translation_error_m"].append(np.linalg.norm(detection[:3] - self.truth))
            cosine = abs(np.dot(detection[3:], self.truth_rotation))
            self.values["pose_rotation_error_deg"].append(float(np.degrees(2 * np.arccos(np.clip(cosine, 0, 1)))))

    def initialize_distance(self):
        if self.robot_xml is None or self.env_xml is None or self.obstacle_pose is None:
            return False
        name = "obstacle_capsule_0"
        self.model = RobotModels(RobotModelParameters(
            robot_urdf=self.robot_xml, env_urdf=self.env_xml, moving_joint_names=JOINTS,
            robot_attachment_frame="universe", collision_as_capsule=True,
            collision_pairs=[("fer_hand_sc_capsule_0", name)],
        ))
        self.pin_data = self.model.robot_model.createData()
        self.geom_data = pin.GeometryData(self.model.collision_model)
        self.obstacle_index = self.model.collision_model.getGeometryId(name)
        self.tool_index = self.model.robot_model.getFrameId("fer_hand")
        return True

    def report(self, clearance):
        summary = dict(self.counts)
        for name, samples in self.values.items():
            array = np.asarray(samples, dtype=float)
            finite = array.size > 0 and np.isfinite(array).all()
            values = {"samples": len(samples), "finite": bool(finite)}
            if finite:
                values.update(min=float(array.min()), max=float(array.max()),
                              rms=float(np.sqrt(np.mean(array ** 2))),
                              median=float(np.median(array)), p95=float(np.quantile(array, 0.95)))
                if array.ndim == 2:
                    values["per_joint_rms"] = np.sqrt(np.mean(array ** 2, axis=0)).tolist()
                    values["per_joint_range"] = np.ptp(array, axis=0).tolist()
                if name in ("actual_distance_m", "prediction_min_m"):
                    values["below_clearance"] = int(np.count_nonzero(array < clearance))
            summary[name] = values
        if self.mode == "pick_place":
            summary["status"] = self.status
            for state in ("planning", "planned", "grasped", "complete"):
                summary[state] = any(item["state"].split(":", 1)[0] == state for item in self.status)
            if self.ground_history:
                summary["peak_object_z_m"] = max(position[2] for _stamp, position in self.ground_history)
                summary["initial_object_position_m"] = self.ground_history[0][1]
                summary["final_object_position_m"] = self.ground_history[-1][1]
        return summary


def stop_gazebo(partition):
    marker = ("IGN_PARTITION=" + partition).encode()
    for process in Path("/proc").glob("[0-9]*"):
        try:
            argv = (process / "cmdline").read_bytes()
            if argv.startswith(b"ign gazebo ") and marker in (process / "environ").read_bytes().split(b"\0"):
                os.kill(int(process.name), signal.SIGTERM)
        except (OSError, ValueError):
            continue


def execute(args, out):
    if args.baseline and args.mode == "pick_place":
        raise ValueError("The original pick task requires an interactive operator. See EXPERIMENTS.md.")
    if args.disturbance and (args.baseline or args.mode != "collision_avoidance"):
        raise ValueError("--disturbance applies to Lite collision_avoidance")
    if args.plan_only and args.mode != "pick_place":
        raise ValueError("--plan-only applies to pick_place")
    package = MODES[args.mode] if args.baseline else "agimus_lite"
    launch_args = ["use_rviz:=false", "gz_headless:=true"]
    launch_args += ["use_gazebo:=true"] if args.baseline else [f"mode:={args.mode}"]
    if args.plan_only:
        launch_args.append("plan_only:=true")
    command = ["ros2", "launch", package, "bringup.launch.py", *launch_args, *args.launch_arg]
    node = Observer(args.mode, args.baseline)
    partition = f"agimus-lite-measure-{os.getpid()}"
    env = {**os.environ, "IGN_PARTITION": partition, "RCUTILS_COLORIZED_OUTPUT": "0"}
    result = {"command": command, "passed": False}
    start_wall = time.monotonic()
    with out.with_suffix(".log").open("w") as log:
        process = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT,
                                   env=env, start_new_session=True)

        def wait_for(condition, timeout):
            deadline = time.monotonic() + timeout
            while not condition():
                if process.poll() is not None:
                    raise RuntimeError(f"Launch exited with code {process.returncode}")
                if time.monotonic() >= deadline:
                    raise RuntimeError("Timed out waiting for experiment data")
                rclpy.spin_once(node, timeout_sec=0.1)

        try:
            if args.mode == "pick_place":
                wait_for(node.trigger.service_is_ready, 60)
                node.start = node.clock
                response = node.trigger.call_async(Trigger.Request())
                wait_for(response.done, 10)
                if not response.result().success:
                    raise RuntimeError(response.result().message)
                expected = "planned" if args.plan_only else "complete"
                wait_for(lambda: node.status and (
                    node.status[-1]["state"] == expected or node.status[-1]["state"].startswith("failed:")
                ), args.timeout)
                result["passed"] = node.status[-1]["state"] == expected
                if not args.plan_only:
                    if result["passed"]:
                        completed_sim = node.clock
                        wait_for(lambda: node.clock - completed_sim >= 0.6, 30)
                    if node.ground_history:
                        x, y, z = node.ground_history[-1][1]
                        result["object_in_destination_bin"] = abs(x - 0.422) < 0.18 and abs(y + 0.16) < 0.135 and 0.015 < z < 0.21
                        peak_z = max(position[2] for _stamp, position in node.ground_history)
                        result["lifted_object"] = peak_z - node.ground_history[0][1][2] > 0.05
                        result["passed"] &= result["object_in_destination_bin"] and result["lifted_object"]
                    elif result["passed"]:
                        result["passed"] = False
                        result["error"] = "No Gazebo ground truth to verify the final object position"
            else:
                wait_for(lambda: node.first_control is not None and node.joints is not None, 90)
                if args.mode == "collision_avoidance":
                    wait_for(node.initialize_distance, 15)
                node.start = node.clock
                if args.disturbance:
                    wait_for(lambda: node.clock - node.start >= 3.0, args.timeout)
                    entity = 'name: "panda::fer_hand", type: LINK'
                    q_before = node.joints.copy()
                    sample_index = len(node.values["positions_rad"])
                    result["disturbance"] = {"force_y_n": 5.0, "start_sim_seconds": node.clock}
                    subprocess.run([
                        "ign", "topic", "-t", "/world/empty/wrench/persistent", "-m",
                        "ignition.msgs.EntityWrench", "-p", f"entity: {{ {entity} }} wrench: {{ force: {{ y: 5 }} }}",
                    ], env=env, check=True, timeout=15, stdout=log, stderr=log)
                    try:
                        until = node.clock + 0.4
                        wait_for(lambda: node.clock >= until, 30)
                    finally:
                        subprocess.run([
                            "ign", "topic", "-t", "/world/empty/wrench/clear", "-m",
                            "ignition.msgs.Entity", "-p", entity,
                        ], env=env, check=True, timeout=15, stdout=log, stderr=log)
                    result["disturbance"]["end_sim_seconds"] = node.clock
                    during_pulse = np.asarray(node.values["positions_rad"][sample_index:])
                    if during_pulse.size:
                        result["disturbance"]["joint_excursion_rad"] = float(np.max(np.abs(during_pulse - q_before)))
                wait_for(lambda: node.clock - node.start >= args.sim_seconds, args.timeout)
                result["passed"] = (len(node.values["positions_rad"]) > 10
                                    and np.max(np.ptp(node.values["positions_rad"], axis=0)) > 0.005
                                    and (args.mode == "pd_plus" or node.counts["mpc_debug"] > 10))
                if args.require_visualization and node.counts["rendered_curves"] < 3:
                    result["passed"] = False
                    result["error"] = "Reference, prediction and observed curves were not all published"
        except (RuntimeError, subprocess.SubprocessError) as error:
            result["error"] = str(error)
        finally:
            result["wall_seconds"] = round(time.monotonic() - start_wall, 3)
            result["sim_seconds"] = node.clock - node.start if node.start is not None else 0.0
            result["metrics"] = node.report(args.clearance)
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
                try:
                    process.wait(timeout=12)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGTERM)
                    process.wait(timeout=8)
            stop_gazebo(partition)
            node.destroy_node()
    out.write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps(result, indent=2))
    return result["passed"]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=MODES)
    parser.add_argument("--baseline", action="store_true")
    parser.add_argument("--plan-only", action="store_true", help="Verify HPP planning without executing the pick/place path")
    parser.add_argument("--disturbance", action="store_true", help="Apply a 5 N lateral pulse in the Lite Gazebo collision mode")
    parser.add_argument("--require-visualization", action="store_true", help="Require the three MPC trajectory marker curves")
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--sim-seconds", default=16.0, type=float)
    parser.add_argument("--timeout", default=160.0, type=float)
    parser.add_argument("--clearance", default=0.01, type=float)
    parser.add_argument("--launch-arg", action="append", default=[])
    args = parser.parse_args()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    rclpy.init(args=[])
    try:
        return 0 if execute(args, args.output) else 1
    finally:
        rclpy.try_shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
