"""Entry point for the four Panda experiments."""
from ipaddress import IPv4Address
from math import isfinite

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnShutdown
from launch.substitutions import LaunchConfiguration

from agimus_lite.bringup.robot import robot_actions
from agimus_lite.bringup.session import Session
from agimus_lite.bringup.experiments import experiment_actions

MODES = ("pd_plus", "mpc", "pick_place", "collision_avoidance")
VISION = ("apriltag_det", "happypose", "simulate_apriltag_det", "simulate_happypose")
BOOL = ("true", "false")
INITIAL = "0.0 -0.78 0.0 -2.35 0.0 1.57 0.78 0.0"

ARGUMENTS = {
    "mode": ("pd_plus", MODES, "Experiment to run"),
    "backend": ("sim", ("sim", "hardware"), "Gazebo physics or local Franka FCI"),
    "confirm_hardware": ("false", BOOL, "Explicit operator confirmation for FCI"),
    "robot_ip": ("", None, "Franka FCI IPv4 address"),
    "arm_id": ("fer", ("fer", "fr3"), "Franka Emika Panda or Franka Research 3"),
    "use_rviz": ("true", BOOL, "Open RViz"),
    "rviz_config": ("", None, "Optional RViz configuration"),
    "start_gazebo": ("true", BOOL, "Start Gazebo for the sim backend"),
    "gz_headless": ("false", BOOL, "Run the Gazebo server without the GUI"),
    "gz_world": ("", None, "Override the Gazebo world file"),
    "initial_joint_position": (INITIAL, None, "Seven simulated arm positions and one finger position"),
    "robot_safety_distance": ("0.03", None, "Franka collision geometry inflation in meters"),
    "lfc_config": ("", None, "Override linear feedback and joint estimator ROS parameters"),
    "controller_config": ("", None, "Override PD+ or AGIMUS MPC ROS parameters"),
    "ocp_config": ("", None, "Override MPC OCP definition"),
    "task_config": ("", None, "Override trajectory or goal publisher ROS parameters"),
    "mpc_ocp": ("custom", ("custom", "default"), "Demo 03 OCP selection"),
    "vision_type": ("apriltag_det", VISION, "Pick/place pose source"),
    "dataset_name": ("tless", ("tless", "ycbv"), "Object model dataset"),
    "object_name": ("obj_31", None, "HPP object name"),
    "camera_driver": ("auto", ("auto", "external"), "Start Gazebo or RealSense camera integration"),
    "happypose_config": ("", None, "HappyPose ROS parameters file to start a local detector"),
    "plan_only": ("false", BOOL, "Compute the pick/place plan and keep the gripper and arm stationary"),
    "release_height": ("0.15", None, "Simulated pick/place release height above the tray in meters"),
    "hpp_port": ("13341", None, "Local HPP CORBA port"),
    "visual_servoing": ("true", BOOL, "Enable visual servoing during the HPP approach path"),
    "use_ft_sensor": ("false", BOOL, "Enable the upstream force/torque broadcaster"),
    "ft_sensor_ip": ("", None, "Force/torque sensor IPv4 address on hardware"),
    "obstacle_config": ("", None, "Override the live collision obstacle pose parameters"),
    "record_bag": ("", None, "Record experiment topics into a rosbag2 directory"),
}


def launch_setup(context):
    options = {name: LaunchConfiguration(name).perform(context) for name in ARGUMENTS}
    hardware = options["backend"] == "hardware"
    if hardware:
        if options["confirm_hardware"] != "true":
            raise RuntimeError("Franka FCI requires confirm_hardware:=true")
        IPv4Address(options["robot_ip"])
        if options["use_ft_sensor"] == "true":
            IPv4Address(options["ft_sensor_ip"])
        if options["mode"] == "pick_place" and options["vision_type"].startswith("simulate_"):
            raise RuntimeError("Simulated detections are available with backend:=sim")
    elif options["robot_ip"] or options["ft_sensor_ip"]:
        raise RuntimeError("Robot and sensor IP addresses apply to backend:=hardware")
    if options["ocp_config"] and options["mode"] == "mpc" and options["mpc_ocp"] == "default":
        raise RuntimeError("Use mpc_ocp:=custom with an OCP configuration file")
    positions = [float(x) for x in options["initial_joint_position"].strip("\x27\"").split()]
    if len(positions) != 8 or not all(isfinite(x) for x in positions):
        raise RuntimeError("initial_joint_position requires eight finite positions")
    if options["mode"] == "pick_place":
        height = float(options["release_height"])
        if not isfinite(height) or height <= 0:
            raise RuntimeError("release_height must be a positive finite distance")
    session = Session(options)
    try:
        task, startup = experiment_actions(session)
        robot = robot_actions(session, task)
    except Exception:
        session.temp.cleanup()
        raise
    actions = [
        RegisterEventHandler(OnShutdown(on_shutdown=lambda _event, _context: session.temp.cleanup())),
        *startup, *robot,
    ]
    if options["record_bag"]:
        topics = [
            "/clock", "/joint_states", "/franka/joint_states", "/tf", "/tf_static",
            "/robot_description_with_collision", "/robot_srdf_description",
            "/sensor", "/control", "/ocp_x0", "/ocp_solve_time", "/pd_plus/reference",
            "/mpc_input", "/mpc_debug", "/environment_description", "/target_object",
            "/object/detections", "/happypose/detections", "/obstacle_capsule_0", "/agimus_lite/ground_truth",
            "/agimus_lite/pick_place/status",
        ]
        actions.append(ExecuteProcess(
            cmd=["ros2", "bag", "record", "-o", options["record_bag"], *topics], output="screen",
        ))
    return actions


def generate_launch_description():
    return LaunchDescription([
        *[DeclareLaunchArgument(name, default_value=default, choices=choices, description=description)
          for name, (default, choices, description) in ARGUMENTS.items()],
        OpaqueFunction(function=launch_setup),
    ])
