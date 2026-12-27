"""Mode-specific ROS nodes. The control algorithms run in the upstream libraries."""
from pathlib import Path

import xacro
import yaml

from launch.actions import RegisterEventHandler, TimerAction
from launch.event_handlers import OnProcessStart
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode
from launch_ros.parameter_descriptions import ParameterValue

from .robot import _include
from .session import PACKAGE, static_tf


def _environment(session, relative_file, mappings=None):
    description = xacro.process_file(
        str(session.share / "models" / relative_file), mappings=mappings or {},
    ).toxml()
    return session.node(
        "robot_state_publisher", "robot_state_publisher", name="environment_publisher",
        remappings=[("robot_description", "environment_description")],
        parameters=[{"robot_description": ParameterValue(description, value_type=str)}],
    )


def _mpc(session):
    extra = {}
    if session.mode != "mpc" or session.options["mpc_ocp"] == "custom":
        ocp = session.config("ocp_definition_file.yaml", option="ocp_config")
        extra = {"ocp": {"definition_yaml_file": ocp}}
    config = session.config(
        "agimus_controller_params.yaml", option="controller_config",
        replacements={"ocp_file": extra.get("ocp", {}).get("definition_yaml_file", "")},
    )
    mpc_config = yaml.safe_load(Path(config).read_text())["agimus_controller_node"]["ros__parameters"]
    controller = session.node(
        PACKAGE, "agimus_controller_node",
        parameters=[config, extra, {"moving_joint_names": session.joints}],
        remappings=[("robot_description", "robot_description_with_collision")],
    )
    return controller, mpc_config["ocp"]


def _delayed_start(trigger, delay, node):
    return RegisterEventHandler(OnProcessStart(
        target_action=trigger,
        on_start=[TimerAction(period=delay, actions=[node])],
    ))


def _vision(session, object_frame):
    vision = session.options["vision_type"]
    actions = []
    if vision.endswith("happypose"):
        actions.append(session.node(PACKAGE, "happypose_to_tf"))
    if vision == "simulate_happypose":
        actions.append(session.node(
            PACKAGE, "happypose_simulation",
            parameters=[{
                "object_id": object_frame, "base_name": "support_link",
                "camera_name": "camera_color_optical_frame",
                "object_pose_in_base_txyz": [0.15, -0.2, 1.05],
                "object_pose_in_base_qxyzw": [0.0, 0.0, 0.70710678, 0.70710678],
            }],
        ))
        return actions
    if vision == "simulate_apriltag_det":
        actions.append(static_tf(
            session, "support_link", object_frame,
            xyz=(0.15, -0.2, 1.05), xyzw=(0, 0, 0.70710678, 0.70710678),
        ))
    else:
        if session.options["camera_driver"] == "auto":
            if session.sim:
                actions.append(session.node(
                    "ros_gz_bridge", "parameter_bridge",
                    arguments=[
                        "/agimus_lite/camera/image@sensor_msgs/msg/Image[ignition.msgs.Image",
                        "/agimus_lite/camera/camera_info@sensor_msgs/msg/CameraInfo[ignition.msgs.CameraInfo",
                    ],
                    remappings=[
                        ("/agimus_lite/camera/image", "/camera/color/image_raw"),
                        ("/agimus_lite/camera/camera_info", "/camera/color/camera_info"),
                    ],
                ))
                actions.append(static_tf(session, "world", "sim_camera_optical_frame",
                                          xyz=(0.48, 0.20, 0.86), xyzw=(1, 0, 0, 0)))
            else:
                actions.append(_include(
                    "realsense2_camera", "rs_launch.py",
                    {"camera_name": "camera", "camera_namespace": "", "enable_depth": "false",
                     "publish_tf": "false"},
                ))
        if vision == "happypose" and session.options["happypose_config"]:
            actions.append(session.node(
                "happypose_ros", "happypose_node", name="happypose_node",
                parameters=[session.options["happypose_config"]],
                remappings=[
                    ("/cam_1/color/image_raw", "/camera/color/image_raw"),
                    ("/cam_1/color/camera_info", "/camera/color/camera_info"),
                ],
            ))
        if vision == "apriltag_det":
            image = "/camera/color/image_raw"
            if not session.sim or session.options["camera_driver"] == "external":
                image = "/camera/color/image_rect"
                actions.append(ComposableNodeContainer(
                    name="camera_rectification", namespace="",
                    package="rclcpp_components", executable="component_container", output="screen",
                    composable_node_descriptions=[ComposableNode(
                        package="image_proc", plugin="image_proc::RectifyNode",
                        parameters=[session.time],
                        remappings=[("image", "/camera/color/image_raw"),
                                    ("camera_info", "/camera/color/camera_info"), ("image_rect", image)],
                    )],
                ))
            # Gazebo's ideal pinhole camera exposes rectified images directly.
            actions.append(session.node(
                "apriltag_ros", "apriltag_node",
                parameters=[str(session.mode_config / "apriltag.yaml")],
                remappings=[("image_rect", image), ("camera_info", "/camera/color/camera_info")],
            ))
    if vision.endswith("apriltag_det"):
        actions.append(session.node(
            PACKAGE, "apriltag_pose",
            parameters=[{"reference_frame": f"{session.arm}_link0", "object_frame": object_frame}],
        ))
    return actions


def _pick_place(session, controller, timing):
    opts = session.options
    object_id = int(opts["object_name"].removeprefix("obj_"))
    object_frame = f"{opts['dataset_name']}-obj_{object_id:06d}"
    for kind, suffix in (("urdf", "urdf"), ("srdf", "srdf")):
        model = session.share / "models/pick_place" / kind / opts["dataset_name"] / f"obj_{object_id:02d}.{suffix}"
        if not model.is_file():
            raise RuntimeError(f"Missing pick/place model {model}")
    if opts["vision_type"].endswith("apriltag_det") and object_frame != "tless-obj_000031":
        raise RuntimeError("The AprilTag calibration is for tless obj_31")
    trajectory_config = session.config("trajectory_weights.yaml", option="task_config")
    task = session.node(
        PACKAGE, "pick_and_place", parameters=[
            trajectory_config,
            {
                "vision_type": opts["vision_type"], "dataset_name": opts["dataset_name"],
                "arm_id": session.arm, "object_name": f"obj_{object_id:02d}",
                "physical_scene": session.sim and opts["vision_type"] in ("apriltag_det", "happypose"),
                "plan_only": session.enabled("plan_only"),
                "release_height": float(opts["release_height"]),
            },
            {"visual_servoing_enabled": session.enabled("visual_servoing"),
             "moving_joint_names": session.joints, **timing},
        ],
        additional_env={"HPP_HOST": "127.0.0.1", "HPP_PORT": opts["hpp_port"]},
    )
    pose_relay = session.node(
        PACKAGE, "visual_target",
        parameters=[{"object_frame": object_frame}],
    )
    startup = [
        pose_relay,
        _environment(session, "pick_place/urdf/environment.urdf.xacro",
                     {"physical_scene": str(session.sim and not opts["vision_type"].startswith("simulate_")).lower()}),
        static_tf(session, "world" if session.sim else f"{session.arm}_link0", "support_link",
                  xyz=(0.422, 0.0, -0.92), xyzw=(0, 0, 1, 0)),
        *_vision(session, object_frame),
    ]
    if session.sim and not opts["vision_type"].startswith("simulate_"):
        startup.append(session.node(
            "ros_gz_bridge", "parameter_bridge",
            arguments=["/world/empty/dynamic_pose/info@tf2_msgs/msg/TFMessage[ignition.msgs.Pose_V"],
            remappings=[("/world/empty/dynamic_pose/info", "/agimus_lite/ground_truth")],
        ))
    return [controller, task], startup


def experiment_actions(session):
    if session.mode == "pd_plus":
        params = session.config("pd_plus_controller_params.yaml", option="controller_config")
        return [session.node(PACKAGE, "pd_plus_controller", parameters=[params])], []
    controller, ocp = _mpc(session)
    timing = {"ocp_dt": float(ocp.get("dt", 0.01))}
    display = []
    if session.enabled("use_rviz"):
        tool = session.arm + ("_hand" if session.mode == "collision_avoidance" else "_hand_tcp")
        sequence = ocp.get("dt_factor_n_seq", {})
        display = [session.node(
            PACKAGE, "trajectory_display", parameters=[{
                "arm_id": session.arm,
                "tool_frame_id": tool,
                "dt_factors": sequence.get("factors", [1]),
                "dt_steps": sequence.get("n_steps", [19]),
            }],
        )]
    if session.mode == "pick_place":
        task, startup = _pick_place(session, controller, timing)
        return task, startup + display
    if session.mode == "mpc":
        params = session.config("trajectory_weights.yaml", option="task_config")
        reference = session.node(
            PACKAGE, "simple_trajectory_publisher",
            parameters=[params, {"moving_joint_names": session.joints, **timing}],
        )
        return [controller], [
            _delayed_start(controller, 2.0, reference),
            _environment(session, "mpc/obstacles.xacro"),
            static_tf(session, session.arm + "_link0", "obstacle1"),
        ] + display
    params = session.config("goal_publisher_params.yaml", option="task_config")
    target = session.node(PACKAGE, "goal_publisher", name="goal_publisher_node", parameters=[params])
    obstacle_params = session.config("obstacle.yaml", option="obstacle_config")
    obstacle = session.node(
        PACKAGE, "obstacle_pose_publisher", name="obstacle_pose_publisher_node",
        parameters=[obstacle_params, {"arm_id": session.arm}],
    )
    return [controller, obstacle], [
        _delayed_start(controller, 5.0, target),
        _environment(session, "collision_avoidance/environment.urdf.xacro"),
    ] + display
