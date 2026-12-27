"""One Panda model pipeline, with Gazebo and local FCI backends."""
from pathlib import Path

import xacro
import yaml
from ament_index_python.packages import get_package_share_directory
from launch.actions import IncludeLaunchDescription, Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.parameter_descriptions import ParameterValue

from .session import PACKAGE, after_success


def _include(package, filename, arguments):
    launch_dir = Path(get_package_share_directory(package)) / "launch"
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(launch_dir / filename)),
        launch_arguments=arguments.items(),
    )


def _spawner(session, *controllers, arguments=()):
    return session.node(
        "controller_manager", "spawner",
        arguments=[*controllers, "--controller-manager-timeout", "60", "--service-call-timeout", "30", *arguments],
    )


def _simulation(session, default_controllers, world):
    if session.options["gz_world"]:
        world = Path(session.options["gz_world"])
    spawner = session.node(
        "ros_gz_sim", "create",
        arguments=["-topic", "/robot_description", "-name", "panda"],
    )
    bridge = session.node(
        "ros_gz_bridge", "parameter_bridge",
        parameters=[{"config_file": str(session.share / "config/robot/gz_bridge.yaml")}],
    )
    actions = [bridge, after_success(spawner, default_controllers), spawner]
    if session.enabled("start_gazebo"):
        gui_config = session.share / "config/robot/gz_gui.config"
        gz_args = f'"{world}" -r --gui-config "{gui_config}"'
        if session.enabled("gz_headless"):
            gz_args += " -s"
        actions.insert(0, _include("ros_gz_sim", "gz_sim.launch.py", {"gz_args": gz_args, "on_exit_shutdown": "true"}))
    return actions


def _hardware(session, controller_params, default_controllers, load_feedback):
    manager = session.node(
        "controller_manager", "ros2_control_node",
        parameters=[controller_params, {"arm_id": session.arm, "load_gripper": True}],
        remappings=[
            ("joint_states", "franka/joint_states"),
            ("/controller_manager/robot_description", "/robot_description"),
        ],
        on_exit=Shutdown(),
    )
    apply_safety = session.node(
        PACKAGE, "disable_franka_collisions",
        parameters=[str(session.share / "config/robot/franka_collisions_default.yaml")],
    )
    gripper = _include(
        "franka_gripper", "gripper.launch.py",
        {"robot_ip": session.options["robot_ip"], "use_fake_hardware": "false",
         "arm_id": session.arm},
    )
    return [
        after_success(default_controllers, apply_safety),
        after_success(apply_safety, load_feedback),
        manager, gripper, default_controllers,
    ]


def robot_actions(session, on_active):
    description = Path(get_package_share_directory("franka_description"))
    model = description / "robots" / session.arm
    config = session.share / "config/robot"
    controller_params = session.config("controllers.yaml", base=config)
    if session.sim and session.mode == "pick_place":
        resolved = Path(controller_params)
        controllers = yaml.safe_load(resolved.read_text())
        profiles = yaml.safe_load((session.mode_config / "sim_gripper.yaml").read_text())
        controllers["gripper_action_controller"]["ros__parameters"].update({
            f"gains.{session.arm}_finger_joint1": profiles["finger_gains"],
        })
        resolved.write_text(yaml.safe_dump(controllers, sort_keys=False))
    feedback_params = session.config("linear_feedback_controller_params.yaml", option="lfc_config", base=config)
    model_args = {
        "robot_ip": session.options["robot_ip"],
        "arm_id": session.arm,
        "ros2_control": "true",
        "hand": "true",
        "use_fake_hardware": "false",
        "gazebo": str(session.sim).lower(),
        "gazebo_effort": "true",
        "with_sc": "false",
        "franka_controllers_params": controller_params,
        "use_camera": str(session.mode == "pick_place" and (not session.sim
                          or session.options["vision_type"] == "simulate_happypose")).lower(),
        "use_ft_sensor": str(session.enabled("use_ft_sensor")).lower(),
        "ft_sensor_ip": session.options["ft_sensor_ip"],
        "rdt_sampling_rate": "1166",
        "internal_filter_rate": "1",
        "use_hardware_biasing": "true",
        "initial_joint_position": session.options["initial_joint_position"].strip("\x27\""),
        "robot_safety_distance": session.options["robot_safety_distance"],
    }
    xacro_file = str(model / f"{session.arm}.urdf.xacro")
    urdf = xacro.process_file(xacro_file, mappings=model_args).toxml()
    collision_urdf = xacro.process_file(
        xacro_file, mappings={**model_args, "gazebo": "false", "with_sc": "true"},
    ).toxml()
    states = session.node(
        "robot_state_publisher", "robot_state_publisher",
        parameters=[{"robot_description": ParameterValue(urdf, value_type=str)}],
    )
    model_publisher = session.node(
        PACKAGE, "robot_models",
        parameters=[{
            "robot_description_with_collision": ParameterValue(collision_urdf, value_type=str),
            "robot_srdf_description": ParameterValue((model / f"{session.arm}.srdf").read_text(), value_type=str),
        }],
    )
    joint_states = session.node(
        "joint_state_publisher", "joint_state_publisher",
        parameters=[{"source_list": ["franka/joint_states", f"{session.arm}_gripper/joint_states"], "rate": 30}],
        on_exit=Shutdown(),
    )
    load_feedback = _spawner(
        session, "linear_feedback_controller", "joint_state_estimator",
        arguments=["--activate-as-group", "--param-file", feedback_params],
    )
    standard = ["joint_state_broadcaster"]
    if session.sim:
        standard.append("gripper_action_controller")
    if session.enabled("use_ft_sensor"):
        standard.append("force_torque_sensor_broadcaster")
        if not session.sim:
            standard.append("net_ft_diagnostic_broadcaster")
    default_controllers = _spawner(session, *standard)
    actions = [states, model_publisher, joint_states, after_success(load_feedback, *on_active)]
    if session.sim:
        if session.mode == "pick_place":
            model_dir = session.share / "models/pick_place"
            world = Path(session.temp.name) / "pick_place.sdf"
            world.write_text((model_dir / world.name).read_text().replace("@MODEL_DIR@", model_dir.as_uri()))
        else:
            world = description / "worlds/empty.sdf"
            if session.mode == "collision_avoidance" and not session.options["gz_world"]:
                world_xml = world.read_text()
                world = Path(session.temp.name) / "collision_avoidance.sdf"
                plugin = (
                    '<plugin filename="ignition-gazebo-apply-link-wrench-system" '
                    'name="ignition::gazebo::systems::ApplyLinkWrench"/>'
                )
                world.write_text(world_xml.replace('</world>', plugin + '\n  </world>'))
        actions += [after_success(default_controllers, load_feedback)]
        actions += _simulation(session, default_controllers, world)
    else:
        actions += _hardware(session, controller_params, default_controllers, load_feedback)
    if session.enabled("use_rviz"):
        fallback = "collision_avoidance.rviz" if session.mode == "collision_avoidance" else "franka.rviz"
        rviz = session.options["rviz_config"]
        if not rviz:
            config = session.share / "visualization" / fallback
            rviz = Path(session.temp.name) / fallback
            settings = yaml.safe_load(config.read_text())
            visualizer = settings["Visualization Manager"]
            visualizer["Global Options"]["Fixed Frame"] = f"{session.arm}_link0"
            if session.mode == "pick_place" and not session.options["vision_type"].startswith("simulate_"):
                visualizer["Displays"].append({
                    "Class": "rviz_default_plugins/Image",
                    "Enabled": True,
                    "Name": "RGB camera",
                    "Topic": {"Value": "/camera/color/image_raw", "Reliability Policy": "Best Effort"},
                    "Value": True,
                })
            rviz.write_text(yaml.safe_dump(settings, sort_keys=False))
        actions.append(session.node("rviz2", "rviz2", arguments=["-d", str(rviz)]))
    return actions
