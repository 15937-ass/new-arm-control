#!/usr/bin/env python3
"""Check installed Franka model interfaces without instantiating FCI."""
from pathlib import Path
import xml.etree.ElementTree as ET

import xacro
from ament_index_python.packages import get_package_share_directory

description = Path(get_package_share_directory("franka_description"))
for arm in ("fer", "fr3"):
    model_file = description / "robots" / arm / f"{arm}.urdf.xacro"
    for sim, fake in (("false", "false"), ("false", "true"), ("true", "false")):
        xml = xacro.process_file(str(model_file), mappings={
            "arm_id": arm, "robot_ip": "192.0.2.1", "ros2_control": "true",
            "use_fake_hardware": fake, "hand": "true", "gazebo": sim,
            "gazebo_effort": "true",
        }).toxml()
        robot = ET.fromstring(xml)
        joints = robot.find("ros2_control").findall("joint")
        by_name = {joint.get("name"): joint for joint in joints}
        for i in range(1, 8):
            joint = by_name[f"{arm}_joint{i}"]
            assert joint.find("command_interface[@name='effort']") is not None
            assert joint.find("state_interface[@name='position']") is not None
            assert joint.find("state_interface[@name='velocity']") is not None
            limits = robot.find(f"joint[@name='{arm}_joint{i}']/limit")
            assert float(limits.get("velocity")) > 0
            assert float(limits.get("effort")) > 0
        print(arm, sim, fake, robot.findtext("ros2_control/hardware/plugin"))
