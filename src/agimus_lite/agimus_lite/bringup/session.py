"""Paths and launch helpers shared by the experiment and robot backends."""
from pathlib import Path
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch.actions import EmitEvent, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch_ros.actions import Node

PACKAGE = "agimus_lite"


class Session:
    def __init__(self, options):
        self.options = options
        self.share = Path(get_package_share_directory(PACKAGE))
        self.mode = options["mode"]
        self.arm = options["arm_id"]
        self.joints = [f"{self.arm}_joint{i}" for i in range(1, 8)]
        self.sim = options["backend"] == "sim"
        self.time = {"use_sim_time": self.sim}
        self.mode_config = self.share / "config" / self.mode
        self.temp = tempfile.TemporaryDirectory(prefix="agimus-lite-")

    def enabled(self, name):
        return self.options[name] == "true"

    def config(self, filename, *, option=None, base=None, replacements=None):
        override = self.options[option] if option else ""
        source = Path(override) if override else (base or self.mode_config) / filename
        data = source.read_text()
        for key, value in {"arm_id": self.arm, **(replacements or {})}.items():
            data = data.replace("${" + key + "}", str(value))
        path = Path(self.temp.name) / filename
        path.write_text(data)
        return str(path)

    def node(self, package, executable, *, parameters=(), **kwargs):
        return Node(
            package=package, executable=executable, output="screen",
            parameters=[self.time, *parameters], **kwargs,
        )


def after_success(process, *next_actions):
    """Keep the arm and higher-level tasks inactive on a startup failure."""
    def on_exit(event, _context):
        if event.returncode == 0:
            return list(next_actions)
        return [EmitEvent(event=Shutdown(reason=f"Startup process failed ({event.returncode})"))]

    return RegisterEventHandler(OnProcessExit(target_action=process, on_exit=on_exit))


def static_tf(session, parent, child, *, xyz=(0, 0, 0), xyzw=(0, 0, 0, 1)):
    return session.node(
        "tf2_ros", "static_transform_publisher",
        arguments=[
            "--x", str(xyz[0]), "--y", str(xyz[1]), "--z", str(xyz[2]),
            "--qx", str(xyzw[0]), "--qy", str(xyzw[1]), "--qz", str(xyzw[2]), "--qw", str(xyzw[3]),
            "--frame-id", parent, "--child-frame-id", child,
        ],
    )
