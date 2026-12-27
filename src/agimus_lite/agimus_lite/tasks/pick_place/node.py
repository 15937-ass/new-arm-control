"""Operator-triggered pick/place task. The status topic reports execution progress."""
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
from std_srvs.srv import Trigger

from .orchestrator import Orchestrator


def main():
    rclpy.init()
    task = None
    pending = False
    busy = False

    def trigger(_request, response):
        nonlocal pending
        if busy or pending:
            response.message = "Pick and place is already running"
        else:
            pending = True
            response.success = True
            response.message = "Pick and place accepted. Follow /agimus_lite/pick_place/status."
        return response

    def report(state):
        status.publish(String(data=state))
        task._node.get_logger().info(state)

    try:
        task = Orchestrator(report=report)
        status = task._node.create_publisher(
            String, "/agimus_lite/pick_place/status",
            QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        task._node.create_service(Trigger, "/agimus_lite/pick_place/start", trigger)
        report("ready")
        while rclpy.ok():
            rclpy.spin_once(task._node)
            if pending:
                pending = False
                busy = True
                try:
                    task.pick_and_place(task.object_name)
                except Exception as error:
                    report(f"failed:{error}")
                finally:
                    busy = False
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if task is not None:
            task.close()
        rclpy.try_shutdown()
