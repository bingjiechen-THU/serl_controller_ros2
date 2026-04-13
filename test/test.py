from __future__ import annotations

import subprocess
import time

from absl import app, flags
import geometry_msgs.msg as geom_msg
import numpy as np
import rcl_interfaces.srv
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from scipy.spatial.transform import Rotation as R

FLAGS = flags.FLAGS
flags.DEFINE_string("robot_ip", None, "IP address of the robot.", required=True)
flags.DEFINE_string("robot_type", "fr3", "Franka robot type.")
flags.DEFINE_string("controller_name", "cartesian_impedance_controller", "Controller name.")
flags.DEFINE_string("namespace", "", "Optional ROS 2 namespace.")
flags.DEFINE_bool("load_gripper", False, "Whether to load the Franka gripper.")


def normalize_namespace(namespace: str) -> str:
    namespace = namespace.strip().strip("/")
    return f"/{namespace}" if namespace else ""


class ControllerClient(Node):
    def __init__(self, namespace: str, controller_name: str):
        super().__init__("serl_controller_test_client")
        controller_ns = f"{namespace}/{controller_name}" if namespace else f"/{controller_name}"
        self.publisher = self.create_publisher(
            geom_msg.PoseStamped, f"{controller_ns}/equilibrium_pose", 10
        )
        self.param_client = self.create_client(
            rcl_interfaces.srv.SetParameters, f"{controller_ns}/set_parameters"
        )

    def publish_pose(self, position: np.ndarray, quat_xyzw: np.ndarray):
        msg = geom_msg.PoseStamped()
        msg.header.frame_id = "base"
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.position = geom_msg.Point(
            x=float(position[0]), y=float(position[1]), z=float(position[2])
        )
        msg.pose.orientation = geom_msg.Quaternion(
            x=float(quat_xyzw[0]),
            y=float(quat_xyzw[1]),
            z=float(quat_xyzw[2]),
            w=float(quat_xyzw[3]),
        )
        self.publisher.publish(msg)

    def update_params(self, params: dict[str, float]):
        if not self.param_client.wait_for_service(timeout_sec=5.0):
            raise RuntimeError("Controller parameter service is not available.")
        request = rcl_interfaces.srv.SetParameters.Request()
        request.parameters = [
            Parameter(name=name, value=float(value)).to_parameter_msg()
            for name, value in params.items()
        ]
        future = self.param_client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)
        response = future.result()
        if response is None:
            raise RuntimeError("No response returned from parameter service.")
        for result in response.results:
            if not result.successful:
                raise RuntimeError(result.reason or "Failed to update parameters.")


def main(_):
    namespace = normalize_namespace(FLAGS.namespace)
    process = subprocess.Popen(
        [
            "ros2",
            "launch",
            "serl_franka_controllers_ros2",
            "impedance.launch.py",
            f"robot_ip:={FLAGS.robot_ip}",
            f"robot_type:={FLAGS.robot_type}",
            f"namespace:={FLAGS.namespace}",
            f"load_gripper:={'true' if FLAGS.load_gripper else 'false'}",
            f"controller_name:={FLAGS.controller_name}",
        ]
    )

    try:
        time.sleep(5.0)
        rclpy.init()
        node = ControllerClient(namespace=namespace, controller_name=FLAGS.controller_name)

        input("Press enter to publish the initial pose target.")
        initial_quat = R.from_euler("xyz", [np.pi, 0.0, np.pi / 2.0]).as_quat()
        node.publish_pose(np.array([0.5, 0.0, 0.2]), initial_quat)
        time.sleep(1.0)

        input("Press enter to tighten reference clipping.")
        node.update_params(
            {
                "translational_clip_x": 0.005,
                "translational_clip_y": 0.005,
                "translational_clip_z": 0.005,
                "translational_clip_neg_x": 0.005,
                "translational_clip_neg_y": 0.005,
                "translational_clip_neg_z": 0.005,
                "rotational_clip_x": 0.04,
                "rotational_clip_y": 0.04,
                "rotational_clip_z": 0.04,
                "rotational_clip_neg_x": 0.04,
                "rotational_clip_neg_y": 0.04,
                "rotational_clip_neg_z": 0.04,
            }
        )

        input("Press enter to move the target upward.")
        for i in range(10):
            node.publish_pose(np.array([0.5, 0.0, 0.2 + i * 0.02]), initial_quat)
            time.sleep(0.2)

        input("Press enter to move the target back down.")
        for i in range(10):
            node.publish_pose(np.array([0.5, 0.0, 0.4 - i * 0.02]), initial_quat)
            time.sleep(0.1)

        input("Press enter to stop the test.")
        node.destroy_node()
        rclpy.shutdown()
    finally:
        process.terminate()
        process.wait(timeout=10)


if __name__ == "__main__":
    app.run(main)
