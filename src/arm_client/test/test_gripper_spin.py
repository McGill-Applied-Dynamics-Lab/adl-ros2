"""Gripper: a blocking wait must not take the node away from its spin thread.

`rclpy.spin_once(node)` in a blocking wait moved the node to the global executor and then removed it from there:
afterwards no joint state was received (stale width) and no non-blocking action's future resolved.
Runs on its own ROS domain, localhost only, with its own namespace: nothing reaches a real robot.
"""

import os
import threading
import time

os.environ["ROS_DOMAIN_ID"] = "87"
os.environ["ROS_LOCALHOST_ONLY"] = "1"

import pytest  # noqa: E402

rclpy = pytest.importorskip("rclpy")
from rclpy.executors import SingleThreadedExecutor  # noqa: E402
from sensor_msgs.msg import JointState  # noqa: E402

from arm_client.gripper.franka_hand import Gripper  # noqa: E402

NAMESPACE = "test_gripper_spin"


class DoneAfter:
    """A future done after `seconds` (like GripperActionFuture)."""

    def __init__(self, seconds):
        self.t_done = time.monotonic() + seconds

    def done(self):
        return time.monotonic() >= self.t_done

    def result(self):
        return True


@pytest.fixture
def gripper_and_publisher():
    if not rclpy.ok():
        rclpy.init()
    publisher_node = rclpy.create_node("fake_franka_gripper", namespace=NAMESPACE)
    publisher = publisher_node.create_publisher(JointState, "franka_gripper/joint_states", 10)

    def publish():
        publisher.publish(JointState(name=["f1", "f2"], position=[0.02, 0.02]))

    publisher_node.create_timer(0.02, publish)
    executor = SingleThreadedExecutor()
    executor.add_node(publisher_node)
    stop = threading.Event()

    def spin():
        while not stop.is_set():
            executor.spin_once(timeout_sec=0.05)

    thread = threading.Thread(target=spin, daemon=True)
    thread.start()
    gripper = Gripper(namespace=NAMESPACE)
    gripper.wait_until_ready(timeout=5.0)
    yield gripper
    stop.set()
    thread.join(timeout=1.0)
    gripper.node.destroy_node()
    publisher_node.destroy_node()


def test_joint_states_keep_coming_after_a_blocking_wait(gripper_and_publisher):
    gripper = gripper_and_publisher
    assert gripper.value == pytest.approx(0.04)
    assert gripper.wait_for_action(DoneAfter(0.3), timeout=2.0)
    time.sleep(0.5)  # Joint states every 20 ms: fresh if the node is still spun
    assert gripper.joint_state_age < 0.2
    assert gripper.node.executor is not None
