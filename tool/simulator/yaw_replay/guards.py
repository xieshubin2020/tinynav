"""Check command and reset behavior using the repository node on private ROS 2 topics."""

import os
import contextlib
import io

os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "OFF"
os.environ.pop("ROS_STATIC_PEERS", None)
os.environ.pop("ROS_DISCOVERY_SERVER", None)
os.environ["ROS_DOMAIN_ID"] = "93"

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Path
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from scipy.spatial.transform import Rotation
from tinynav.platforms.simulator_control import SimulatorControlNode
from loop import spin_until


def plan(t, heading, rate, speed=0.5, frame="world", pitch=0):
    msg = Path()
    msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(t, 1_000_000_000)
    msg.header.frame_id = frame
    cam = np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])
    start = Rotation.from_euler("ZY", [heading + 0.1 * rate, pitch]).as_matrix()
    for i in [0, 1]:
        pose = PoseStamped()
        pose.header = msg.header
        p, q = pose.pose.position, pose.pose.orientation
        p.x, p.y, p.z = (start @ [speed * i, 0.0, 0.0]).tolist()
        m = start @ Rotation.from_euler("z", rate * i).as_matrix() @ cam
        q.x, q.y, q.z, q.w = Rotation.from_matrix(m).as_quat().tolist()
        msg.poses.append(pose)
    return msg


def run():
    channel = f"/local_guards_{os.getpid()}"
    rclpy.init(
        args=[
            "--ros-args",
            "-p",
            "sim_yaw_mpc:=true",
            "-r",
            "/cmd_vel:=" + channel + "/cmd",
            "-r",
            "/planning/trajectory_path:=" + channel + "/plan",
        ]
    )
    sim = SimulatorControlNode()
    driver = Node("guard_tests")
    received = []
    driver.create_subscription(Twist, channel + "/cmd", received.append, 10)
    ex = SingleThreadedExecutor()
    ex.add_node(driver)
    ex.add_node(sim)

    def send(path):
        with contextlib.redirect_stdout(io.StringIO()):
            sim.path_callback(path)
        spin_until(ex, lambda: bool(received))
        assert len(received) == 1
        return received.pop()

    def assert_rate(cmd, rate, speed):
        np.testing.assert_allclose(
            [cmd.linear.x, cmd.linear.y, cmd.angular.z], [speed, 0.0, rate], atol=1e-11, rtol=0.0
        )

    try:
        assert sim.cmd_pub.topic_name == channel + "/cmd"
        spin_until(ex, lambda: sim.cmd_pub.get_subscription_count() == 1)
        s = 100_000_000
        r = 0.75 / 7
        # The first pose is 100 ms ahead. Crossing pi must not change the optimum.
        for theta in [0.0, 3.14, -3.14]:
            sim.yaw_mpc.reset()
            assert_rate(send(plan(s, theta, r)), r, 0.5)
            assert_rate(send(plan(s * 2, theta + r * 0.1, 0.0)), r * 0.25**2 / (0.25**2 + 5 * 0.1**2), 0.5)
            assert_rate(send(plan(s * 3, theta + r * 0.1, 0.0)), 0.0, 0.5)

        for frame, pitch in [("map", 0.0), ("world", 0.3)]:
            sim.yaw_mpc.reset()
            send(plan(s, 0.0, r))
            assert_rate(send(plan(s * 2, 0.01, 0.0, frame=frame, pitch=pitch)), 0.0, 0.5)
            assert_rate(send(plan(s * 3, 0.01, -r)), -r, 0.5)
        # Both ends of the interval must be planar. Tilt only pose 1.
        sim.yaw_mpc.reset()
        send(plan(s, 0.0, r))
        tilted = plan(s * 2, 0.01, 0.0)
        tilted.poses[1].pose.orientation = plan(s * 2, 0.01, 0.0, pitch=0.3).poses[1].pose.orientation
        assert_rate(send(tilted), 0.0, 0.5)
        assert_rate(send(plan(s * 3, 0.01, -r)), -r, 0.5)
        for v, w in [(-0.3, 0.0), (0.0, 0.0), (0.0, r), (0.6, 2 * r), (2.0, 1.0)]:
            sim.yaw_mpc.reset()
            send(plan(s, 0.0, r))
            assert_rate(send(plan(s * 2, 0.01, w, speed=v)), min(w, 0.75), min(v, 1.0))
            assert_rate(send(plan(s * 3, 0.01, 0.0)), 0.0, 0.5)
        for bad_msg in [Path(), None]:
            sim.yaw_mpc.reset()
            send(plan(s, 0.0, r))
            sim.path_callback(bad_msg)
            assert_rate(send(plan(s * 2, 0.01, 0.0)), 0.0, 0.5)
        print("13 simulator callback sequences passed")
    finally:
        ex.shutdown()
        sim.destroy_node()
        driver.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    run()
