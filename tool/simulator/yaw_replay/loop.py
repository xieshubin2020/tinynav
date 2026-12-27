"""Replay free-space planner paths through the simulator node on an isolated ROS graph.

The goal stays fixed in the world and every forward candidate has zero obstacle cost.
Each step regenerates the actual planner lattice from the previous integrated Twist.
No Gazebo, camera, physical motion, obstacle inference or networked ROS peers.
Run from any directory, with your checkout on PYTHONPATH, ROS 2 Jazzy and TinyNav
dependencies active. Pass --mode base on an unmodified checkout, then --mode off
and --mode on on the candidate branch. Use a fresh output path for each run.
"""

import argparse
import contextlib
import csv
import io
import math
import os
import random
from pathlib import Path
import time

os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "OFF"
os.environ.pop("ROS_STATIC_PEERS", None)
os.environ.pop("ROS_DISCOVERY_SERVER", None)
os.environ["ROS_DOMAIN_ID"] = "93"
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from geometry_msgs.msg import Twist
from nav_msgs.msg import Path as PathMsg
from std_msgs.msg import Header
from scipy.spatial.transform import Rotation

from tinynav.core.math_utils import matrix_to_quat
from tinynav.core.planning_node import PlanningNode, generate_trajectories
from tinynav.platforms.simulator_control import SimulatorControlNode


def advance(x, y, yaw, v, w, step):
    a = w * step / 2
    d = v * step * (math.sin(a) / a if a else 1)
    return x + d * math.cos(yaw + a), y + d * math.sin(yaw + a), yaw + 2 * a


def spin_until(executor, condition):
    deadline = time.monotonic() + 6
    while not condition():
        if time.monotonic() > deadline:
            raise RuntimeError("ROS loopback timed out")
        executor.spin_once(timeout_sec=0.03)


def drive(driver, commands, runner, case, out):
    x = y = 0.0
    angle = case.get("initial", 0.0)
    goal = np.array([*case["goal"], 0.0])
    driver.last_param = np.zeros(2)
    now_ns = 1_000_000_000
    cam = np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])
    rng = random.Random(case.get("seed", 15))
    variation = 0.0
    last_rate = 0.0
    for k in range(600):
        dist = math.hypot(goal[0] - x, goal[1] - y)
        if dist <= 0.4:
            break
        dt = case["dts"][k % len(case["dts"])]
        q = matrix_to_quat(Rotation.from_euler("z", angle).as_matrix() @ cam)
        candidates, rates = generate_trajectories(np.array([x, y, 0.0]), q)
        offset = case.get("jitter", 0.0) * np.array([rng.gauss(0, 1), rng.gauss(0, 1), 0])
        score = [
            PlanningNode.trajectory_cost(driver, traj, rate, 0.0, goal + offset, False)
            for traj, rate in zip(candidates, rates)
        ]
        chosen = int(np.argmin(score))
        driver.last_param = rates[chosen]
        header = Header()
        header.stamp.sec, header.stamp.nanosec = divmod(now_ns, 1_000_000_000)
        PlanningNode.publish_selected_path(driver, candidates, [chosen], header)
        spin_until(runner, lambda: len(commands) > 0)
        assert len(commands) == 1
        cmd = commands.pop()
        v, w = cmd.linear.x, cmd.angular.z
        assert math.isfinite(v) and math.isfinite(w)
        assert abs(v) <= 1.00000001 and abs(w) <= 0.75000001
        out.writerow([case["name"], k, now_ns, dt, x, y, angle, dist, chosen, v, w])
        variation += abs(w - last_rate)
        last_rate = w
        now_ns += round(dt * 1e9)
        x, y, angle = advance(x, y, angle, v, w, dt)
    else:
        raise RuntimeError("did not reach goal")
    return k, dist, variation + abs(last_rate), x, y


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--mode", choices=["base", "off", "on"], required=True)
    parser.add_argument("--csv", type=Path, required=True)
    parser.add_argument("--full", action="store_true")
    args = parser.parse_args()
    channel = f"/local_replay_{os.getpid()}"
    launch = [
        "--ros-args",
        "-r",
        "/planning/trajectory_path:=" + channel + "/plan",
        "-r",
        "/cmd_vel:=" + channel + "/twist",
    ]
    if args.mode != "base":
        launch += ["-p", "sim_yaw_mpc:=" + ("true" if args.mode == "on" else "false")]
    rclpy.init(args=launch)
    driver = Node("yaw_replay")
    sim = SimulatorControlNode()
    ex = SingleThreadedExecutor()
    ex.add_node(driver)
    ex.add_node(sim)
    commands = []
    try:
        driver.path_pub = driver.create_publisher(PathMsg, channel + "/plan", 10)
        driver.create_subscription(Twist, channel + "/twist", commands.append, 10)
        assert sim.cmd_pub.topic_name == channel + "/twist"
        spin_until(
            ex,
            lambda: (
                driver.path_pub.get_subscription_count() == 1 and sim.cmd_pub.get_subscription_count() == 1
            ),
        )
        with args.csv.open("x", newline="") as dst:
            w = csv.writer(dst, lineterminator="\n")
            w.writerow(["case", "step", "stamp_ns", "dt", "x", "y", "yaw", "distance", "index", "v", "w"])
            for spec in scenarios(args.full):
                with contextlib.redirect_stdout(io.StringIO()):
                    n, distance, tv, x, y = drive(driver, commands, ex, spec, w)
                print(
                    f"{spec['name']:18} {n:3d}  d={distance:.5f}  tv={tv:.8f}  x={x:.6f}  y={y:.6f}",
                    flush=True,
                )
    finally:
        ex.shutdown()
        sim.destroy_node()
        driver.destroy_node()
        rclpy.shutdown()


def scenarios(full):
    goals = [(5, 1), (5, -1), (5, 0), (5, 2), (3, 5), (10, 6), (0, 4), (-1, 4)]
    for j, goal in enumerate(goals):
        yield {"name": f"goal{j}", "goal": goal, "dts": [0.1]}
    if full:
        for j, goal in enumerate(
            [
                (4.2, 0.7),
                (7.2, -1.8),
                (3.75, 0.12),
                (2.3, 2.7),
                (6.2, -4.8),
                (5.1, 0.42),
                (4.36, 0.05),
                (12.0, 4.23),
            ]
        ):
            for name, dts in [
                ("5hz", [0.2]),
                ("15hz", [1 / 15]),
                ("uneven", [0.095, 0.08, 0.16, 0.07, 0.11, 0.09]),
            ]:
                yield {"name": f"hold{j}-{name}", "goal": goal, "dts": dts}
            yield {"name": f"hold{j}-noise", "goal": goal, "dts": [0.1], "jitter": 0.01, "seed": 70 + j}

        rng = random.Random(20261227)
        for i in range(48):
            # Independent oblique goals, randomized frame, irregular update times.
            bearing = rng.uniform(-math.pi, math.pi)
            heading = rng.uniform(-math.pi, math.pi)
            distance = rng.uniform(1.3, 9.5)
            yield dict(
                name=f"extra{i:02d}",
                goal=(distance * math.cos(bearing), distance * math.sin(bearing)),
                initial=heading,
                dts=[rng.uniform(0.0667, 0.180) for _ in range(11)],
                jitter=0.015 if i % 2 else 0.0,
                seed=1700 + i,
            )


if __name__ == "__main__":
    main()
