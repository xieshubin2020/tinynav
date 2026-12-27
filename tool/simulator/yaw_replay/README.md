# Isolated simulator yaw replay

The change under review is [7cd70bb](https://github.com/xieshubin2020/tinynav/commit/7cd70bb28b3a4458a63ef280f8c14d9a014e5d6d). This branch keeps the measurement scripts separate from the controller patch. AI assistance was used for implementation, testing and documentation.

## What ran

On each control step the driver regenerates TinyNav's trajectory lattice from the integrated pose, scores all candidates with `PlanningNode.trajectory_cost` and zero obstacle cost, and calls `PlanningNode.publish_selected_path`. A real ROS 2 Path goes to `SimulatorControlNode`. The returned Twist drives an ideal planar unicycle for the scheduled interval. The next iteration starts at the resulting pose. The experiment stops once the pose is within 0.40 m of the fixed goal. Sensor stamps, including irregular spacing, are simulated.

All messages stay within one process. The scripts turn off automatic discovery and remap both topics. Run in an isolated development environment with no other ROS participants. No hardware, Gazebo, cameras, obstacle avoidance, GPU inference or real-time deadline tests are involved. These results measure command changes in free space. They cannot establish safety, travel time gains, mechanical wear or energy consumption.

## Results

Each run starts and ends with a conceptual zero rate. Total variation (TV) is the sum of the absolute differences between consecutive yaw rate commands including both boundaries, in rad/s. Reduction uses the ratio of totals over a fixed case set. Steps exclude those two boundaries.

| Cases | Stock steps | MPC steps | Stock TV | MPC TV | Change |
| --- | ---: | ---: | ---: | ---: | ---: |
| 8 initial goals, 10 Hz | 783 | 783 | 22.500 | 12.595 | -44.02% |
| 32 additional frequency, jitter and noise cases | 3,096 | 3,098 | 101.357 | 53.205 | -47.51% |
| 48 randomized goals and starting headings | 4,139 | 4,138 | 122.357 | 92.823 | -24.14% |
| All 88 | 8,018 | 8,019 | 246.214 | 158.624 | -35.58% |

The first set informed development. I added the last 48 cases after selecting the bounds. For the 88 cases, 70 reduced TV and 18 were unchanged at 8 decimal places. All reached the same tolerance. Two cases took one extra step (67 and 100 ms of simulated time), one took one fewer (164 ms). The furthest endpoints of a paired run were 27.3 mm apart or less. Maximum separation at shared sample times was 33.5 mm or less. Neither statistic measures clearance from obstacles. See [the per-case results](comparison.csv) and [the goal at (5, 1) m](sample.csv).

Platform: Apple M4 Pro, arm64, ROS 2 Jazzy, rclpy 7.1.12, Fast DDS, Python 3.12.16, NumPy 1.26.4, SciPy 1.14.1, Numba 0.61.2. The default go2 model, nonnegative forward candidates and zero obstacle costs were used. No collision or sensor model is assumed. The reverse candidate receives the existing planner penalty.

## Reproduction

Check out this branch and use TinyNav's ROS 2 Jazzy Python environment. The commands below expect NumPy, SciPy, Numba and the ordinary Python dependencies of the planner and simulator to be available. They create two detached worktrees and new CSV files inside a temporary directory. Keep the same ROS configuration, Python packages and CPU for all three runs.

```bash
set -eu
replay="$(git rev-parse --show-toplevel)/tool/simulator/yaw_replay"
work="$(mktemp -d)"
git worktree add --detach "$work/base" e1a94d6a140163b9ce352ea00859fec60ad7fa9d
git worktree add --detach "$work/change" 7cd70bb28b3a4458a63ef280f8c14d9a014e5d6d
export ROBOT_TYPE=go2
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export VECLIB_MAXIMUM_THREADS=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export PYTHONDONTWRITEBYTECODE=1 NUMBA_CACHE_DIR="$work/numba"
PYTHONPATH="$work/change" python "$replay/guards.py"
for mode in base off on
do
    tree="$work/change"
    if test "$mode" = base
    then
        tree="$work/base"
    fi
    PYTHONPATH="$tree" python "$replay/loop.py" --mode "$mode" --csv "$work/$mode.csv" --full
done
python "$replay/evaluate.py" "$work"
git worktree remove "$work/base"
git worktree remove "$work/change"
echo "$work/comparison.csv"
```

Omit `--full` on all three runs for the eight-case smoke test. The evaluator checks byte equality between the original and disabled traces before reporting differences. The unmodified and disabled CSV files matched byte-for-byte on the test machine. Floating-point and planner tie-breaking differences across systems are possible. The results are descriptive and cover the stated fixtures only.
