# Isolated simulator yaw replay

The change under review is [fd81ccc](https://github.com/xieshubin2020/tinynav/commit/fd81cccb25ab0136b7f28177b7c692e82df5437e). This branch keeps the measurement scripts separate from the controller patch. Implementation, tests and documentation were AI-assisted.

## What ran

On each control step the driver regenerates TinyNav's trajectory lattice from the integrated pose, scores all candidates with `PlanningNode.trajectory_cost` and zero obstacle cost, and calls `PlanningNode.publish_selected_path`. A real ROS 2 Path goes to `SimulatorControlNode`. The returned Twist drives an ideal planar unicycle for the scheduled interval. The next iteration starts at the resulting pose. The experiment stops once the pose is within 0.40 m of the fixed goal. Sensor stamps, including irregular spacing, are simulated.

All messages stay within one process. The scripts turn off automatic discovery and remap both topics. Run in an isolated development environment with no other ROS participants. No hardware, Gazebo, cameras, obstacle avoidance, GPU inference or real-time deadline tests are involved. These results measure command changes in free space. They cannot establish safety, travel time gains, mechanical wear or energy consumption.

## Results

Each run starts and ends with a conceptual zero rate. Total variation (TV) is the sum of the absolute differences between consecutive yaw rate commands including both boundaries, in rad/s. Reduction uses the ratio of totals over a fixed case set. Steps exclude those two boundaries.

| Cases | Stock steps | MPC steps | Stock TV | MPC TV | Change |
| --- | ---: | ---: | ---: | ---: | ---: |
| 8 initial goals, 10 Hz | 783 | 783 | 22.500 | 12.595 | -44.021% |
| 32 additional frequency, jitter and noise cases | 3,096 | 3,098 | 101.357 | 53.205 | -47.507% |
| 48 randomized goals and starting headings | 4,139 | 4,138 | 122.357 | 92.823 | -24.137% |
| All 88 | 8,018 | 8,019 | 246.214 | 158.624 | -35.575% |

The first set informed development. The last 48 cases were added after selecting the bounds. For the 88 cases, 70 reduced TV and 18 differed by less than 1e-8 rad/s. All reached the same tolerance. Two cases took one extra step (67 and 100 ms of simulated time), one took one fewer (164 ms). The furthest endpoints of a paired run were 27.3 mm apart or less. Maximum separation at shared sample times was 33.5 mm or less. Neither statistic measures clearance from obstacles. See [the per-case results](comparison.csv) and [the goal at (5, 1) m](sample.csv).

For the goal at (5, 1) m, stock and MPC took 85 steps. The first yaw difference above 1e-8 rad/s occurs at step 15. The planner chooses straight motion after a 0.10714 rad/s turn. MPC emits 0.05952 rad/s, then zero at step 16. By step 17 the two paths have diverged enough to select different lattice entries. This is a closed-loop comparison, so each controller sees its own replans.

The replay used an arm64 host with ROS 2 Jazzy, rclpy 7.1.12, Fast DDS, Python 3.12.16, NumPy 1.26.4, SciPy 1.14.1 and Numba 0.61.2. The default go2 model, nonnegative forward candidates and zero obstacle costs were used. No collision or sensor model is assumed. The reverse candidate receives the existing planner penalty.

The CSV files above use NumPy 1.26.4. A second full run with the project's pinned NumPy 1.26.1 made the same candidate choices in each mode. The two versions differed by less than 1e-12 in every numeric trace field. With 1.26.1, the original, patched with no parameter and patched with the parameter set to false produced byte-identical traces. All 13 callback sequences passed, including a path where only the second pose tilts out of the plane.

## Reproduction

Check out this branch and use TinyNav's ROS 2 Jazzy Python environment. The commands below expect NumPy, SciPy, Numba and the ordinary Python dependencies of the planner and simulator to be available. They create two detached worktrees and new CSV files inside a temporary directory. Keep the same ROS configuration, Python packages and CPU for all four runs.

```bash
set -eu
replay="$(git rev-parse --show-toplevel)/tool/simulator/yaw_replay"
work="$(mktemp -d)"
git worktree add --detach "$work/base" e1a94d6a140163b9ce352ea00859fec60ad7fa9d
git worktree add --detach "$work/change" fd81cccb25ab0136b7f28177b7c692e82df5437e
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
# --mode base passes no parameter, including when run on the patched tree.
PYTHONPATH="$work/change" python "$replay/loop.py" --mode base --csv "$work/default.csv" --full
cmp "$work/base.csv" "$work/default.csv"
python "$replay/evaluate.py" "$work"
git worktree remove "$work/base"
git worktree remove "$work/change"
echo "$work/comparison.csv"
```

Omit `--full` on all four runs for the eight-case smoke test. The evaluator checks byte equality between the original and disabled traces before reporting differences. Floating-point and planner tie-breaking differences across systems are possible. The results are descriptive and cover the stated fixtures only.
