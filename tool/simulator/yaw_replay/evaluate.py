"""Compare logs from loop.py. Only reads CSV files in the chosen directory."""

import csv
import math
import sys
import collections
from pathlib import Path

root = Path(sys.argv[1] if len(sys.argv) > 1 else ".")
assert (root / "base.csv").read_bytes() == (root / "off.csv").read_bytes(), "disabled path changed"


def read(name):
    data = collections.defaultdict(list)
    with (root / name).open() as f:
        for row in csv.DictReader(f):
            case = row.pop("case")
            data[case].append({k: float(v) for k, v in row.items()})
    return data


def end(a):
    q = a[-1]
    half = q["w"] * q["dt"] / 2
    d = q["v"] * q["dt"] * (math.sin(half) / half if half else 1.0)
    return q["x"] + d * math.cos(q["yaw"] + half), q["y"] + d * math.sin(q["yaw"] + half)


def variation(a):
    rates = [0.0] + [x["w"] for x in a] + [0.0]
    return sum(abs(x - y) for x, y in zip(rates, rates[1:]))


def elapsed(a):
    return sum(v["dt"] for v in a)


stock = read("base.csv")
mpc = read("on.csv")
assert stock.keys() == mpc.keys()
rows = []
for case, a in stock.items():
    b = mpc[case]
    diff = max(math.hypot(q["x"] - r["x"], q["y"] - r["y"]) for q, r in zip(a, b))
    rows.append(
        (
            case,
            len(a),
            len(b),
            variation(a),
            variation(b),
            math.dist(end(a), end(b)),
            diff,
            elapsed(b) - elapsed(a),
        )
    )
with (root / "comparison.csv").open("w", newline="") as out:
    wr = csv.writer(out, lineterminator="\n")
    wr.writerow(
        [
            "case",
            "base_steps",
            "mpc_steps",
            "base_tv_rad_per_s",
            "mpc_tv_rad_per_s",
            "end_gap_m",
            "max_common_sample_gap_m",
            "extra_time_s",
        ]
    )
    wr.writerows(rows)
for tag, g in [("initial", rows[:8]), ("extended", rows[8:40]), ("randomized", rows[40:]), ("all", rows)]:
    if not g:
        continue
    totals = [round(sum(v), 9) for v in list(zip(*g))[1:5]]
    print(tag, "totals", totals, f"reduction {100 * (1 - totals[3] / totals[2]):.3f}%")
    print(
        "better/equal/worse:",
        *(
            sum(round(row[4] - row[3], 8) * sign > 0 for row in g)
            if sign
            else sum(abs(row[4] - row[3]) < 1e-8 for row in g)
            for sign in [-1, 0, 1]
        ),
    )
    print("max end gap (m)", max((r[5], r[0]) for r in g), "max shared gap (m)", max((r[6], r[0]) for r in g))
    print("step differences", [(r[0], r[2] - r[1], round(r[-1], 3)) for r in g if r[2] != r[1]])
    print("higher TV", [(r[0], round(r[3], 3), round(r[4], 3)) for r in g if r[3] + 1e-6 < r[4]])
