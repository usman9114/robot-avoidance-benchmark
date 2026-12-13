"""Run every scenario through every strategy; write CSV, a summary table and a chart.

  python benchmark.py            # 40 encounters (the client's real job asks for 200)
  python benchmark.py --n 200
"""
import argparse
import csv
import platform
from collections import defaultdict
from dataclasses import asdict
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

from robosim.core import PeriodicReplan, PlanOnce, World, make_scenarios, run_encounter

OUT = Path("results")
FIELDS = ["seed", "kind", "strategy", "reached_goal", "collision", "time_s", "min_distance_m",
          "safety_stops", "plans", "plan_ms_mean", "plan_ms_max"]


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--n", type=int, default=40)
    ap.add_argument("--seed", type=int, default=7)
    ap.add_argument("--resolution", type=int, default=4, help="grid cells per metre: the computational load level")
    args = ap.parse_args()
    OUT.mkdir(exist_ok=True)
    world = World(resolution=args.resolution)
    rows = []
    for sc in make_scenarios(args.n, args.seed):
        for strat in (PlanOnce(), PeriodicReplan()):
            r = asdict(run_encounter(sc, strat, world))
            r.pop("trace")
            rows.append(r)
    with (OUT / "encounters.csv").open("w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=FIELDS)
        w.writeheader()
        w.writerows(rows)

    groups = defaultdict(list)
    for r in rows:
        groups[(r["strategy"], r["kind"])].append(r)
    lines = ["| strategy | kind | n | collisions | reached goal | mean time s | safety stops | plans | plan ms mean | plan ms max |",
             "|---|---|---|---|---|---|---|---|---|---|"]
    for (s, k), rs in sorted(groups.items()):
        n = len(rs)
        lines.append(
            f"| {s} | {k} | {n} | {sum(r['collision'] for r in rs)} | {sum(r['reached_goal'] for r in rs)} | "
            f"{sum(r['time_s'] for r in rs)/n:.1f} | {sum(r['safety_stops'] for r in rs)} | "
            f"{sum(r['plans'] for r in rs)} | {sum(r['plan_ms_mean'] for r in rs)/n:.2f} | "
            f"{max(r['plan_ms_max'] for r in rs):.2f} |")
    lines.append(f"\nMachine: {platform.machine()}, Python {platform.python_version()}. "
                 f"Seed {args.seed}, {args.n} encounters, {args.resolution} cells per metre. Planning times are real measurements and vary between machines and runs.")
    (OUT / "summary.md").write_text("\n".join(lines) + "\n")
    print("\n".join(lines))

    fig, ax = plt.subplots(figsize=(6, 3.5))
    labels = [f"{s}\n{k}" for (s, k) in sorted(groups)]
    ax.bar(labels, [sum(r["collision"] for r in groups[g]) for g in sorted(groups)], color="#c44e52")
    ax.set_ylabel("collisions")
    ax.set_title("Collisions per strategy and encounter type")
    fig.tight_layout()
    fig.savefig(OUT / "collisions.png", dpi=120)


if __name__ == "__main__":
    main()
