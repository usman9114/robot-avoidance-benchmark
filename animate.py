"""Top-down GIF of one encounter for each strategy.  python animate.py [seed]"""
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, PillowWriter
from matplotlib.patches import Circle, Rectangle

from robosim.core import PeriodicReplan, PlanOnce, World, make_scenarios, run_encounter


def main() -> None:
    seed = int(sys.argv[1]) if len(sys.argv) > 1 else 0
    sc = make_scenarios(seed + 1)[seed]
    world = World()
    runs = [run_encounter(sc, s, world, keep_trace=True) for s in (PlanOnce(), PeriodicReplan())]
    fig, axes = plt.subplots(1, 2, figsize=(10, 3.6))
    artists = []
    for ax, r in zip(axes, runs):
        ax.set_xlim(0, world.width_m); ax.set_ylim(0, world.height_m); ax.set_aspect("equal")
        for x0, y0, x1, y1 in world.boxes:
            ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, color="#888"))
        ax.plot(*sc.goal, "g*", ms=12)
        robot = Circle(sc.start, 0.25, color="#1f77b4"); obs = Circle(sc.obs_start, 0.25, color="#d62728")
        ax.add_patch(robot); ax.add_patch(obs)
        (trail,) = ax.plot([], [], "-", color="#1f77b4", lw=1)
        outcome = "COLLISION" if r.collision else ("goal" if r.reached_goal else "timeout")
        ax.set_title(f"{r.strategy} ({sc.kind}): {outcome}, {r.safety_stops} safety stops", fontsize=9)
        artists.append((robot, obs, trail, r.trace))
    frames = max(len(a[3]) for a in artists)

    def update(i):
        out = []
        for robot, obs, trail, tr in artists:
            j = min(i, len(tr) - 1)
            _, rx, ry, ox, oy = tr[j]
            robot.center, obs.center = (rx, ry), (ox, oy)
            trail.set_data([p[1] for p in tr[: j + 1]], [p[2] for p in tr[: j + 1]])
            out += [robot, obs, trail]
        return out

    anim = FuncAnimation(fig, update, frames=range(0, frames, 2), blit=True)
    Path("results").mkdir(exist_ok=True)
    out = Path("results") / f"encounter_{seed}_{sc.kind}.gif"
    anim.save(out, writer=PillowWriter(fps=20))
    print(out)


if __name__ == "__main__":
    main()
