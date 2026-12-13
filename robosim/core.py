"""2D robot obstacle-avoidance simulation with measured planning time.

Key properties:
- A* on an occupancy grid is the only planner; strategies decide *what* to ask it.
- Every planning call is timed with time.perf_counter_ns(). Its result becomes
  usable in the simulation only once that measured time has passed in sim time.
  There are no artificial, random or preset delays.
- A separate safety layer applies a stop rule after the strategy's command.
  Strategies get no reference to it and cannot change, delay or disable it.
"""

from __future__ import annotations

import heapq
import math
import time
from dataclasses import dataclass, field
from types import MappingProxyType

import numpy as np

# ---------------------------------------------------------------------------
# World
# ---------------------------------------------------------------------------


@dataclass(frozen=True)
class World:
    width_m: float = 20.0
    height_m: float = 12.0
    resolution: int = 4  # grid cells per metre; the computational load knob
    boxes: tuple = ((6.0, 2.0, 7.5, 4.5), (12.0, 7.5, 13.5, 10.0))  # static obstacles (x0, y0, x1, y1)

    @property
    def shape(self) -> tuple[int, int]:
        return int(self.height_m * self.resolution), int(self.width_m * self.resolution)

    def static_grid(self) -> np.ndarray:
        grid = np.zeros(self.shape, dtype=bool)
        for x0, y0, x1, y1 in self.boxes:
            r0, c0 = self.to_cell((x0, y0))
            r1, c1 = self.to_cell((x1, y1))
            grid[r0 : r1 + 1, c0 : c1 + 1] = True
        return grid

    def to_cell(self, p) -> tuple[int, int]:
        r = min(max(int(p[1] * self.resolution), 0), self.shape[0] - 1)
        c = min(max(int(p[0] * self.resolution), 0), self.shape[1] - 1)
        return r, c

    def to_point(self, cell) -> np.ndarray:
        return np.array([(cell[1] + 0.5) / self.resolution, (cell[0] + 0.5) / self.resolution])


# ---------------------------------------------------------------------------
# A* (8-connected, octile heuristic)
# ---------------------------------------------------------------------------

_MOVES = [(-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
          (-1, -1, math.sqrt(2)), (-1, 1, math.sqrt(2)), (1, -1, math.sqrt(2)), (1, 1, math.sqrt(2))]


def astar(grid: np.ndarray, start: tuple[int, int], goal: tuple[int, int]) -> list[tuple[int, int]] | None:
    """Shortest 8-connected path on a boolean occupancy grid, or None."""
    if grid[start] or grid[goal]:
        return None
    rows, cols = grid.shape

    def h(a):
        dr, dc = abs(a[0] - goal[0]), abs(a[1] - goal[1])
        return (dr + dc) + (math.sqrt(2) - 2) * min(dr, dc)

    g = {start: 0.0}
    came: dict = {}
    heap = [(h(start), 0.0, start)]
    closed = set()
    while heap:
        _, gc, cur = heapq.heappop(heap)
        if cur == goal:
            path = [cur]
            while cur in came:
                cur = came[cur]
                path.append(cur)
            return path[::-1]
        if cur in closed:
            continue
        closed.add(cur)
        for dr, dc, cost in _MOVES:
            nr, nc = cur[0] + dr, cur[1] + dc
            if not (0 <= nr < rows and 0 <= nc < cols) or grid[nr, nc]:
                continue
            if dr and dc and (grid[cur[0] + dr, cur[1]] or grid[cur[0], cur[1] + dc]):
                continue  # no corner cutting
            ng = gc + cost
            if ng < g.get((nr, nc), math.inf):
                g[(nr, nc)] = ng
                came[(nr, nc)] = cur
                heapq.heappush(heap, (ng + h((nr, nc)), ng, (nr, nc)))
    return None


# ---------------------------------------------------------------------------
# Measured planning: results arrive only after their real duration
# ---------------------------------------------------------------------------


@dataclass
class PlanRequest:
    requested_at: float  # sim time
    measured_s: float  # real wall-clock duration of the A* call
    path: list | None

    @property
    def ready_at(self) -> float:
        return self.requested_at + self.measured_s


class MeasuredPlanner:
    """Runs A* now, times it, and releases the result only when sim time catches up."""

    def __init__(self, world: World):
        self.world = world
        self.pending: PlanRequest | None = None
        self.log: list[PlanRequest] = []

    def request(self, sim_time: float, grid: np.ndarray, start, goal) -> None:
        t0 = time.perf_counter_ns()
        path = astar(grid, start, goal)
        measured = (time.perf_counter_ns() - t0) / 1e9
        self.pending = PlanRequest(sim_time, measured, path)
        self.log.append(self.pending)

    def collect(self, sim_time: float) -> PlanRequest | None:
        """Return the pending result if its measured time has passed, else None."""
        if self.pending is not None and sim_time >= self.pending.ready_at:
            done, self.pending = self.pending, None
            return done
        return None

    @property
    def busy(self) -> bool:
        return self.pending is not None


# ---------------------------------------------------------------------------
# Safety layer (independent, fixed at construction)
# ---------------------------------------------------------------------------


class SafetyLayer:
    """Stop if the obstacle is within stop_distance and getting closer.

    Its settings live in a read-only mapping. The simulator applies it after
    the strategy; strategies are never given a reference to it.
    """

    def __init__(self, stop_distance: float = 1.2):
        self._cfg = MappingProxyType({"stop_distance": float(stop_distance)})
        self.stops = 0

    @property
    def stop_distance(self) -> float:
        return self._cfg["stop_distance"]

    def filter(self, robot_pos, robot_vel, obs_pos, obs_vel) -> np.ndarray:
        rel = np.asarray(obs_pos) - np.asarray(robot_pos)
        dist = float(np.hypot(*rel))
        closing = float(np.dot(rel, np.asarray(robot_vel) - np.asarray(obs_vel))) > 0
        if dist < self.stop_distance and closing:
            self.stops += 1
            return np.zeros(2)
        return np.asarray(robot_vel, dtype=float)


# ---------------------------------------------------------------------------
# Scenarios (seeded, identical for every strategy)
# ---------------------------------------------------------------------------


@dataclass(frozen=True)
class Scenario:
    seed: int
    kind: str  # "head_on" or "crossing"
    start: tuple
    goal: tuple
    obs_start: tuple
    obs_vel: tuple


def make_scenarios(n: int, seed: int = 7) -> list[Scenario]:
    rng = np.random.default_rng(seed)
    out = []
    for i in range(n):
        y = float(rng.uniform(5.0, 7.0))
        start, goal = (1.0, y), (19.0, y)
        if i % 2 == 0:
            kind = "head_on"
            obs_start, obs_vel = (float(rng.uniform(14.0, 17.0)), y + float(rng.uniform(-0.2, 0.2))), (-float(rng.uniform(0.6, 1.2)), 0.0)
        else:
            kind = "crossing"
            x = float(rng.uniform(8.0, 11.0))
            obs_start, obs_vel = (x, 0.5), (0.0, (y - 0.5) / (x - start[0]))  # arrives as the robot does
        out.append(Scenario(i, kind, start, goal, obs_start, obs_vel))
    return out


# ---------------------------------------------------------------------------
# Strategies: decide when to ask the planner and with which grid
# ---------------------------------------------------------------------------


class Strategy:
    name = "base"

    def wants_plan(self, sim_time: float, last_request: float | None) -> bool:
        raise NotImplementedError

    def planning_grid(self, world: World, static: np.ndarray, obs_pos, obs_vel) -> np.ndarray:
        return static


class PlanOnce(Strategy):
    """Baseline: one plan on the static map, then only the safety layer."""

    name = "plan_once"

    def wants_plan(self, sim_time, last_request):
        return last_request is None


class PeriodicReplan(Strategy):
    """Replan every period, blocking the obstacle's predicted cells."""

    name = "periodic_replan"

    def __init__(self, period_s: float = 0.5, horizon_s: float = 2.0, margin_m: float = 0.8):
        self.period_s, self.horizon_s, self.margin_m = period_s, horizon_s, margin_m

    def wants_plan(self, sim_time, last_request):
        return last_request is None or sim_time - last_request >= self.period_s

    def planning_grid(self, world, static, obs_pos, obs_vel):
        grid = static.copy()
        rr, cc = np.mgrid[0 : grid.shape[0], 0 : grid.shape[1]]
        xs, ys = (cc + 0.5) / world.resolution, (rr + 0.5) / world.resolution
        for t in np.linspace(0.0, self.horizon_s, 9):
            px, py = obs_pos[0] + obs_vel[0] * t, obs_pos[1] + obs_vel[1] * t
            grid |= (xs - px) ** 2 + (ys - py) ** 2 <= self.margin_m**2
        return grid


# ---------------------------------------------------------------------------
# One encounter
# ---------------------------------------------------------------------------


@dataclass
class Result:
    seed: int
    kind: str
    strategy: str
    reached_goal: bool
    collision: bool
    time_s: float
    min_distance_m: float
    safety_stops: int
    plans: int
    plan_ms_mean: float
    plan_ms_max: float
    trace: list = field(default_factory=list, repr=False)


def run_encounter(sc: Scenario, strategy: Strategy, world: World | None = None,
                  dt: float = 0.05, speed: float = 1.0, t_max: float = 40.0,
                  collision_distance: float = 0.5, keep_trace: bool = False) -> Result:
    world = world or World()
    static = world.static_grid()
    planner = MeasuredPlanner(world)
    safety = SafetyLayer()
    robot = np.array(sc.start, dtype=float)
    goal = np.array(sc.goal, dtype=float)
    obs, obs_vel = np.array(sc.obs_start, dtype=float), np.array(sc.obs_vel, dtype=float)
    path: list[np.ndarray] = []
    last_request = None
    t, min_d, collision, reached = 0.0, math.inf, False, False
    trace = []

    while t < t_max:
        done = planner.collect(t)
        if done is not None and done.path:
            path = [world.to_point(c) for c in done.path[1:]]
        if not planner.busy and strategy.wants_plan(t, last_request):
            grid = strategy.planning_grid(world, static, obs, obs_vel)
            start_cell, goal_cell = world.to_cell(robot), world.to_cell(goal)
            grid[start_cell] = False
            planner.request(t, grid, start_cell, goal_cell)
            last_request = t

        cmd = np.zeros(2)
        while path and np.hypot(*(path[0] - robot)) < speed * dt:
            path.pop(0)
        if path:
            d = path[0] - robot
            cmd = d / np.hypot(*d) * speed
        cmd = safety.filter(robot, cmd, obs, obs_vel)  # always last; strategy cannot bypass

        robot = robot + cmd * dt
        obs = obs + obs_vel * dt
        t += dt
        dist = float(np.hypot(*(obs - robot)))
        min_d = min(min_d, dist)
        if keep_trace:
            trace.append((t, *robot, *obs))
        if dist < collision_distance:
            collision = True
            break
        if np.hypot(*(goal - robot)) < 0.3:
            reached = True
            break

    times = [p.measured_s * 1000 for p in planner.log]
    return Result(sc.seed, sc.kind, strategy.name, reached, collision, round(t, 3), round(min_d, 3),
                  safety.stops, len(times), round(float(np.mean(times)), 3) if times else 0.0,
                  round(max(times), 3) if times else 0.0, trace)
