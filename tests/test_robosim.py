import numpy as np
import pytest

from robosim.core import (MeasuredPlanner, PeriodicReplan, PlanOnce, SafetyLayer, World,
                          astar, make_scenarios, run_encounter)


def test_astar_finds_shortest_straight_path():
    grid = np.zeros((5, 10), dtype=bool)
    path = astar(grid, (2, 0), (2, 9))
    assert path[0] == (2, 0) and path[-1] == (2, 9) and len(path) == 10


def test_astar_goes_around_a_wall_and_never_through_it():
    grid = np.zeros((7, 7), dtype=bool)
    grid[0:6, 3] = True  # wall with a gap at the bottom row
    path = astar(grid, (0, 0), (0, 6))
    assert path is not None
    assert not any(grid[c] for c in path)
    assert (6, 3) in path


def test_astar_returns_none_when_blocked():
    grid = np.zeros((5, 5), dtype=bool)
    grid[:, 2] = True
    assert astar(grid, (0, 0), (0, 4)) is None


def test_plan_result_is_not_available_before_its_measured_time():
    planner = MeasuredPlanner(World())
    grid = World().static_grid()
    planner.request(10.0, grid, (20, 2), (20, 70))
    req = planner.pending
    assert req.measured_s > 0  # a real measurement, not a preset value
    assert planner.collect(10.0 + req.measured_s / 2) is None
    assert planner.collect(req.ready_at) is req
    assert not planner.busy


def test_safety_layer_stops_when_close_and_closing():
    safety = SafetyLayer(stop_distance=1.2)
    v = safety.filter([0, 0], [1, 0], [1.0, 0], [-1, 0])
    assert np.allclose(v, 0) and safety.stops == 1


def test_safety_layer_lets_robot_move_away():
    safety = SafetyLayer(stop_distance=1.2)
    v = safety.filter([0, 0], [-1, 0], [1.0, 0], [0, 0])
    assert np.allclose(v, [-1, 0])


def test_safety_settings_are_read_only():
    safety = SafetyLayer()
    with pytest.raises(TypeError):
        safety._cfg["stop_distance"] = 0.0
    with pytest.raises(AttributeError):
        safety.stop_distance = 0.0


def test_scenarios_are_reproducible_and_alternate_kinds():
    a, b = make_scenarios(10, seed=3), make_scenarios(10, seed=3)
    assert a == b
    assert [s.kind for s in a[:4]] == ["head_on", "crossing", "head_on", "crossing"]


@pytest.mark.parametrize("strategy", [PlanOnce(), PeriodicReplan()])
def test_acceptance_open_world_reaches_goal(strategy):
    # Acceptance scenario: an obstacle that never comes near must not stop the robot.
    sc = make_scenarios(1)[0]
    far = type(sc)(sc.seed, "far", sc.start, sc.goal, (10.0, 11.5), (0.0, 0.0))
    r = run_encounter(far, strategy)
    assert r.reached_goal and not r.collision and r.safety_stops == 0


def test_acceptance_replanning_avoids_head_on_obstacle():
    sc = make_scenarios(1)[0]
    assert sc.kind == "head_on"
    assert run_encounter(sc, PlanOnce()).collision
    assert not run_encounter(sc, PeriodicReplan()).collision
