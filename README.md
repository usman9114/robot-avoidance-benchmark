# robot-avoidance-benchmark

This is a small 2D simulation in plain Python (NumPy, Matplotlib, pytest). A robot
follows an A* route while one moving obstacle comes at it, either head-on or
crossing. Two sample strategies run on identical, seeded scenarios. It needs no ROS,
no physics engine and no cloud, and it runs on an ordinary laptop.

![head-on encounter](results/encounter_0_head_on.gif)

## The three ideas it demonstrates

1. **Planning time is measured, never preset.** `MeasuredPlanner` times each A* call
   with `time.perf_counter_ns()`. The new path is used only once simulation time has
   moved past `request time + measured duration`. While it waits, the robot keeps
   following its old path. Nothing in the simulation adds random or fixed delays.
2. **The safety layer is independent.**
   - `SafetyLayer` stops the robot whenever the obstacle is closer than 1.2 m and
     getting closer.
   - The simulator always applies it last, after the strategy's command.
   - Strategies never receive a reference to it, and its setting is read-only.
   - Tests check all of this.
3. **Every strategy sees the same encounters.** `make_scenarios(n, seed)` builds the
   same encounters every time, alternating head-on and crossing, and every strategy
   runs on that same list.

## Run it

```bash
python3 -m venv .venv && .venv/bin/pip install -r requirements.txt
.venv/bin/python -m pytest -q          # 11 tests
.venv/bin/python benchmark.py          # 40 encounters -> results/encounters.csv, summary.md, collisions.png
.venv/bin/python benchmark.py --n 200 --resolution 16   # bigger run, heavier planning load
.venv/bin/python animate.py 0          # GIF of encounter 0, both strategies side by side
```

`--resolution` is the computational load level: it sets the number of grid cells per
metre, and a finer grid makes each A* call slower.

## Results (one run, 40 encounters, 4 cells per metre, Apple arm64 laptop)

| strategy | kind | n | collisions | reached goal | mean time s | safety stops | plans | plan ms mean | plan ms max |
|---|---|---|---|---|---|---|---|---|---|
| periodic_replan | crossing | 20 | 0 | 20 | 23.5 | 186 | 923 | 0.27 | 0.73 |
| periodic_replan | head_on | 20 | 0 | 20 | 19.8 | 356 | 775 | 0.36 | 1.37 |
| plan_once | crossing | 20 | 0 | 20 | 20.0 | 887 | 20 | 0.25 | 0.26 |
| plan_once | head_on | 20 | 20 | 0 | 8.1 | 329 | 20 | 0.25 | 0.29 |

**Two strategies, two different failures.**
- **`plan_once`** plans once on the static map and leaves the rest to the safety stop.
  - Every head-on encounter ends in a collision: stopping does not help when the
    obstacle keeps coming.
  - In crossing encounters it simply waits until the obstacle has passed.
- **`periodic_replan`** blocks the obstacle's predicted cells and replans every 0.5 s.
  - It avoided every collision.
  - It is slower on crossings than `plan_once`.

**Load changes the outcome, not only the timing.** A test run with 20 encounters at
16 cells per metre put each A* call at about 2 to 4 ms on average, with a maximum of
19 ms. In that run, `periodic_replan` collided in 5 of 10 crossing encounters. I have
not yet worked out why; it is the kind of effect a load level is there to expose.

Planning times are real measurements, so they differ between machines and runs. The
CSV records each encounter.

## What this is and is not

This is a self-made demo, built to show a working method for this kind of benchmark.
The two strategies are simple examples. They are not anyone's research strategies.
