| strategy | kind | n | collisions | reached goal | mean time s | safety stops | plans | plan ms mean | plan ms max |
|---|---|---|---|---|---|---|---|---|---|
| periodic_replan | crossing | 20 | 0 | 20 | 23.5 | 186 | 923 | 0.27 | 0.73 |
| periodic_replan | head_on | 20 | 0 | 20 | 19.8 | 356 | 775 | 0.36 | 1.37 |
| plan_once | crossing | 20 | 0 | 20 | 20.0 | 887 | 20 | 0.25 | 0.26 |
| plan_once | head_on | 20 | 20 | 0 | 8.1 | 329 | 20 | 0.25 | 0.29 |

Machine: arm64, Python 3.15.2. Seed 7, 40 encounters, 4 cells per metre. Planning times are real measurements and vary between machines and runs.
