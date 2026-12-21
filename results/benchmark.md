# Benchmark results

## Summary per method

| Method | Success | Mean time [ms] | Mean path [m] (successes) | Mean efficiency | Mean expanded |
|---|---:|---:|---:|---:|---:|
| gradient | 1/9 | 19 | 11.05 | 0.85 | 52 |
| random_escape | 7/9 | 31 | 19.61 | 0.46 | 3225 |
| best_first | 8/9 | 248 | 11.33 | 0.72 | 29961 |
| navigation_function | 8/9 | 42 | 10.21 | 0.79 | 89370 |

## All runs

| Scenario | Method | Result | Path [m] | Effic. | Rot. [deg] | Min clr [m] | Expanded | Local min | Time [ms] |
|---|---|---|---:|---:|---:|---:|---:|---:|---:|
| 01_open_field | gradient | OK | 11.05 | 0.85 | 0 | 0.40 | 97 | 0 | 10 |
| 01_open_field | random_escape | OK | 11.05 | 0.85 | 0 | 0.40 | 97 | 0 | 10 |
| 01_open_field | best_first | OK | 11.09 | 0.85 | 0 | 0.40 | 97 | 0 | 10 |
| 01_open_field | navigation_function | OK | 11.28 | 0.84 | 0 | 0.57 | 90433 | 0 | 30 |
| 02_u_trap | gradient | FAIL (stuck in a local minimum of the potential) | 4.20 | 0.00 | 0 | 0.50 | 43 | 1 | 10 |
| 02_u_trap | random_escape | OK | 19.09 | 0.37 | 90 | 0.10 | 632 | 1 | 12 |
| 02_u_trap | best_first | OK | 13.53 | 0.52 | 150 | 0.41 | 8280 | 28 | 67 |
| 02_u_trap | navigation_function | OK | 9.42 | 0.74 | 0 | 0.57 | 105440 | 0 | 33 |
| 03_narrow_door | gradient | FAIL (stuck in a local minimum of the potential) | 2.48 | 0.00 | 10 | 0.49 | 38 | 1 | 45 |
| 03_narrow_door | random_escape | FAIL (local minimum, escape limit (60) reached) | 5.38 | 0.00 | 20 | 0.16 | 10545 | 2 | 85 |
| 03_narrow_door | best_first | OK | 6.60 | 0.88 | 180 | 0.10 | 101302 | 14 | 833 |
| 03_narrow_door | navigation_function | OK | 6.05 | 0.96 | 140 | 0.10 | 224928 | 0 | 107 |
| 04_corridor_turn | gradient | FAIL (stuck in a local minimum of the potential) | 4.85 | 0.00 | 70 | 0.25 | 103 | 1 | 33 |
| 04_corridor_turn | random_escape | OK | 10.79 | 0.70 | 210 | 0.05 | 297 | 1 | 34 |
| 04_corridor_turn | best_first | OK | 10.19 | 0.74 | 90 | 0.25 | 212 | 2 | 34 |
| 04_corridor_turn | navigation_function | OK | 10.17 | 0.74 | 90 | 0.22 | 14278 | 0 | 38 |
| 05_cluttered | gradient | FAIL (stuck in a local minimum of the potential) | 2.90 | 0.00 | 0 | 0.36 | 25 | 1 | 9 |
| 05_cluttered | random_escape | OK | 33.46 | 0.32 | 670 | 0.10 | 2506 | 4 | 18 |
| 05_cluttered | best_first | OK | 17.81 | 0.59 | 350 | 0.10 | 23699 | 197 | 184 |
| 05_cluttered | navigation_function | OK | 14.34 | 0.74 | 80 | 0.10 | 60057 | 0 | 22 |
| 06_maze | gradient | FAIL (stuck in a local minimum of the potential) | 4.80 | 0.00 | 0 | 0.20 | 25 | 1 | 3 |
| 06_maze | random_escape | OK | 39.70 | 0.18 | 2050 | 0.20 | 2807 | 6 | 10 |
| 06_maze | best_first | OK | 21.77 | 0.33 | 40 | 0.20 | 1090 | 140 | 7 |
| 06_maze | navigation_function | OK | 21.19 | 0.34 | 40 | 0.20 | 3450 | 0 | 3 |
| 07_parking_slot | gradient | FAIL (stuck in a local minimum of the potential) | 3.77 | 0.00 | 40 | 0.51 | 61 | 1 | 46 |
| 07_parking_slot | random_escape | OK | 13.96 | 0.35 | 670 | 0.05 | 3996 | 2 | 61 |
| 07_parking_slot | best_first | OK | 5.56 | 0.87 | 90 | 0.20 | 66406 | 14 | 581 |
| 07_parking_slot | navigation_function | OK | 5.21 | 0.93 | 90 | 0.20 | 157026 | 0 | 86 |
| 08_no_path | gradient | FAIL (stuck in a local minimum of the potential) | 3.70 | 0.00 | 0 | 0.50 | 38 | 1 | 10 |
| 08_no_path | random_escape | FAIL (local minimum, escape limit (60) reached) | 16.89 | 0.00 | 150 | 0.10 | 7148 | 2 | 36 |
| 08_no_path | best_first | FAIL (no path: start and goal are not connected in the C-space) | 0.00 | 0.00 | 0 | 0.00 | 66954 | 24 | 495 |
| 08_no_path | navigation_function | FAIL (no path: start and goal are not connected in the C-space) | 0.00 | 0.00 | 0 | 0.00 | 38750 | 0 | 22 |
| 09_goal_near_wall | gradient | FAIL (stuck in a local minimum of the potential) | 3.70 | 0.00 | 0 | 0.80 | 38 | 1 | 10 |
| 09_goal_near_wall | random_escape | OK | 9.25 | 0.44 | 320 | 0.10 | 998 | 1 | 13 |
| 09_goal_near_wall | best_first | OK | 4.04 | 1.00 | 0 | 0.50 | 1610 | 6 | 21 |
| 09_goal_near_wall | navigation_function | OK | 4.00 | 1.00 | 0 | 0.50 | 109972 | 0 | 35 |
