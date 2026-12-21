# Micronavigator: Potential-Field Micro-Navigation for a Rectangular Robot

**Course:** Intelligent Robotics, practical work, Topic 3 (THI, Master AI, Prof. J. Schweiger)  
**Language / stack:** Python 3.10+ · NumPy · SciPy · Matplotlib · PyYAML  
**Package:** `micronav` v1.0.0 (CLI command `micronav`, interactive Matplotlib GUI)  
**Repository:** [https://github.com/gravityfall-007/Micronavigator](https://github.com/gravityfall-007/Micronavigator)

![U-trap scenario: gradient descent vs. random escape vs. best-first vs. navigation function](docs/figures/02_u_trap.png)

## Overview

Micronavigator plans collision-free paths for a **rectangular robot of any size** on a
**static occupancy grid**, using the **artificial potential field method**. Planning happens in
the full configuration space **(x, y, θ)**, so the robot's shape and orientation are part of the
plan: a long robot can turn to pass a door that would block it head-on.

The project covers the whole pipeline: defining scenarios, building the configuration space,
computing the potential, searching it with four strategies, showing the result, recording
statistics for every run, and evaluating the planners over a set of benchmark scenarios.

## Problem statement

> A planning system for micro-navigation is to be implemented. Planning is based on a static,
> simple occupancy grid using the potential field method. The robot has a rectangular shape of
> variable size. The plan found is visualized. Planning statistics are kept. The performance of
> the planner is evaluated using various planning scenarios.

## How it works

```
scenario.yaml ─┐
default.yaml ──┼─> merged config ─> OccupancyGrid ─> ConfigurationSpace (n_theta layers)
--set / GUI ───┘                                       │  C-obstacles + clearance
                                                       v
                               PotentialField U(θ, y, x)  or  NF1 navigation function
                                                       v
               Planner (gradient | random_escape | best_first | navigation_function)
                                                       v
                         PlanResult: path, statistics, potential, explored cells
                                                       v
                              visualisation (GUI / PNG) + statistics log (CSV)
```

1. **Occupancy grid.** A binary grid with metric resolution, built from shapes (rectangles,
   circles, polygons, walls, seeded random boxes) or an ASCII picture in a YAML scenario file.
2. **Configuration space.** For each of `n_theta` orientations, obstacles are dilated with the
   robot's swept footprint (plus a safety margin) to give the C-obstacles. A Euclidean distance
   transform gives the clearance of every configuration.
3. **Potential field.** U = U_att + U_rep (Khatib 1986): quadratic or conic attraction to the
   goal, and FIRAS-style repulsion inside an influence distance ρ₀.
4. **Search.** A 3-D lattice with up to 10 neighbours per configuration: 8 translations and
   2 on-the-spot rotations. Diagonal moves cannot cut obstacle corners.

### Planning strategies

| Strategy | Idea | Local minima | Complete? |
|---|---|---|---|
| `gradient` | Pure steepest descent on U | Gets stuck and reports it | No |
| `random_escape` | Descent plus random walks out of minima (Randomized Path Planner, Barraquand & Latombe) | Escapes with some probability | Probabilistically |
| `best_first` | Priority queue on U; fills a potential "well" until it spills over | Fills them, at the cost of extra expansions | Yes, at grid resolution |
| `navigation_function` | NF1 wavefront (Dijkstra) from the goal with an obstacle-clearance penalty; one minimum by construction | None | Yes, at grid resolution |

The complete planners report *no path* when start and goal are not connected. They never
return an invalid path.

## Features

- Rectangular robot with configurable length, width and safety margin
- Planning in (x, y, θ) with swept footprints, so rotations are collision-free
- Optional fixed goal orientation (for example, parking)
- Visualisation: potential, clearance and C-space heat maps, the path, robot footprints along
  the path, local minima, explored cells, and an animation of the robot
- Statistics for every run: success or failure reason, path length, efficiency, total rotation,
  minimum clearance, expanded nodes, local minima, escapes, timing; exported to CSV and Markdown
- Interactive simulator: parameter sliders, mouse editing of start, goal and obstacles, automatic
  reload when a scenario file changes, and saving of edited scenarios
- Layered configuration: defaults, then scenario, then command-line `--set` overrides
- Benchmark and parameter-sweep tools that produce tables and figures
- Test suite (pytest, 16 tests)

## Evaluation scenarios

| # | Scenario | What it tests |
|---|---|---|
| 1 | `01_open_field` | Baseline: scattered obstacles, no traps |
| 2 | `02_u_trap` | Classic local minimum: U-shaped obstacle in front of the goal |
| 3 | `03_narrow_door` | 0.7 m door: the 0.8 × 0.4 m robot must turn 90° to pass |
| 4 | `04_corridor_turn` | 1.0 m L-shaped corridor: the robot must rotate in the corner |
| 5 | `05_cluttered` | 35 seeded random boxes with many small minima |
| 6 | `06_maze` | ASCII maze with deep minima and long detours |
| 7 | `07_parking_slot` | Fixed goal orientation: enter a 1.0 m slot |
| 8 | `08_no_path` | Closed goal room: the planner must detect failure correctly |
| 9 | `09_goal_near_wall` | Goal close to a wall (goals non-reachable with obstacles nearby) |

## Results

Benchmark over all 9 scenarios × 4 strategies (`results/benchmark.md`):

| Strategy | Success | Mean time [ms] | Mean path [m] | Mean efficiency |
|---|---:|---:|---:|---:|
| `gradient` | 1/9 | 19 | 11.05 | 0.85 |
| `random_escape` | 7/9 | 31 | 19.61 | 0.46 |
| `best_first` | 8/9 | 248 | 11.33 | 0.72 |
| `navigation_function` | **8/9** | **42** | **10.21** | 0.79 |

The ninth scenario, `08_no_path`, has no solution. Both complete planners correctly report that
no path exists.

**Main findings**

- Plain gradient descent is not enough for micro-navigation. It gets stuck in local minima in
  almost every realistic case (doors, corridors, niches, goals near walls).
- Adding a search strategy (best-first), or replacing the potential with a navigation function,
  makes the method complete and reliable at grid resolution.
- The orientation dimension matters for a rectangular robot. Planning in (x, y, θ) lets long
  robots pass openings that a circular robot model would treat as blocked.
- The recommended default is `navigation_function`: it gave the shortest paths and was fast.
  `best_first` is the better choice when the classical Khatib potential itself should be followed.

## Project structure

```
Micronavigator/
├── src/micronav/      # package: grid, robot, C-space, potential, planner, GUI, CLI
├── scenarios/         # 9 YAML evaluation scenarios
├── config/            # default.yaml (all parameters)
├── results/           # benchmark & sweep CSV/Markdown + figures
├── docs/              # full documentation, demo guide, figures
├── tests/             # pytest suite
└── tools/             # documentation build script
```

## Limitations and possible extensions

- **Holonomic model.** Car-like robots would need kinematic constraints, for example
  Reeds–Shepp curves or hybrid A*.
- **Grid paths.** Paths are made of 8-connected moves, so path smoothing would give smoother
  trajectories.
- **Static map only.** Dynamic obstacles would need re-planning in a loop.
- **Conservative discretisation.** A finer resolution reduces over-inflation, at higher cost.
- **Pure-Python search loops.** Numba or a C++ extension could make them 10–100× faster.

## Further reading

- Source code: [https://github.com/gravityfall-007/Micronavigator](https://github.com/gravityfall-007/Micronavigator)
  (clone with `git clone https://github.com/gravityfall-007/Micronavigator.git`)
- Setup and usage: [`README.md`](README.md)
- Full technical report: [`docs/Micronavigator_Documentation.md`](docs/Micronavigator_Documentation.md)
- Live demo guide: [`docs/DEMO_GUIDE.md`](docs/DEMO_GUIDE.md)
