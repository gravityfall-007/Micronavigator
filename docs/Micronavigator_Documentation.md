# Intelligent Robotics – Practical Work

## Topic 3: Micronavigator – Potential Field Planning for a Rectangular Robot

| | |
|---|---|
| **Course** | Intelligent Robotics, Master AI – Technische Hochschule Ingolstadt |
| **Lecturer** | Prof. J. Schweiger |
| **Author** | *&lt;your name&gt;*, matriculation no. *&lt;…&gt;* |
| **Date** | *&lt;submission date&gt;* |
| **Language / tools** | Python 3.13, NumPy, SciPy, Matplotlib, PyYAML, pytest |

---

## Contents

1. [Task](#1-task)
2. [Solution overview](#2-solution-overview)
3. [Theory](#3-theory)
4. [Design and implementation](#4-design-and-implementation)
5. [Planning statistics](#5-planning-statistics)
6. [Scenarios](#6-scenarios)
7. [Evaluation](#7-evaluation)
8. [Interactive simulator (live demo)](#8-interactive-simulator-live-demo)
9. [Tests](#9-tests)
10. [Limitations and possible extensions](#10-limitations-and-possible-extensions)
11. [Conclusion](#11-conclusion)
12. [References](#12-references)
- [Appendix A – Configuration reference](#appendix-a--configuration-reference)
- [Appendix B – Scenario file format](#appendix-b--scenario-file-format)

---

## 1. Task

> *A planning system for micro-navigation is to be implemented. Planning is based on a static,
> simple occupancy grid using the potential field method. The robot has a rectangular shape of
> variable size. The plan found is visualized. Planning statistics are kept. The performance of the
> planner is evaluated using various planning scenarios.*

*Micro-navigation* is the local, fine-grained part of robot navigation. A global (macro) planner
supplies a route between rooms. The micro-navigator moves the robot precisely through the local
environment: around furniture, through doors, along corridors and into parking or docking
positions. In these situations the **real shape and orientation** of the robot matter. A point or
circle model is either unsafe (too small) or too conservative (a long robot no longer fits through a
door).

## 2. Solution overview

The Micronavigator is a Python package (`micronav`) with a command-line interface and an
interactive Matplotlib GUI. Planning takes place in the **configuration space (x, y, θ)** of the
rectangular robot. An artificial potential field is defined on this space and searched with four
different strategies.

| Requirement | Solution | Where |
|---|---|---|
| Static, simple occupancy grid | Binary grid (`True` = occupied) with metric resolution. Built from geometric shapes (rect, circle, polygon, wall, random boxes) or an ASCII picture defined in a YAML scenario file | `grid.py` |
| Rectangular robot of variable size | `RectRobot(length, width, safety_margin)`. The footprint is rasterised for every orientation. Size can be changed in the scenario file, by `--set`, or with GUI sliders | `robot.py` |
| Correct handling of the shape | 3-D configuration space: for each of `n_theta` orientations the occupied cells are dilated with the (swept) robot footprint → C-obstacles. Clearance per configuration via a Euclidean distance transform | `cspace.py` |
| Potential field method | U = U_att + U_rep (Khatib): quadratic or conic attraction, FIRAS-type repulsion with influence distance ρ0 | `potential.py` |
| Planning | Four strategies on the potential: **gradient** (pure steepest descent), **random_escape** (randomised escape from local minima, RPP), **best_first** (best-first search on U), **navigation_function** (numerical navigation function NF1, free of local minima) | `planner.py` |
| Plan is visualised | Map, potential / clearance / C-space heat map, path, robot footprints along the path, local minima, explored cells, animation of the robot | `visualize.py`, `gui.py` |
| Planning statistics are kept | `PlanStats` record per run (success, failure reason, path length, rotation, clearance, nodes expanded, local minima, escapes, times …). A `StatsLog` collects all runs and exports CSV/Markdown | `stats.py` |
| Evaluation with various scenarios | 9 scenario files, benchmark (all scenarios × all methods) and parameter sweeps, with tables and figures | `benchmark.py`, `scenarios/` |
| Editable parameters / scenarios | Layered configuration (defaults < scenario < overrides). GUI sliders and mouse editing, automatic reload when the YAML file is edited, saving of edited scenarios | `config.py`, `scenario.py`, `gui.py` |

Program flow for a single planning request:

```
scenario.yaml ─┐
default.yaml ──┼─> merged config ─> OccupancyGrid ─> ConfigurationSpace (n_theta layers)
--set / GUI ───┘                                           │   C-obstacles + clearance
                                                           v
                                     PotentialField U(θ,y,x) │ or NF1 (Dijkstra)
                                                           v
                     Planner (gradient | random_escape | best_first | navigation_function)
                                                           v
                                PlanResult: path, PlanStats, potential, explored cells
                                                           v
                                    visualisation (GUI / PNG) + StatsLog (CSV)
```

## 3. Theory

### 3.1 Occupancy grid

The environment is a 2-D grid with resolution *r* (m/cell). Cell (i<sub>y</sub>, i<sub>x</sub>) covers
[i<sub>x</sub>·r, (i<sub>x</sub>+1)·r) × [i<sub>y</sub>·r, (i<sub>y</sub>+1)·r). As required by the task the grid is
**static and simple**: each cell is either free or occupied (no probabilities). A shape marks every
cell it overlaps. The map border and everything outside the map count as occupied.

### 3.2 Configuration space of a rectangular robot

A configuration is q = (x, y, θ). The robot occupies the rectangle

  A(q) = { (x, y) + R(θ)·(u, v) : |u| ≤ L/2 + m, |v| ≤ W/2 + m }

with length *L*, width *W* and safety margin *m*. A rectangle is **point symmetric**, so θ and
θ + 180° occupy exactly the same cells. The orientation therefore only has to be sampled in
[0°, 180°), which halves the C-space compared to [0°, 360°).

**C-obstacles.** For orientation bin *k* the robot footprint is rasterised as a binary kernel
K<sub>k</sub>. The C-obstacle layer is the morphological dilation (Minkowski sum) of the obstacle cells
with the footprint:

  C<sub>obs,k</sub> = O ⊕ K<sub>k</sub>

The robot centre in a cell of C<sub>obs,k</sub> means the rectangle overlaps an obstacle. This reduces
collision checking for every later query to one array look-up.

**Swept kernels.** The planner only knows discrete orientations. When it rotates from bin *k* to
*k+1*, the robot passes through all angles in between. Each kernel K<sub>k</sub> is therefore the union of
the footprints over [θ<sub>k</sub> − Δθ/2, θ<sub>k</sub> + Δθ/2]. Two neighbouring bins share the boundary angle, so
every rotation step on the lattice is collision free.

**Clearance.** The Euclidean distance transform of each free layer gives ρ(q), the distance from q to
the nearest C-obstacle in that layer. It approximates the distance between the robot's outline and
the closest obstacle, and it is the input of the repulsive potential.

### 3.3 Potential field (Khatib 1986)

The robot is treated as a particle in the C-space, moving under the force −∇U of an artificial
potential

  U(q) = U<sub>att</sub>(q) + U<sub>rep</sub>(q)

**Attractive potential** (*d* = distance to the goal):

- quadratic: U<sub>att</sub> = ½ · k<sub>att</sub> · d²  (force grows with distance)
- conic: U<sub>att</sub> = k<sub>att</sub> · d  (constant force magnitude)

If a goal orientation θ<sub>g</sub> is given, the distance also contains the rotation, weighted by a lever
arm (the half diagonal *R* of the rectangle):

  d² = (x − x<sub>g</sub>)² + (y − y<sub>g</sub>)² + (w<sub>rot</sub> · R · Δθ)²

**Repulsive potential** (FIRAS function):

  U<sub>rep</sub> = ½ · k<sub>rep</sub> · (1/ρ − 1/ρ<sub>0</sub>)²  if ρ ≤ ρ<sub>0</sub>, otherwise 0

with influence distance ρ<sub>0</sub>. Configurations inside C-obstacles get U = ∞.

**Known problems of potential fields** (Koren & Borenstein 1991):

1. **Local minima.** Attraction and repulsion cancel each other, for example inside a U-shaped
   obstacle or in front of a gap that is too narrow.
2. **No passage through narrow openings.** Overlapping repulsive fields close openings that would
   be physically wide enough.
3. **GNRON** (*goal non-reachable with obstacles nearby*, Ge & Cui 2000). The repulsion of an
   obstacle close to the goal shifts the minimum of U away from the goal.
4. **Oscillations** in narrow passages. These are not an issue here, because the planner works on a
   discrete lattice and only accepts strictly decreasing steps.

The four planning strategies differ in how they deal with problems 1 to 3.

### 3.4 Discrete search space

The C-space is a 3-D lattice (θ<sub>k</sub>, i<sub>y</sub>, i<sub>x</sub>). Each configuration has up to 10 neighbours:

| Move | Count | Cost |
|---|---|---|
| translation (same θ) | 8 (4 straight, 4 diagonal) | r or r·√2 |
| rotation on the spot to θ<sub>k±1</sub> | 2 | w<sub>rot</sub> · R · Δθ (arc length of a corner) |

Diagonal moves are only allowed if both adjacent straight cells are free, so the robot cannot cut
the corner of an obstacle. A holonomic (omnidirectional) robot is assumed. This is the usual model
for micro-navigation planners. A differential-drive robot can execute such a plan by turning on the
spot before translating.

### 3.5 Planning strategies

| Method | Principle | Local minima | Complete? |
|---|---|---|---|
| `gradient` | Steepest descent: always move to the neighbour with the lowest U. Stop when no neighbour is lower. | Gets stuck; reports *local minimum* | No |
| `random_escape` | Steepest descent. In a local minimum a **random walk** is made, then descent restarts. The new minimum is accepted if it is lower (or the goal). The walk keeps its direction with p = 0.85 and gets longer after repeated failures. Based on the Randomized Path Planner (Barraquand & Latombe 1991). | Escapes with a certain probability | Probabilistically (limited by `max_escapes`) |
| `best_first` | Best-first search: a priority queue ordered by U always expands the configuration with the lowest potential. In a local minimum the "well" is filled up cell by cell until the search spills over its rim (Latombe 1991). | Fills them (costs expansions) | Yes (at grid resolution) |
| `navigation_function` | Numerical navigation function **NF1**: a wavefront (Dijkstra) from the goal over the free C-space. Edge costs are increased near obstacles: c = len · (1 + w · max(0, 1 − ρ/ρ<sub>0</sub>)²). The result is a potential with exactly **one** minimum (the goal). Steepest descent on it always succeeds if a path exists. | None by construction | Yes (at grid resolution) |

Both complete methods report *no path* when the search space is exhausted. The planner never
returns a wrong path.

## 4. Design and implementation

### 4.1 Project structure

```
Micronavigator/
├── config/default.yaml        default parameters (documented)
├── scenarios/*.yaml           planning scenarios (editable, also live)
├── src/micronav/
│   ├── config.py              YAML loading, deep merge, dotted overrides (--set a.b=c)
│   ├── grid.py                OccupancyGrid, rasterisation of shapes / ASCII maps
│   ├── robot.py               RectRobot: corners, footprint kernels, swept kernels
│   ├── cspace.py              ConfigurationSpace: C-obstacles + clearance per orientation
│   ├── potential.py           PotentialField: U_att, U_rep, U
│   ├── planner.py             PotentialFieldPlanner: 4 methods, PlanResult
│   ├── stats.py               PlanStats, StatsLog (CSV export, summaries)
│   ├── scenario.py            Session: config + cached grid / C-space, save scenario
│   ├── visualize.py           drawing of scene, potential, path, footprints
│   ├── gui.py                 interactive simulator (live demo)
│   ├── benchmark.py           benchmark over scenarios, parameter sweeps
│   └── cli.py                 command line interface (micronav ...)
├── tests/test_micronav.py     27 unit / integration tests
├── results/                   benchmark output (CSV, Markdown, figures)
└── docs/                      this documentation, demo guide, figures
```

### 4.2 Important design decisions

| Decision | Reason |
|---|---|
| Plan in (x, y, θ) instead of inflating the map with a circle | A circle around a 0.9 × 0.4 m robot has a diameter of ~1 m and does not fit through a 1 m corridor. The sweep with `n_theta = 1` (§7.3) shows exactly this. |
| θ only in [0°, 180°) | The rectangle is point symmetric, so half the memory and computing time is needed. |
| Swept kernel per orientation bin | Rotation between discrete orientations is guaranteed to be collision free. |
| C-space computed once, cached | Dilation + distance transform are the most expensive step (≈ 10–45 ms). Changing gains, the start/goal or the method only recomputes the potential (1–5 ms). The GUI stays interactive. |
| Potential as a 3-D NumPy array | Vectorised computation of U for all ~10<sup>5</sup>–10<sup>6</sup> configurations at once. |
| NF1 via `scipy.sparse.csgraph.dijkstra` | The graph is built vectorised from array slices. The Dijkstra runs in C and is fast enough for the live demo. |
| YAML scenario files + layered config | Scenarios can be changed during the presentation without touching code. The GUI reloads them automatically. |
| Errors never crash the GUI | Invalid YAML or impossible poses are shown in the status line. The previous state stays usable. |

### 4.3 Main classes

- **`OccupancyGrid`** – `occ[iy, ix]`, `resolution`, conversion world ↔ cell.
- **`RectRobot`** – `length`, `width`, `safety_margin`; `corners(x, y, θ)`, `kernel(θ, r)`,
  `swept_kernel(θ, Δθ, r)`.
- **`ConfigurationSpace`** – `obstacle[k, iy, ix]`, `free`, `clearance`, `thetas`;
  `pose_to_node`, `node_to_pose`, `angle_diff` (period π).
- **`PotentialField`** – `U_att`, `U_rep`, `U` (3-D arrays).
- **`PotentialFieldPlanner`** – `plan(start, goal, method) → PlanResult` with `nodes`,
  `poses (x, y, θ unwrapped)`, `stats`, `potential`, `expanded`, `local_minima`, `message`.
- **`Session`** – a scenario with its merged config. Lazily builds and caches grid and C-space;
  `plan()`, `save()`.

### 4.4 Goal condition

The goal is reached when the robot centre is within `goal_tolerance` of the goal position and,
if a goal orientation is given, the orientation is within `goal_theta_tolerance_deg` (at least
half an orientation bin). If no free configuration satisfies this, the planner immediately reports
*goal pose in collision for this robot*. In the same way a start pose in collision is reported
before any search starts.

## 5. Planning statistics

Every planning run produces a `PlanStats` record. The GUI shows it live, and the session log can be
exported as CSV.

| Field | Meaning |
|---|---|
| `success`, `failure_reason` | Result and reason (local minimum, escape limit, no path, start/goal in collision, limits) |
| `robot_length`, `robot_width`, `grid_cells`, `resolution` | Problem size (`nx × ny × n_theta`) |
| `cspace_free_ratio` | Share of free configurations: how "tight" the scenario is for this robot |
| `straight_line_m` | Euclidean distance start → goal (lower bound) |
| `path_length_m`, `path_steps` | Length of the planned path (or of the path until failure) |
| `path_efficiency` | straight line / path length (1.0 = straight path) |
| `rotation_deg` | Sum of all orientation changes along the path |
| `min_clearance_m`, `mean_clearance_m` | Safety distance along the path |
| `nodes_expanded` | Search effort: descent steps, walk + descent steps (RPP), expanded nodes (best-first), configurations reached by the wavefront (NF1) |
| `local_minima` | Number of local minima of U that were met (best-first: expanded configurations that are local minima) |
| `escapes` | Number of random walks (random_escape) |
| `time_cspace_ms`, `time_potential_ms`, `time_search_ms`, `time_total_ms` | Run time of each phase |

## 6. Scenarios

| # | Scenario | Purpose | Grid (nx × ny × nθ) |
|---|---|---|---|
| 1 | `01_open_field` | Reference: a few scattered obstacles, no traps | 100 × 80 × 18 @ 0.10 m |
| 2 | `02_u_trap` | Classic local minimum: U-shaped obstacle in front of the goal | 100 × 80 × 18 |
| 3 | `03_narrow_door` | 0.7 m door: the 0.8 × 0.4 m robot must turn 90° to pass | 160 × 120 × 18 @ 0.05 m |
| 4 | `04_corridor_turn` | 1.0 m L-corridor: long robot must rotate in the corner | 160 × 160 × 18 @ 0.05 m |
| 5 | `05_cluttered` | 35 random boxes (seeded), many small minima | 100 × 80 × 18 |
| 6 | `06_maze` | ASCII maze: deep local minima, long detours | 37 × 21 × 18 @ 0.20 m |
| 7 | `07_parking_slot` | Fixed goal orientation (90°): enter a 1.0 m slot | 160 × 120 × 18 @ 0.05 m |
| 8 | `08_no_path` | Goal room closed: correct failure detection | 100 × 80 × 18 |
| 9 | `09_goal_near_wall` | GNRON: goal close to a wall | 100 × 80 × 18 |

## 7. Evaluation

All results were produced with `micronav benchmark` and `micronav sweep` (default parameters,
Apple M-series CPU, Python 3.13). The full tables are in `results/benchmark.md` and
`results/benchmark.csv`. Times include C-space construction.

### 7.1 Benchmark: all scenarios × all methods

![Benchmark summary](figures/benchmark_summary.png)

**Summary per method** (9 scenarios; scenario 8 has no solution, so 8/9 is the best possible):

| Method | Success | Mean time [ms] | Mean path [m] (successes) | Mean efficiency | Mean expanded |
|---|---:|---:|---:|---:|---:|
| gradient | 1/9 | 20 | 11.05 | 0.85 | 52 |
| random_escape | 7/9 | 32 | 19.61 | 0.46 | 3 225 |
| best_first | **8/9** | 248 | 11.33 | 0.72 | 29 961 |
| navigation_function | **8/9** | 43 | **10.21** | **0.79** | 89 370 |

**Selected individual results:**

| Scenario | gradient | random_escape | best_first | navigation_function |
|---|---|---|---|---|
| 01 open field | OK 11.05 m, 11 ms | OK 11.05 m | OK 11.09 m | OK 11.28 m, 31 ms |
| 02 U-trap | **local min.** | OK 19.09 m, 11 escapes | OK 13.53 m, 8 280 exp. | OK **9.42 m** |
| 03 narrow door | local min. | escape limit | OK 6.60 m, 834 ms | OK 6.05 m, 108 ms |
| 04 corridor turn | local min. | OK 10.79 m | OK 10.19 m, 212 exp. | OK 10.17 m |
| 05 cluttered | local min. | OK 33.46 m | OK 17.81 m | OK 14.34 m |
| 06 maze | local min. | OK 39.70 m | OK 21.77 m, 7 ms | OK 21.19 m, 4 ms |
| 07 parking slot | local min. | OK 13.96 m | OK 5.56 m | OK 5.21 m |
| 08 no path | local min. | escape limit | **no path** (correct) | **no path** (correct) |
| 09 goal near wall | local min. (GNRON) | OK 9.25 m | OK 4.04 m | OK 4.00 m |

### 7.2 Discussion of the methods

**Pure gradient descent** is the fastest method (≈ 10 ms, about 50 steps), and in the free
reference scenario its path is as good as the others. In every scenario with a trap it fails.
Typical failures:

- **U-trap** (Fig. 2): the robot drives straight into the U and stops in front of the back wall.
  This is exactly the theoretical local minimum.
- **Door / corridor / parking slot**: the overlapping repulsive fields of both door posts create a
  minimum in front of the opening (problem 2 in §3.3).
- **Goal near wall** (Fig. 9): the robot stops 0.35 m before the goal (GNRON).

![U-trap: all four methods](figures/02_u_trap.png)

**Random escape (RPP)** solves 7 of 9 scenarios with very little effort (≈ 30 ms). The price is
path quality: the random walks are part of the path (efficiency 0.46 on average; 39.7 m in the
maze where 21 m are enough). It fails at the narrow door: a random walk almost never hits the
narrow region of the C-space where the robot is aligned with the door. In the *no path* scenario it
can only give up after `max_escapes` and cannot prove that no path exists.

**Best-first search** is complete: it solves every solvable scenario and proves *no path* in
scenario 8. Its paths follow the valleys of U and keep the obstacle distance requested by the
repulsive term. In a local minimum it has to fill the whole basin first. The orange area in the
figures shows the expanded cells. With fine grids (0.05 m) and large basins this costs up to
10<sup>5</sup> expansions and 0.8 s in pure Python. In the maze, on the other hand, it is very efficient
(1 090 expansions, 7 ms), because the narrow corridors keep the basins small.

**Navigation function (NF1)** is the best overall method: it is complete, it gives the shortest
paths (mean efficiency 0.79), and it is fast (4–108 ms) because the wavefront runs in compiled
code. It visits the whole connected C-space (`nodes_expanded` is large), but each visit is cheap.
Because the potential has only one minimum, GNRON and local minima cannot occur. The clearance
term in the edge cost keeps the path away from obstacles (min. clearance 0.57 m in the U-trap
compared to 0.10 m for the random walk).

![Narrow door](figures/03_narrow_door.png)

**Rotation.** In the door, corridor and parking scenarios, both complete methods rotate the robot
to the orientation that fits (e.g. 90° in the corridor corner, Fig. 4). With a fixed goal
orientation (parking slot) the robot ends inside the tolerance of 90°.

![Parking slot with fixed goal orientation](figures/07_parking_slot.png)

![Maze](figures/06_maze.png)

### 7.3 Parameter studies

**Robot width vs. door (scenario 3).** The robot passes the 0.7 m door up to a width of 0.5 m.
From 0.6 m on, no path exists. The difference to the geometric limit (0.7 m) is the deliberate
safety margin of the discretisation: half a cell (2.5 cm per side) plus the ±5° sweep of an
orientation bin (0.8 m × sin 5° ≈ 3.5 cm per side). A finer grid and more orientation bins reduce
this margin, at the cost of planning time.

![Sweep robot width](figures/sweep_03_narrow_door_robot_width.png)

**Number of orientations (scenario 4).** With `n_theta = 1` the footprint must cover *all*
orientations (a disk with the robot's diagonal). It does not fit into the corridor at all: the
start pose is already in collision. With 2 or more orientations the corridor becomes passable.
Path length converges from 4 orientations on, and planning time grows linearly with `n_theta`.
This shows why the orientation dimension is needed for a rectangular robot.

![Sweep n_theta](figures/sweep_04_corridor_turn_planner_n_theta.png)

**Repulsive gain vs. GNRON (scenario 9).** Gradient descent only reaches the goal for k_rep = 0.
Even k_rep = 0.05 shifts the minimum outside the 0.1 m goal tolerance. The navigation function
reaches the goal for all values.

![Sweep k_rep](figures/sweep_09_goal_near_wall_planner_k_rep.png)

### 7.4 Conclusions of the evaluation

1. The classic potential field method (gradient descent) alone is **not sufficient** for
   micro-navigation: local minima appear in nearly every realistic situation (doors, corridors,
   niches, goals near walls).
2. Combined with a **search strategy** (best-first) or replaced by a **navigation function**, the
   potential field method becomes complete and reliable at grid resolution.
3. For a rectangular robot, the **orientation dimension** is essential. Planning in (x, y, θ) with
   swept footprints gives collision-free rotations and lets long robots pass openings that a
   circular model would block.
4. Recommended configuration: `navigation_function` (best quality and speed). `best_first` is a
   good alternative when the classical Khatib potential itself should be followed.

## 8. Interactive simulator (live demo)

Start: `micronav gui -s 02_u_trap` (see README). A step-by-step guide with prepared answers is in
[`DEMO_GUIDE.md`](DEMO_GUIDE.md).

```
┌───────────────────────────────────────────┬───────────────────────────────────┐
│                                           │ Method (4)        │ View (4)      │
│        map: potential / clearance /       │ Mouse mode        │ Options       │
│        C-space heat map, obstacles,       │  start/goal/      │  auto replan  │
│        path, footprints, local minima,    │  add box/erase    │  goal θ free  │
│        start (green), goal (red)          │                   │  footprints … │
│                                           │ sliders: length, width, margin,   │
│                                           │  k_att, k_rep, ρ0, n_theta, tol.  │
│                                           │ [Plan][Animate][Undo][Export CSV] │
│                                           │ [<Prev][Next>][Reload][Save]      │
│                                           │ statistics of the current plan    │
└───────────────────────────────────────────┴───────────────────────────────────┘
```

| Action | How |
|---|---|
| Change robot size or gains | Slider. The plan is recomputed automatically after 0.3 s |
| Change method / view | Radio buttons, or keys `m` / `v` |
| Move start / goal | Mode *start* or *goal*, click. **Drag** sets the orientation, **scroll** rotates by 15° |
| Free vs. fixed goal orientation | Option *goal theta free* |
| Add / remove an obstacle | Mode *add box* / *erase box*, drag a rectangle; `u` = undo |
| Edit the scenario file | Edit `scenarios/*.yaml` in any editor and save. The GUI reloads it within 1 s |
| Change scenario | `n` / `b` or buttons |
| Animate the robot | `a` |
| Save the edited scenario | `s` → `scenarios/<name>_edited.yaml` |
| Export statistics | `e` → `results/session_stats_<time>.csv` |

## 9. Tests

`pytest` runs 27 tests (≈ 1.3 s), among them:

- grid rasterisation, ASCII orientation, map border
- the footprint kernel rotates correctly (90° = transpose); the swept kernel contains the plain kernel
- C-space: the robot fits through a door lengthwise but not crosswise; outside the map is occupied
- the potential has its minimum at the goal, U = ∞ in C-obstacles, U_rep = 0 beyond ρ0
- all four methods succeed in an open map; every path step is a legal lattice move and
  collision free
- U-trap: gradient descent fails with a local minimum, NF1 and best-first succeed
- *no path* is detected, start in collision is detected
- the fixed goal orientation is reached (parking slot)
- a wider robot no longer fits through the door
- all scenario files load and build

## 10. Limitations and possible extensions

- **Holonomic model.** The planner assumes that the robot can translate in any direction.
  A car-like robot would need kinematic constraints (e.g. Reeds–Shepp primitives, hybrid A*).
- **Grid path.** Paths consist of 8-connected moves (45° steps). Path smoothing (shortcuts with
  collision checking) or a final continuous gradient step would give smoother trajectories.
- **Static map.** As the task requires, the map is static. Dynamic obstacles would need re-planning
  in a loop (the cached C-space makes partial updates possible).
- **Conservative discretisation.** Half-cell inflation and swept kernels are deliberately
  conservative (see §7.3). A finer resolution reduces this at higher cost.
- **Performance.** Best-first and descent loops are pure Python. Numba or a C++ extension would
  speed them up by 10–100×.

## 11. Conclusion

The Micronavigator implements potential field planning for a rectangular robot of variable size
on a static occupancy grid. It covers C-space construction with swept footprints, the Khatib
potential, and four planning strategies from pure gradient descent to a local-minima-free
navigation function. Plans are visualised, statistics are recorded for every run, and nine
scenarios plus parameter studies evaluate the performance. The evaluation confirms the known
weaknesses of the pure potential field method and shows how best-first search and navigation
functions remove them. The interactive simulator allows every parameter and scenario to be
changed live, with the plan updated immediately.

## 12. References

1. O. Khatib, "Real-time obstacle avoidance for manipulators and mobile robots,"
   *International Journal of Robotics Research*, 5(1), pp. 90–98, 1986.
2. J. Barraquand and J.-C. Latombe, "Robot motion planning: A distributed representation
   approach," *International Journal of Robotics Research*, 10(6), pp. 628–649, 1991.
3. J.-C. Latombe, *Robot Motion Planning*. Kluwer Academic Publishers, 1991.
4. Y. Koren and J. Borenstein, "Potential field methods and their inherent limitations for mobile
   robot navigation," *Proc. IEEE ICRA*, pp. 1398–1404, 1991.
5. S. S. Ge and Y. J. Cui, "New potential functions for mobile robot path planning,"
   *IEEE Transactions on Robotics and Automation*, 16(5), pp. 615–620, 2000.
6. H. Choset et al., *Principles of Robot Motion: Theory, Algorithms, and Implementations*.
   MIT Press, 2005.
7. R. Siegwart, I. Nourbakhsh, D. Scaramuzza, *Introduction to Autonomous Mobile Robots*,
   2nd ed. MIT Press, 2011.
8. Lecture notes *Intelligent Robotics*, Prof. J. Schweiger, THI.

---

## Appendix A – Configuration reference

`config/default.yaml`. Every key can be overridden in a scenario file, on the command line
(`--set key=value`) or, for the most important ones, with GUI sliders.

| Key | Default | Meaning |
|---|---|---|
| `robot.length` | 0.60 | Length along the heading [m] |
| `robot.width` | 0.40 | Width [m] |
| `robot.safety_margin` | 0.00 | Extra inflation per side [m] |
| `planner.method` | best_first | `gradient`, `random_escape`, `best_first`, `navigation_function` |
| `planner.n_theta` | 18 | Orientation bins over [0°, 180°) |
| `planner.attractive` | quadratic | `quadratic` or `conic` |
| `planner.k_att` | 1.0 | Attractive gain ξ |
| `planner.k_rep` | 1.0 | Repulsive gain η |
| `planner.rho0` | 0.8 | Influence distance ρ0 [m] |
| `planner.rotation_weight` | 1.0 | Weight of rotation in cost/potential |
| `planner.goal_tolerance` | 0.15 | Position tolerance at the goal [m] |
| `planner.goal_theta_tolerance_deg` | 10 | Orientation tolerance (fixed goal orientation) |
| `planner.max_steps` | 5000 | Gradient descent step limit |
| `planner.max_expansions` | 400000 | Best-first expansion limit |
| `planner.nf_clearance_weight` | 2.0 | NF1 extra cost near obstacles |
| `planner.escape.max_escapes` | 60 | random_escape: max. random walks |
| `planner.escape.walk_length` | 25 | random_escape: base walk length |
| `planner.escape.seed` | 1 | Random seed (reproducible results) |
| `visualization.footprint_every` | 6 | Draw the robot every n steps |
| `visualization.animation_interval_ms` | 25 | Animation speed |
| `visualization.potential_clip_percentile` | 85 | Colour scale of the potential |

## Appendix B – Scenario file format

```yaml
name: my_scenario
description: one line shown in the GUI title

map:
  width: 10.0            # [m]      (not needed for ascii maps)
  height: 8.0            # [m]
  resolution: 0.1        # [m/cell]
  border: true           # walls around the map
  obstacles:             # all coordinates in metres, origin bottom left
    - {type: rect,    x: 2, y: 1, w: 1.0, h: 0.5}           # lower-left corner + size
    - {type: circle,  x: 5, y: 5, r: 0.7}
    - {type: polygon, points: [[7, 4], [8.5, 4.7], [7.8, 5.5]]}
    - {type: wall,    x1: 1, y1: 7, x2: 4, y2: 7, thickness: 0.2}
    - {type: random_boxes, n: 20, min_size: 0.3, max_size: 0.9, seed: 7, area: [1, 1, 9, 7]}
  free_areas:            # cleared after the obstacles (e.g. carve corridors)
    - {type: rect, x: 0.3, y: 0.5, w: 6.0, h: 1.0}
  # alternative: ascii: |   ('#' = occupied, first line = top row)

robot:   {length: 0.6, width: 0.4, safety_margin: 0.0}
start:   {x: 1.0, y: 1.0, theta_deg: 0}
goal:    {x: 9.0, y: 7.0, theta_deg: null}   # null = free orientation
planner: {method: navigation_function, rho0: 0.5}   # any planner key (optional)
```
