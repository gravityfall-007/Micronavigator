# Micronavigator – Potential Field Planner for a Rectangular Robot

Intelligent Robotics practical work, **Topic 3: Micronavigator** (THI, Master AI, Prof. J. Schweiger)

> A planning system for micro-navigation is to be implemented. Planning is based on a static,
> simple occupancy grid using the potential field method. The robot has a rectangular shape of
> variable size. The plan found is visualized. Planning statistics are kept. The performance of the
> planner is evaluated using various planning scenarios.

![U-trap: gradient descent vs. random escape vs. best-first vs. navigation function](docs/figures/02_u_trap.png)

**Features**

- Static binary occupancy grid, defined by shapes (rect, circle, polygon, wall, random boxes) or an ASCII picture
- Rectangular robot of any size; planning in the configuration space **(x, y, θ)** with swept footprints
- Potential field U = U_att + U_rep (Khatib) with four planning strategies:
  `gradient`, `random_escape`, `best_first`, `navigation_function`
- Visualisation of the plan: potential / clearance / C-space maps, robot footprints, local minima, explored cells, animation
- Planning statistics for every run (path length, rotation, clearance, expanded nodes, local minima, timing …), CSV export
- 9 evaluation scenarios, benchmark and parameter sweeps with tables and figures
- **Live-editable**: GUI sliders, mouse editing of start/goal/obstacles, automatic reload when a scenario file changes

Full documentation: [`docs/Micronavigator_Documentation.md`](docs/Micronavigator_Documentation.md) ·
Live demo guide: [`docs/DEMO_GUIDE.md`](docs/DEMO_GUIDE.md)

---

## 1. Requirements

| | Version |
|---|---|
| Python | 3.10 or newer (developed and tested with 3.13) |
| OS | macOS, Linux or Windows |
| Packages | numpy, scipy, matplotlib, pyyaml (+ pytest, markdown for tests/docs) |

The GUI uses Matplotlib's native backend: `macosx` on macOS, `TkAgg` or `QtAgg` on Linux/Windows.
On Linux, install Tk if needed (`sudo apt install python3-tk`).

## 2. How the project was created

These steps are already done in this folder. They are listed here so the setup can be reproduced
from scratch.

```bash
# 1. project folder and layout
mkdir Micronavigator && cd Micronavigator
mkdir -p src/micronav scenarios config tests docs/figures results tools

# 2. package metadata (pyproject.toml) with the dependencies and the 'micronav' command
#    -> see pyproject.toml ; requirements.txt lists the same packages for pip

# 3. virtual environment with uv (fast) ...
uv venv --python 3.13 .venv
uv pip install --python .venv/bin/python -e ".[dev]"
#    ... or with the standard library only
python3 -m venv .venv
.venv/bin/pip install -e ".[dev]"

# 4. source code in src/micronav/, scenarios in scenarios/, defaults in config/default.yaml
```

## 3. Environment setup

Choose **one** of the two options.

### Option A – uv (recommended, fast)

```bash
cd Micronavigator
uv venv --python 3.13 .venv            # uv downloads Python 3.13 if it is missing
source .venv/bin/activate              # Windows: .venv\Scripts\activate
uv pip install -e ".[dev]"
```

### Option B – standard `venv` + `pip`

```bash
cd Micronavigator
python3 -m venv .venv
source .venv/bin/activate              # Windows: .venv\Scripts\activate
python -m pip install --upgrade pip
pip install -e ".[dev]"                # or: pip install -r requirements.txt && pip install -e .
```

### Check the installation

```bash
pytest -q                 # -> 27 passed
micronav list             # -> list of the 9 scenarios
```

`pip install -e .` installs the package in *editable* mode, so changes in `src/` take effect
immediately. It also creates the `micronav` command. Without installing, the program can be
started with `PYTHONPATH=src python -m micronav …`.

## 4. Running the program

All commands assume the virtual environment is active. Without activating it, use
`.venv/bin/micronav` instead of `micronav`.

### 4.1 Interactive simulator (GUI) – for the live demo

```bash
micronav gui                                   # starts with 01_open_field
micronav gui -s 02_u_trap                      # a specific scenario
micronav gui -s 03_narrow_door --set robot.width=0.5 planner.method=navigation_function
```

| Control | Function |
|---|---|
| **Method** radio buttons | gradient / random_escape / best_first / navigation_function |
| **View** radio buttons | potential, occupancy, c-space (C-obstacles at the start orientation), clearance |
| **Sliders** | robot length/width, safety margin, k_att, k_rep, ρ0, n_theta, goal tolerance → automatic re-plan |
| **Mouse mode** *start* / *goal* | click = position, **drag** = position + orientation, **scroll** = rotate ±15° |
| **Mouse mode** *add box* / *erase box* | drag a rectangle to add or remove an obstacle |
| **Options** | auto replan, goal θ free, footprints, explored cells, watch file |
| Keys | `p` plan · `a` animate · `m` next method · `v` next view · `u` undo edit · `n`/`b` next/previous scenario · `r` reload · `s` save scenario · `e` export statistics CSV · `f` full screen |

**Live scenario editing:** open `scenarios/<name>.yaml` in any editor while the GUI is running.
Each time you save, the GUI reloads the file and re-plans within about one second. A syntax error is
shown in the status line and does not crash the program.

### 4.2 Single planning run (terminal)

```bash
micronav plan -s 02_u_trap -m gradient                       # statistics in the terminal
micronav plan -s 02_u_trap -m navigation_function --save u_trap.png
micronav plan -s 07_parking_slot --show                      # opens a figure window
micronav plan -s 01_open_field --set robot.length=1.0 robot.width=0.6 planner.k_rep=3
```

Exit code: 0 = path found, 2 = no path.

### 4.3 Evaluation: benchmark and parameter sweeps

```bash
micronav benchmark                                   # all scenarios × all methods
micronav benchmark -s 02_u_trap 06_maze -m best_first navigation_function
micronav sweep -s 03_narrow_door --param robot.width --values 0.3 0.4 0.5 0.6 0.7
micronav sweep -s 04_corridor_turn --param planner.n_theta --values 1 2 4 8 18 36
micronav sweep -s 09_goal_near_wall --param planner.k_rep --values 0 0.1 0.5 1 2 -m gradient navigation_function
```

Output in `results/`:

| File | Content |
|---|---|
| `benchmark.csv` | all statistics of all runs |
| `benchmark.md` | summary per method + table of all runs |
| `figures/<scenario>.png` | the four methods side by side |
| `figures/benchmark_summary.png` | success matrix, planning time, path length |
| `sweep_*.csv`, `figures/sweep_*.png` | parameter study |

### 4.4 Overriding parameters

Every value of `config/default.yaml` or of a scenario can be overridden with `--set key=value`
(dotted keys; values are parsed as YAML):

```bash
--set robot.width=0.5 planner.method=gradient goal.theta_deg=null planner.escape.seed=3
```

Precedence: `config/default.yaml` < `scenarios/<name>.yaml` < `--set` / GUI.

## 5. Scenarios

| Scenario | Purpose |
|---|---|
| `01_open_field` | Reference case, no traps |
| `02_u_trap` | Classic local minimum (U-shaped obstacle) |
| `03_narrow_door` | Robot must rotate to pass a 0.7 m door |
| `04_corridor_turn` | Long robot turns in a 1 m L-corridor |
| `05_cluttered` | 35 random boxes (seeded) |
| `06_maze` | ASCII maze, deep local minima |
| `07_parking_slot` | Fixed goal orientation (90°) |
| `08_no_path` | Unreachable goal, failure detection |
| `09_goal_near_wall` | GNRON problem (goal close to a wall) |

### Creating your own scenario

Copy an existing file and edit it:

```yaml
name: my_room
description: my own test scenario
map:
  width: 8.0
  height: 6.0
  resolution: 0.05
  border: true
  obstacles:
    - {type: rect,   x: 3.0, y: 0.0, w: 0.2, h: 2.5}      # lower-left corner, width, height [m]
    - {type: circle, x: 5.5, y: 4.0, r: 0.6}
    - {type: wall,   x1: 1, y1: 5, x2: 4, y2: 5, thickness: 0.15}
robot: {length: 0.8, width: 0.45}
start: {x: 1.0, y: 1.0, theta_deg: 0}
goal:  {x: 7.0, y: 5.0, theta_deg: null}     # null = any orientation at the goal
planner: {method: navigation_function}
```

Then run `micronav gui -s my_room`. The complete format, including ASCII maps, `random_boxes`
and `free_areas`, is described in Appendix B of the documentation.

## 6. Project structure

```
Micronavigator/
├── README.md                   this file
├── pyproject.toml              package definition, dependencies, 'micronav' command
├── requirements.txt            same dependencies for plain pip
├── config/default.yaml         default parameters (commented)
├── scenarios/*.yaml            planning scenarios
├── src/micronav/
│   ├── grid.py                 occupancy grid + map rasterisation
│   ├── robot.py                rectangular robot, footprint kernels
│   ├── cspace.py               configuration space (C-obstacles, clearance)
│   ├── potential.py            attractive + repulsive potential
│   ├── planner.py              4 planning methods
│   ├── stats.py                planning statistics
│   ├── scenario.py             scenario session (config + cached C-space)
│   ├── visualize.py            drawing
│   ├── gui.py                  interactive simulator
│   ├── benchmark.py            benchmark + parameter sweeps
│   ├── config.py               YAML config, overrides
│   └── cli.py                  command line interface
├── tests/test_micronav.py      27 tests
├── tools/build_docs.py         Markdown -> HTML (for PDF export)
├── docs/                       documentation, demo guide, figures
└── results/                    benchmark output
```

## 7. Documentation as HTML / PDF

```bash
python tools/build_docs.py
open docs/Micronavigator_Documentation.html      # Windows: start …, Linux: xdg-open …
```

In the browser, choose **File → Print → Save as PDF** to get the PDF for the submission. The
figures are embedded in the HTML file. After changing scenarios, re-run `micronav benchmark` and
copy `results/figures/*.png` to `docs/figures/` so that the documentation shows the new results.

## 8. Troubleshooting

| Problem | Solution |
|---|---|
| `micronav: command not found` | Activate the venv (`source .venv/bin/activate`) or use `.venv/bin/micronav` |
| GUI window does not open (Linux) | `sudo apt install python3-tk`, or `pip install pyqt6` |
| `ModuleNotFoundError: micronav` | Run `pip install -e .` inside the activated venv |
| Planning is slow with a fine grid | Use a coarser `map.resolution` or fewer `planner.n_theta`; prefer `navigation_function` |
| Status line: *start pose in collision* | Move the start (mode *start*) or make the robot smaller |
| Status line: *ERROR loading …yaml* | YAML syntax error in the scenario file; fix and save (auto reload) |
