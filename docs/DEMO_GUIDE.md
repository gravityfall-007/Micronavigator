# Live Demo Guide – Micronavigator

A cheat sheet for the presentation: a suggested demo sequence, and how to react quickly when the
professor asks for a change.

## 0. Before the presentation (5 min)

```bash
cd Micronavigator
source .venv/bin/activate          # Windows: .venv\Scripts\activate
pytest -q                          # 27 passed -> everything works
micronav gui -s 01_open_field      # window opens with a plan
```

- Open one scenario file (e.g. `scenarios/02_u_trap.yaml`) in an editor **next to** the GUI
  window. Edits saved there appear in the GUI within about one second.
- Make the window large (or full screen with `f`).
- Keep a terminal open for `micronav benchmark` / `micronav sweep`.

## 1. Suggested demo sequence (≈ 10 min)

| Step | Action | What to say |
|---|---|---|
| 1 | `01_open_field`, method **gradient** | Robot = rectangle; potential = attraction to the goal + repulsion from obstacles; steepest descent. Show the statistics panel. |
| 2 | View **c-space**, scroll over the start (mode *start*) | The C-obstacles change with the orientation: this is the rectangle's configuration space (dilation with the rotated footprint). |
| 3 | `n` → `02_u_trap`, **gradient** | The robot gets stuck inside the U → local minimum (red ×). The classic weakness of potential fields. |
| 4 | Switch to **random_escape** | Random walks escape the minimum, but give a long detour (look at the path length). |
| 5 | Switch to **best_first**, option *explored cells* | The well is filled up (orange cells), then the search spills over the rim. Complete, but costs expansions. |
| 6 | Switch to **navigation_function** | NF1 = wavefront from the goal: only one minimum, so it always finds a path if one exists. Shortest path, keeps its distance from obstacles. |
| 7 | `03_narrow_door`, press `a` | The robot rotates to pass the door lengthwise. Then drag the **width** slider to 0.6 → *no path* (correctly detected). |
| 8 | `07_parking_slot` | Fixed goal orientation of 90°. Untick *goal theta free* to show the difference. |
| 9 | `08_no_path` | Complete methods prove that no path exists; gradient/random escape can only give up. |
| 10 | Terminal: `micronav benchmark` | Statistics over all scenarios → `results/benchmark.md` and the figures. |

## 2. "Please change …" – how to do it quickly

| Request | Fastest way |
|---|---|
| "Make the robot longer / wider" | Sliders *robot length* / *robot width* |
| "Add an obstacle here" | Mode **add box**, drag a rectangle on the map (`u` = undo) |
| "Remove this obstacle / open the wall" | Mode **erase box**, drag over it |
| "Put the goal somewhere else" | Mode **goal**, click (drag = orientation) |
| "Start facing the other way" | Mode **start**, scroll the mouse wheel over the map (±15° per step) |
| "Goal with a fixed orientation" | Mode **goal**, drag in the wanted direction (or untick *goal theta free*) |
| "Stronger repulsion / larger safety distance" | Sliders *k_rep*, *rho0*, *safety margin* |
| "Coarser orientation resolution" | Slider *n_theta* (try 1 in `04_corridor_turn` → no path) |
| "A circle obstacle / polygon / wall" | Add a line to `map.obstacles` in the YAML file and save (auto-reload) |
| "Change the map resolution" | YAML: `map.resolution: 0.05`, save |
| "A completely new scenario" | Copy a YAML file in `scenarios/`, edit it, then open it with `n` / `b`, or `micronav gui -s <name>` |
| "Run without the GUI" | `micronav plan -s 02_u_trap -m gradient --set robot.width=0.5 --save out.png` |
| "Compare all methods for a parameter" | `micronav sweep -s 03_narrow_door --param robot.width --values 0.3 0.5 0.7` |
| "Keep the edited scenario" | `s` → saved as `scenarios/<name>_edited.yaml` |
| "Show the numbers" | Statistics panel; `e` exports all runs of the session as CSV |

Example YAML edit (add a circular pillar):

```yaml
  obstacles:
    - {type: circle, x: 3.0, y: 4.0, r: 0.5}
```

Example: open a door in `08_no_path` by shortening the upper wall segment:

```yaml
    - {type: rect, x: 6.0, y: 4.8, w: 0.2, h: 3.2}   # was y: 4.0, h: 4.0 -> 0.8 m door
```

If a YAML edit has a syntax error, the status line shows the error and the GUI keeps the last
valid state. Fix the file and save again.

## 3. Likely questions and short answers

**Why plan in (x, y, θ) and not just inflate the obstacles?**
Inflating by the circumscribed circle is too conservative for a long rectangle (0.9 × 0.4 m → a
~1 m circle does not fit into a 1 m corridor). Inflating by the inscribed circle is unsafe. Only the
C-space with orientation is exact (sweep `n_theta=1` in scenario 4 shows this).

**Why only 0°–180°?**
A rectangle is point symmetric: θ and θ+180° cover the same cells. This halves memory and time.

**How is collision checked?**
Once per orientation: the occupancy grid is dilated with the rasterised (swept) footprint
(Minkowski sum). After that a collision check is a single array look-up.

**What does "swept kernel" mean?**
The footprint of a bin is the union over its angular interval. Two neighbouring bins share an
angle, so a rotation between them is collision free even though only discrete orientations are
planned.

**Why does the robot fail at width 0.6 m although the door is 0.7 m?**
Deliberate safety margin of the discretisation: half a cell per side + the ±5° sweep of the bin.
With a finer resolution / more bins the limit gets closer to 0.7 m.

**What is a local minimum, and why does it occur?**
A point where ∇U = 0 but which is not the goal: the attractive and repulsive forces cancel each
other (U-trap, in front of narrow doors, goals near walls).

**How do the four methods handle local minima?**
Gradient: stops. Random escape: random walk + new descent (probabilistic). Best-first: fills the
minimum (complete). Navigation function: has no local minima by construction.

**Why is NF1 free of local minima?**
It is the shortest-path distance to the goal (Dijkstra). Every cell except the goal has a
neighbour that is closer to the goal, so a strictly decreasing step always exists.

**Is the path optimal?**
NF1 gives the shortest path w.r.t. the edge costs (length + clearance penalty) on the 8-connected
lattice. Best-first follows the potential, not the shortest route. Gradient / RPP give no guarantee.

**What does the planner do if there is no path?**
Best-first and NF1 explore the reachable C-space and report *no path* (scenario 8). It never
returns a colliding path. Start / goal poses in collision are reported immediately.

**What are k_att, k_rep and ρ0?**
Gains of the attractive / repulsive potentials, and the distance beyond which obstacles have no
influence. Larger k_rep / ρ0 → more distance from obstacles, but more local minima and GNRON.

**What statistics are kept?**
Success / reason, path length, efficiency, rotation, clearance (min/mean), expanded nodes, local
minima, escapes, time per phase. Live in the GUI, CSV export, benchmark tables.

**Complexity?**
C-space: O(n<sub>θ</sub> · N · |K|) for the dilations (N = cells, |K| = kernel cells). NF1: Dijkstra
O(M log M) with M = n<sub>θ</sub> · N configurations. Best-first: O(E log E) for E expansions. Gradient:
O(steps).

**How would this run on the real robot?**
The micronavigator delivers a sequence of poses (x, y, θ). A path follower (e.g. the behaviours
from the lecture) drives from pose to pose: turn on the spot, then drive straight. The occupancy
grid would come from the laser scanner / environment model.
