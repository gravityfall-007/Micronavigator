"""Potential field planner for micro-navigation.

The search space is the discretised configuration space (theta_k, iy, ix).
Neighbourhood of a configuration (lattice moves):
    * 8 translations in the plane (same orientation), cost res or res*sqrt(2)
    * 2 rotations on the spot to the neighbouring orientation bins,
      cost = rotation_weight * half_diagonal * dtheta (arc length of a corner)
Diagonal moves are only allowed if both adjacent straight cells are free
(no cutting of obstacle corners).

Methods
-------
gradient            steepest descent on U. Fast, but stops in local minima.
random_escape       steepest descent; in a local minimum random walks are made and
                    the descent is restarted (Randomized Path Planner, Barraquand &
                    Latombe 1991). Probabilistically resolves local minima.
best_first          best-first search guided by U: always expand the configuration
                    with the lowest potential. Local minima are 'filled up'.
                    Complete at grid resolution.
navigation_function numerical navigation function NF1: wavefront (Dijkstra) from the
                    goal over the free C-space, costs increase near obstacles. Has a
                    single minimum (the goal), so steepest descent always succeeds
                    if a path exists.
"""
from __future__ import annotations

import heapq
import math
import time
from dataclasses import dataclass, field

import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import dijkstra

from .cspace import ConfigurationSpace
from .potential import PotentialField, PotentialParams
from .stats import PlanStats

METHODS = ("gradient", "random_escape", "best_first", "navigation_function")

Node = tuple[int, int, int]
PLANAR_MOVES = [(0, 1, 0), (0, -1, 0), (0, 0, 1), (0, 0, -1),
                (0, 1, 1), (0, 1, -1), (0, -1, 1), (0, -1, -1)]


@dataclass
class PlanResult:
    success: bool
    stats: PlanStats
    nodes: list[Node] = field(default_factory=list)
    poses: np.ndarray = field(default_factory=lambda: np.zeros((0, 3)))  # x, y, theta (unwrapped)
    potential: np.ndarray | None = None       # [n_theta, ny, nx] field used for the search
    expanded: np.ndarray | None = None        # [ny, nx] bool, cells expanded by best-first
    local_minima: list[tuple[float, float]] = field(default_factory=list)
    message: str = ""


class PotentialFieldPlanner:
    def __init__(self, cs: ConfigurationSpace, planner_cfg: dict):
        self.cs = cs
        self.cfg = planner_cfg
        self.params = PotentialParams.from_cfg(planner_cfg)
        res = cs.grid.resolution
        self.moves: list[tuple[int, int, int, float]] = [
            (dk, dy, dx, res * (math.sqrt(2) if dx and dy else 1.0)) for dk, dy, dx in PLANAR_MOVES
        ]
        if cs.n_theta > 1:
            rot_cost = float(planner_cfg.get("rotation_weight", 1.0)) * cs.robot.half_diagonal * cs.dtheta
            self.moves += [(1, 0, 0, rot_cost), (-1, 0, 0, rot_cost)]

    # ------------------------------------------------------------------
    def neighbours(self, node: Node):
        k, iy, ix = node
        cs = self.cs
        ny, nx = cs.grid.ny, cs.grid.nx
        free = cs.free
        for dk, dy, dx, cost in self.moves:
            nk, niy, nix = (k + dk) % cs.n_theta, iy + dy, ix + dx
            if not (0 <= niy < ny and 0 <= nix < nx) or not free[nk, niy, nix]:
                continue
            if dx and dy and not (free[k, iy + dy, ix] and free[k, iy, ix + dx]):
                continue
            yield (nk, niy, nix), cost

    def goal_mask(self, goal: tuple[float, float, float | None]) -> np.ndarray:
        cs = self.cs
        gx, gy, gth = goal
        X, Y = cs.grid.cell_centers()
        tol = max(float(self.cfg.get("goal_tolerance", 0.15)), cs.grid.resolution * 0.75)
        pos_ok = (np.hypot(X - gx, Y - gy) <= tol)[None, :, :]
        if gth is None:
            th_ok = np.ones((cs.n_theta, 1, 1), dtype=bool)
        else:
            th_tol = math.radians(float(self.cfg.get("goal_theta_tolerance_deg", 10)))
            th_tol = max(th_tol, cs.dtheta / 2.0 + 1e-9)
            th_ok = (np.abs(cs.angle_diff(cs.thetas, gth)) <= th_tol)[:, None, None]
        return pos_ok & th_ok & cs.free

    # ------------------------------------------------------------------
    def plan(self, start: tuple[float, float, float], goal: tuple[float, float, float | None],
             method: str | None = None, scenario: str = "") -> PlanResult:
        method = method or self.cfg.get("method", "best_first")
        if method not in METHODS:
            raise ValueError(f"unknown method '{method}'. Choose one of {METHODS}")
        cs = self.cs
        st = PlanStats(
            scenario=scenario, method=method,
            robot_length=cs.robot.length, robot_width=cs.robot.width,
            grid_cells=f"{cs.grid.nx}x{cs.grid.ny}x{cs.n_theta}", resolution=cs.grid.resolution,
            cspace_free_ratio=cs.free_ratio(),
            straight_line_m=math.hypot(goal[0] - start[0], goal[1] - start[1]),
            time_cspace_ms=cs.build_time_ms,
        )

        t0 = time.perf_counter()
        if method == "navigation_function":
            potential = None
        else:
            pf = PotentialField(cs, goal, self.params)
            potential = pf.U
            st.time_potential_ms = pf.compute_time_ms

        result = PlanResult(False, st, potential=potential)
        start_node = cs.pose_to_node(*start)
        gmask = self.goal_mask(goal)

        if not cs.grid.inside(start[0], start[1]) or not cs.is_free(start_node):
            return self._finish(result, t0, "start pose in collision")
        if not gmask.any():
            return self._finish(result, t0, "goal pose in collision for this robot")

        ts = time.perf_counter()
        if method == "gradient":
            self._gradient(result, start_node, gmask)
        elif method == "random_escape":
            self._random_escape(result, start_node, gmask)
        elif method == "best_first":
            self._best_first(result, start_node, gmask)
        else:
            self._navigation_function(result, start_node, gmask)
        st.time_search_ms = (time.perf_counter() - ts) * 1000.0
        return self._finish(result, t0, result.message, start_theta=start[2])

    # ------------------------------------------------------------------
    def _finish(self, r: PlanResult, t0: float, message: str, start_theta: float | None = None) -> PlanResult:
        st = r.stats
        r.message = message
        if r.success:
            r.message = message or "goal reached"
        else:
            st.failure_reason = message
        st.success = r.success
        if r.nodes:
            poses = np.array([self.cs.node_to_pose(n) for n in r.nodes])
            th = np.unwrap(poses[:, 2], period=math.pi)
            if start_theta is not None:   # show the orientation continuous with the given start
                th += round((start_theta - th[0]) / math.pi) * math.pi
            poses[:, 2] = th
            r.poses = poses
            st.path_steps = len(r.nodes) - 1
            st.path_length_m = float(np.sum(np.hypot(np.diff(poses[:, 0]), np.diff(poses[:, 1]))))
            st.rotation_deg = float(np.degrees(np.sum(np.abs(np.diff(th)))))
            clr = np.array([self.cs.clearance[n] for n in r.nodes])
            st.min_clearance_m = float(clr.min())
            st.mean_clearance_m = float(clr.mean())
            if r.success and st.path_length_m > 0:
                st.path_efficiency = min(1.0, st.straight_line_m / st.path_length_m)
            elif r.success:
                st.path_efficiency = 1.0
        st.time_total_ms = st.time_cspace_ms + st.time_potential_ms + st.time_search_ms
        return r

    # ------------------------------------------------------------------
    def _descend(self, U: np.ndarray, node: Node, gmask: np.ndarray, max_steps: int) -> tuple[list[Node], str]:
        """Steepest descent from node. Returns (path incl. node, 'goal'|'minimum'|'steps')."""
        path = [node]
        cur = node
        for _ in range(max_steps):
            if gmask[cur]:
                return path, "goal"
            best, best_u = None, U[cur]
            for nb, _c in self.neighbours(cur):
                if U[nb] < best_u - 1e-12:
                    best, best_u = nb, U[nb]
            if best is None:
                return path, "minimum"
            cur = best
            path.append(cur)
        return path, "steps"

    def _gradient(self, r: PlanResult, start: Node, gmask: np.ndarray) -> None:
        U = r.potential
        path, why = self._descend(U, start, gmask, int(self.cfg.get("max_steps", 5000)))
        r.nodes = path
        r.stats.nodes_expanded = len(path)
        if why == "goal":
            r.success = True
        elif why == "minimum":
            r.stats.local_minima = 1
            r.local_minima.append(self.cs.node_to_pose(path[-1])[:2])
            r.message = "stuck in a local minimum of the potential"
        else:
            r.message = "step limit reached"

    def _random_escape(self, r: PlanResult, start: Node, gmask: np.ndarray) -> None:
        U = r.potential
        esc = self.cfg.get("escape", {}) or {}
        max_esc = int(esc.get("max_escapes", 60))
        walk_len = int(esc.get("walk_length", 25))
        rng = np.random.default_rng(int(esc.get("seed", 1)))
        max_steps = int(self.cfg.get("max_steps", 5000))
        evaluated = 0

        path, why = self._descend(U, start, gmask, max_steps)
        evaluated += len(path)
        minima: set[Node] = set()
        fails = 0
        while why != "goal":
            cur_min = path[-1]
            if cur_min not in minima:
                minima.add(cur_min)
                r.local_minima.append(self.cs.node_to_pose(cur_min)[:2])
            if r.stats.escapes >= max_esc or len(path) > 20 * max_steps:
                r.message = f"local minimum, escape limit ({max_esc}) reached"
                break
            r.stats.escapes += 1
            # random walk with direction persistence (gets much further away
            # than an uncorrelated walk), longer after repeated failures
            length = walk_len * (1 + fails // 5)
            walk = self._random_walk(cur_min, length, rng)
            node = walk[-1] if walk else cur_min
            evaluated += len(walk)
            seg, why2 = self._descend(U, node, gmask, max_steps)
            evaluated += len(seg)
            if why2 == "goal" or U[seg[-1]] < U[cur_min] - 1e-9:
                path = path + walk + seg[1:]
                why = why2
                fails = 0
            else:
                fails += 1
        r.nodes = path
        r.success = why == "goal"
        r.stats.local_minima = len(minima)
        r.stats.nodes_expanded = evaluated

    def _random_walk(self, node: Node, length: int, rng: np.random.Generator,
                     keep_direction: float = 0.85) -> list[Node]:
        """Random walk on the lattice. A move is repeated with probability
        `keep_direction`, otherwise (or when blocked) a new random move is drawn."""
        walk: list[Node] = []
        move = None
        for _ in range(length):
            options = {}
            for nb, _c in self.neighbours(node):
                d = ((nb[0] - node[0] + 1) % self.cs.n_theta - 1, nb[1] - node[1], nb[2] - node[2])
                options[d] = nb
            if not options:
                break
            if move not in options or rng.random() > keep_direction:
                keys = list(options)
                move = keys[rng.integers(len(keys))]
            node = options[move]
            walk.append(node)
        return walk

    def _best_first(self, r: PlanResult, start: Node, gmask: np.ndarray) -> None:
        U = r.potential
        cs = self.cs
        max_exp = int(self.cfg.get("max_expansions", 400000))
        visited = np.zeros(cs.obstacle.shape, dtype=bool)
        parent: dict[Node, Node | None] = {}
        counter = 0
        heap: list = [(U[start], counter, start, None)]
        expansions = 0
        minima = 0
        while heap:
            u, _, node, par = heapq.heappop(heap)
            if visited[node]:
                continue
            visited[node] = True
            parent[node] = par
            expansions += 1
            if gmask[node]:
                path = [node]
                while parent[path[-1]] is not None:
                    path.append(parent[path[-1]])
                r.nodes = path[::-1]
                r.success = True
                break
            if expansions >= max_exp:
                r.message = f"expansion limit ({max_exp}) reached"
                break
            is_minimum = True
            for nb, _c in self.neighbours(node):
                if U[nb] < u - 1e-12:
                    is_minimum = False
                if not visited[nb]:
                    counter += 1
                    heapq.heappush(heap, (U[nb], counter, nb, node))
            if is_minimum:              # expanded a local minimum of U -> the search 'fills the well'
                minima += 1
                r.local_minima.append(cs.node_to_pose(node)[:2])
        else:
            r.message = "no path: start and goal are not connected in the C-space"
        r.stats.nodes_expanded = expansions
        r.stats.local_minima = minima
        r.expanded = visited.any(axis=0)

    def _navigation_function(self, r: PlanResult, start: Node, gmask: np.ndarray) -> None:
        cs = self.cs
        n, ny, nx = cs.obstacle.shape
        free = cs.free
        rho0 = max(float(self.cfg.get("rho0", 0.8)), 1e-6)
        w = float(self.cfg.get("nf_clearance_weight", 2.0))
        penalty = 1.0 + w * np.clip(1.0 - cs.clearance / rho0, 0.0, 1.0) ** 2
        idx = np.arange(n * ny * nx).reshape(n, ny, nx)

        rows, cols, costs = [], [], []
        res = cs.grid.resolution
        # undirected: half of the planar moves + one rotation direction
        for dy, dx in [(0, 1), (1, 0), (1, 1), (1, -1)]:
            ys = slice(0, ny - dy)
            yd = slice(dy, ny)
            xs = slice(max(0, -dx), nx - max(0, dx))
            xd = slice(max(0, dx), nx - max(0, -dx))
            ok = free[:, ys, xs] & free[:, yd, xd]
            if dx and dy:   # no corner cutting
                ok &= free[:, yd, xs] & free[:, ys, xd]
            base = res * (math.sqrt(2) if dx and dy else 1.0)
            a, b = idx[:, ys, xs][ok], idx[:, yd, xd][ok]
            c = base * 0.5 * (penalty[:, ys, xs][ok] + penalty[:, yd, xd][ok])
            rows.append(a), cols.append(b), costs.append(c)
        if n > 1:
            rot = float(self.cfg.get("rotation_weight", 1.0)) * cs.robot.half_diagonal * cs.dtheta
            nxt = np.roll(np.arange(n), -1)
            ok = free & free[nxt]
            if n == 2:   # avoid the duplicate edge 0-1 / 1-0
                ok[1] = False
            a, b = idx[ok], idx[nxt][ok]
            c = rot * 0.5 * (penalty[ok] + penalty[nxt][ok])
            rows.append(a), cols.append(b), costs.append(c)
        rows, cols, costs = np.concatenate(rows), np.concatenate(cols), np.concatenate(costs)
        N = n * ny * nx
        graph = coo_matrix((costs, (rows, cols)), shape=(N, N)).tocsr()
        sources = idx[gmask]
        dist, pred, _src = dijkstra(graph, directed=False, indices=sources, min_only=True,
                              return_predecessors=True)
        D = dist.reshape(n, ny, nx)
        r.potential = D
        r.stats.nodes_expanded = int(np.isfinite(dist).sum())   # the wavefront visits the whole component
        s = idx[start]
        if not np.isfinite(dist[s]):
            r.message = "no path: start and goal are not connected in the C-space"
            r.nodes = []
            return
        path = [s]
        while pred[path[-1]] >= 0:
            path.append(int(pred[path[-1]]))
        r.nodes = [tuple(int(v) for v in np.unravel_index(p, (n, ny, nx))) for p in path]
        r.success = True
