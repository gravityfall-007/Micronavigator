"""Static, simple (binary) occupancy grid.

World coordinates are in metres with the origin in the lower left corner of the
map. Cell (iy, ix) covers [ix*res, (ix+1)*res) x [iy*res, (iy+1)*res); its
centre is ((ix+0.5)*res, (iy+0.5)*res). The array is indexed grid[iy, ix].

A map is described in a scenario file either by geometric shapes (in metres)
or by an ASCII picture ('#' = occupied, anything else = free).
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np
from matplotlib.path import Path as MplPath

OBSTACLE_TYPES = ("rect", "circle", "polygon", "wall", "random_boxes")


@dataclass
class OccupancyGrid:
    occ: np.ndarray          # bool array [ny, nx]; True = occupied
    resolution: float        # [m / cell]

    @property
    def ny(self) -> int:
        return self.occ.shape[0]

    @property
    def nx(self) -> int:
        return self.occ.shape[1]

    @property
    def width(self) -> float:
        return self.nx * self.resolution

    @property
    def height(self) -> float:
        return self.ny * self.resolution

    @property
    def extent(self) -> tuple[float, float, float, float]:
        """(left, right, bottom, top) for matplotlib imshow."""
        return (0.0, self.width, 0.0, self.height)

    def world_to_cell(self, x: float, y: float) -> tuple[int, int]:
        ix = int(np.clip(np.floor(x / self.resolution), 0, self.nx - 1))
        iy = int(np.clip(np.floor(y / self.resolution), 0, self.ny - 1))
        return iy, ix

    def cell_to_world(self, iy: int, ix: int) -> tuple[float, float]:
        return (ix + 0.5) * self.resolution, (iy + 0.5) * self.resolution

    def cell_centers(self) -> tuple[np.ndarray, np.ndarray]:
        xs = (np.arange(self.nx) + 0.5) * self.resolution
        ys = (np.arange(self.ny) + 0.5) * self.resolution
        return np.meshgrid(xs, ys)  # X[iy, ix], Y[iy, ix]

    def inside(self, x: float, y: float) -> bool:
        return 0.0 <= x < self.width and 0.0 <= y < self.height

    def occupancy_ratio(self) -> float:
        return float(self.occ.mean())


# --------------------------------------------------------------------------
# rasterisation of shapes
# --------------------------------------------------------------------------
def _shape_mask(shape: dict, X: np.ndarray, Y: np.ndarray, res: float) -> np.ndarray:
    """Cells covered by a shape. Cells that the shape overlaps are marked."""
    t = shape.get("type", "rect")
    h = res / 2.0
    if t == "rect":
        x, y, w, hh = (float(shape[k]) for k in ("x", "y", "w", "h"))
        return (X + h > x) & (X - h < x + w) & (Y + h > y) & (Y - h < y + hh)
    if t == "circle":
        cx, cy, r = float(shape["x"]), float(shape["y"]), float(shape["r"])
        return np.hypot(X - cx, Y - cy) <= r + h * 0.5
    if t == "polygon":
        pts = np.asarray(shape["points"], dtype=float)
        path = MplPath(pts)
        inside = path.contains_points(np.c_[X.ravel(), Y.ravel()], radius=res * 0.5)
        inside |= path.contains_points(np.c_[X.ravel(), Y.ravel()], radius=-res * 0.5)
        return inside.reshape(X.shape)
    if t == "wall":
        x1, y1, x2, y2 = (float(shape[k]) for k in ("x1", "y1", "x2", "y2"))
        thick = float(shape.get("thickness", res))
        dx, dy = x2 - x1, y2 - y1
        seg2 = dx * dx + dy * dy
        if seg2 == 0:
            d = np.hypot(X - x1, Y - y1)
        else:
            t_ = np.clip(((X - x1) * dx + (Y - y1) * dy) / seg2, 0.0, 1.0)
            d = np.hypot(X - (x1 + t_ * dx), Y - (y1 + t_ * dy))
        return d <= thick / 2.0 + h * 0.5
    if t == "random_boxes":
        rng = np.random.default_rng(int(shape.get("seed", 0)))
        n = int(shape.get("n", 10))
        lo, hi = float(shape.get("min_size", 0.2)), float(shape.get("max_size", 0.6))
        x0, y0, x1, y1 = shape.get("area", [0, 0, X.max() + h, Y.max() + h])
        mask = np.zeros(X.shape, dtype=bool)
        for _ in range(n):
            w, hh = rng.uniform(lo, hi, size=2)
            bx = rng.uniform(x0, max(x0, x1 - w))
            by = rng.uniform(y0, max(y0, y1 - hh))
            mask |= _shape_mask({"type": "rect", "x": bx, "y": by, "w": w, "h": hh}, X, Y, res)
        return mask
    raise ValueError(f"unknown obstacle type '{t}'. Known: {', '.join(OBSTACLE_TYPES)}")


def grid_from_ascii(text: str, resolution: float) -> OccupancyGrid:
    """'#' = occupied. The first text line is the TOP row of the map."""
    lines = [ln.rstrip("\n") for ln in text.strip("\n").splitlines()]
    nx = max(len(ln) for ln in lines)
    occ = np.zeros((len(lines), nx), dtype=bool)
    for row, ln in enumerate(lines):
        for col, ch in enumerate(ln):
            if ch == "#":
                occ[len(lines) - 1 - row, col] = True
    return OccupancyGrid(occ, float(resolution))


def build_grid(map_cfg: dict) -> OccupancyGrid:
    """Create the occupancy grid from the 'map' section of a scenario."""
    res = float(map_cfg.get("resolution", 0.1))
    if map_cfg.get("ascii"):
        grid = grid_from_ascii(map_cfg["ascii"], res)
        X, Y = grid.cell_centers()
    else:
        width, height = float(map_cfg.get("width", 10.0)), float(map_cfg.get("height", 8.0))
        nx, ny = int(round(width / res)), int(round(height / res))
        grid = OccupancyGrid(np.zeros((ny, nx), dtype=bool), res)
        X, Y = grid.cell_centers()

    for shape in map_cfg.get("obstacles", []) or []:
        grid.occ |= _shape_mask(shape, X, Y, res)
    for shape in map_cfg.get("free_areas", []) or []:      # e.g. 'erase' edits from the GUI
        grid.occ &= ~_shape_mask(shape, X, Y, res)

    if map_cfg.get("border", True):
        grid.occ[0, :] = grid.occ[-1, :] = True
        grid.occ[:, 0] = grid.occ[:, -1] = True
    return grid
