"""Configuration space of the rectangular robot on the occupancy grid.

C = (theta_k, iy, ix): n_theta orientation layers of the 2-D grid.
For every orientation layer k the C-obstacles are the occupied cells dilated
with the (swept) robot footprint: robot centre in a C-obstacle cell
<=> rectangle overlaps an occupied cell. Outside the map counts as occupied.

The clearance of a configuration is the Euclidean distance (metres) to the
nearest C-obstacle cell in the same layer, i.e. how far the robot can move
before touching an obstacle. It is the rho of the repulsive potential.
"""
from __future__ import annotations

import math
import time

import numpy as np
from scipy import ndimage

from .grid import OccupancyGrid
from .robot import RectRobot


class ConfigurationSpace:
    def __init__(self, grid: OccupancyGrid, robot: RectRobot, n_theta: int = 18):
        if n_theta < 1:
            raise ValueError("n_theta must be >= 1")
        t0 = time.perf_counter()
        self.grid = grid
        self.robot = robot
        self.n_theta = int(n_theta)
        self.dtheta = math.pi / self.n_theta
        self.thetas = np.arange(self.n_theta) * self.dtheta
        res = grid.resolution

        ny, nx = grid.occ.shape
        self.obstacle = np.zeros((self.n_theta, ny, nx), dtype=bool)
        self.clearance = np.zeros((self.n_theta, ny, nx), dtype=float)

        for k, th in enumerate(self.thetas):
            kern = robot.swept_kernel(float(th), self.dtheta, res) if self.n_theta > 1 else \
                robot.swept_kernel(0.0, math.pi, res, samples=19)
            r = kern.shape[0] // 2
            padded = np.pad(grid.occ, r, constant_values=True)      # outside = occupied
            dil = ndimage.binary_dilation(padded, structure=kern)
            self.obstacle[k] = dil[r:-r, r:-r]
            free_p = np.pad(~self.obstacle[k], 1, constant_values=False)
            self.clearance[k] = ndimage.distance_transform_edt(free_p)[1:-1, 1:-1] * res

        self.free = ~self.obstacle
        self.build_time_ms = (time.perf_counter() - t0) * 1000.0

    # ------------------------------------------------------------------
    def theta_to_bin(self, theta: float) -> int:
        """Orientation (rad, any value) -> bin index (period pi)."""
        return int(round((theta % math.pi) / self.dtheta)) % self.n_theta

    def bin_to_theta(self, k: int) -> float:
        return float(self.thetas[k % self.n_theta])

    def pose_to_node(self, x: float, y: float, theta: float) -> tuple[int, int, int]:
        iy, ix = self.grid.world_to_cell(x, y)
        return self.theta_to_bin(theta), iy, ix

    def node_to_pose(self, node: tuple[int, int, int]) -> tuple[float, float, float]:
        k, iy, ix = node
        x, y = self.grid.cell_to_world(iy, ix)
        return x, y, self.bin_to_theta(k)

    def is_free(self, node: tuple[int, int, int]) -> bool:
        k, iy, ix = node
        return bool(self.free[k, iy, ix])

    def free_ratio(self) -> float:
        return float(self.free.mean())

    @staticmethod
    def angle_diff(a: np.ndarray | float, b: float) -> np.ndarray | float:
        """Smallest difference of two orientations with period pi (result in [-pi/2, pi/2))."""
        return (np.asarray(a) - b + math.pi / 2.0) % math.pi - math.pi / 2.0
