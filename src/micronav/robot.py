"""Rectangular robot of variable size.

The robot frame has its origin in the centre of the rectangle, x along the
heading. A pose is (x, y, theta). A rectangle is point symmetric, therefore the
poses (x, y, theta) and (x, y, theta + 180 deg) occupy exactly the same cells:
the configuration space only needs theta in [0, 180).
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np


@dataclass
class RectRobot:
    length: float              # [m] along the heading
    width: float               # [m] perpendicular to the heading
    safety_margin: float = 0.0

    def __post_init__(self):
        if self.length <= 0 or self.width <= 0:
            raise ValueError("robot length and width must be > 0")

    @property
    def half_length(self) -> float:
        return self.length / 2.0 + self.safety_margin

    @property
    def half_width(self) -> float:
        return self.width / 2.0 + self.safety_margin

    @property
    def half_diagonal(self) -> float:
        """Radius of the circumscribed circle (lever arm for rotations)."""
        return math.hypot(self.half_length, self.half_width)

    def corners(self, x: float, y: float, theta: float) -> np.ndarray:
        """4x2 array with the world coordinates of the (un-inflated) corners."""
        hl, hw = self.length / 2.0, self.width / 2.0
        local = np.array([[hl, hw], [-hl, hw], [-hl, -hw], [hl, -hw]])
        c, s = math.cos(theta), math.sin(theta)
        rot = np.array([[c, -s], [s, c]])
        return local @ rot.T + np.array([x, y])

    # ------------------------------------------------------------------
    def kernel(self, theta: float, resolution: float) -> np.ndarray:
        """Footprint rasterised on the grid, centred in an odd sized array.

        A cell belongs to the footprint if its centre lies inside the rectangle
        inflated by half a cell (cells that are touched count as occupied).
        """
        r = int(math.ceil((self.half_diagonal + resolution) / resolution))
        offs = np.arange(-r, r + 1) * resolution
        DX, DY = np.meshgrid(offs, offs)               # DX[iy, ix]
        c, s = math.cos(theta), math.sin(theta)
        u = DX * c + DY * s                            # along the heading
        v = -DX * s + DY * c                           # across the heading
        pad = resolution / 2.0
        return (np.abs(u) <= self.half_length + pad) & (np.abs(v) <= self.half_width + pad)

    def swept_kernel(self, theta: float, dtheta: float, resolution: float, samples: int = 5) -> np.ndarray:
        """Union of the footprints for orientations in [theta - dtheta/2, theta + dtheta/2].

        Using the swept area for an orientation bin guarantees that a rotation
        between two neighbouring bins (which passes through the shared bin
        boundary) is collision free, although only discrete bins are planned.
        """
        out = None
        for a in np.linspace(theta - dtheta / 2.0, theta + dtheta / 2.0, samples):
            k = self.kernel(float(a), resolution)
            if out is None:
                out = k
            else:  # all kernels use the same size (same half diagonal)
                out |= k
        return out
