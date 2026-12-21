"""Artificial potential field in the configuration space (Khatib 1986).

    U(q) = U_att(q) + U_rep(q)

Attractive potential (d = distance of q to the goal):
    quadratic : U_att = 0.5 * k_att * d^2
    conic     : U_att = k_att * d
If the goal orientation is fixed, d also contains the rotation:
    d^2 = d_xy^2 + (rotation_weight * r * dtheta)^2,  r = half diagonal of the robot

Repulsive potential (rho = clearance of q, rho0 = influence distance):
    U_rep = 0.5 * k_rep * (1/rho - 1/rho0)^2   if rho <= rho0
            0                                  otherwise
Configurations inside C-obstacles get U = +inf.
"""
from __future__ import annotations

import time
from dataclasses import dataclass

import numpy as np

from .cspace import ConfigurationSpace


@dataclass
class PotentialParams:
    k_att: float = 1.0
    k_rep: float = 1.0
    rho0: float = 0.8
    attractive: str = "quadratic"
    rotation_weight: float = 1.0

    @classmethod
    def from_cfg(cls, p: dict) -> "PotentialParams":
        return cls(
            k_att=float(p.get("k_att", 1.0)),
            k_rep=float(p.get("k_rep", 1.0)),
            rho0=float(p.get("rho0", 0.8)),
            attractive=str(p.get("attractive", "quadratic")),
            rotation_weight=float(p.get("rotation_weight", 1.0)),
        )


class PotentialField:
    def __init__(self, cs: ConfigurationSpace, goal: tuple[float, float, float | None],
                 params: PotentialParams):
        t0 = time.perf_counter()
        self.cs = cs
        self.params = params
        gx, gy, gth = goal
        X, Y = cs.grid.cell_centers()
        d_xy = np.hypot(X - gx, Y - gy)[None, :, :]                       # [1, ny, nx]
        if gth is None:
            d2 = np.broadcast_to(d_xy ** 2, cs.obstacle.shape)
        else:
            dth = cs.angle_diff(cs.thetas, gth)[:, None, None]             # [n, 1, 1]
            lever = params.rotation_weight * cs.robot.half_diagonal
            d2 = d_xy ** 2 + (lever * dth) ** 2

        if params.attractive == "conic":
            self.U_att = params.k_att * np.sqrt(d2)
        elif params.attractive == "quadratic":
            self.U_att = 0.5 * params.k_att * d2
        else:
            raise ValueError("attractive must be 'quadratic' or 'conic'")

        rho = np.maximum(cs.clearance, cs.grid.resolution * 0.5)
        rho0 = max(params.rho0, 1e-6)
        self.U_rep = np.where(rho <= rho0, 0.5 * params.k_rep * (1.0 / rho - 1.0 / rho0) ** 2, 0.0)

        self.U = self.U_att + self.U_rep
        self.U[cs.obstacle] = np.inf
        self.compute_time_ms = (time.perf_counter() - t0) * 1000.0

    def __call__(self, node: tuple[int, int, int]) -> float:
        return float(self.U[node])
