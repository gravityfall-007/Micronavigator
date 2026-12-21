"""Scenarios: map + robot + start/goal + planner parameters in one YAML file.

A `Session` bundles a merged configuration with the objects built from it and
caches the configuration space, so that changing only planner gains does not
rebuild the C-space (important for interactive use).
"""
from __future__ import annotations

import copy
import math
from pathlib import Path

import yaml

from .config import deep_merge, load_defaults, load_yaml, resolve_scenario_path
from .cspace import ConfigurationSpace
from .grid import OccupancyGrid, build_grid
from .planner import PlanResult, PotentialFieldPlanner
from .robot import RectRobot

SCENARIO_KEYS = ("name", "description", "map", "robot", "start", "goal", "planner")


def load_config(scenario: str | Path, overrides: dict | None = None) -> tuple[dict, Path]:
    path = resolve_scenario_path(scenario)
    cfg = deep_merge(load_defaults(), load_yaml(path))
    cfg = deep_merge(cfg, overrides or {})
    cfg.setdefault("name", path.stem)
    return cfg, path


def pose_from_cfg(p: dict, allow_free_theta: bool = False) -> tuple[float, float, float | None]:
    th = p.get("theta_deg", 0.0 if not allow_free_theta else None)
    return float(p["x"]), float(p["y"]), (None if th is None else math.radians(float(th)))


class Session:
    def __init__(self, cfg: dict, path: Path | None = None):
        self.path = path
        self.cfg = cfg
        self._grid: OccupancyGrid | None = None
        self._grid_key = None
        self._cs: ConfigurationSpace | None = None
        self._cs_key = None

    @classmethod
    def from_scenario(cls, scenario: str | Path, overrides: dict | None = None) -> "Session":
        cfg, path = load_config(scenario, overrides)
        return cls(cfg, path)

    @property
    def name(self) -> str:
        return str(self.cfg.get("name", "scenario"))

    # -- built objects (cached) ------------------------------------------
    @property
    def grid(self) -> OccupancyGrid:
        key = yaml.safe_dump(self.cfg["map"], sort_keys=True)
        if self._grid is None or key != self._grid_key:
            self._grid = build_grid(self.cfg["map"])
            self._grid_key = key
            self._cs = None
        return self._grid

    @property
    def robot(self) -> RectRobot:
        r = self.cfg["robot"]
        return RectRobot(float(r["length"]), float(r["width"]), float(r.get("safety_margin", 0.0)))

    @property
    def cspace(self) -> ConfigurationSpace:
        grid = self.grid
        rb = self.robot
        key = (rb.length, rb.width, rb.safety_margin, int(self.cfg["planner"]["n_theta"]), self._grid_key)
        if self._cs is None or key != self._cs_key:
            self._cs = ConfigurationSpace(grid, rb, int(self.cfg["planner"]["n_theta"]))
            self._cs_key = key
        return self._cs

    @property
    def start(self) -> tuple[float, float, float]:
        return pose_from_cfg(self.cfg["start"])  # type: ignore[return-value]

    @property
    def goal(self) -> tuple[float, float, float | None]:
        return pose_from_cfg(self.cfg["goal"], allow_free_theta=True)

    def plan(self, method: str | None = None) -> PlanResult:
        planner = PotentialFieldPlanner(self.cspace, self.cfg["planner"])
        return planner.plan(self.start, self.goal, method or self.cfg["planner"]["method"], self.name)

    # -- persistence -------------------------------------------------------
    def scenario_dict(self) -> dict:
        """The scenario part of the config (what gets written to a YAML file)."""
        out = {k: copy.deepcopy(self.cfg[k]) for k in SCENARIO_KEYS if k in self.cfg}
        out.pop("visualization", None)
        return out

    def save(self, path: str | Path) -> Path:
        path = Path(path)
        path.parent.mkdir(parents=True, exist_ok=True)
        with open(path, "w", encoding="utf-8") as fh:
            fh.write(f"# Micronavigator scenario (saved from the GUI)\n")
            yaml.safe_dump(self.scenario_dict(), fh, sort_keys=False, default_flow_style=None)
        return path
