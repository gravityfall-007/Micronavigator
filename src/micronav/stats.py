"""Planning statistics: one PlanStats record per planning run and a log of runs."""
from __future__ import annotations

import csv
from dataclasses import asdict, dataclass, fields
from pathlib import Path


@dataclass
class PlanStats:
    scenario: str = ""
    method: str = ""
    success: bool = False
    failure_reason: str = ""
    # robot / problem
    robot_length: float = 0.0
    robot_width: float = 0.0
    grid_cells: str = ""              # "nx x ny x n_theta"
    resolution: float = 0.0
    cspace_free_ratio: float = 0.0
    straight_line_m: float = 0.0
    # result quality
    path_length_m: float = 0.0
    rotation_deg: float = 0.0
    path_steps: int = 0
    path_efficiency: float = 0.0      # straight line / path length (1 = optimal straight path)
    min_clearance_m: float = 0.0
    mean_clearance_m: float = 0.0
    # search effort
    nodes_expanded: int = 0
    local_minima: int = 0
    escapes: int = 0
    # timing
    time_cspace_ms: float = 0.0
    time_potential_ms: float = 0.0
    time_search_ms: float = 0.0
    time_total_ms: float = 0.0

    def as_row(self) -> dict:
        row = asdict(self)
        for k, v in row.items():
            if isinstance(v, float):
                row[k] = round(v, 4)
        return row

    def summary_lines(self, width: int = 44) -> list[str]:
        import textwrap
        ok = "SUCCESS" if self.success else f"FAILED: {self.failure_reason}"
        wrapped = textwrap.wrap(ok, width=width - 11) or [""]
        lines = [
            f"Scenario : {self.scenario}",
            f"Method   : {self.method}",
            f"Result   : {wrapped[0]}",
            *[" " * 11 + w for w in wrapped[1:]],
            f"Robot    : {self.robot_length:.2f} x {self.robot_width:.2f} m",
            f"Grid     : {self.grid_cells} @ {self.resolution:.3f} m",
            f"C-free   : {100 * self.cspace_free_ratio:.1f} %",
            "",
            f"Path len : {self.path_length_m:.2f} m  (straight {self.straight_line_m:.2f} m)",
            f"Efficien.: {self.path_efficiency:.2f}",
            f"Rotation : {self.rotation_deg:.0f} deg",
            f"Steps    : {self.path_steps}",
            f"Clearance: min {self.min_clearance_m:.2f} / mean {self.mean_clearance_m:.2f} m",
            "",
            f"Expanded : {self.nodes_expanded}",
            f"Local min: {self.local_minima}   escapes: {self.escapes}",
            f"Time     : {self.time_total_ms:.0f} ms total",
            f"  C-space {self.time_cspace_ms:.0f} | potential {self.time_potential_ms:.0f} ms",
            f"  search  {self.time_search_ms:.0f} ms",
        ]
        return lines


class StatsLog:
    """Keeps all planning runs of a session (GUI) or a benchmark."""

    def __init__(self):
        self.records: list[PlanStats] = []

    def add(self, s: PlanStats) -> None:
        self.records.append(s)

    def __len__(self) -> int:
        return len(self.records)

    def write_csv(self, path: str | Path) -> Path:
        path = Path(path)
        path.parent.mkdir(parents=True, exist_ok=True)
        names = [f.name for f in fields(PlanStats)]
        with open(path, "w", newline="", encoding="utf-8") as fh:
            w = csv.DictWriter(fh, fieldnames=names)
            w.writeheader()
            for r in self.records:
                w.writerow(r.as_row())
        return path

    def summary_by_method(self) -> dict[str, dict]:
        out: dict[str, dict] = {}
        for r in self.records:
            d = out.setdefault(r.method, {"runs": 0, "success": 0, "time": [], "length": [],
                                          "expanded": [], "efficiency": []})
            d["runs"] += 1
            d["time"].append(r.time_total_ms)
            d["expanded"].append(r.nodes_expanded)
            if r.success:
                d["success"] += 1
                d["length"].append(r.path_length_m)
                d["efficiency"].append(r.path_efficiency)
        return out
