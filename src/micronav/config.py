"""Configuration handling: YAML loading, deep merge and dotted overrides.

Precedence (low -> high):  config/default.yaml  <  scenario file  <  overrides
"""
from __future__ import annotations

import copy
from pathlib import Path
from typing import Any

import yaml

PROJECT_ROOT = Path(__file__).resolve().parents[2]
DEFAULT_CONFIG = PROJECT_ROOT / "config" / "default.yaml"
SCENARIO_DIR = PROJECT_ROOT / "scenarios"
RESULTS_DIR = PROJECT_ROOT / "results"


def load_yaml(path: str | Path) -> dict:
    with open(path, "r", encoding="utf-8") as fh:
        data = yaml.safe_load(fh) or {}
    if not isinstance(data, dict):
        raise ValueError(f"{path}: top level of a YAML config must be a mapping")
    return data


def deep_merge(base: dict, override: dict) -> dict:
    """Return a new dict: `override` merged recursively into `base`."""
    out = copy.deepcopy(base)
    for key, value in (override or {}).items():
        if isinstance(value, dict) and isinstance(out.get(key), dict):
            out[key] = deep_merge(out[key], value)
        else:
            out[key] = copy.deepcopy(value)
    return out


def set_dotted(cfg: dict, dotted_key: str, value: Any) -> None:
    """cfg['a']['b']['c'] = value for dotted_key 'a.b.c' (creates sub dicts)."""
    keys = dotted_key.split(".")
    node = cfg
    for k in keys[:-1]:
        if not isinstance(node.get(k), dict):
            node[k] = {}
        node = node[k]
    node[keys[-1]] = value


def get_dotted(cfg: dict, dotted_key: str, default: Any = None) -> Any:
    node: Any = cfg
    for k in dotted_key.split("."):
        if not isinstance(node, dict) or k not in node:
            return default
        node = node[k]
    return node


def parse_overrides(items: list[str] | None) -> dict:
    """Parse ['robot.width=0.5', 'planner.method=gradient'] into a nested dict.

    Values are parsed with YAML, so numbers, booleans, null and lists work:
    'goal.theta_deg=null', 'start=[1, 1, 90]'.
    """
    out: dict = {}
    for item in items or []:
        if "=" not in item:
            raise ValueError(f"override '{item}' must have the form key=value")
        key, raw = item.split("=", 1)
        set_dotted(out, key.strip(), yaml.safe_load(raw))
    return out


def load_defaults() -> dict:
    return load_yaml(DEFAULT_CONFIG)


def resolve_scenario_path(name_or_path: str | Path) -> Path:
    """Accept a path, a file name or a bare scenario name ('u_trap')."""
    p = Path(name_or_path)
    candidates = [p, SCENARIO_DIR / p, SCENARIO_DIR / f"{p}.yaml", SCENARIO_DIR / f"{p}.yml"]
    for c in candidates:
        if c.is_file():
            return c.resolve()
    available = ", ".join(s.stem for s in list_scenarios())
    raise FileNotFoundError(f"scenario '{name_or_path}' not found. Available: {available}")


def list_scenarios() -> list[Path]:
    return sorted(list(SCENARIO_DIR.glob("*.yaml")) + list(SCENARIO_DIR.glob("*.yml")))
