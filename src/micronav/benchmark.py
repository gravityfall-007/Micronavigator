"""Evaluation of the planner on several scenarios (benchmark) and parameter sweeps."""
from __future__ import annotations

import copy
from pathlib import Path

import matplotlib

import matplotlib.pyplot as plt
import numpy as np

from .config import get_dotted, list_scenarios, resolve_scenario_path, set_dotted
from .planner import METHODS
from .scenario import Session
from .stats import StatsLog
from .visualize import draw_scene


def _method_grid_figure(session: Session, results: dict, path: Path):
    n = len(results)
    cols = 2 if n > 1 else 1
    rows = int(np.ceil(n / cols))
    g = session.grid
    aspect = g.height / g.width
    fig, axes = plt.subplots(rows, cols, figsize=(6.2 * cols, 6.2 * rows * aspect + 0.9), squeeze=False)
    for ax, (m, r) in zip(axes.ravel(), results.items()):
        st = r.stats
        ok = "OK" if st.success else "FAIL"
        title = (f"{m}: {ok} | L={st.path_length_m:.1f} m | "
                 f"exp={st.nodes_expanded} | {st.time_total_ms:.0f} ms")
        draw_scene(ax, g, session.cspace, session.robot, session.start, session.goal, r,
                   view="potential", footprint_every=8, title=title,
                   clip_percentile=float(session.cfg.get("visualization", {}).get("potential_clip_percentile", 85)))
        ax.title.set_fontsize(9)
        ax.tick_params(labelsize=7)
        ax.xaxis.label.set_fontsize(8)
        ax.yaxis.label.set_fontsize(8)
    for ax in axes.ravel()[n:]:
        ax.axis("off")
    fig.suptitle(f"{session.name} - {session.cfg.get('description', '')}", fontsize=11)
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)


def _markdown_table(log: StatsLog) -> str:
    head = ("| Scenario | Method | Result | Path [m] | Effic. | Rot. [deg] | Min clr [m] | "
            "Expanded | Local min | Time [ms] |\n|---|---|---|---:|---:|---:|---:|---:|---:|---:|\n")
    rows = []
    for r in log.records:
        res = "OK" if r.success else f"FAIL ({r.failure_reason})"
        rows.append(f"| {r.scenario} | {r.method} | {res} | {r.path_length_m:.2f} | {r.path_efficiency:.2f} | "
                    f"{r.rotation_deg:.0f} | {r.min_clearance_m:.2f} | {r.nodes_expanded} | "
                    f"{r.local_minima} | {r.time_total_ms:.0f} |")
    return head + "\n".join(rows) + "\n"


def _summary_table(log: StatsLog) -> str:
    out = ("| Method | Success | Mean time [ms] | Mean path [m] (successes) | Mean efficiency | "
           "Mean expanded |\n|---|---:|---:|---:|---:|---:|\n")
    for m, d in log.summary_by_method().items():
        mean = lambda v: float(np.mean(v)) if v else float("nan")  # noqa: E731
        out += (f"| {m} | {d['success']}/{d['runs']} | {mean(d['time']):.0f} | {mean(d['length']):.2f} | "
                f"{mean(d['efficiency']):.2f} | {mean(d['expanded']):.0f} |\n")
    return out


def _summary_plots(log: StatsLog, scenarios: list[str], methods: list[str], path: Path):
    S, M = len(scenarios), len(methods)
    succ = np.zeros((S, M))
    time_ms = np.full((S, M), np.nan)
    length = np.full((S, M), np.nan)
    for r in log.records:
        i, j = scenarios.index(r.scenario), methods.index(r.method)
        succ[i, j] = 1.0 if r.success else 0.0
        time_ms[i, j] = r.time_total_ms
        if r.success:
            length[i, j] = r.path_length_m
    fig, axes = plt.subplots(1, 3, figsize=(17, 0.55 * S + 2.5))
    ax = axes[0]
    ax.imshow(succ, cmap="RdYlGn", vmin=0, vmax=1, aspect="auto")
    for i in range(S):
        for j in range(M):
            ax.text(j, i, "OK" if succ[i, j] else "FAIL", ha="center", va="center", fontsize=8)
    ax.set_title("success")
    for ax_, data, title in ((axes[1], time_ms, "planning time [ms]"), (axes[2], length, "path length [m]")):
        y = np.arange(S)
        h = 0.8 / M
        for j, m in enumerate(methods):
            ax_.barh(y + (j - (M - 1) / 2) * h, np.nan_to_num(data[:, j]), height=h, label=m)
        ax_.set_title(title)
        ax_.invert_yaxis()
        if title.startswith("planning"):
            ax_.set_xscale("log")
    for ax_ in axes:
        ax_.set_yticks(range(S))
        ax_.set_yticklabels(scenarios, fontsize=8)
    axes[0].set_xticks(range(M))
    axes[0].set_xticklabels(methods, rotation=20, fontsize=8)
    axes[2].legend(fontsize=8, loc="lower right")
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)


def run_benchmark(scenarios: list[str] | None = None, methods: list[str] | None = None,
                  out_dir: str | Path = "results", overrides: dict | None = None,
                  figures: bool = True, verbose: bool = True) -> StatsLog:
    paths = [resolve_scenario_path(s) for s in scenarios] if scenarios else list_scenarios()
    paths = [p for p in paths if not p.stem.endswith("_edited")] if not scenarios else paths
    methods = list(methods or METHODS)
    out = Path(out_dir)
    (out / "figures").mkdir(parents=True, exist_ok=True)
    log = StatsLog()
    names = []
    for p in paths:
        session = Session.from_scenario(p, overrides)
        names.append(session.name)
        results = {}
        for m in methods:
            r = session.plan(m)
            results[m] = r
            log.add(r.stats)
            if verbose:
                st = r.stats
                print(f"{session.name:20s} {m:20s} {'OK  ' if st.success else 'FAIL'} "
                      f"len={st.path_length_m:6.2f} m  expanded={st.nodes_expanded:7d}  "
                      f"minima={st.local_minima:4d}  t={st.time_total_ms:7.1f} ms  {st.failure_reason}")
        if figures:
            _method_grid_figure(session, results, out / "figures" / f"{session.name}.png")
    log.write_csv(out / "benchmark.csv")
    md = "# Benchmark results\n\n## Summary per method\n\n" + _summary_table(log) + \
         "\n## All runs\n\n" + _markdown_table(log)
    (out / "benchmark.md").write_text(md, encoding="utf-8")
    if figures:
        _summary_plots(log, names, methods, out / "figures" / "benchmark_summary.png")
    if verbose:
        print("\n" + _summary_table(log))
        print(f"results written to {out.resolve()}")
    return log


def run_sweep(scenario: str, param: str, values: list, methods: list[str] | None = None,
              out_dir: str | Path = "results", overrides: dict | None = None, verbose: bool = True) -> StatsLog:
    """Vary one parameter (e.g. robot.width) and record the planning statistics."""
    methods = list(methods or METHODS)
    out = Path(out_dir)
    (out / "figures").mkdir(parents=True, exist_ok=True)
    log = StatsLog()
    table = {m: [] for m in methods}
    base = Session.from_scenario(scenario, overrides)
    for v in values:
        cfg = copy.deepcopy(base.cfg)
        set_dotted(cfg, param, v)
        session = Session(cfg, base.path)
        for m in methods:
            r = session.plan(m)
            log.add(r.stats)
            table[m].append(r.stats)
            if verbose:
                st = r.stats
                print(f"{param}={v!s:8s} {m:20s} {'OK  ' if st.success else 'FAIL'} "
                      f"len={st.path_length_m:6.2f}  expanded={st.nodes_expanded:7d}  t={st.time_total_ms:7.1f} ms")
    tag = f"sweep_{base.name}_{param.replace('.', '_')}"
    log.write_csv(out / f"{tag}.csv")

    x = np.array([float(v) for v in values])
    fig, axes = plt.subplots(1, 3, figsize=(15, 4))
    for m in methods:
        sts = table[m]
        axes[0].plot(x, [s.success for s in sts], "o-", label=m)
        axes[1].plot(x, [s.path_length_m if s.success else np.nan for s in sts], "o-", label=m)
        axes[2].plot(x, [s.time_total_ms for s in sts], "o-", label=m)
    for ax, t in zip(axes, ("success (1 = path found)", "path length [m]", "planning time [ms]")):
        ax.set_xlabel(param)
        ax.set_title(t)
        ax.grid(alpha=0.3)
    axes[2].set_yscale("log")
    axes[0].legend(fontsize=8)
    fig.suptitle(f"Parameter sweep on {base.name}: {param}")
    fig.tight_layout()
    fig.savefig(out / "figures" / f"{tag}.png", dpi=110)
    plt.close(fig)
    if verbose:
        print(f"results written to {(out / (tag + '.csv')).resolve()}")
    return log
