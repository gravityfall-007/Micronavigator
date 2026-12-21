"""Command line interface:  micronav <command> [options]

  micronav list                                   list the scenarios
  micronav gui   [-s SCENARIO] [--set k=v ...]    interactive planner (live demo)
  micronav plan  -s SCENARIO [-m METHOD] [--set k=v ...] [--save fig.png] [--show]
  micronav benchmark [-s S1 S2 ...] [-m M1 M2 ...] [-o results]
  micronav sweep -s SCENARIO --param robot.width --values 0.3 0.4 0.5 [-m ...]
"""
from __future__ import annotations

import argparse
import sys

import yaml

from .config import RESULTS_DIR, list_scenarios, load_yaml, parse_overrides
from .planner import METHODS


def _common(p: argparse.ArgumentParser):
    p.add_argument("--set", dest="overrides", nargs="*", default=[], metavar="KEY=VALUE",
                   help="override any config value, e.g. robot.width=0.5 planner.k_rep=2 goal.theta_deg=null")


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(prog="micronav", description="Micronavigator - potential field planner")
    sub = ap.add_subparsers(dest="cmd")

    sub.add_parser("list", help="list available scenarios")

    g = sub.add_parser("gui", help="interactive planner window")
    g.add_argument("-s", "--scenario", default="01_open_field")
    _common(g)

    p = sub.add_parser("plan", help="plan once and print the statistics")
    p.add_argument("-s", "--scenario", required=True)
    p.add_argument("-m", "--method", choices=METHODS)
    p.add_argument("--view", default="potential", choices=("potential", "occupancy", "c-space", "clearance"))
    p.add_argument("--save", help="save a figure of the plan (png/pdf/svg)")
    p.add_argument("--show", action="store_true", help="show the figure in a window")
    _common(p)

    b = sub.add_parser("benchmark", help="evaluate all methods on several scenarios")
    b.add_argument("-s", "--scenarios", nargs="*", help="scenario names (default: all)")
    b.add_argument("-m", "--methods", nargs="*", choices=METHODS)
    b.add_argument("-o", "--out", default=str(RESULTS_DIR))
    b.add_argument("--no-figures", action="store_true")
    _common(b)

    w = sub.add_parser("sweep", help="vary one parameter and record the statistics")
    w.add_argument("-s", "--scenario", required=True)
    w.add_argument("--param", required=True, help="dotted config key, e.g. robot.width")
    w.add_argument("--values", nargs="+", required=True)
    w.add_argument("-m", "--methods", nargs="*", choices=METHODS)
    w.add_argument("-o", "--out", default=str(RESULTS_DIR))
    _common(w)

    args = ap.parse_args(argv)
    if args.cmd is None:
        ap.print_help()
        return 0

    if args.cmd == "list":
        for path in list_scenarios():
            d = load_yaml(path)
            print(f"{path.stem:24s} {d.get('description', '')}")
        return 0

    overrides = parse_overrides(getattr(args, "overrides", []))

    if args.cmd == "gui":
        from .gui import run_gui
        run_gui(args.scenario, overrides)
        return 0

    if args.cmd == "plan":
        if not args.show:
            import matplotlib
            matplotlib.use("Agg")
        from .scenario import Session
        from .visualize import plot_result_figure
        session = Session.from_scenario(args.scenario, overrides)
        result = session.plan(args.method)
        print("\n".join(result.stats.summary_lines(width=70)))
        if args.save or args.show:
            plot_result_figure(session, result, view=args.view, path=args.save, show=args.show)
            if args.save:
                print(f"figure saved to {args.save}")
        return 0 if result.success else 2

    import matplotlib
    matplotlib.use("Agg")
    from .benchmark import run_benchmark, run_sweep

    if args.cmd == "benchmark":
        run_benchmark(args.scenarios, args.methods, args.out, overrides, figures=not args.no_figures)
        return 0
    if args.cmd == "sweep":
        values = [yaml.safe_load(v) for v in args.values]
        run_sweep(args.scenario, args.param, values, args.methods, args.out, overrides)
        return 0
    return 1


if __name__ == "__main__":
    sys.exit(main())
