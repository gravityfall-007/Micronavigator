"""Interactive Micronavigator GUI (matplotlib widgets).

Everything that is needed for a live demonstration:
  * sliders for robot size and planner parameters  -> automatic re-planning
  * method / view selection
  * mouse editing: set start / goal (drag = orientation), add or erase boxes
  * scenario switching, reload, save, and automatic reload when the scenario
    YAML file is edited in an editor
  * animation of the robot along the plan, statistics panel, CSV export
"""
from __future__ import annotations

import math
import time
import traceback
from datetime import datetime
from pathlib import Path

import matplotlib
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
from matplotlib.widgets import Button, CheckButtons, RadioButtons, Slider

from .config import RESULTS_DIR, SCENARIO_DIR, get_dotted, list_scenarios, set_dotted
from .planner import METHODS, PlanResult
from .scenario import Session
from .stats import StatsLog
from .visualize import VIEWS, draw_scene, robot_patch

MODES = ("start", "goal", "add box", "erase box")

# (config key, label, min, max, step)
SLIDERS = [
    ("robot.length", "robot length [m]", 0.1, 2.0, 0.05),
    ("robot.width", "robot width [m]", 0.1, 1.5, 0.05),
    ("robot.safety_margin", "safety margin [m]", 0.0, 0.3, 0.01),
    ("planner.k_att", "k_att (attract.)", 0.1, 5.0, 0.1),
    ("planner.k_rep", "k_rep (repuls.)", 0.0, 10.0, 0.1),
    ("planner.rho0", "rho0 influence [m]", 0.05, 3.0, 0.05),
    ("planner.n_theta", "n_theta (orient.)", 1, 36, 1),
    ("planner.goal_tolerance", "goal tolerance [m]", 0.05, 1.0, 0.05),
]

HELP = ("Mouse: click = set (drag = set orientation) | scroll = rotate start/goal | drag box in box modes   "
        "Keys: p plan  a animate  m method  v view  u undo  n/b next/prev  r reload  s save  e export CSV")


def _free_keymaps():
    """Remove matplotlib default key bindings that clash with ours."""
    for k in list(matplotlib.rcParams):
        if k.startswith("keymap.") and k not in ("keymap.quit", "keymap.fullscreen"):
            matplotlib.rcParams[k] = []


class MicroNavApp:
    def __init__(self, scenario: str | Path, overrides: dict | None = None):
        _free_keymaps()
        self.overrides = overrides or {}
        self.log = StatsLog()
        self.result: PlanResult | None = None
        self.view = "potential"
        self.mode = "start"
        self.edits: list[tuple[str, dict]] = []
        self._suspend = False
        self._press = None
        self._rubber = None
        self._anim_timer = None
        self._anim_i = 0
        self._anim_patch = None
        self._file_mtime = 0.0
        self.flags = {"auto replan": True, "goal theta free": False, "footprints": True,
                      "explored cells": True, "watch file": True}

        self.session = self._load_session(scenario)
        self._build_figure()
        self._sync_widgets()
        self.plan()

    # ------------------------------------------------------------------ setup
    def _load_session(self, scenario) -> Session:
        s = Session.from_scenario(scenario, self.overrides)
        self.edits = []
        self._file_mtime = s.path.stat().st_mtime if s.path else 0.0
        self.flags["goal theta free"] = s.cfg["goal"].get("theta_deg") is None
        return s

    def _build_figure(self):
        self.fig = plt.figure("Micronavigator - potential field planner", figsize=(14, 8))
        f = self.fig
        self.ax = f.add_axes([0.045, 0.085, 0.53, 0.85])
        self.cax = f.add_axes([0.585, 0.085, 0.009, 0.85])

        X0 = 0.64
        f.text(X0, 0.965, "Method", fontsize=9, weight="bold")
        self.rb_method = RadioButtons(f.add_axes([X0, 0.80, 0.16, 0.16]), METHODS, active=0)
        f.text(0.815, 0.965, "View", fontsize=9, weight="bold")
        self.rb_view = RadioButtons(f.add_axes([0.815, 0.80, 0.17, 0.16]), VIEWS, active=0)
        f.text(X0, 0.785, "Mouse mode", fontsize=9, weight="bold")
        self.rb_mode = RadioButtons(f.add_axes([X0, 0.65, 0.16, 0.13]), MODES, active=0)
        f.text(0.815, 0.785, "Options", fontsize=9, weight="bold")
        self.cb = CheckButtons(f.add_axes([0.815, 0.65, 0.17, 0.13]), list(self.flags),
                               list(self.flags.values()))
        for w in (self.rb_method, self.rb_view, self.rb_mode):
            for lbl in w.labels:
                lbl.set_fontsize(9)
        for lbl in self.cb.labels:
            lbl.set_fontsize(9)

        self.sliders: dict[str, Slider] = {}
        y = 0.605
        for key, label, lo, hi, step in SLIDERS:
            sax = f.add_axes([0.745, y, 0.19, 0.022])
            sl = Slider(sax, label, lo, hi, valinit=lo, valstep=step)
            sl.label.set_fontsize(8.5)
            sl.valtext.set_fontsize(8.5)
            sl.on_changed(lambda v, k=key: self._on_slider(k, v))
            self.sliders[key] = sl
            y -= 0.034

        def button(rect, text, cb):
            b = Button(f.add_axes(rect), text)
            b.label.set_fontsize(9)
            b.on_clicked(lambda _e: cb())
            return b

        bw, bh, gap = 0.083, 0.04, 0.004
        row1, row2 = 0.29, 0.245
        self.buttons = [
            button([X0, row1, bw, bh], "Plan (p)", self.plan),
            button([X0 + (bw + gap), row1, bw, bh], "Animate (a)", self.animate),
            button([X0 + 2 * (bw + gap), row1, bw, bh], "Undo edit (u)", self.undo),
            button([X0 + 3 * (bw + gap), row1, bw, bh], "Export CSV (e)", self.export_stats),
            button([X0, row2, bw, bh], "< Prev (b)", lambda: self.switch_scenario(-1)),
            button([X0 + (bw + gap), row2, bw, bh], "Next > (n)", lambda: self.switch_scenario(+1)),
            button([X0 + 2 * (bw + gap), row2, bw, bh], "Reload (r)", self.reload),
            button([X0 + 3 * (bw + gap), row2, bw, bh], "Save scen. (s)", self.save_scenario),
        ]

        self.stats_ax = f.add_axes([X0, 0.005, 0.35, 0.225])
        self.stats_ax.axis("off")
        self.status = f.text(0.045, 0.012, "", fontsize=9, color="#004c99")
        f.text(0.045, 0.045, HELP, fontsize=7.5, color="#555555")

        self.rb_method.on_clicked(self._on_method)
        self.rb_view.on_clicked(self._on_view)
        self.rb_mode.on_clicked(self._on_mode)
        self.cb.on_clicked(self._on_check)
        f.canvas.mpl_connect("button_press_event", self._on_press)
        f.canvas.mpl_connect("motion_notify_event", self._on_motion)
        f.canvas.mpl_connect("button_release_event", self._on_release)
        f.canvas.mpl_connect("scroll_event", self._on_scroll)
        f.canvas.mpl_connect("key_press_event", self._on_key)

        self._replan_timer = f.canvas.new_timer(interval=300)
        self._replan_timer.single_shot = True
        self._replan_timer.add_callback(self.plan)
        self._watch_timer = f.canvas.new_timer(interval=1000)
        self._watch_timer.add_callback(self._check_file)
        self._watch_timer.start()

    def _sync_widgets(self):
        """Copy the configuration into the widgets without triggering callbacks."""
        self._suspend = True
        try:
            cfg = self.session.cfg
            for key, sl in self.sliders.items():
                v = float(get_dotted(cfg, key, sl.valmin))
                if v < sl.valmin or v > sl.valmax:          # widen the range if the file needs it
                    sl.valmin, sl.valmax = min(sl.valmin, v), max(sl.valmax, v)
                    sl.ax.set_xlim(sl.valmin, sl.valmax)
                sl.set_val(v)
            m = cfg["planner"].get("method", "best_first")
            if m in METHODS:
                self.rb_method.set_active(METHODS.index(m))
            want = self.flags["goal theta free"]
            idx = list(self.flags).index("goal theta free")
            if self.cb.get_status()[idx] != want:
                self.cb.set_active(idx)
            self.flags["goal theta free"] = want
        finally:
            self._suspend = False

    # ------------------------------------------------------------- planning
    def plan(self):
        self._stop_animation()
        self._replan_timer.stop()
        try:
            t0 = time.perf_counter()
            self.result = self.session.plan()
            self.log.add(self.result.stats)
            dt = (time.perf_counter() - t0) * 1000
            st = self.result.stats
            msg = "path found" if st.success else f"no path: {st.failure_reason}"
            self.set_status(f"[{self.session.name}] {st.method}: {msg}  ({dt:.0f} ms wall time)",
                            ok=st.success)
        except Exception as exc:  # keep the GUI alive during a demo
            traceback.print_exc()
            self.result = None
            self.set_status(f"ERROR: {exc}", ok=False)
        self.redraw()

    def request_replan(self):
        if self.flags["auto replan"]:
            self._replan_timer.stop()
            self._replan_timer.start()
        else:
            self.result = None
            self.redraw()
            self.set_status("parameters changed - press Plan (p)")

    def redraw(self):
        s = self.session
        viz = s.cfg.get("visualization", {})
        try:
            draw_scene(self.ax, s.grid, s.cspace, s.robot, s.start, s.goal, self.result, view=self.view,
                       footprint_every=int(viz.get("footprint_every", 6)),
                       show_expanded=self.flags["explored cells"], show_footprints=self.flags["footprints"],
                       clip_percentile=float(viz.get("potential_clip_percentile", 85)),
                       title=f"{s.name}: {s.cfg.get('description', '')}", colorbar_ax=self.cax)
        except Exception as exc:
            traceback.print_exc()
            self.set_status(f"ERROR while drawing: {exc}", ok=False)
        self._anim_patch = None
        self._rubber = None
        self._draw_stats()
        self.fig.canvas.draw_idle()

    def _draw_stats(self):
        ax = self.stats_ax
        ax.clear()
        ax.axis("off")
        if self.result is None:
            ax.text(0, 1, "no plan", va="top", family="monospace", fontsize=8)
            return
        lines = self.result.stats.summary_lines(width=46)
        half = 9
        ax.text(0.0, 1.0, "\n".join(lines[:half]), va="top", family="monospace", fontsize=7.6)
        ax.text(0.53, 1.0, "\n".join(lines[half:] + ["", f"Runs in session: {len(self.log)}"]),
                va="top", family="monospace", fontsize=7.6)

    def set_status(self, text: str, ok: bool = True):
        self.status.set_text(text)
        self.status.set_color("#006400" if ok else "#b00000")
        self.fig.canvas.draw_idle()

    # ---------------------------------------------------------- animation
    def animate(self):
        if self.result is None or len(self.result.poses) == 0:
            self.set_status("nothing to animate - plan first", ok=False)
            return
        self._stop_animation()
        self.redraw()
        P = self.result.poses
        self._anim_i = 0
        self._anim_patch = robot_patch(self.session.robot, *P[0], fill=True, fc="#ff9900", ec="k",
                                       lw=1.5, alpha=0.9, zorder=10)
        self.ax.add_patch(self._anim_patch)
        interval = int(self.session.cfg.get("visualization", {}).get("animation_interval_ms", 25))
        self._anim_timer = self.fig.canvas.new_timer(interval=interval)
        self._anim_timer.add_callback(self._anim_step)
        self._anim_timer.start()

    def _anim_step(self):
        if self._anim_patch is None or self.result is None:
            self._stop_animation()
            return
        P = self.result.poses
        self._anim_i += 1
        if self._anim_i >= len(P):
            self._stop_animation()
            return
        self._anim_patch.set_xy(self.session.robot.corners(*P[self._anim_i]))
        self.fig.canvas.draw_idle()

    def _stop_animation(self):
        if self._anim_timer is not None:
            self._anim_timer.stop()
            self._anim_timer = None

    # ------------------------------------------------------------ widgets
    def _on_slider(self, key: str, value):
        if self._suspend:
            return
        if key == "planner.n_theta":
            value = int(value)
        set_dotted(self.session.cfg, key, float(value) if not isinstance(value, int) else value)
        self.request_replan()

    def _on_method(self, label):
        if self._suspend:
            return
        self.session.cfg["planner"]["method"] = label
        self.plan()

    def _on_view(self, label):
        self.view = label
        self.redraw()

    def _on_mode(self, label):
        self.mode = label
        self.set_status(f"mouse mode: {label}")

    def _on_check(self, label):
        if self._suspend:
            return
        self.flags[label] = not self.flags[label]
        if label == "goal theta free":
            g = self.session.cfg["goal"]
            if self.flags[label]:
                g["theta_deg"] = None
            else:
                g["theta_deg"] = float(g.get("_last_theta_deg", 0.0))
            self.request_replan()
        elif label == "auto replan" and self.flags[label]:
            self.plan()
        else:
            self.redraw()

    # -------------------------------------------------------------- mouse
    def _toolbar_active(self) -> bool:
        tb = getattr(self.fig.canvas, "toolbar", None) or getattr(
            getattr(self.fig.canvas, "manager", None), "toolbar", None)
        return bool(getattr(tb, "mode", ""))

    def _on_press(self, ev):
        if ev.inaxes is not self.ax or ev.xdata is None or self._toolbar_active() or ev.button != 1:
            return
        self._press = (ev.xdata, ev.ydata)

    def _on_motion(self, ev):
        if self._press is None or ev.inaxes is not self.ax or ev.xdata is None:
            return
        x0, y0 = self._press
        if self._rubber is not None:
            self._rubber.remove()
            self._rubber = None
        if self.mode in ("add box", "erase box"):
            color = "#202020" if self.mode == "add box" else "#ffffff"
            self._rubber = Rectangle((min(x0, ev.xdata), min(y0, ev.ydata)), abs(ev.xdata - x0),
                                     abs(ev.ydata - y0), fc=color, ec="#ff9900", alpha=0.6, lw=1.5)
            self.ax.add_patch(self._rubber)
        else:
            (self._rubber,) = self.ax.plot([x0, ev.xdata], [y0, ev.ydata], "-", color="#ff9900", lw=2)
        self.fig.canvas.draw_idle()

    def _on_release(self, ev):
        if self._press is None:
            return
        x0, y0 = self._press
        self._press = None
        x1 = ev.xdata if (ev.inaxes is self.ax and ev.xdata is not None) else x0
        y1 = ev.ydata if (ev.inaxes is self.ax and ev.ydata is not None) else y0
        res = self.session.grid.resolution
        dragged = math.hypot(x1 - x0, y1 - y0) > 2 * res
        cfg = self.session.cfg
        if self.mode in ("start", "goal"):
            pose = cfg[self.mode]
            pose["x"], pose["y"] = round(x0, 3), round(y0, 3)
            if dragged:
                th = round(math.degrees(math.atan2(y1 - y0, x1 - x0)), 1)
                pose["theta_deg"] = th
                if self.mode == "goal":
                    pose["_last_theta_deg"] = th
                    self._set_flag("goal theta free", False)
            self.set_status(f"{self.mode} set to ({x0:.2f}, {y0:.2f}"
                            + (f", {pose['theta_deg']:.0f} deg)" if pose.get("theta_deg") is not None else ")"))
            self.request_replan()
        elif dragged:
            box = {"type": "rect", "x": round(min(x0, x1), 3), "y": round(min(y0, y1), 3),
                   "w": round(abs(x1 - x0), 3), "h": round(abs(y1 - y0), 3)}
            listname = "obstacles" if self.mode == "add box" else "free_areas"
            cfg["map"].setdefault(listname, [])
            if cfg["map"][listname] is None:
                cfg["map"][listname] = []
            cfg["map"][listname].append(box)
            self.edits.append((listname, box))
            self.set_status(f"{'added' if listname == 'obstacles' else 'erased'} box "
                            f"x={box['x']} y={box['y']} w={box['w']} h={box['h']}  (undo: u)")
            self.request_replan()
        else:
            self.redraw()

    def _on_scroll(self, ev):
        if ev.inaxes is not self.ax or self.mode not in ("start", "goal"):
            return
        pose = self.session.cfg[self.mode]
        th = pose.get("theta_deg")
        th = 0.0 if th is None else float(th)
        th = (th + (15.0 if ev.button == "up" else -15.0)) % 360.0
        pose["theta_deg"] = th
        if self.mode == "goal":
            pose["_last_theta_deg"] = th
            self._set_flag("goal theta free", False)
        self.set_status(f"{self.mode} orientation = {th:.0f} deg")
        self.request_replan()

    def _set_flag(self, label: str, value: bool):
        idx = list(self.flags).index(label)
        if self.flags[label] != value:
            self._suspend = True
            try:
                self.cb.set_active(idx)
            finally:
                self._suspend = False
            self.flags[label] = value

    def _on_key(self, ev):
        k = ev.key
        if k == "p":
            self.plan()
        elif k == "a":
            self.animate()
        elif k == "u":
            self.undo()
        elif k == "n":
            self.switch_scenario(+1)
        elif k == "b":
            self.switch_scenario(-1)
        elif k == "r":
            self.reload()
        elif k == "s":
            self.save_scenario()
        elif k == "e":
            self.export_stats()
        elif k == "m":
            i = (METHODS.index(self.session.cfg["planner"]["method"]) + 1) % len(METHODS)
            self.rb_method.set_active(i)
        elif k == "v":
            self.rb_view.set_active((VIEWS.index(self.view) + 1) % len(VIEWS))

    # ----------------------------------------------------- scenario files
    def undo(self):
        if not self.edits:
            self.set_status("nothing to undo", ok=False)
            return
        listname, box = self.edits.pop()
        lst = self.session.cfg["map"].get(listname) or []
        if box in lst:
            lst.remove(box)
        self.set_status("undone last map edit")
        self.request_replan()

    def switch_scenario(self, step: int):
        paths = list_scenarios()
        cur = self.session.path
        i = paths.index(cur) if cur in paths else -1
        self._open(paths[(i + step) % len(paths)])

    def reload(self):
        self._open(self.session.path, reason="reloaded from file")

    def _open(self, path, reason="opened"):
        method = self.session.cfg["planner"].get("method")
        try:
            self.session = self._load_session(path)
        except Exception as exc:
            traceback.print_exc()
            first = str(exc).strip().splitlines()[0] if str(exc).strip() else type(exc).__name__
            self.set_status(f"ERROR loading {Path(path).name}: {first} (fix the file, it is reloaded automatically)",
                            ok=False)
            return
        # keep the method the user selected unless the file sets one explicitly
        if method and "method" not in (self._file_planner_keys(path)):
            self.session.cfg["planner"]["method"] = method
        self._sync_widgets()
        self.plan()
        self.set_status(f"{Path(path).name} {reason}", ok=True)

    @staticmethod
    def _file_planner_keys(path) -> set:
        from .config import load_yaml
        try:
            return set((load_yaml(path).get("planner") or {}).keys())
        except Exception:
            return set()

    def _check_file(self):
        if not self.flags["watch file"] or self.session.path is None:
            return
        try:
            m = self.session.path.stat().st_mtime
        except OSError:
            return
        if m != self._file_mtime:
            self._file_mtime = m
            self._open(self.session.path, reason="changed on disk -> reloaded")

    def save_scenario(self):
        cur = self.session.path
        stem = cur.stem if cur is not None else self.session.name
        if not stem.endswith("_edited"):
            stem = f"{stem}_edited"
        path = SCENARIO_DIR / f"{stem}.yaml"
        self.session.cfg["name"] = stem
        for p in ("start", "goal"):
            self.session.cfg[p].pop("_last_theta_deg", None)
        self.session.save(path)
        self.session.path = path
        self._file_mtime = path.stat().st_mtime
        self.set_status(f"scenario saved to scenarios/{path.name}")

    def export_stats(self):
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        p = self.log.write_csv(RESULTS_DIR / f"session_stats_{stamp}.csv")
        self.set_status(f"{len(self.log)} runs exported to results/{p.name}")


def run_gui(scenario: str, overrides: dict | None = None):
    app = MicroNavApp(scenario, overrides)
    plt.show()
    return app
