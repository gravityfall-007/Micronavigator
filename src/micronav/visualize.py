"""Drawing helpers shared by the GUI and the batch / benchmark plots."""
from __future__ import annotations

import math

import numpy as np
from matplotlib import colors
from matplotlib.axes import Axes
from matplotlib.patches import Polygon

from .cspace import ConfigurationSpace
from .grid import OccupancyGrid
from .planner import PlanResult
from .robot import RectRobot

VIEWS = ("potential", "occupancy", "c-space", "clearance")

OBSTACLE_CMAP = colors.ListedColormap([(0, 0, 0, 0), (0.12, 0.12, 0.14, 1.0)])
CSPACE_CMAP = colors.ListedColormap([(0, 0, 0, 0), (0.85, 0.25, 0.25, 0.35)])
EXPANDED_CMAP = colors.ListedColormap([(0, 0, 0, 0), (1.0, 0.55, 0.1, 0.25)])


def background_image(view: str, cs: ConfigurationSpace, result: PlanResult | None,
                     theta_bin: int, clip_percentile: float = 85.0):
    """Return (array, cmap, norm, label) for the background layer of the map."""
    if view == "potential" and result is not None and result.potential is not None:
        # min over all orientations: potential of the best orientation at each (x, y)
        U = result.potential.min(axis=0)
        finite = np.isfinite(U)
        if finite.any():
            # the repulsive term is huge close to obstacles; clip the colour scale so
            # that the slope of the attractive part stays visible
            hi = np.percentile(U[finite], clip_percentile)
            lo = U[finite].min()
            U[~finite] = np.nan
            label = "navigation function NF1 (cost to goal, min over theta)" if result.stats.method == "navigation_function" \
                else "potential U = U_att + U_rep (min over theta, clipped)"
            return U, "viridis", colors.PowerNorm(0.6, lo, max(hi, lo + 1e-9), clip=True), label
    if view == "clearance":
        C = cs.clearance[theta_bin].copy()
        C[cs.obstacle[theta_bin]] = np.nan
        return C, "magma", colors.Normalize(0, max(np.nanmax(C), 1e-6)), "clearance rho [m]"
    if view == "c-space":
        return cs.obstacle[theta_bin].astype(float), CSPACE_CMAP, colors.Normalize(0, 1), \
            f"C-obstacles for theta = {math.degrees(cs.bin_to_theta(theta_bin)):.0f} deg"
    return None, None, None, "occupancy grid"


def robot_patch(robot: RectRobot, x: float, y: float, theta: float, **kw) -> Polygon:
    return Polygon(robot.corners(x, y, theta), closed=True, **kw)


def heading_marker(robot: RectRobot, x: float, y: float, theta: float) -> tuple[list, list]:
    """Small line from the centre to the front edge: shows the heading."""
    fx = x + math.cos(theta) * robot.length / 2.0
    fy = y + math.sin(theta) * robot.length / 2.0
    return [x, fx], [y, fy]


def draw_scene(ax: Axes, grid: OccupancyGrid, cs: ConfigurationSpace, robot: RectRobot,
               start, goal, result: PlanResult | None, view: str = "potential",
               footprint_every: int = 6, show_expanded: bool = True, show_footprints: bool = True,
               clip_percentile: float = 85.0, title: str | None = None, colorbar_ax=None):
    """Draw the complete scene into `ax`. Returns the background image (for a colour bar)."""
    ax.clear()
    ext = grid.extent
    theta_bin = cs.theta_to_bin(start[2])
    bg, cmap, norm, label = background_image(view, cs, result, theta_bin, clip_percentile)
    im = None
    if bg is not None:
        im = ax.imshow(bg, origin="lower", extent=ext, cmap=cmap, norm=norm, interpolation="nearest")
    if show_expanded and result is not None and result.expanded is not None:
        ax.imshow(result.expanded.astype(float), origin="lower", extent=ext, cmap=EXPANDED_CMAP,
                  norm=colors.Normalize(0, 1), interpolation="nearest")
    ax.imshow(grid.occ.astype(float), origin="lower", extent=ext, cmap=OBSTACLE_CMAP,
              norm=colors.Normalize(0, 1), interpolation="nearest")

    # path and footprints
    if result is not None and len(result.poses):
        P = result.poses
        color = "#1f77b4" if result.success else "#d62728"
        if show_footprints:
            idx = list(range(0, len(P), max(1, footprint_every)))
            for i in idx:
                ax.add_patch(robot_patch(robot, *P[i], fill=False, ec=color, lw=0.6, alpha=0.45))
        ax.plot(P[:, 0], P[:, 1], "-", color="white", lw=3.2, alpha=0.8)
        ax.plot(P[:, 0], P[:, 1], "-", color=color, lw=1.8)
        if not result.success:
            ax.add_patch(robot_patch(robot, *P[-1], fill=True, fc="#d62728", ec="k", lw=1, alpha=0.6))
    if result is not None:
        for (mx, my) in result.local_minima[:200]:
            ax.plot(mx, my, "x", color="#ff3030", ms=7, mew=2)

    # start and goal
    ax.add_patch(robot_patch(robot, *start, fill=True, fc="#2ca02c", ec="k", lw=1.2, alpha=0.85))
    hx, hy = heading_marker(robot, *start)
    ax.plot(hx, hy, "k-", lw=1.5)
    gth = goal[2]
    if gth is None:
        ax.add_patch(robot_patch(robot, goal[0], goal[1], 0.0, fill=False, ec="#d62728", lw=1.2, ls="--"))
        ax.plot(goal[0], goal[1], "*", color="#d62728", ms=14, mec="k")
    else:
        ax.add_patch(robot_patch(robot, goal[0], goal[1], gth, fill=True, fc="#d62728", ec="k", lw=1.2,
                                 alpha=0.75))
        gx, gy = heading_marker(robot, goal[0], goal[1], gth)
        ax.plot(gx, gy, "k-", lw=1.5)

    ax.set_xlim(ext[0], ext[1])
    ax.set_ylim(ext[2], ext[3])
    ax.set_aspect("equal")
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    if title:
        ax.set_title(title, fontsize=10)
    if colorbar_ax is not None:
        colorbar_ax.clear()
        if im is not None:
            cb = ax.figure.colorbar(im, cax=colorbar_ax)
            cb.set_label(label, fontsize=8)
            cb.ax.tick_params(labelsize=7)
        else:
            colorbar_ax.axis("off")
    return im, label


def plot_result_figure(session, result: PlanResult, view: str = "potential", path=None, show=False):
    """Standalone figure (map + statistics) for batch mode."""
    import matplotlib.pyplot as plt

    fig = plt.figure(figsize=(12, 6.5))
    ax = fig.add_axes([0.06, 0.08, 0.58, 0.84])
    cax = fig.add_axes([0.655, 0.08, 0.012, 0.84])
    tax = fig.add_axes([0.71, 0.08, 0.28, 0.84])
    tax.axis("off")
    viz = session.cfg.get("visualization", {})
    draw_scene(ax, session.grid, session.cspace, session.robot, session.start, session.goal, result,
               view=view, footprint_every=int(viz.get("footprint_every", 6)),
               clip_percentile=float(viz.get("potential_clip_percentile", 85)),
               title=f"{session.name} - {result.stats.method}", colorbar_ax=cax)
    tax.text(0, 1, "\n".join(result.stats.summary_lines()), va="top", family="monospace", fontsize=9)
    if path:
        fig.savefig(path, dpi=130)
    if show:
        plt.show()
    else:
        plt.close(fig)
    return fig
