"""Unit and integration tests:  pytest -q"""
import math

import numpy as np
import pytest

from micronav.config import deep_merge, list_scenarios, parse_overrides
from micronav.cspace import ConfigurationSpace
from micronav.grid import build_grid, grid_from_ascii
from micronav.planner import METHODS, PLANAR_MOVES, PotentialFieldPlanner
from micronav.potential import PotentialField, PotentialParams
from micronav.robot import RectRobot
from micronav.scenario import Session

PLANNER_CFG = {"n_theta": 8, "k_att": 1.0, "k_rep": 1.0, "rho0": 0.5, "goal_tolerance": 0.15,
               "max_steps": 5000, "max_expansions": 200000, "nf_clearance_weight": 2.0,
               "escape": {"max_escapes": 60, "walk_length": 25, "seed": 1}}


def empty_map(w=5.0, h=4.0, res=0.1, obstacles=None):
    return build_grid({"width": w, "height": h, "resolution": res, "border": True, "obstacles": obstacles or []})


# --------------------------------------------------------------------- config
def test_overrides_and_merge():
    o = parse_overrides(["robot.width=0.5", "goal.theta_deg=null", "planner.method=gradient"])
    assert o == {"robot": {"width": 0.5}, "goal": {"theta_deg": None}, "planner": {"method": "gradient"}}
    merged = deep_merge({"robot": {"width": 0.4, "length": 0.6}}, o)
    assert merged["robot"] == {"width": 0.5, "length": 0.6}


# ----------------------------------------------------------------------- grid
def test_grid_rect_and_border():
    g = empty_map(obstacles=[{"type": "rect", "x": 1.0, "y": 1.0, "w": 0.5, "h": 0.5}])
    assert g.occ.shape == (40, 50)
    assert g.occ[0].all() and g.occ[:, 0].all()            # border
    iy, ix = g.world_to_cell(1.25, 1.25)
    assert g.occ[iy, ix]
    iy, ix = g.world_to_cell(2.5, 2.5)
    assert not g.occ[iy, ix]


def test_ascii_first_line_is_top():
    g = grid_from_ascii("#..\n...\n...", 1.0)
    assert g.occ[2, 0] and not g.occ[0, 0]


# ---------------------------------------------------------------------- robot
def test_kernel_rotates():
    r = RectRobot(0.93, 0.27)   # edges not exactly on cell centres (no float ties)
    k0, k90 = r.kernel(0.0, 0.1), r.kernel(math.pi / 2, 0.1)
    assert k0.sum() == k90.sum()
    assert np.array_equal(k0, k90.T)                        # 90 deg rotation = transpose
    assert k0.any(axis=0).sum() > k0.any(axis=1).sum()      # long along x at theta = 0


def test_swept_kernel_contains_kernel():
    r = RectRobot(0.8, 0.4)
    k = r.kernel(0.3, 0.05)
    ks = r.swept_kernel(0.3, math.radians(10), 0.05)
    assert (ks | k).sum() == ks.sum() and ks.sum() >= k.sum()


# -------------------------------------------------------------------- c-space
def test_cspace_orientation_matters_in_door():
    # vertical wall at x = 2.0 .. 2.2 with a 0.5 m door between y = 1.75 and 2.25
    g = empty_map(obstacles=[{"type": "rect", "x": 2.0, "y": 0.0, "w": 0.2, "h": 1.75},
                             {"type": "rect", "x": 2.0, "y": 2.25, "w": 0.2, "h": 2.0}], res=0.05)
    cs = ConfigurationSpace(g, RectRobot(0.8, 0.3), n_theta=8)
    node0 = cs.pose_to_node(2.1, 2.0, 0.0)              # lengthwise through the door
    node90 = cs.pose_to_node(2.1, 2.0, math.pi / 2)     # crosswise -> collides
    assert cs.is_free(node0)
    assert not cs.is_free(node90)


def test_outside_map_is_obstacle():
    g = build_grid({"width": 3, "height": 3, "resolution": 0.1, "border": False})
    cs = ConfigurationSpace(g, RectRobot(0.6, 0.4), n_theta=4)
    assert not cs.is_free(cs.pose_to_node(0.1, 1.5, 0.0))
    assert cs.is_free(cs.pose_to_node(1.5, 1.5, 0.0))


def test_angle_period_pi():
    assert abs(ConfigurationSpace.angle_diff(math.radians(179), 0.0) - math.radians(-1)) < 1e-9


# ------------------------------------------------------------------ potential
def test_potential_minimum_at_goal_and_inf_in_obstacles():
    g = empty_map()
    cs = ConfigurationSpace(g, RectRobot(0.4, 0.3), n_theta=4)
    pf = PotentialField(cs, (2.5, 2.0, None), PotentialParams(rho0=0.5))
    k, iy, ix = np.unravel_index(np.nanargmin(np.where(np.isfinite(pf.U), pf.U, np.nan)), pf.U.shape)
    x, y, _ = cs.node_to_pose((k, iy, ix))
    assert math.hypot(x - 2.5, y - 2.0) < 0.1
    assert np.isinf(pf.U[cs.obstacle]).all()
    assert (pf.U_rep[cs.clearance > 0.5] == 0).all()


# -------------------------------------------------------------------- planner
def _check_path(cs, nodes):
    for n in nodes:
        assert cs.is_free(n), f"path node {n} in collision"
    for a, b in zip(nodes, nodes[1:]):
        dk = (b[0] - a[0]) % cs.n_theta
        dy, dx = b[1] - a[1], b[2] - a[2]
        planar = dk == 0 and (0, dy, dx) in PLANAR_MOVES
        rotation = dy == 0 and dx == 0 and dk in (1, cs.n_theta - 1)
        assert planar or rotation, f"illegal step {a} -> {b}"


@pytest.mark.parametrize("method", METHODS)
def test_all_methods_open_map(method):
    g = empty_map()
    cs = ConfigurationSpace(g, RectRobot(0.5, 0.3), n_theta=8)
    r = PotentialFieldPlanner(cs, PLANNER_CFG).plan((0.8, 0.8, 0.0), (4.0, 3.0, None), method)
    assert r.success, r.message
    _check_path(cs, r.nodes)
    assert r.stats.path_length_m >= r.stats.straight_line_m - 0.3


def test_u_trap_gradient_fails_navigation_function_succeeds():
    s = Session.from_scenario("02_u_trap")
    rg = s.plan("gradient")
    assert not rg.success and rg.stats.local_minima >= 1
    rn = s.plan("navigation_function")
    assert rn.success
    _check_path(s.cspace, rn.nodes)
    rb = s.plan("best_first")
    assert rb.success
    _check_path(s.cspace, rb.nodes)


def test_no_path_detected():
    s = Session.from_scenario("08_no_path")
    for m in ("best_first", "navigation_function"):
        r = s.plan(m)
        assert not r.success and "no path" in r.message


def test_start_in_collision():
    g = empty_map(obstacles=[{"type": "rect", "x": 1.0, "y": 1.0, "w": 1.0, "h": 1.0}])
    cs = ConfigurationSpace(g, RectRobot(0.5, 0.3), n_theta=4)
    r = PotentialFieldPlanner(cs, PLANNER_CFG).plan((1.5, 1.5, 0.0), (4.0, 3.0, None), "best_first")
    assert not r.success and "start" in r.message


def test_fixed_goal_orientation_reached():
    s = Session.from_scenario("07_parking_slot")
    r = s.plan("navigation_function")
    assert r.success
    final_th = r.poses[-1, 2]
    assert abs(ConfigurationSpace.angle_diff(final_th, math.radians(90))) <= math.radians(10) + 1e-9


def test_wider_robot_blocks_door():
    ok = Session.from_scenario("03_narrow_door").plan("navigation_function")
    blocked = Session.from_scenario("03_narrow_door", {"robot": {"width": 0.75}}).plan("navigation_function")
    assert ok.success and not blocked.success


# ------------------------------------------------------------------ scenarios
@pytest.mark.parametrize("path", list_scenarios(), ids=lambda p: p.stem)
def test_scenarios_load(path):
    s = Session.from_scenario(path)
    assert s.grid.occ.any()
    assert s.cspace.free.any()
