"""Run: uv run --with pytest,numpy,trimesh,scipy,networkx,rtree python -m pytest"""
import json
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "analysis"))
import sim_core as core  # noqa: E402


def block(kg=1.0, cm3=1000.0, cb=(0, 0, 0)):
    V = core.Vehicle("block")
    V.add("weight", kg, 0, (0, 0, -10))
    V.add("float", 0, cm3, cb)
    V.V_outer = 1e-3
    grid = np.array([(x, y, 0.0) for x in range(-50, 60, 20) for y in range(-50, 60, 20)])
    for axis in range(3):
        V.drag.append((axis, grid[:, [(axis + 1) % 3, (axis + 2) % 3, axis]] if axis else grid[:, [2, 0, 1]], 400.0, 1.0))
    V.thrusters = [((0, 0, -10), (1, 0, 0), "left"), ((0, 0, -10), (1, 0, 0), "right"),
                   ((0, 0, -10), (0, 0, 1), "front"), ((0, 0, -10), (0, 0, 1), "rear")]
    core.setup(V)
    return V


def test_neutral_stays_light_rises_heavy_sinks():
    still, up, down = (core.simulate(block(kg), lambda t: {}, 3)[-1] for kg in (1.0, 0.95, 1.05))
    assert abs(still[3]) < 1e-6
    assert up[3] > 0.05 and down[3] < -0.05


def test_top_speed_is_where_drag_equals_thrust():
    V = block()
    v = core.simulate(V, lambda t: {"surge": 1}, 30)[-1][4]
    area = sum(len(P) * a for ax, P, a, cd in V.drag if ax == 0)
    assert v == pytest.approx((2 * 2 * core.ASSUME["thrust_fwd_N"] / (core.RHO * area)) ** 0.5, rel=0.02)


def test_float_above_the_weight_rights_itself():
    side = core.simulate(block(cb=(0, 0, 20)), lambda t: {}, 15, q0=(0.7071, 0.7071, 0, 0))[-1]
    assert abs(side[10]) < 5


def test_fast_drag_is_the_plain_formula():
    rng = np.random.default_rng(1)
    V = block()
    V.drag = [(int(ax), rng.normal(size=(40, 3)), 1e-4, 1.1) for ax in (0, 1, 2, 1)]
    v, w = rng.normal(size=3), rng.normal(size=3)
    F, M = np.zeros(3), np.zeros(3)
    for axis, P, a, cd in V.drag:
        u = v[axis] + np.cross(w, P)[:, axis]
        f = np.zeros((len(P), 3))
        f[:, axis] = -0.5 * core.RHO * cd * a * u * np.abs(u)
        F += f.sum(0)
        M += np.cross(P, f).sum(0)
    F2, M2 = np.zeros(3), np.zeros(3)
    for axis, (i, j), pi, pj, k in core._drag_tables(V):
        u = v[axis] + w[i] * pj - w[j] * pi
        f = k * u * np.abs(u)
        F2[axis] += f.sum()
        M2[i] += pj @ f
        M2[j] -= pi @ f
    assert np.allclose(F, F2) and np.allclose(M, M2)


def run(*args):
    return subprocess.run([sys.executable, ROOT / "analysis" / "sim.py", *args], capture_output=True, text=True)


def test_float_only_matches_the_saved_results():
    out = run("--float", "--noodle-len", "200", "--json").stdout.splitlines()
    saved = (ROOT / "analysis/results/petg_flooded_200_asdrawn.txt").read_text().splitlines()
    assert out[:4] == saved[:4]
    assert json.loads(out[-1])["noodle_mm"] == pytest.approx(305, abs=1)


def test_a_heavier_motor_needs_a_longer_noodle():
    out = run("--float", "--set", "pump_motor_kg=0.32", "--json").stdout.splitlines()
    assert "with pump_motor_kg = 0.32" in out
    assert json.loads(out[-1])["net_g"] == pytest.approx(52 - 80, abs=2)


@pytest.mark.parametrize("args", [["--nodle-len=300"], ["--noodle-hole=60"], ["--set", "pump_motor=1"]])
def test_mistakes_are_refused(args):
    done = run(*args)
    assert done.returncode == 2 and "error" in done.stderr


def test_the_whole_simulation_gives_the_saved_result():
    done = run()
    assert done.stdout == (ROOT / "analysis/results/petg_flooded_320_trim.txt").read_text(), done.stderr
