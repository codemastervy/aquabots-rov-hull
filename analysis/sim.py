# /// script
# dependencies = ["numpy", "trimesh", "scipy", "networkx", "rtree"]
# ///
"""6-DOF simulation of the Aqua Bots ROV (Onshape frame + pool noodle), from the part meshes in design/parts.

Axes: x forward (the end without the tether ring, STL -Y), y left (STL +X), z up.

Run:  uv run analysis/sim.py                      (PETG, parts flooded, 320 mm noodle, trims from the software)
      uv run analysis/sim.py --pla --sealed --noodle-len=200 --noodle-hole=20 --no-trim
      uv run analysis/sim.py --float --set pump_motor_kg=0.32      (only: does it float, and what noodle does it need?)
      uv run analysis/sim.py --help
"""
import argparse
import json
import math
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np
import trimesh

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import sim_core as sim  # noqa: E402
from sim_core import ASSUME, RHO, Vehicle, simulate  # noqa: E402

PARTS = HERE.parent / "design" / "parts"


def number(low, high):
    def check(text):
        value = float(text)
        if not low <= value <= high:
            raise argparse.ArgumentTypeError(f"must be from {low:g} to {high:g}")
        return value
    return check


def assumption(text):
    name, _, value = text.partition("=")
    if name not in ASSUME:
        raise argparse.ArgumentTypeError(f"no assumption called {name}. There are: {', '.join(ASSUME)}")
    return name, float(value)


def options(argv=None):
    p = argparse.ArgumentParser(description="Simulates the Aqua Bots ROV: does it float, sit level, and drive straight?")
    p.add_argument("--pla", action="store_true", help="PLA instead of PETG")
    p.add_argument("--sealed", action="store_true", help="air stays in the 15 %% gyroid infill (default: flooded through drain holes)")
    p.add_argument("--noodle-len", type=number(0, 1000), default=320.0, metavar="MM", help="pool noodle length (default 320)")
    p.add_argument("--noodle-hole", type=number(0, 55), default=0.0, metavar="MM", help="hole down the middle of the noodle (default 0: solid)")
    p.add_argument("--no-trim", action="store_true", help="motors exactly as wired (v13 original settings)")
    p.add_argument("--set", type=assumption, action="append", default=[], metavar="NAME=VALUE",
                   help="use your own measurement, such as pump_motor_kg=0.32 (names: ASSUME in sim_core.py)")
    p.add_argument("--float", action="store_true", help="only the weight, the float and the noodle length; takes seconds")
    p.add_argument("--json", action="store_true", help="also print the numbers as JSON")
    return p.parse_args(argv)


ARG = options(sys.argv[1:] if __name__ == "__main__" else [])
ASSUME.update(ARG.set)
PLA, SEALED, TRIM = ARG.pla, ARG.sealed, not ARG.no_trim
NOODLE_L, NOODLE_HOLE = ARG.noodle_len, ARG.noodle_hole
DENSITY = 1.24 if PLA else 1.27
# Bambu Studio, 15 % gyroid, 3 walls, 4 top/bottom layers (print/process.json), model only
WEIGHT_G = {"frame": 216.36, "pod": 100.86, "skid": 169.08} if PLA else {"frame": 213.06, "pod": 99.33, "skid": 166.51}
SKID_PLASTIC_CM3 = 380.0      # the skid as modelled (100 % infill weighed 483 g PETG in the slicer)
NOODLE_DENSITY = 0.030        # pool noodle foam, g/cm3
# SETUP > EXTRAS > FRAME > NEW FRAME in the ROV software (rov.py DEFAULT_DESIGNS "new")
DESIGN = {"pitch_mix": 0.25, "heave_front": 0.75, "heave_rear": 1.0, "surge_pitch": 0.3}
if not TRIM:
    DESIGN = {"pitch_mix": 1.0, "heave_front": 1.0, "heave_rear": 1.0, "surge_pitch": 0.0}


def mix(cmd):
    """rov.py mixing with the design trim."""
    s, yw, hv, pt = (cmd.get(k, 0.0) for k in ("surge", "yaw", "heave", "pitch"))
    p = pt * DESIGN["pitch_mix"] + s * DESIGN["surge_pitch"]
    out = {"left": s - yw, "right": s + yw, "front": hv * DESIGN["heave_front"] + p, "rear": hv * DESIGN["heave_rear"] - p}
    k = max(1.0, *(abs(v) for v in out.values()))
    return {r: v / k for r, v in out.items()}


sim.mix = mix


def tf(v):
    v = np.asarray(v, float)
    out = np.empty_like(v)
    out[..., 0], out[..., 1], out[..., 2] = -v[..., 1], v[..., 0], v[..., 2]
    return out


def load(name):
    return trimesh.load(PARTS / f"{name}.stl", force="mesh")


def vol_c(p):
    """Outer volume (cm3) and centre; the Onshape export leaves some skid pieces open, so close them or use the hull."""
    if not p.is_watertight:
        q = p.copy(); q.fill_holes()
        if q.is_watertight:
            p = q
    if p.is_watertight:
        return abs(p.volume) / 1000, tf(p.center_mass)
    h = p.convex_hull
    return h.volume / 1000, tf(h.center_mass)


def printed(kind, outer_cm3, share=1.0):
    """(kg, displaced cm3) of a 15 % gyroid print: sealed = it displaces its outer volume; flooded = only its plastic."""
    g = WEIGHT_G[kind] * share
    return g / 1000, (outer_cm3 if SEALED else g / DENSITY)


def vox_drag(V, mesh, cds, depth_c, pitch=3.0):
    pts = tf(mesh.voxelized(pitch).points)
    for axis in range(3):
        o = [k for k in range(3) if k != axis]
        uniq = np.unique(np.round(pts[:, o] / pitch).astype(int), axis=0) * pitch
        P = np.zeros((len(uniq), 3)); P[:, o[0]] = uniq[:, 0]; P[:, o[1]] = uniq[:, 1]; P[:, axis] = depth_c[axis]
        V.drag.append((axis, P, pitch * pitch, cds[axis]))


def build():
    V = Vehicle("aqua bot (Onshape frame)")
    frame = load("frame")
    fv, fc = vol_c(frame)
    V.add("frame", *printed("frame", fv), fc)
    pods = {r: load("pod_" + r) for r in ("left", "right", "front", "rear")}
    for role, p in pods.items():
        v, c = vol_c(p)
        V.add(role + "/holster", *printed("pod", v), c)
        V.add(role + "/motor", ASSUME["pump_motor_kg"], 184.1, c)        # SEAFLO 1100 motor, strainer cut off
        V.add(role + "/prop", ASSUME["prop_kg"], ASSUME["prop_cm3"], c)
        V.entrained.append((0.15, c))
    noodle = load("noodle")
    nv, nc = vol_c(noodle)
    nv = nv * NOODLE_L / 200 * (1 - (NOODLE_HOLE / 56) ** 2)            # modelled 56 x 200 mm, solid
    V.add("pool noodle", nv * NOODLE_DENSITY / 1000, nv, nc)
    skid = [p for p in load("skid").split(only_watertight=False) if p.extents.max() > 15]   # drop export slivers
    vs = [vol_c(p) for p in skid]
    k = SKID_PLASTIC_CM3 / sum(v for v, _ in vs)
    for (v, c) in vs:
        V.add("skid", *printed("skid", v * k, v * k / SKID_PLASTIC_CM3), c)
    front_x = tf(frame.bounds)[:, 0].max()
    V.add("camera", ASSUME["camera_kg"], ASSUME["camera_cm3"], (front_x - 20, 0, 0))
    V.add("zip ties / screws", ASSUME["fasteners_kg"], ASSUME["fasteners_cm3"], (0, 0, 0))
    V.add("wiring + splices", ASSUME["wiring_kg"], ASSUME["wiring_cm3"], (0, 0, -20))
    allp = tf(np.concatenate([frame.vertices, noodle.vertices, load("skid").vertices] + [p.vertices for p in pods.values()]))
    V.V_outer = np.prod(allp.max(0) - allp.min(0)) * 1e-9 * 0.45
    vox_drag(V, frame, (1.2, 1.2, 1.2), (0, 0, 0))
    for role, p in pods.items():
        vox_drag(V, p, (0.8, 1.0, 1.0) if role in ("left", "right") else (1.0, 1.0, 0.8), tf(p.bounds.mean(0)))
    vox_drag(V, noodle, (1.0, 0.9, 0.9), nc)
    for p in skid:
        vox_drag(V, p, (1.0, 1.0, 1.0), tf(p.bounds.mean(0)))
    c = {r: tf(p.bounds.mean(0)) for r, p in pods.items()}
    V.thrusters = [(c["left"], (1, 0, 0), "left"), (c["right"], (1, 0, 0), "right"),
                   (c["front"], (0, 0, 1), "front"), (c["rear"], (0, 0, 1), "rear")]
    sim.setup(V)
    return V


def turned(deg, axis):
    a = math.radians(deg) / 2
    q = [math.cos(a), 0, 0, 0]
    q[axis] = math.sin(a)
    return tuple(q)


# name: (commands, seconds, starting attitude)
RUNS = {
    "rest": ({}, 30, turned(0, 1)),
    "forward": ({"surge": 1}, 25, turned(0, 1)),
    "reverse": ({"surge": -1}, 25, turned(0, 1)),
    "up": ({"heave": 1}, 25, turned(0, 1)),
    "down": ({"heave": -1}, 25, turned(0, 1)),
    "spin": ({"yaw": 1}, 25, turned(0, 1)),
    "turn": ({"surge": 1, "yaw": 0.5}, 25, turned(0, 1)),
    "tilt 40%": ({"pitch": 0.4}, 15, turned(0, 1)),
    "tilt 100%": ({"pitch": 1.0}, 15, turned(0, 1)),
    "on its side": ({}, 20, turned(90, 1)),
    "upside down": ({}, 20, turned(178, 1)),
    "nose down 90 deg": ({}, 20, turned(90, 2)),
}


def one_run(V, design, name):
    DESIGN.update(design)      # a new process starts with the defaults
    sim.mix = mix
    cmd, seconds, q0 = RUNS[name]
    return simulate(V, lambda t: cmd, seconds, q0=q0)


def main():
    V = build()
    net = (V.V * RHO - V.m) * 1000
    print(f"=== {'PLA' if PLA else 'PETG'}, 15 % gyroid parts {'SEALED (air trapped)' if SEALED else 'FLOODED (drain holes)'}, "
          f"noodle 56 x {NOODLE_L:.0f} mm{f' with {NOODLE_HOLE:.0f} mm hole' if NOODLE_HOLE else ''}, "
          f"{'trim: new frame' if TRIM else 'no trim (v13 settings)'} ===")
    for name, value in ARG.set:
        print(f"with {name} = {value:g}")
    print(f"mass in air {V.m*1000:.0f} g; net {net:+.0f} g ({'floats up' if net > 0 else 'SINKS'})")
    print(f"centre of buoyancy {V.cb[2]-V.cg[2]:.1f} mm above the centre of gravity, {V.cb[0]-V.cg[0]:+.1f} mm ahead")
    per_mm = math.pi / 4 * (56 ** 2 - NOODLE_HOLE ** 2) / 1000 * (1 - NOODLE_DENSITY)
    print(f"noodle: each 1 mm = {per_mm:.2f} g of lift; for +15 g change the length by {(15 - net) / per_mm:+.0f} mm")
    basics = {"net_g": float(net), "mass_g": V.m * 1000, "BG_mm": float(V.cb[2] - V.cg[2])}
    if ARG.float:
        return {**basics, "noodle_mm": NOODLE_L + (15 - net) / per_mm}
    with ProcessPoolExecutor() as pool:
        logs = dict(zip(RUNS, pool.map(one_run, [V] * len(RUNS), [DESIGN] * len(RUNS), RUNS)))
    last = {name: log[-1] for name, log in logs.items()}
    r = last["rest"]
    print(f"at rest: roll {r[10]:+.1f} deg, pitch {r[11]:+.1f} deg, drifting {r[6]*100:+.1f} cm/s (+ = up)")
    f, b, u, d, t = (last[k] for k in ("forward", "reverse", "up", "down", "turn"))
    res = {"fwd": f[4], "fwd_pitch": f[11], "rev": -b[4], "rev_pitch": b[11], "up": u[6], "up_pitch": u[11],
           "down": -d[6], "down_pitch": d[11], "spin": abs(last["spin"][9]), "turn_radius": abs(t[4] / math.radians(t[9]))}
    print("forward {fwd:.2f} m/s (tilt {fwd_pitch:+.1f} deg) | reverse {rev:.2f} m/s ({rev_pitch:+.1f}) | up {up:.2f} m/s "
          "({up_pitch:+.1f}) | down {down:.2f} m/s ({down_pitch:+.1f}) | spin {spin:.0f} deg/s | turn radius {turn_radius:.2f} m"
          .format(**res))
    for p in ("40%", "100%"):
        lg = logs["tilt " + p]
        late = [row[11] for row in lg if row[0] > 10]
        flips = max(abs(row[10]) for row in lg) > 120 or max(abs(x) for x in late) > 85
        print(f"tilt stick {p}: " + ("FLIPS OVER" if flips else f"holds {abs(np.mean(late)):.0f} deg"))
    for name in ("on its side", "upside down", "nose down 90 deg"):
        tu = next((row[0] for row in logs[name] if abs(row[10]) < 10 and abs(row[11]) < 10), None)
        print(f"released {name}: " + (f"upright after {tu:.1f} s" if tu is not None else "DOES NOT RIGHT ITSELF (20 s)"))
    return {**basics, **{k: float(v) for k, v in res.items()}}


if __name__ == "__main__":
    out = main()
    if ARG.json:
        print(json.dumps(out))
