#!/usr/bin/env python3
"""Sweep one leg through its hip and knee range beside the chassis and list every collision.

    python3 check_leg_sweep.py ROOT [left|right] [grid [SCRIPTS]]

Builds a throw-away assembly (chassis fixed, one leg on it), keys both servos along a path that visits a grid of
hip angle x knee-stop angle inside the end stops, and runs motion.interference on it. Nothing under ROOT is changed.
"""
import json, os, subprocess, sys, tempfile
HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(sys.argv[1])
side = (sys.argv[2] if len(sys.argv) > 2 else "left")
n = int(sys.argv[3]) if len(sys.argv) > 3 else 7
S = side[0].upper()
SCRIPTS = os.path.abspath(sys.argv[4]) if len(sys.argv) > 4 else os.path.join(HERE, "scripts")
kin = json.load(open(os.path.join(SCRIPTS, "_info.json")))["kin"]
(h0, h1), (k0, k1) = kin["HIP_LIM"], kin["KNEE_LIM"]
eps = 0.3
hips = [h0 + eps + (h1 - h0 - 2 * eps) * i / (n - 1) for i in range(n)]
rels = [k0 + eps + (k1 - k0 - 2 * eps) * i / (n - 1) for i in range(n)]
path = []                                   # boustrophedon over the grid: hip angle, crank-from-thigh angle
for i, h in enumerate(hips):
    for r in (rels if i % 2 == 0 else rels[::-1]):
        path.append((h, r))
hip_keys = [[i, round(h, 4)] for i, (h, r) in enumerate(path)]
knee_keys = [[i, round(h + r, 4)] for i, (h, r) in enumerate(path)]      # servo angle = thigh angle + crank-from-thigh
A = lambda k: os.path.join(ROOT, "assemblies", k + ".sc")
info = json.load(open(os.path.join(SCRIPTS, "_info.json")))
legocc = info["occurrences"]["leg_" + side]
study = {"command": "motion.study", "params": {"name": "Sweep", "steps": len(path) - 1, "keys": [
    {"joint": f"Hip servo {S}", "points": hip_keys}, {"joint": f"Knee servo {S}", "points": knee_keys}]}}
base = [
    {"command": "file.new", "params": {"name": "leg_sweep"}},
    {"command": "component.insert_design", "params": {"path": A("chassis"), "name": "chassis", "structure": True}},
    {"command": "component.insert_design", "params": {"path": A("leg_" + side), "name": "leg", "structure": True, "flexible": True}},
    {"command": "joint.as_built", "params": {"type": "rigid", "a": "chassis:1", "b": "leg:1", "quiet": True}},
    study,
    # the leg's own parts against each other, then the leg against the chassis: the chassis is not checked against itself
    {"command": "motion.interference", "params": {"study": "Sweep", "samples": len(path) * 2, "budget_s": 900, "occurrences": legocc}},
    {"command": "motion.interference", "params": {"study": "Sweep", "samples": len(path) * 2, "budget_s": 900, "occurrences": legocc, "against": ["chassis:1"]}},
]
with tempfile.TemporaryDirectory() as d:
    sc, out = os.path.join(d, "sweep.json"), os.path.join(d, "out.json")
    json.dump({"commands": base}, open(sc, "w"))
    r = subprocess.run(["solidcraft-cli", "run", sc, "--results", "--json-out", out, "--quiet"], capture_output=True, text=True)
    res = json.load(open(out))
if isinstance(res, dict):
    sys.exit("failed: " + json.dumps(res.get("error"))[:800])
print(f"{side} leg, {len(path)} poses (hip {h0:.1f}..{h1:.1f}, knee stop {k0:.1f}..{k1:.1f})")
cols = []
for label, x in (("leg parts against each other", res[-2]), ("leg against chassis", res[-1])):
    print(f"  {label}: clear {x.get('clear')}, truncated {x.get('truncated')}" + (f", checked to step {x.get('checked_to')}" if x.get("truncated") else ""))
    cols += x.get("collisions", [])
x = {"collisions": cols}
FIT = 0.2      # mm: pins and bushings seated in their holes show up as shallower "collisions" than this at every step
real = [c for c in x.get("collisions", []) if (c.get("depth_mm") or 0) >= FIT]
print(f"  {len(x.get('collisions', [])) - len(real)} seated fits ignored (under {FIT} mm); {len(real)} real collisions")
for c in sorted(real, key=lambda c: -(c.get("depth_mm") or 0)):
    st = c.get("steps", [])
    where = [f"hip {path[min(int(round(a)), len(path) - 1)][0]:.0f} knee-stop {path[min(int(round(a)), len(path) - 1)][1]:.0f}" for a, b in st[:2]]
    print(f"  {c['a']:28s} x {c['b']:28s} depth {(c.get("depth_mm") or 0):6.2f} mm  vol {(c.get("volume_mm3") or 0):9.2f}  steps {st[:3]}  first at {where[:1]}")
