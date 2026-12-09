#!/usr/bin/env python3
"""Rebuild every part file and assembly headlessly with solidcraft-cli, in dependency order.

    python3 build_all.py [ROOT [SCRIPTS]]        (as gen_conga.py takes them)

Steps: generate the scripts; build the parts; chassis and legs; the robot; read the occurrence ids the pair's
coupler joint needs (scripts/_pair_ids.json) and generate again; build the pair.
"""
import json, os, subprocess, sys, tempfile
HERE = os.path.dirname(os.path.abspath(__file__))
args = sys.argv[1:]
ROOT = os.path.abspath(args[0]) if args else os.path.dirname(HERE)
SCRIPTS = os.path.abspath(args[1]) if len(args) > 1 else os.path.join(HERE, "scripts")


def gen():
    subprocess.run([sys.executable, os.path.join(HERE, "gen_conga.py"), ROOT, SCRIPTS], check=True, stdout=subprocess.DEVNULL)


def run(script):
    out = script + ".out"
    r = subprocess.run(["solidcraft-cli", "run", script, "--results", "--json-out", out, "--quiet"], capture_output=True, text=True)
    res = json.load(open(out)) if os.path.exists(out) else None
    if os.path.exists(out): os.remove(out)
    if r.returncode or isinstance(res, dict):
        sys.exit(f"FAILED {os.path.basename(script)}: {r.stderr.strip()[:500]} {json.dumps((res or {}).get('error') if isinstance(res, dict) else None)[:500]}")
    bad = [(x.get("name"), x.get("conflicts") or x.get("warnings")) for x in res if isinstance(x, dict) and (x.get("conflicts") or x.get("warnings"))]
    return bad


gen()
parts = sorted(f for f in os.listdir(SCRIPTS) if f.startswith("part_"))
for f in parts:
    run(os.path.join(SCRIPTS, f))
print(len(parts), "part files built")
for a in ("chassis", "leg_left", "leg_right", "conga_robot"):
    bad = run(os.path.join(SCRIPTS, f"asm_{a}.json"))
    print("built", a, "| conflicts or warnings:", bad or "none")
# the pair: find the ids of the two robots and of the chassis inside a robot
robot = os.path.join(ROOT, "assemblies", "conga_robot.sc")
with tempfile.TemporaryDirectory() as d:
    sc, out = os.path.join(d, "ids.json"), os.path.join(d, "out.json")
    json.dump({"commands": [
        {"command": "file.new", "params": {"name": "ids"}},
        {"command": "component.insert_design", "params": {"path": robot, "name": "conga_robot", "structure": True, "flexible": True}},
        {"command": "component.insert_design", "params": {"path": robot, "reuse": True, "translate": [140, 0, 0], "flexible": True}},
        {"command": "joint.list", "params": {"moving_only": True}}]}, open(sc, "w"))
    subprocess.run(["solidcraft-cli", "run", sc, "--results", "--json-out", out, "--quiet"], capture_output=True, text=True)
    res = json.load(open(out))
rh = [j for j in res[3]["joints"] if j["name"].endswith("Ride height")]
ids = dict(robot_1=res[1]["occurrence"], robot_2=res[2]["occurrence"], chassis=rh[0]["b_inside"][0])
json.dump(ids, open(os.path.join(SCRIPTS, "_pair_ids.json"), "w"))
gen()
bad = run(os.path.join(SCRIPTS, "asm_conga_pair.json"))
print("built conga_pair with ids", ids, "| conflicts or warnings:", bad or "none")
