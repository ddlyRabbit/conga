#!/usr/bin/env python3
"""Write the manufacturing files into ROOT/exports from the saved designs.

    python3 export_all.py [ROOT [SCRIPTS]]

  exports/dxf/    one DXF per laser-cut part: outline on layer OUTLINE, holes on layer CUT, mm.
                  Drawn without the countersinks, so every hole is at its drilled size.
  exports/stl/    one STL per printed part (a part with several bodies gives one file with all of them)
  exports/step/   STEP of each turned or machined part, and of the robot and the pair
"""
import json, os, subprocess, sys, tempfile
HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(sys.argv[1]) if len(sys.argv) > 1 else os.path.dirname(HERE)
SCRIPTS = os.path.abspath(sys.argv[2]) if len(sys.argv) > 2 else os.path.join(HERE, "scripts")
info = json.load(open(os.path.join(SCRIPTS, "_info.json")))
EX = os.path.join(ROOT, "exports")
for d in ("dxf", "stl", "step"):
    os.makedirs(os.path.join(EX, d), exist_ok=True)
n = dict(dxf=0, stl=0, step=0)
for key, p in info["parts"].items():
    sc = os.path.join(ROOT, "parts", p["folder"], key + ".sc")
    if p["folder"] == "laser_al":
        cm = [c for c in json.load(open(os.path.join(SCRIPTS, f"part_{key}.json")))["commands"]
              if c["command"] not in ("solid.cone", "file.save", "material.create", "material.assign", "document.metadata.set")]
        out = os.path.join(EX, "dxf", key + ".dxf")
        cm += [{"command": "sketch.create", "params": {"plane": {"face": list(info["dxf"][key])}, "project_edges": True, "name": "DXF outline"}},
               {"command": "sketch.finish", "params": {}},
               {"command": "sketch.export_dxf", "params": {"sketch": "DXF outline", "path": out, "layers": "roles", "join": True}}]
        with tempfile.TemporaryDirectory() as d:
            f = os.path.join(d, "x.json")
            json.dump({"commands": cm}, open(f, "w"))
            r = subprocess.run(["solidcraft-cli", "run", f, "--quiet"], capture_output=True, text=True)
        if r.returncode: sys.exit(f"DXF failed for {key}: {r.stderr.strip()[:400]}")
        n["dxf"] += 1
    elif p["folder"] in ("printed", "machined"):
        ext = "stl" if p["folder"] == "printed" else "step"
        r = subprocess.run(["solidcraft-cli", "run", "--in", sc, "--out", os.path.join(EX, ext, f"{key}.{ext}"), "--quiet"], capture_output=True, text=True)
        if r.returncode: sys.exit(f"export failed for {key}: {r.stderr.strip()[:400]}")
        n[ext] += 1
for a in ("conga_robot", "conga_pair"):
    r = subprocess.run(["solidcraft-cli", "run", "--in", os.path.join(ROOT, "assemblies", a + ".sc"), "--out", os.path.join(EX, "step", a + ".step"), "--quiet"], capture_output=True, text=True)
    if r.returncode: sys.exit(f"export failed for {a}: {r.stderr.strip()[:400]}")
    n["step"] += 1
print("exported", n)
