#!/usr/bin/env python3
"""List the overlaps between bodies of an assembly as it stands (inspect.interference).
    python3 check_static.py ASSEMBLY.sc [min_mm3]
Screws are drawn at their thread's root diameter, and bought parts have their mounting holes, so an overlap listed
here is a real one: two parts in the same place."""
import json, os, subprocess, sys, tempfile
sc, lim = sys.argv[1], float(sys.argv[2]) if len(sys.argv) > 2 else 0.05
with tempfile.TemporaryDirectory() as d:
    f, out = os.path.join(d, "q.json"), os.path.join(d, "o.json")
    json.dump({"commands": [{"command": "inspect.interference", "params": {}}]}, open(f, "w"))
    subprocess.run(["solidcraft-cli", "run", f, "--in", sc, "--results", "--json-out", out, "--quiet"], capture_output=True, text=True)
    r = json.load(open(out))
if isinstance(r, dict): sys.exit("failed: " + json.dumps(r.get("error"))[:600])
x = r[-1]
real = sorted((i for i in x.get("interferences", []) if i["volume_mm3"] >= lim), key=lambda i: -i["volume_mm3"])
print(f"{os.path.basename(sc)}: {x.get('checked')} bodies, {x.get('pairs_candidate')} close pairs, {len(real)} overlaps of {lim} mm3 or more")
short = lambda n: (n.split("(")[-1].rstrip(")") if "/" in n else n)[-52:]
for i in real[:60]:
    c_ = i.get("center", [0, 0, 0])
    print(f"  {i['volume_mm3']:8.2f} mm3  {short(i['a']):52s} | {short(i['b']):52s} at ({c_[0]:.1f}, {c_[1]:.1f}, {c_[2]:.1f})")
