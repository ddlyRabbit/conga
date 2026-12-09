#!/usr/bin/env python3
"""Compare every body of a built robot with the rev G STEP: volume and world bounding box.
    python3 check_robot.py conga_robot.sc REF.json [dx]     (dx shifts the reference along x)"""
import json, subprocess, sys
sc, REF = sys.argv[1], sys.argv[2]
dx = float(sys.argv[3]) if len(sys.argv) > 3 else 0.0
ref = json.load(open(REF))["bodies"]
got = json.loads(subprocess.run(["solidcraft-cli", "eval", sc], capture_output=True, text=True).stdout)["bodies"]
box = lambda b: b["bbox"]["min"] + b["bbox"]["max"]
used, worst, rows = set(), 0.0, []
for r in ref:
    rb = box(r); rb[0] += dx; rb[3] += dx
    best = min(((max(abs(a - b) for a, b in zip(rb, box(g))), i) for i, g in enumerate(got) if i not in used), default=(9e9, -1))
    d, i = best
    if i >= 0 and d < 5: used.add(i)
    dv = (got[i]["volume_mm3"] - r["volume_mm3"]) / r["volume_mm3"] * 100 if i >= 0 else 0
    worst = max(worst, d)
    rows.append((d, r["name"], got[i]["name"] if i >= 0 else "-", dv))
for d, rn, gn, dv in sorted(rows, reverse=True)[:8]:
    print(f"  bbox off {d:7.4f} mm  vol {dv:+.3f}%  {rn:20s} -> {gn}")
print(f"reference bodies {len(ref)}, built bodies {len(got)}, matched {len(used)}, worst bbox deviation {worst:.4f} mm")
print("total volume built", round(sum(g['volume_mm3'] for g in got), 1), "reference", round(sum(r['volume_mm3'] for r in ref), 1))
