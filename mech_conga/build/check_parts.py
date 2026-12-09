#!/usr/bin/env python3
"""Measure every saved part file and compare it with what the generator expects (body count, and volume where stated).
    python3 check_parts.py [ROOT [SCRIPTS]]"""
import json, os, subprocess, sys
HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(sys.argv[1]) if len(sys.argv) > 1 else os.path.dirname(HERE)
SCRIPTS = os.path.abspath(sys.argv[2]) if len(sys.argv) > 2 else os.path.join(HERE, "scripts")
info = json.load(open(os.path.join(SCRIPTS, "_info.json")))["parts"]
bad = 0
for key, p in info.items():
    sc = os.path.join(ROOT, "parts", p["folder"], key + ".sc")
    r = subprocess.run(["solidcraft-cli", "eval", sc], capture_output=True, text=True)
    try:
        m = json.loads(r.stdout)
    except Exception:
        bad += 1; print("FAIL", key, r.stderr.strip()[:200]); continue
    vol = sum(b["volume_mm3"] for b in m["bodies"])
    why = []
    if len(m["bodies"]) != p["bodies"]: why.append(f"{len(m['bodies'])} bodies, expected {p['bodies']}")
    if p["vol"] and abs(vol - p["vol"]) / p["vol"] > 2e-3: why.append(f"volume {vol:.1f}, expected {p['vol']:.1f}")
    if not all(b.get("closed", True) for b in m["bodies"]): why.append("open body")
    if why: bad += 1; print("??  ", key, "; ".join(why))
print(f"{len(info)} part files measured, {bad} problems")
