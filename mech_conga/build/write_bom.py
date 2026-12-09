#!/usr/bin/env python3
"""Write exports/bom_conga_robot.csv from the generator's part list and placement counts.
    python3 write_bom.py [ROOT [SCRIPTS]]"""
import csv, json, os, sys
HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(sys.argv[1]) if len(sys.argv) > 1 else os.path.dirname(HERE)
SCRIPTS = os.path.abspath(sys.argv[2]) if len(sys.argv) > 2 else os.path.join(HERE, "scripts")
info = json.load(open(os.path.join(SCRIPTS, "_info.json")))["parts"]
how = {"laser_al": "laser cut", "printed": "3D print", "machined": "turned or machined", "purchased": "buy", "hardware": "buy"}
# Needed to build one robot but not drawn as bodies
EXTRA = [
    ("HW-INS-M3x5.7", "Heat-set insert M3 x 5.7 (hole 4.0 x 6.7 deep): rear module 10, cover 6, belly tray 2", 18),
    ("HW-INS-M3x4", "Heat-set insert M3 x 4, short (hole 4.0 x 5 deep): cover ribs 6, cover bracket 2, belly tray 4", 12),
    ("HW-SHIM-3x6x0.2", "Shim ring 3 x 6 x 0.2, DIN 988: one under each shoulder screw as needed to set 0.1 to 0.2 mm end play", 12),
    ("HW-M3x6-PAN", "Pan head screw M3 x 6: horn centre screws, supplied with the ST3215", 4),
    ("CHEM-243", "Medium threadlocker (Loctite 243 or similar): shoulder screws, crank and horn screws", 1),
    ("CHEM-641", "Bearing retaining compound (Loctite 641 or similar): 6704 outer ring in the thigh", 1),
    ("CHEM-VHB", "Double-sided foam tape: buck converters, markers, bumpers, pogo connectors and pedestal", 1),
]
rows = []
for key, p in info.items():
    if p["qty"] == 0: continue
    rows.append([p["pn"], p["desc"], f"parts/{p['folder']}/{key}.sc", p["qty"], p["qty"] * 2, how[p["folder"]], "drawn"])
rows += [[pn, d, "", q, q * 2, "buy", "not drawn"] for pn, d, q in EXTRA]
os.makedirs(os.path.join(ROOT, "exports"), exist_ok=True)
with open(os.path.join(ROOT, "exports", "bom_conga_robot.csv"), "w", newline="") as f:
    w = csv.writer(f)
    w.writerow(["part_number", "description", "file", "qty_per_robot", "qty_for_pair", "source", "in_cad"])
    w.writerows(rows)
print(len(rows), "BOM lines;", sum(r[3] for r in rows if r[6] == "drawn"), "drawn items per robot")
