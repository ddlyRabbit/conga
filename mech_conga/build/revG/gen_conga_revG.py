#!/usr/bin/env python3
"""Conga robot rev G -> SolidCraft command scripts.

Writes one command script per part and per assembly into build/scripts/.
Each script is a SolidCraft batch ({"commands": [...]}) that makes the design
and saves it under the mech_conga root given on the command line.

    python3 gen_conga.py [ROOT [SCRIPTS]]   (ROOT defaults to the folder above build/, SCRIPTS to build/scripts)

Geometry and kinematics follow conga_robot.py of the rev G CAD pack.
Frames: x forward, y left, z up.  Body frame: origin on the hip axis, on the
centre plane, at the body floor.  Robot frame = body frame + (0, 0, ride).
"""
import json, math, os, sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(sys.argv[1]) if len(sys.argv) > 1 else os.path.dirname(HERE)
SCRIPTS = os.path.abspath(sys.argv[2]) if len(sys.argv) > 2 else os.path.join(HERE, "scripts")
os.makedirs(SCRIPTS, exist_ok=True)

# ------------------------------------------------------------------ parameters (mm), rev G
P = dict(
    ride=120.0, body_len_rear=62.0, latch_servo=(34.0, 20.0, 23.0), latch_shaft_from_end=9.0,
    body_len_front=72.0, body_h=75.0, body_w=82.0, plate_t=3.0,
    hip_above_floor=35.0, hip_servo_dx=26.0, crank=28.0, hip_arm=20.0,
    thigh=80.0, shank=90.0, lever=28.0,
    wheel_d=72.6, wheel_w=24.6, wheel_pcd=18.0, wheel_hole=2.3,
    servo=(45.2, 24.7, 35.0), servo_shaft_from_end=11.3,
    coupler_z_above_floor=17.0, gap=6.0, wedge=(26.0, 20.0, 18.0, 12.0, 12.0), latch_pin_d=5.0,
    pogo=(20.0, 4.0, 4.0), pogo_pitch=2.54, pogo_y=28.0,
)
RIDE = P["ride"]
T = P["plate_t"]
YP = P["body_w"] / 2
YI = YP - T
TOP = P["body_h"]                 # body frame: floor is z = 0
HIPZ = P["hip_above_floor"]
CZ = P["coupler_z_above_floor"]
XR, XF = -P["body_len_rear"], P["body_len_front"]
RW = P["wheel_d"] / 2
SL, SW, SD = P["servo"]
SOFF = P["servo_shaft_from_end"]
BX = P["hip_servo_dx"]
PITCH = P["body_len_front"] + P["body_len_rear"] + P["gap"]
Y_HORN = (YP, YP + 3)
Y_THIGH = (YP + 3, YP + 6)
Y_SHANK = (YP + 6.5, YP + 9.5)
Y_CRANK = (YP + 10, YP + 13)
Y_ROD = (YP + 13.5, YP + 16.5)
Y_WHEEL = (YP + 17.5, YP + 17.5 + P["wheel_w"])
KS_ANG, KS_R = 60.0, 10.5


# ------------------------------------------------------------------ leg kinematics (world x, z; ground z = 0)
def lever(hipz, wx=0.0):
    H, W = (0.0, hipz), (wx, RW)
    l1, l2 = P["thigh"], P["shank"]
    dx, dz = W[0] - H[0], W[1] - H[1]
    d = min(max(math.hypot(dx, dz), abs(l1 - l2) + 0.01), l1 + l2 - 0.01)
    a = (l1 * l1 - l2 * l2 + d * d) / (2 * d)
    h = math.sqrt(max(l1 * l1 - a * a, 0))
    ux, uz = dx / math.hypot(dx, dz), dz / math.hypot(dx, dz)
    c1 = (H[0] + a * ux - h * uz, H[1] + a * uz + h * ux)
    c2 = (H[0] + a * ux + h * uz, H[1] + a * uz - h * ux)
    K = c1 if c1[0] < c2[0] else c2                      # knee points backwards
    la = math.atan2(W[1] - K[1], W[0] - K[0])            # shank direction = lever direction
    D = (K[0] + P["lever"] * math.cos(la), K[1] + P["lever"] * math.sin(la))
    return H, K, W, D, la


def pose(ride, wx=0.0):
    """Leg points in the BODY frame at a ride height, and the angles (deg) of thigh and shank."""
    H, K, W, D, la = lever(ride + HIPZ, wx)
    C = (P["crank"] * math.cos(la), ride + HIPZ + P["crank"] * math.sin(la))
    b = lambda p: (p[0], p[1] - ride)
    return dict(H=b(H), K=b(K), W=b(W), D=b(D), C=b(C),
                thigh=math.degrees(math.atan2(K[1] - H[1], K[0] - H[0])), shank=math.degrees(la))


_sw = [pose(r, wx) for r in range(60, 166, 5) for wx in (-40, 0, 40)]
_ta = [p["thigh"] % 360 for p in _sw]
_rh = [(p["shank"] - p["thigh"]) % 360 for p in _sw]
ARM_OFF = 90.0 - (min(_ta) + max(_ta)) / 2
_dl = math.degrees(math.asin(10.5 / 30.0)) + 3.0
HIP_STOP = (min(_ta) - _dl, max(_ta) + _dl)
KNEE_STOP = (min(_rh) - 3.0, max(_rh) + 3.0)
CR = pose(RIDE)                                           # cruise pose
ROD = math.hypot(CR["D"][0] - CR["C"][0], CR["D"][1] - CR["C"][1])
TDIR = CR["thigh"] % 360
AL = TDIR + ARM_OFF                                        # hip drive arm direction at cruise
pol = lambda c, r, a: (c[0] + r * math.cos(math.radians(a)), c[1] + r * math.sin(math.radians(a)))
A1 = pol(CR["H"], P["hip_arm"], AL)
BH = (BX, HIPZ)
A2 = pol(BH, P["hip_arm"], AL)
P1 = pol(CR["H"], KS_R, TDIR + KS_ANG)
S1, S2 = pol(CR["H"], 30.0, HIP_STOP[0]), pol(CR["H"], 30.0, HIP_STOP[1])
# End stops, as angles from the cruise pose (deg).
# Hip: the thigh (16 wide) meets a 4 mm stop pin standing 30 mm from the hip, so it stops asin(10/30) short of the pin.
_hc = math.degrees(math.asin((16 / 2 + 4 / 2) / 30.0))
HIP_LIM = (HIP_STOP[0] + _hc - TDIR, HIP_STOP[1] - _hc - TDIR)
# Knee: a 3 mm pin in the thigh hub rides in the crank's 3.6 mm arc slot, so the stop is the crank's angle
# measured from the thigh, not the servo's own angle. The pin runs 0.3 mm past each end's centre.
RHO0 = (CR["shank"] - CR["thigh"]) % 360
_kc = math.degrees((3.6 - 3.0) / 2 / KS_R)
KNEE_LIM = (KNEE_STOP[0] - _kc - RHO0, KNEE_STOP[1] + _kc - RHO0)

# coupler
BY, BZ, TY, TZ, TL = P["wedge"]
PIN_X = XF + P["gap"] + TL / 2
SX = XR + 2 + SW / 2                                       # latch shaft axis
LL_, LW_, LH_ = P["latch_servo"]
LZ1 = TOP - 6.5
LZ0 = LZ1 - LH_
CB0, CB1 = CZ + 11.3, CZ + 14.3
CT0, CT1 = LZ1 + 1, TOP - 3
PINL = XR + TL / 2
PL, PWD, PD = P["pogo"]
PY = P["pogo_y"]
FACE = PITCH + XR

# ------------------------------------------------------------------ command helpers
r6 = lambda v: round(float(v), 6)
pt = lambda *v: [r6(x) for x in v]


def c(command, **params):
    return {"command": command, "params": params}


def box(x0, x1, y0, y1, z0, z1, op="new", name=None, body=None, targets=None, hz=None):
    p = dict(length=r6(x1 - x0), width=r6(y1 - y0), height=hz if hz else r6(z1 - z0), corner=pt(x0, y0, z0), operation=op)
    if name: p["name"] = name
    if body: p["body_name"] = body
    if targets: p["targets"] = targets
    return c("solid.box", **p)


def cyl(base, r, h, axis="Z", op="new", name=None, body=None, targets=None):
    p = dict(radius=r6(r), height=h if isinstance(h, str) else r6(h), base=pt(*base), axis=axis, operation=op)
    if name: p["name"] = name
    if body: p["body_name"] = body
    if targets: p["targets"] = targets
    return c("solid.cylinder", **p)


class Sketch:
    """One fully fixed sketch: draws by coordinates, fixes every curve, finishes."""

    def __init__(self, name, plane="XY", offset=None):
        p = dict(plane=plane, name=name)
        if offset is not None: p["offset"] = r6(offset)
        self.name, self.cmds, self.n = name, [c("sketch.create", **p)], dict(l=0, c=0, a=0)
        self.ids = []

    def _add(self, **k):
        for kind, n in k.items():
            for _ in range(n):
                self.n[kind] += 1
                self.ids.append(f"{kind}{self.n[kind]}")

    def poly(self, pts):
        self.cmds.append(c("sketch.line", points=[pt(*p) for p in pts], closed=True)); self._add(l=len(pts)); return self

    def circle(self, centre, d):
        self.cmds.append(c("sketch.circle.center", center=pt(*centre), diameter=r6(d))); self._add(c=1); return self

    def rect(self, p0, p1):
        self.cmds.append(c("sketch.rectangle.two_point", p0=pt(*p0), p1=pt(*p1))); self._add(l=4); return self

    def slot(self, p0, p1, w):
        self.cmds.append(c("sketch.slot.center_to_center", p0=pt(*p0), p1=pt(*p1), width=r6(w)))
        self.n["l"] += 1; self.ids.append(f"l{self.n['l']}")
        self.n["a"] += 1; self.ids.append(f"a{self.n['a']}")
        self.n["l"] += 1; self.ids.append(f"l{self.n['l']}")
        self.n["a"] += 1; self.ids.append(f"a{self.n['a']}")
        self.n["l"] += 1                                   # the construction centre line
        return self

    def arc_slot(self, centre, start, sweep, w):
        self.cmds.append(c("sketch.slot.arc_center", center=pt(*centre), start=pt(*start), sweep=r6(sweep), width=r6(w)))
        for _ in range(5):                                 # four outline arcs and the centre arc
            self.n["a"] += 1; self.ids.append(f"a{self.n['a']}")
        return self

    def done(self, fix=True):
        out = list(self.cmds)
        if fix and self.ids:
            out.append(c("sketch.constraint.fix", entities=self.ids, fixed=True))
        out += [c("sketch.solve"), c("sketch.finish")]
        return out


def ext(sketch, dist, name, op="new", body=None, **kw):
    p = dict(sketch=sketch, distance=dist, operation=op, name=name, **kw)
    if body: p["body_name"] = body
    return c("solid.extrude", **p)


MATS = {  # name: (density g/cm3, colour)
    "Al 5052 3 mm": (2.70, "#ccd1d9"), "Al 5052 2 mm": (2.70, "#ccd1d9"),
    "Al 5052 3 mm, orange anodised": (2.70, "#f78c26"), "Al 5052 3 mm, red anodised": (2.70, "#f0591a"),
    "Al 6061, red anodised": (2.70, "#f0591a"),
    "PETG-CF, 60% infill": (0.75, "#333840"), "TPU, 60% infill": (0.70, "#80878f"),
    "Steel pin": (7.85, "#80878f"), "Steel stop pin": (7.85, "#f0591a"),
}


def finish(bodies, material, part_number, description, kind, mass_g=None, volume=None, colour=None):
    """Material (a lumped density for bought parts), look and design properties."""
    out = []
    if material in MATS:
        dens, col = MATS[material]
    else:
        dens, col = round(mass_g / (volume / 1000.0), 4), colour
    out.append(c("material.create", name=material, density_g_cm3=dens, color=col))
    out.append(c("material.assign", bodies=bodies, material=material))
    out.append(c("document.metadata.set", values=dict(project="Conga", part_number=part_number, revision="G",
                                                       description=description, material=material, finish=kind)))
    return out


PARTS = {}   # key -> dict(folder, cmds, ref=[names in the rev G STEP], pn, desc)


def part(key, folder, cmds, ref, pn, desc, vol=None):
    """vol: the expected volume where the part departs from rev G on purpose (otherwise it is checked against `ref`)."""
    PARTS[key] = dict(folder=folder, cmds=cmds, ref=ref, pn=pn, desc=desc, vol=vol, path=os.path.join(ROOT, "parts", folder, key + ".sc"))


# ------------------------------------------------------------------ laser-cut aluminium (drawn flat on XY)
def flat_link(body, length, width, holes, hub=0.0, flange=0.0, extra_slots=(), extra_holes=(), arc=None):
    """Stadium link flat on XY, pivots at (0,0) and (length,0), thickness t."""
    cm = [c("parameters.add", name="t", expression="3 mm")]
    cm += Sketch("Outline").slot((0, 0), (length, 0), width).done()
    cm.append(ext("Outline", "t", "Link", body=body))
    if hub:
        cm.append(cyl((0, 0, 0), hub, "t", op="join", name="Hub"))
    if flange:
        cm.append(cyl((length, 0, 0), flange, "t", op="join", name="Wheel flange"))
    for i, (p0, p1, w) in enumerate(extra_slots):
        cm += Sketch(f"Arm outline {i + 1}").slot(p0, p1, w).done()
        cm.append(ext(f"Arm outline {i + 1}", "t", f"Arm {i + 1}", op="join"))
    s = Sketch("Holes")
    if holes[0]: s.circle((0, 0), holes[0])
    if holes[1]: s.circle((length, 0), holes[1])
    for (p, d) in extra_holes: s.circle(p, d)
    cm += s.done()
    cm.append(ext("Holes", "t", "Pivot holes", op="cut"))
    if arc:
        a0, a1, r, w = arc
        cm += Sketch("Stop slot").arc_slot((0, 0), pol((0, 0), r, a0), a1 - a0, w).done()
        cm.append(ext("Stop slot", "t", "Knee stop slot", op="cut"))
    return cm


AL3, AL2, ORG, RED = "Al 5052 3 mm", "Al 5052 2 mm", "Al 5052 3 mm, orange anodised", "Al 5052 3 mm, red anodised"

sp = Sketch("Profile").poly([(XR, 8), (XR + 8, 0), (XF - 8, 0), (XF, 8), (XF, 40), (XF + 4, TOP - 2), (XF + 2, TOP), (XR + 8, TOP), (XR, TOP - 8)])
sp.circle((0, HIPZ), 13).circle((BX, HIPZ), 13)
for hx, hz in ((XR + 8, 10), (XR + 8, TOP - 10), (XF - 8, 10), (XF - 6, TOP - 10), (-35, TOP - 8), (30, TOP - 8)):
    sp.circle((hx, hz), 3.2)
for s_ in (S1, S2):                                        # hip stop pins press into the plate
    sp.circle(s_, 4)
part("side_plate", "laser_al", [c("parameters.add", name="t", expression="3 mm")] + sp.done() + [ext("Profile", "t", "Plate", body="Side plate")]
     + finish(["Side plate"], AL3, "CG-101", "Side plate, left and right alike. Local x = body x, local y = body z", "laser cut"),
     ["side_plate_L"], "CG-101", "Side plate", vol=29136.8 - 2 * math.pi * 2 ** 2 * T)      # rev G plate less the two stop pin holes

part("rear_plate", "laser_al", [c("parameters.add", name="t", expression="2 mm"),
     box(-YI, YI, 2, TOP - 3, 0, 2, name="Plate", body="Rear plate", hz="t"),
     box(-17.1, 17.1, CZ - 13.1, CZ + 11.1, -1, 3, op="cut", name="Socket window"),
     box(PY - PWD / 2 - 0.2, PY + PWD / 2 + 0.2, CZ - PL / 2 - 0.2, CZ + PL / 2 + 0.2, -1, 3, op="cut", name="Pogo window")]
     + finish(["Rear plate"], AL2, "CG-102", "Rear plate. Local x = body y, local y = body z", "laser cut"), ["rear_plate"], "CG-102", "Rear plate")

part("front_fascia", "laser_al", [c("parameters.add", name="t", expression="2 mm"),
     box(-YI, YI, 2, 36, 0, 2, name="Plate", body="Front fascia", hz="t")]
     + finish(["Front fascia"], AL2, "CG-103", "Front fascia. Local x = body y, local y = body z", "laser cut"), ["front_fascia"], "CG-103", "Front fascia")

part("top_tab", "laser_al", [box(XF - 12 - PIN_X, 5, -8, 8, 0, 2.5, name="Tab", body="Top tab"),
     cyl((0, 0, -3.5), P["latch_pin_d"] / 2, 3.6, op="join", name="Roof lock pin")]
     + finish(["Top tab"], RED, "CG-104", "Roof tab with lock pin. Origin on the pin axis, under the tab", "laser cut, pin pressed in"), ["top_tab"], "CG-104", "Roof tab")

_px = PINL - SX                                            # follower pin, seen from the latch shaft
yoke = []
for i, (z0, z1) in enumerate(((0.0, CB1 - CB0), (CT0 - CB0, CT1 - CB0))):
    n = ("Bottom", "Top")[i]
    if i == 0:       # bottom hook first, then the spine, then the top hook's arm before its disc: every join touches the yoke
        yoke += [cyl((0, 0, z0), 11, z1 - z0, name=f"{n} hook disc", body="Yoke"), box(-2.5, 2.5, -21.5, 0, z0, z1, op="join", name=f"{n} hook arm"),
                 box(-2.5, 2.5, -21.5, -18.5, 0, CT1 - CB0, op="join", name="Spine")]
    else:
        yoke += [box(-2.5, 2.5, -21.5, 0, z0, z1, op="join", name=f"{n} hook arm"), cyl((0, 0, z0), 11, z1 - z0, op="join", name=f"{n} hook disc")]
yoke += [cyl((_px, 0, -1), P["latch_pin_d"] / 2 + 0.4, CT1 - CB0 + 2, op="cut", name="Pin seats"),
         box(_px - 2.9, _px + 2.9, 0, 12, -1, CT1 - CB0 + 1, op="cut", name="Pin entry slots"),
         cyl((0, 0, -1), 5.2, CB1 - CB0 + 2, op="cut", name="Bottom shaft bore"),
         cyl((0, 0, CT0 - CB0 - 1), 4.2, CT1 - CT0 + 2, op="cut", name="Top shaft bore"),
         cyl((0, 0, CB1 - CB0), 4, LZ0 - 2 - CB1, op="new", name="Shaft extension", body="Shaft extension")]
part("latch_yoke", "laser_al", yoke + finish(["Yoke", "Shaft extension"], ORG, "CG-105",
     "Latch yoke: two hooks on one spine. Origin on the latch shaft axis, under the bottom hook", "laser cut, assembled"),
     ["latch_cam", "latch_cam (2)"], "CG-105", "Latch yoke")

A1L = pol((0, 0), P["hip_arm"], ARM_OFF)
P1L = pol((0, 0), KS_R, KS_ANG)
part("thigh", "laser_al", flat_link("Thigh", P["thigh"], 16, (15, 6), hub=14.0, extra_slots=[((0, 0), A1L, 10)], extra_holes=[(A1L, 4), (P1L, 3)])
     + finish(["Thigh"], AL3, "CG-201", "Thigh with hip drive arm. Origin at the hip, +x to the knee", "laser cut"), ["thigh_L"], "CG-201", "Thigh")
_wh = [((P["shank"] + P["wheel_pcd"] / 2 * math.cos(math.radians(a)), P["wheel_pcd"] / 2 * math.sin(math.radians(a))), P["wheel_hole"]) for a in (45, 135, 225, 315)]
part("shank", "laser_al", flat_link("Shank", P["shank"], 14, (6, 6), flange=13.0, extra_holes=[((P["lever"], 0), 4.1)] + _wh)
     + finish(["Shank"], AL3, "CG-202", "Shank with wheel flange and push rod pick-up. Origin at the knee, +x to the wheel", "laser cut"), ["shank_L"], "CG-202", "Shank")
part("crank", "laser_al", flat_link("Crank", P["crank"], 10, (8, 4), hub=14.0, arc=(KS_ANG - KNEE_STOP[1], KS_ANG - KNEE_STOP[0], KS_R, 3.6))
     + finish(["Crank"], ORG, "CG-203", "Knee crank with stop slot. Origin at the hip axis, +x to the push rod", "laser cut"), ["crank_L"], "CG-203", "Knee crank")
part("push_rod", "laser_al", flat_link("Push rod", ROD, 7, (4, 4))
     + finish(["Push rod"], ORG, "CG-204", "Knee push rod. Origin at the crank pin, +x to the shank pin", "laser cut"), ["push_rod_L"], "CG-204", "Knee push rod")
part("hip_link", "laser_al", flat_link("Hip link", BX, 7, (4, 4))
     + finish(["Hip link"], ORG, "CG-205", "Hip drive link. Origin at the thigh arm pin, +x to the horn pin", "laser cut"), ["hip_link_L"], "CG-205", "Hip drive link")

# ------------------------------------------------------------------ printed parts (drawn in body position)
PETG, TPU = "PETG-CF, 60% infill", "TPU, 60% infill"
cover = [box(XR + 2, XF - 2, -YI, YI, TOP - 3, TOP, name="Cover", body="Top cover"),
         box(-34, -31, -22, 22, TOP - 4, TOP + 1, op="cut", name="Vent"),
         c("solid.pattern.rectangular", features=["Vent"], dir1=[1, 0, 0], count1=6, spacing1=7, name="Vents"),
         box(XR + 1.9, XR + 13, -9, 9, TOP - 3.1, TOP + 0.1, op="cut", name="Latch notch"),
         box(XF - 12.1, XF, -8.2, 8.2, TOP - 2.6, TOP + 0.1, op="cut", name="Roof tab recess")]
part("top_cover", "printed", cover + finish(["Top cover"], PETG, "CG-301", "Top cover with vents, body position", "FDM print"), ["top_cover"], "CG-301", "Top cover")
part("belly_tray", "printed", [box(-31.4, XF - 2, -YI, YI, 0, 21, name="Tray", body="Belly tray"),
     c("solid.shell", faces=[pt(19.3, 0, 21)], thickness=2, name="Hollow")]
     + finish(["Belly tray"], PETG, "CG-302", "Belly tray for the 5S pack, body position", "FDM print"), ["belly_tray"], "CG-302", "Belly tray")


def frustum_sketches(tag, x0, length, grow):
    a = Sketch(f"{tag} mouth", plane="YZ", offset=x0).rect((-(BY + grow) / 2, CZ - (BZ + grow) / 2), ((BY + grow) / 2, CZ + (BZ + grow) / 2)).done()
    b = Sketch(f"{tag} tip", plane="YZ", offset=x0 + length).rect((-(TY + grow) / 2, CZ - (TZ + grow) / 2), ((TY + grow) / 2, CZ + (TZ + grow) / 2)).done()
    return a + b


sock = [box(XR, XR + TL + 2, -17, 17, CZ - 13, CZ + 11, name="Block", body="Socket funnel")]
sock += frustum_sketches("Pocket", XR - 0.1, TL + 0.3, 0.6)
sock += [c("solid.loft", sections=[{"sketch": "Pocket mouth"}, {"sketch": "Pocket tip"}], operation="cut", name="Wedge pocket"),
         box(XR - 0.1, XR + TL / 2 + 3.2, -3.0, 3.0, CZ + TZ / 2 - 1, CZ + 11.1, op="cut", name="Lock pin slot")]
part("socket_funnel", "printed", sock + finish(["Socket funnel"], PETG, "CG-303", "Rear coupler pocket, body position. TPU lip not modelled", "FDM print"),
     ["socket_funnel"], "CG-303", "Socket funnel")
part("pogo_pedestal", "printed", [box(XF, FACE - PD, PY - 5, PY + 5, CZ - 12, CZ + 12, name="Pedestal", body="Pogo pedestal")]
     + finish(["Pogo pedestal"], PETG, "CG-304", "Pedestal under the male link connector, body position", "FDM print"), ["pogo_pedestal"], "CG-304", "Pogo pedestal")
part("bumpers", "printed", [box(XF + 0.05, XF + 2.5, -YP, -15, 0, 6, name="Front right", body="Bumper front right"),
     box(XF + 0.05, XF + 2.5, 15, 22, 0, 6, name="Front left", body="Bumper front left"),
     box(XR - 2.5, XR - 0.05, -YP, YP, 0, 6, name="Rear", body="Bumper rear")]
     + finish(["Bumper front right", "Bumper front left", "Bumper rear"], TPU, "CG-305", "Three bumper strips, body position", "FDM print"),
     ["bumpers", "bumpers (2)", "bumpers (3)"], "CG-305", "Bumper set")
MS = 18.0
aruco = [box(-0.5, 0, -MS, MS, -MS, MS, name="White field", body="Marker white"),
         box(-0.8, -0.5, -MS + 2, MS - 2, -MS + 2, MS - 2, name="Black field", body="Marker black")]
for i, (cy, cz_) in enumerate(((0, 8), (8, 0), (-8, -8), (0, -8))):
    aruco.append(box(-1, 0.2 - 0.7, cy - 4, cy + 4, cz_ - 4, cz_ + 4, op="cut", name=f"Cell {i + 1}", targets=["Marker black"]))
aruco += [c("material.create", name="Marker white, lumped", density_g_cm3=round(1 / 0.648, 4), color="#f7f7f7"),
          c("material.assign", bodies=["Marker white"], material="Marker white, lumped"),
          c("material.create", name="Marker black, lumped", density_g_cm3=round(1 / 0.2304, 4), color="#1a1c21"),
          c("material.assign", bodies=["Marker black"], material="Marker black, lumped"),
          c("document.metadata.set", values=dict(project="Conga", part_number="CG-306", revision="G", description="ArUco docking marker, 36 mm. Origin at the centre of its back face, normal along -x", material="Printed marker", finish="print"))]
part("aruco_marker", "printed", aruco, ["aruco_white", "aruco_black"], "CG-306", "ArUco marker")

# ------------------------------------------------------------------ machined
nose = [box(XF, XF + P["gap"], -BY / 2, BY / 2, CZ - BZ / 2, CZ + BZ / 2, name="Collar", body="Nose cone")]
nose += frustum_sketches("Wedge", XF + P["gap"], TL, 0.0)
_pz0 = CZ + (BZ + TZ) / 4 - 0.5
nose += [c("solid.loft", sections=[{"sketch": "Wedge mouth"}, {"sketch": "Wedge tip"}], operation="join", name="Wedge"),
         cyl((PIN_X, 0, _pz0), P["latch_pin_d"] / 2, CZ + 13.6 - _pz0, op="join", name="Wedge lock pin")]
part("nose_cone", "machined", nose + finish(["Nose cone"], "Al 6061, red anodised", "CG-401", "Coupler wedge with lock pin, body position", "machined"),
     ["nose_cone"], "CG-401", "Nose cone")


# ------------------------------------------------------------------ bought parts (own datum frames)
def bought(key, cmds, bodies, mat, mass, vol, col, pn, desc, ref, folder="purchased"):
    part(key, folder, cmds + finish(bodies, mat, pn, desc, "bought", mass_g=mass, volume=vol, colour=col), ref, pn, desc.split(".")[0])


BLK, GRY, BLU = "#1a1c21", "#80878f", "#3359cc"
bought("servo_st3215", [box(-SOFF, SL - SOFF, -SW / 2, SW / 2, -SD, 0, name="Case", body="Servo"), cyl((0, 0, 0), 5, 3, op="join", name="Output boss")],
       ["Servo"], "ST3215, lumped", 62, 39311.0, BLK, "CG-501", "Feetech ST3215 servo. Origin on the output face, shaft along +z, case along +x", ["knee_servo_L"])
bought("latch_servo_hd1910", [box(-LW_ / 2, LW_ / 2, -P["latch_shaft_from_end"], LL_ - P["latch_shaft_from_end"], 0, LH_, name="Case", body="Latch servo"),
       cyl((0, 0, -2), 4, 2, op="join", name="Output shaft"), cyl((0, 0, LH_), 4, 1, op="join", name="Idler shaft")],
       ["Latch servo"], "HD-1910, lumped", 21, 15790.8, BLK, "CG-502", "Dual-shaft latch servo. Origin on the shaft axis at the case bottom, output shaft down", ["latch_servo"])
bought("wheel_ddsm210", [cyl((0, 0, 0), 10, Y_WHEEL[0] - Y_SHANK[1], name="Hub spacer", body="Wheel"),
       cyl((0, 0, Y_WHEEL[0] - Y_SHANK[1]), RW, P["wheel_w"], op="join", name="Tyre and motor"),
       cyl((0, 0, Y_WHEEL[1] - Y_SHANK[1]), 26, 1.5, name="Cap", body="Wheel cap"),
       cyl((0, 0, Y_WHEEL[1] - Y_SHANK[1] - 1), 12, 3, op="cut", name="Cap bore", targets=["Wheel cap"])],
       ["Wheel", "Wheel cap"], "DDSM210, lumped", 260, 104348.5 + 2507.0, BLK, "CG-503", "DDSM210 hub wheel. Origin on the mounting face, axle along +z", ["wheel_L", "wheel_cap_L"])
bought("battery_5s", [cyl(((i - 2) * 18.5, -32.5, 0), 9.25, 65, axis="Y", name=f"Cell {i + 1}", body=f"Cell {i + 1}") for i in range(5)],
       [f"Cell {i + 1}" for i in range(5)], "18650 pack, lumped", 265, 5 * 17472.2, "#2e8c57", "CG-504", "5S 18650 pack, cells across the body. Origin at the pack centre",
       ["battery_5s", "battery_5s (2)", "battery_5s (3)", "battery_5s (4)", "battery_5s (5)"])
bought("pi5_with_cooler", [box(-42.5, 42.5, -28, 28, 0, 1.6, name="Board", body="Pi 5"), box(-28.5, 27.5, -20, 20, 1.6, 14, op="join", name="Cooler")],
       ["Pi 5"], "Pi 5 with cooler, lumped", 66, 35392.0, "#1a8040", "CG-505", "Raspberry Pi 5 with active cooler. Origin at the board centre, underside", ["pi5_with_cooler"])
bought("tof_camera", [box(-3, 3, -19, 19, -19, 19, name="Module", body="ToF camera")],
       ["ToF camera"], "ToF camera, lumped", 12, 8664.0, "#0d1a59", "CG-506", "Arducam ToF depth camera. Origin at the module centre, looks along +x", ["tof_camera"])
bought("colour_camera", [box(-9, 0, -12.5, 12.5, -12, 12, name="Module", body="Colour camera"), cyl((0, 0, 0), 4, 3, axis="X", op="join", name="Lens")],
       ["Colour camera"], "5 MP camera, lumped", 5, 5550.8, "#733399", "CG-507", "5 MP colour camera. Origin at the lens centre on the front face, looks along +x", ["colour_camera"])
bought("imu", [box(-10, 10, -7.5, 7.5, 0, 3, name="Board", body="IMU")], ["IMU"], "IMU breakout, lumped", 3, 900.0, "#733399", "CG-508", "IMU breakout. Origin at the board centre, underside", ["imu"])
for key, mass, pn, nm in (("buck_12v", 22, "CG-509", "12 V 8 A buck converter"), ("buck_5v", 18, "CG-510", "5 V 5 A buck converter")):
    bought(key, [box(-11, 11, -8, 8, 0, 13, name="Module", body="Buck converter")], ["Buck converter"], nm + ", lumped", mass, 4576.0, BLU, pn, nm + ". Origin at the centre of the underside", [key])
bought("pogo_female", [box(0, PD, -PWD / 2, PWD / 2, -PL / 2, PL / 2, name="Housing", body="Pogo female")],
       ["Pogo female"], "Pogo 4P female, lumped", 2, 320.0, BLU, "CG-511", "4-pin magnetic link connector, female. Origin at the centre of the mating face, which faces -x", ["pogo_female"])
bought("pogo_male", [box(-PD, 0, -PWD / 2, PWD / 2, -PL / 2, PL / 2, name="Housing", body="Pogo male")]
       + [cyl((-0.5, 0, (i - 1.5) * P["pogo_pitch"]), 0.45, 1.5, axis="X", op="join", name=f"Pin {i + 1}") for i in range(4)],
       ["Pogo male"], "Pogo 4P male, lumped", 2, 322.5, BLU, "CG-512", "4-pin magnetic link connector, male. Origin at the centre of the mating face, which faces +x", ["pogo_male"])
hh = [cyl((0, 0, 0), 11, 3, name="Disc", body="Hip horn")] + Sketch("Arm outline").slot((0, 0), (P["hip_arm"], 0), 10).done() \
    + [ext("Arm outline", 3, "Arm", op="join")] + Sketch("Pin hole").circle((P["hip_arm"], 0), 4).done() + [ext("Pin hole", 3, "Link pin hole", op="cut")]
bought("servo_horn_hip", hh, ["Hip horn"], "Servo horn, hip, lumped", 6, 1502.3, GRY, "CG-513", "Hip servo horn with drive arm. Origin on the servo axis, +x to the link pin", ["hip_horn_L"])
bought("servo_horn_knee", [cyl((0, 0, 0), 11, 3, name="Disc", body="Knee horn"), cyl((0, 0, 3), 7, Y_CRANK[0] - Y_HORN[1], op="join", name="Hub")],
       ["Knee horn"], "Servo horn, knee, lumped", 6, 2218.0, GRY, "CG-514", "Knee servo horn with hub: the thigh turns on the hub, the crank bolts to its end. Origin on the servo face, axis +z", ["knee_horn_L"])

PINS = {  # key: (d, length, material, pn, use, ref)
    "pin_d3x3p3": (3, CB1 - CZ - 11, "Steel stop pin", "CG-901", "Latch stop pin", ["latch_stops"]),
    "pin_d3x10": (3, Y_CRANK[1] - Y_THIGH[0], "Steel stop pin", "CG-902", "Knee stop pin", ["knee_stops_L"]),
    "pin_d4x9": (4, Y_THIGH[1] - YI, "Steel stop pin", "CG-903", "Hip stop pin, pressed through the side plate", ["hip_stops_L"]),
    "pin_d4x6p5": (4, 6.5, "Steel pin", "CG-904", "Hip link pin at the thigh arm, push rod pin at the crank", ["hip_pins_L"]),
    "pin_d4x9p5": (4, Y_SHANK[0] + 3 - Y_HORN[0], "Steel pin", "CG-905", "Hip link pin at the horn", ["hip_pins_L (2)"]),
    "pin_d4x10": (4, Y_ROD[1] - Y_SHANK[0], "Steel pin", "CG-906", "Push rod pin at the shank", ["rod_pins_L (2)"]),
    "pin_d6x6p5": (6, Y_SHANK[1] - Y_THIGH[0], "Steel pin", "CG-907", "Knee pin", ["knee_pin_L"]),
}
for key, (d, ln, mat, pn, use, ref) in PINS.items():
    part(key, "hardware", [cyl((0, 0, 0), d / 2, ln, name="Pin", body="Pin")] + finish(["Pin"], mat, pn, f"{use}, d{d:g} x {ln:g}. Axis +z from the origin", "bought"), ref, pn, use,
         vol=math.pi * d * d / 4 * ln)

# ------------------------------------------------------------------ placements
I3 = ((1, 0, 0), (0, 1, 0), (0, 0, 1))
mul = lambda A, B: tuple(tuple(sum(A[i][k] * B[k][j] for k in range(3)) for j in range(3)) for i in range(3))
app = lambda A, v: tuple(sum(A[i][k] * v[k] for k in range(3)) for i in range(3))
SY = ((1, 0, 0), (0, -1, 0), (0, 0, 1))


def flat_xz(ang):       # local x -> (cos, 0, sin), local y -> (-sin, 0, cos), local z -> -y
    co, si = math.cos(math.radians(ang)), math.sin(math.radians(ang))
    return ((co, -si, 0), (0, 0, -1), (si, co, 0))


AX_Y = ((1, 0, 0), (0, 0, 1), (0, -1, 0))        # local z -> +y, local x -> +x
ROT_PLATE_X = ((0, 0, 1), (1, 0, 0), (0, 1, 0))  # local x -> y, local y -> z, local z -> x


def mirror(Rm, t, M, m=(0, 0, 0)):
    """Right-hand placement of a part whose local symmetry is p -> M p + m."""
    return mul(mul(SY, Rm), M), app(SY, tuple(a + b for a, b in zip(app(Rm, m), t)))


M_FLAT = lambda th: (((1, 0, 0), (0, 1, 0), (0, 0, -1)), (0, 0, th))
M_REV = (((-1, 0, 0), (0, 1, 0), (0, 0, 1)), (0, 0, 0))
M_Y = (((1, 0, 0), (0, -1, 0), (0, 0, 1)), (0, 0, 0))


def mat12(Rm, t):
    return [float(v) for i in range(3) for v in (*Rm[i], t[i])]      # full precision: the rotation must stay rigid


def insert(key, Rm=I3, t=(0, 0, 0), first=True, **kw):
    p = dict(path=PARTS[key]["path"] if key in PARTS else key, matrix=mat12(Rm, t), **kw)
    if not first: p["reuse"] = True
    return c("component.insert_design", **p)


class Asm:
    def __init__(self, name):
        self.name, self.cmds, self.count, self.occ = name, [], {}, []

    def add(self, key, Rm=I3, t=(0, 0, 0), comp=None, **kw):
        comp = comp or key
        n = self.count.get(comp, 0) + 1
        self.count[comp] = n
        self.cmds.append(insert(key, Rm, t, first=(n == 1), **({"name": comp} if n == 1 else {}), **kw))
        o = f"{comp}:{n}"
        self.occ.append(o)
        return o


def rev(name, a, b, point, axis=(0, -1, 0), limits=None):
    """Revolute joint between two parts where they sit (as built), so nothing moves when it is made.
    Leg joints turn about -y: a positive angle is counter-clockwise in the side view, as in conga_robot.py."""
    at = dict(point=pt(*point), z=list(axis))
    if a != 0: at["occurrence"] = a                         # 0 is the assembly itself: the ground
    p = dict(type="revolute", name=name, a=a, b=b, at=at, quiet=True)
    if limits: p["limits"] = [[r6(limits[0]), r6(limits[1])]]
    return c("joint.as_built", **p)


def asm_props(pn, desc):
    return c("document.metadata.set", values=dict(project="Conga", part_number=pn, revision="G", description=desc))


ASMS = {}
RIDES = list(range(60, 166, 5))                            # study step = ride height - 60; cruise (120) is step 60
HIP_KEYS = [[r - 60, r6(pose(r)["thigh"] - CR["thigh"])] for r in RIDES]
KNEE_KEYS = [[r - 60, r6(pose(r)["shank"] - CR["shank"])] for r in RIDES]
RIDE_KEYS = [[r - 60, r - RIDE] for r in RIDES]


def ride_study(name, legs, sliders=()):
    """Both servos of each leg are keyed together: driving one alone lets the other drift."""
    keys = [dict(joint=j, points=RIDE_KEYS) for j in sliders]
    for pre, side in legs:
        keys += [dict(joint=f"{pre}Hip servo {side}", points=HIP_KEYS), dict(joint=f"{pre}Knee servo {side}", points=KNEE_KEYS)]
    return [c("motion.study", name=name, steps=105, keys=keys)]   # the design is built at cruise, which is step 60


# ---- chassis: structure, coupler, electronics (body frame)
ch = Asm("chassis")
o_spl = ch.add("side_plate", ((1, 0, 0), (0, 0, -1), (0, 1, 0)), (0, YP, 0))
ch.add("side_plate", *mirror(((1, 0, 0), (0, 0, -1), (0, 1, 0)), (0, YP, 0), *M_FLAT(T)))
ch.add("rear_plate", ROT_PLATE_X, (XR, 0, 0))
ch.add("front_fascia", ROT_PLATE_X, (XF - 2, 0, 0))
for k in ("top_cover", "belly_tray", "bumpers", "socket_funnel", "nose_cone", "pogo_pedestal"):
    ch.add(k)
ch.add("top_tab", I3, (PIN_X, 0, TOP - 2.5))
ch.add("pogo_female", I3, (XR, PY, CZ))
ch.add("pogo_male", I3, (FACE, PY, CZ))
ch.add("aruco_marker", I3, (XR, 0, 49.0))
ch.add("battery_5s", I3, (-20.1 + 2 * 18.5, 0, 2.3 + 9.25))
ch.add("pi5_with_cooler", I3, (-26.0 + 42.5, 0, TOP - 21))
_c15, _s15 = math.cos(math.radians(15)), math.sin(math.radians(15))
ch.add("tof_camera", ((_c15, 0, _s15), (0, 1, 0), (-_s15, 0, _c15)), (XF - 3.0, -18.5, TOP - 25.6))
ch.add("colour_camera", I3, (XF - 2, 16.5, TOP - 28))
ch.add("imu", I3, (0, 0, TOP - 25))
ch.add("buck_12v", I3, (XR + 16, 29, 3))
ch.add("buck_5v", I3, (XR + 16, -29, 3))
o_ls = ch.add("latch_servo_hd1910", I3, (SX, 0, LZ0))
for a in (-33, 33):
    ch.add("pin_d3x3p3", I3, (SX + 20 * math.sin(math.radians(a)), -20 * math.cos(math.radians(a)), CZ + 11))
for s_ in (S1, S2):
    ch.add("pin_d4x9", AX_Y, (s_[0], YI, s_[1]))
for s_ in (S1, S2):
    ch.add("pin_d4x9", *mirror(AX_Y, (s_[0], YI, s_[1]), *M_REV))
static = list(ch.occ)
o_yoke = ch.add("latch_yoke", I3, (SX, 0, CB0))
LATCH_LIM = 33 - math.degrees(math.asin(2.5 / 20)) - math.degrees(math.asin(1.5 / 20))
ch.cmds += [c("joint.rigid_group", occurrences=static),
            rev("Latch", o_ls, o_yoke, (SX, 0, CB0), axis=(0, 0, 1), limits=(-LATCH_LIM, LATCH_LIM)),
            asm_props("CG-A10", "Chassis: plates, covers, coupler, battery and electronics. Body frame")]
ASMS["chassis"] = ch


# ---- legs (body frame, cruise pose)
def leg(side):
    """One leg module. Component names carry the side (thigh_L, shank_R ...), so the robot assembly can name
    a part of either leg without an occurrence path."""
    L = side == "L"
    a = Asm("leg_left" if L else "leg_right")
    H, K, W, C, D = CR["H"], CR["K"], CR["W"], CR["C"], CR["D"]

    def put(key, Rm, t, sym, comp=None):
        comp = f"{comp or key}_{side}"
        return a.add(key, Rm, t, comp=comp) if L else a.add(key, *mirror(Rm, t, *sym), comp=comp)

    flat = lambda key, p, ang, y0, comp=None: put(key, flat_xz(ang), (p[0], y0 + 3, p[1]), M_FLAT(3), comp)
    piny = lambda key, p, y0, comp: put(key, AX_Y, (p[0], y0, p[1]), M_REV, comp)
    ks = put("servo_st3215", ((-1, 0, 0), (0, 0, 1), (0, 1, 0)), (0, YI, HIPZ), M_Y, "knee_servo")
    hs = put("servo_st3215", ((1, 0, 0), (0, 0, 1), (0, -1, 0)), (BX, YI, HIPZ), M_Y, "hip_servo")
    kh = put("servo_horn_knee", AX_Y, (0, YP, HIPZ), M_REV, "knee_horn")
    hhn = flat("servo_horn_hip", BH, AL, Y_HORN[0], "hip_horn")
    th = flat("thigh", H, TDIR, Y_THIGH[0])
    hl = flat("hip_link", A1, 0.0, Y_SHANK[0])
    sh = flat("shank", K, CR["shank"], Y_SHANK[0])
    cr = flat("crank", H, CR["shank"], Y_CRANK[0])
    pr = flat("push_rod", C, math.degrees(math.atan2(D[1] - C[1], D[0] - C[0])), Y_ROD[0])
    wh = put("wheel_ddsm210", AX_Y, (W[0], Y_SHANK[1], W[1]), M_REV, "wheel")
    p_ks = piny("pin_d3x10", P1, Y_THIGH[0], "knee_stop_pin")
    p_a1 = piny("pin_d4x6p5", A1, Y_THIGH[0], "hip_link_pin_thigh")
    p_a2 = piny("pin_d4x9p5", A2, Y_HORN[0], "hip_link_pin_horn")
    p_k = piny("pin_d6x6p5", K, Y_THIGH[0], "knee_pin")
    p_c = piny("pin_d4x6p5", C, Y_CRANK[0], "rod_pin_crank")
    p_d = piny("pin_d4x10", D, Y_SHANK[0], "rod_pin_shank")
    s = 1 if L else -1
    y = lambda v: s * v
    a.cmds += [
        c("joint.rigid_group", occurrences=[ks, hs]),
        c("joint.rigid_group", occurrences=[kh, cr]),
        c("joint.rigid_group", occurrences=[th, p_ks, p_k]),
        c("joint.rigid_group", occurrences=[hl, p_a1, p_a2]),
        c("joint.rigid_group", occurrences=[pr, p_c, p_d]),
        # hip: the servo turns the thigh 1:1 through the horn arm and the hip link; the stop pins act on the thigh
        rev(f"Hip pivot {side}", ks, th, (0, y(Y_THIGH[0]), HIPZ), limits=HIP_LIM),
        rev(f"Hip servo {side}", hs, hhn, (BX, y(YP), HIPZ), limits=HIP_LIM),
        rev(f"Hip link at horn {side}", hhn, hl, (A2[0], y(Y_SHANK[0]), A2[1])),
        rev(f"Hip link at thigh {side}", hl, th, (A1[0], y(Y_SHANK[0]), A1[1])),
        # knee: the servo turns the shank 1:1 through crank and push rod; the stop is the thigh's pin in the crank's slot
        rev(f"Knee servo {side}", ks, kh, (0, y(YP), HIPZ)),
        rev(f"Knee stop {side}", th, cr, (0, y(Y_CRANK[0]), HIPZ), limits=KNEE_LIM),
        rev(f"Knee {side}", th, sh, (K[0], y(Y_SHANK[0]), K[1])),
        rev(f"Rod at crank {side}", cr, pr, (C[0], y(Y_ROD[0]), C[1])),
        rev(f"Rod at shank {side}", pr, sh, (D[0], y(Y_ROD[0]), D[1])),
        rev(f"Wheel {side}", sh, wh, (W[0], y(Y_SHANK[1]), W[1])),
        *ride_study(f"Ride height {side}", [("", side)]),
        asm_props("CG-A20" if L else "CG-A21", f"{'Left' if L else 'Right'} leg module: hip and knee servos, linkage and hub wheel. Body frame, cruise pose"),
    ]
    return a


ASMS["leg_left"], ASMS["leg_right"] = leg("L"), leg("R")
apath = lambda k: os.path.join(ROOT, "assemblies", k + ".sc")
WY = Y_SHANK[1]                                             # wheel mounting face

# ---- one robot: the body rides up and down on wheels that stay on the ground
rb = Asm("conga_robot")
rb.cmds += [c("component.insert_design", path=apath("chassis"), name="chassis", translate=[0, 0, RIDE], structure=True, flexible=True),
            c("component.insert_design", path=apath("leg_left"), name="leg_left", translate=[0, 0, RIDE], structure=True, flexible=True),
            c("component.insert_design", path=apath("leg_right"), name="leg_right", translate=[0, 0, RIDE], structure=True, flexible=True),
            c("joint.as_built", type="rigid", a="chassis:1", b="leg_left:1", name="Left leg mount", quiet=True),
            c("joint.as_built", type="rigid", a="chassis:1", b="leg_right:1", name="Right leg mount", quiet=True),
            c("occurrence.ground", occurrence="chassis:1", grounded=False),
            c("joint.as_built", type="slider", name="Ride height", a=0, b="chassis:1", at=dict(point=[0, 0, 0], z=[0, 0, 1]), limits=[[60 - RIDE, 165 - RIDE]], quiet=True),
            # each wheel axle is held over its contact point, so the legs fold as the body moves
            rev("Ground contact L", 0, "shank_L:1", (0, WY, RW)),
            rev("Ground contact R", 0, "shank_R:1", (0, -WY, RW)),
            c("motion.study", name="Ride height", steps=105, keys=[dict(joint="Ride height", points=RIDE_KEYS)]),
            asm_props("CG-A00", "Conga robot, one unit, rev G. Ground at z = 0, cruise ride height 120 mm")]
ASMS["conga_robot"] = rb

# ---- two robots, nose to tail: both stand on the same floor, and the wedge seated in the pocket makes the bodies one
# A joint to a part inside a subassembly that is placed twice needs that part's path of occurrence ids. They come from
# joint.list on the pair (the `b` and `b_inside` of each `Ride height`) and stay the same while these scripts do.
ROBOT_1, ROBOT_2, CHASSIS_IN_ROBOT = 2, 196, 63
SEAT = pt(FACE, 0, RIDE + CZ)                               # centre of the leader's pocket mouth
pr2 = Asm("conga_pair")
pr2.cmds += [c("component.insert_design", path=apath("conga_robot"), name="conga_robot", translate=[0, 0, 0], structure=True, flexible=True),
             c("component.insert_design", path=apath("conga_robot"), reuse=True, translate=[PITCH, 0, 0], flexible=True),
             c("occurrence.ground", occurrence="conga_robot:2", grounded=True),
             c("joint.create", type="rigid", name="Coupler lock", flip=True, quiet=True,
               a=dict(occurrence=CHASSIS_IN_ROBOT, path=[ROBOT_1, CHASSIS_IN_ROBOT], point=SEAT, z=[1, 0, 0]),
               b=dict(occurrence=CHASSIS_IN_ROBOT, path=[ROBOT_2, CHASSIS_IN_ROBOT], point=SEAT, z=[1, 0, 0])),
             c("motion.study", name="Chain ride height", steps=105, keys=[dict(joint="Ride height", points=RIDE_KEYS)]),
             asm_props("CG-A01", "Two Conga robots linked nose to tail at 140 mm pitch. conga_robot:1 follows, conga_robot:2 leads")]
ASMS["conga_pair"] = pr2

# ------------------------------------------------------------------ write
if __name__ == "__main__":
    for key, p in PARTS.items():
        os.makedirs(os.path.dirname(p["path"]), exist_ok=True)
        cm = [c("file.new", name=key)] + p["cmds"] + [c("file.save", path=p["path"], overwrite=True)]
        json.dump({"commands": cm}, open(os.path.join(SCRIPTS, f"part_{key}.json"), "w"), indent=1)
    os.makedirs(os.path.join(ROOT, "assemblies"), exist_ok=True)
    for key, a in ASMS.items():
        cm = [c("file.new", name=key)] + a.cmds + [c("file.save", path=apath(key), overwrite=True)]
        json.dump({"commands": cm}, open(os.path.join(SCRIPTS, f"asm_{key}.json"), "w"), indent=1)
    info = dict(parts={k: dict(ref=p["ref"], pn=p["pn"], desc=p["desc"], folder=p["folder"], vol=p["vol"]) for k, p in PARTS.items()},
                kin=dict(ROD=ROD, TDIR=TDIR, ARM_OFF=ARM_OFF, HIP_STOP=HIP_STOP, KNEE_STOP=KNEE_STOP, HIP_LIM=HIP_LIM, KNEE_LIM=KNEE_LIM,
                         LATCH_LIM=LATCH_LIM, cruise=CR, A1=A1, A2=A2, P1=P1, S1=S1, S2=S2,
                         poses={r: pose(r) for r in (60, 90, 120, 150, 165)}))
    json.dump(info, open(os.path.join(SCRIPTS, "_info.json"), "w"), indent=1)
    print(len(PARTS), "parts,", len(ASMS), "assemblies ->", SCRIPTS)
    print(json.dumps(info["kin"], indent=1)[:1500])
