#!/usr/bin/env python3
"""Conga robot rev H (buildable) -> SolidCraft command scripts.

Writes one command script per part and per assembly into build/scripts/.
Each script is a SolidCraft batch ({"commands": [...]}) that makes the design
and saves it under the mech_conga root given on the command line.

    python3 gen_conga.py [ROOT [SCRIPTS]]   (ROOT defaults to the folder above build/, SCRIPTS to build/scripts)

Rev H keeps the rev G architecture and kinematics (conga_robot.py of the rev G CAD pack, kept here as
gen_conga_revG.py) and details it so it can be built: real pivots, fasteners, mounts and bought-part geometry.
Frames: x forward, y left, z up.  Body frame: origin on the hip axis, on the centre plane, at the body floor.
Robot frame = body frame + (0, 0, ride).
"""
import json, math, os, sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(sys.argv[1]) if len(sys.argv) > 1 else os.path.dirname(HERE)
SCRIPTS = os.path.abspath(sys.argv[2]) if len(sys.argv) > 2 else os.path.join(HERE, "scripts")
os.makedirs(SCRIPTS, exist_ok=True)
REV = "H"

# ------------------------------------------------------------------ parameters (mm)
P = dict(
    ride=120.0, body_len_rear=62.0, body_len_front=72.0, body_h=75.0, body_w=82.0, plate_t=3.0,
    hip_above_floor=35.0, hip_servo_dx=26.0, crank=28.0, hip_arm=20.0,
    thigh=80.0, shank=90.0, lever=28.0,
    wheel_d=72.6, wheel_pcd=18.0,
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
BX = P["hip_servo_dx"]
PITCH = P["body_len_front"] + P["body_len_rear"] + P["gap"]

# Bought parts, from the makers' drawings and CAD (see README, "Bought-part data")
SV = dict(  # Feetech ST3215: frame = output axis, on the plane of the four output-face mounting bosses
    near=10.11, far=35.11, half_w=12.36, boss=1.4, body=29.0, ring_r=12.8, ring_h=1.2,
    holes=((8.30, 10.25), (29.00, 10.25)), bump=(9.57, 33.67, 6.72, 2.7),     # x0, x1, half width, height over the body face
    horn_d=19.2, horn_top=3.4, horn_t=2.3, horn_hub_d=10.6, horn_pcd=14.0, stub_d=6.0, stub_len=4.1, mass=55.0)
WH = dict(boss_d=25.0, boss_h=3.7, step=4.5, tyre_w=20.0, cover_d=65.5, holes=3, hole_d=2.3, hole_depth=6.0, mass=260.0)
LS = dict(size=(20.0, 34.0, 23.0), axis_from_end=9.5, horn_d=16.0, horn_proud=3.0, horn_pcd=12.0,
          holes=((8.0, -7.5), (-8.0, -7.5), (8.0, 22.5), (-8.0, 22.5)), mass=21.0)

# Leg stack: planes outboard of the side plate's outer face (p = y - YP on the left side)
PA = (0.4, 3.4)        # hip horn arm, and the horn adapter of the knee column; 0.4 is the servo horn's top face
PB = (5.15, 8.15)      # hip link
PC = (9.9, 12.9)       # thigh
PD = (14.65, 17.65)    # shank
PE = (18.2, 21.2)      # knee crank
PF = (22.45, 25.45)    # push rod
WSP = 5.0              # wheel spacer: the wheel's mounting face stands this far off the shank
PW = PD[1] + WSP
# Pivot hardware: shoulder screw 4 mm / M3 with an ultra-low head, igus GFM-0405-03 flanged bushing
SH_D, SH_HEAD, BUSH = 4.0, (6.0, 1.3), dict(d1=4.0, d2=5.5, d3=9.5, b1=3.0, b2=0.75)
BRG = dict(d=20.0, D=27.0, B=4.0)                     # 6704-2RS thin-section bearing under the thigh
STOP_D = 6.0                                           # hip stop: round M3 standoff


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
    la = math.atan2(W[1] - K[1], W[0] - K[0])            # shank direction = crank direction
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
ARM_OFF = 90.0 - (min(_ta) + max(_ta)) / 2                 # as rev G: the hip drive arms centred on vertical
CR = pose(RIDE)                                           # cruise pose
ROD = math.hypot(CR["D"][0] - CR["C"][0], CR["D"][1] - CR["C"][1])
TDIR = CR["thigh"] % 360
AL = TDIR + ARM_OFF                                        # hip drive arm direction at cruise
RHO0 = (CR["shank"] - CR["thigh"]) % 360                   # shank direction measured from the thigh, at cruise
pol = lambda c, r, a: (c[0] + r * math.cos(math.radians(a)), c[1] + r * math.sin(math.radians(a)))
A1 = pol(CR["H"], P["hip_arm"], AL)
BH = (BX, HIPZ)
A2 = pol(BH, P["hip_arm"], AL)

# End stops, as angles from the cruise pose (deg).
# Hip, rearward: 2 deg past the furthest pose rev G asks for (ride 60, wheel 40 mm back).
# Hip, forward: set by clearance, not by rev G's range. The hip link's waist comes down on the knee column
# (20 mm across) as the thigh swings forward; it keeps HIP_CLEAR of it up to this angle. That drops one corner of
# rev G's range: at ride height 165 the wheel reaches about 25 mm forward, not 40.
LINK_WAIST, COL_D, HIP_CLEAR = 6.0, 20.0, 0.75
_al_max = 180.0 - math.degrees(math.asin((LINK_WAIST / 2 + COL_D / 2 + HIP_CLEAR) / P["hip_arm"]))
HIP_LIM = (min(_ta) - 2.0 - TDIR, _al_max - AL)
STOP_R = 30.0                                              # the hip stops stand this far from the hip axis
_hc = math.degrees(math.asin((16 / 2 + STOP_D / 2) / STOP_R))   # thigh 16 wide meets a round stop
S_LO = pol(CR["H"], STOP_R, TDIR + HIP_LIM[0] - _hc)
S_HI = pol(CR["H"], STOP_R, TDIR + HIP_LIM[1] + _hc)
# Knee: a shoulder screw in the thigh, KS_R from the knee, rides in an arc slot in the shank's knee hub.
KS_R, KS_SLOT = 9.0, SH_D + 0.4
KNEE_RHO = (min(_rh) - 3.0, max(_rh) + 3.0)                # slot ends, as shank-from-thigh angles (rev G's range)
_kc = math.degrees((KS_SLOT - SH_D) / 2 / KS_R)
KNEE_LIM = (KNEE_RHO[0] - _kc - RHO0, KNEE_RHO[1] + _kc - RHO0)
KS_BETA = 180.0 + (KNEE_RHO[0] + KNEE_RHO[1]) / 2          # stop screw direction from the knee, measured from the thigh axis:
#                                                            puts the middle of the slot on the far side of the shank's knee hub

# coupler (latch geometry from latch_fix_check.py of the rev G pack: the corrected yoke)
BY, BZ, TY, TZ, TL = P["wedge"]
PIN_X = XF + P["gap"] + TL / 2
SX = XR + 2 + 24.7 / 2                                     # latch shaft axis, where rev G has it
CB0, CB1 = CZ + 11.3, CZ + 14.3                            # bottom hook plate
CT0, CT1 = TOP - 5.5, TOP - 3.5                            # top hook plate, 2 mm
LZ1 = CT0 - LS["horn_proud"]                               # latch servo's top face: its idler horn carries the top hook
LZ0 = LZ1 - LS["size"][2]
PINL = XR + TL / 2
RP = PINL - SX                                             # lock pins, seen from the latch axis (negative x)
PHI_OPEN, PHI_LOCK = -20.0, 18.0
SPINE_R = 20.0
PL, PWD, PD_ = P["pogo"]
PY = P["pogo_y"]
FACE = PITCH + XR

# ------------------------------------------------------------------ command helpers
r6 = lambda v: round(float(v), 6)
pt = lambda *v: [r6(x) for x in v]


def c(command, **params):
    return {"command": command, "params": params}


def box(x0, x1, y0, y1, z0, z1, op="new", name=None, body=None, targets=None):
    p = dict(length=r6(x1 - x0), width=r6(y1 - y0), height=r6(z1 - z0), corner=pt(x0, y0, z0), operation=op)
    if name: p["name"] = name
    if body: p["body_name"] = body
    if targets: p["targets"] = targets
    return c("solid.box", **p)


def cyl(base, r, h, axis="Z", op="new", name=None, body=None, targets=None):
    p = dict(radius=r6(r), height=r6(h), base=pt(*base), axis=axis, operation=op)
    if name: p["name"] = name
    if body: p["body_name"] = body
    if targets: p["targets"] = targets
    return c("solid.cylinder", **p)


def cone(base, r0, r1, h, axis="Z", op="cut", name=None, body=None, targets=None):
    p = dict(radius=r6(r0), top_radius=r6(r1), height=r6(h), base=pt(*base), axis=axis, operation=op)
    if name: p["name"] = name
    if body: p["body_name"] = body
    if targets: p["targets"] = targets
    return c("solid.cone", **p)


_NAMES = {}


def uniq(name):
    """Feature names must be unique in a design: number the repeats."""
    n = _NAMES.get(name, 0) + 1
    _NAMES[name] = n
    return name if n == 1 else f"{name} {n}"


def hole(x, y, d, z0, z1, name="Hole", targets=None):
    """Round hole along z through z0..z1 (a little over at both ends)."""
    return cyl((x, y, z0 - 0.5), d / 2, z1 - z0 + 1.0, op="cut", name=uniq(name), targets=targets)


def csk(x, y, zface, into, d, dk, name="Countersink", targets=None):
    """90 degree countersink of head diameter dk on the face at zface; `into` is +1 or -1, the way into the part."""
    h = (dk - d) / 2
    return cone((x, y, zface - into * 0.01), dk / 2 + 0.01, d / 2, h + 0.01, axis=[0, 0, into], name=uniq(name), targets=targets)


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

    def done(self):
        out = list(self.cmds)
        if self.ids:
            out.append(c("sketch.constraint.fix", entities=self.ids, fixed=True))
        out += [c("sketch.solve"), c("sketch.finish")]
        return out


def ext(sketch, dist, name, op="new", body=None, **kw):
    p = dict(sketch=sketch, distance=dist, operation=op, name=name, **kw)
    if body: p["body_name"] = body
    return c("solid.extrude", **p)


def prism(name, sk, z0, z1, op="new", body=None, targets=None):
    """Extrude a finished Sketch object's profile from z0 to z1 (sketch on XY at z0)."""
    kw = {}
    if targets: kw["targets"] = targets
    return sk.done() + [ext(sk.name, r6(z1 - z0), name, op=op, body=body, **kw)]


AL3, AL2, ORG, RED = "Al 5052 3 mm", "Al 5052 2 mm", "Al 5052 3 mm, orange anodised", "Al 5052, red anodised"
PETG, TPU = "PETG-CF, 60% infill", "TPU, 60% infill"
MATS = {  # name: (density g/cm3, colour)
    AL3: (2.70, "#ccd1d9"), AL2: (2.70, "#ccd1d9"), ORG: (2.70, "#f78c26"), RED: (2.70, "#f0591a"),
    "Al 5052 2 mm, orange anodised": (2.70, "#f78c26"),
    "Al 6061, red anodised": (2.70, "#f0591a"), "Al 6061": (2.70, "#b8bdc6"),
    "Steel 3 mm": (7.85, "#6f757d"), "Steel, plain": (7.85, "#8a9098"), "Steel, black": (7.85, "#2a2c30"),
    "Steel, stop": (7.85, "#f0591a"), "Brass, plain": (8.5, "#c9a44a"), "iglidur G": (1.46, "#4a4a44"),
    PETG: (0.75, "#333840"), TPU: (0.70, "#80878f"),
}


def finish(bodies, material, part_number, description, kind, mass_g=None, volume=None, colour=None):
    """Material (a lumped density for bought parts), look and design properties."""
    if material in MATS:
        dens, col = MATS[material]
    else:
        dens, col = round(mass_g / (volume / 1000.0), 4), colour
    return [c("material.create", name=material, density_g_cm3=dens, color=col),
            c("material.assign", bodies=bodies, material=material),
            c("document.metadata.set", values=dict(project="Conga", part_number=part_number, revision=REV,
                                                   description=description, material=material, finish=kind))]


PARTS = {}   # key -> dict(folder, cmds, pn, desc, vol)


def part(key, folder, cmds, pn, desc, vol=None, bodies=1, note=""):
    """vol: the volume the part should measure (mm3), where it is easy to state; checked by check_parts.py."""
    _NAMES.clear()
    PARTS[key] = dict(folder=folder, cmds=cmds, pn=pn, desc=desc, vol=vol, bodies=bodies, note=note,
                      path=os.path.join(ROOT, "parts", folder, key + ".sc"))
    return key


# ------------------------------------------------------------------ hardware (own frames: axis +z)
HW = {}      # key -> description, for the BOM


def hw(key, cmds, body, mat, pn, desc, vol=None):
    if key not in PARTS:
        part(key, "hardware", cmds + finish([body], mat, pn, desc, "bought"), pn, desc, vol=vol)
    return key


ROOT_D = {3: 2.5, 2.5: 2.05, 2: 1.6, 2.9: 2.3}      # threads are not drawn: shanks are at the root (tap drill) diameter


def screw_csk(d, L, dk, mat="Steel, black", std="ISO 10642"):
    """Countersunk screw: origin on the head's top face, shank along +z, L overall."""
    dn, d = d, ROOT_D[d]
    k = (dk - d) / 2
    key = f"screw_m{d:g}x{L:g}_csk".replace(".", "p")
    key = f"screw_m{dn:g}x{L:g}_csk".replace(".", "p")
    return hw(key, [cone((0, 0, 0), dk / 2, d / 2, k, op="new", name="Head", body="Screw"),
                    cyl((0, 0, k), d / 2, L - k, op="join", name="Shank")], "Screw", mat,
              f"HW-CSK-M{dn:g}x{L:g}", f"Countersunk socket screw M{dn:g} x {L:g}, {std}. Origin on the head's top face, shank along +z")


def screw_head(d, L, dk, k, kind="button", std="ISO 7380-1", mat="Steel, black", tag="m"):
    """Screw with a head that sits on the surface: origin under the head, shank along +z, head towards -z."""
    key = f"screw_{tag}{d:g}x{L:g}_{kind}".replace(".", "p")
    name = {"m": f"M{d:g}", "st": f"ST{d:g} self-tapping"}[tag]
    return hw(key, [cyl((0, 0, -k), dk / 2, k, name="Head", body="Screw"), cyl((0, 0, 0), ROOT_D[d] / 2, L, op="join", name="Shank")],
              "Screw", mat, f"HW-{kind[:3].upper()}-{tag.upper()}{d:g}x{L:g}",
              f"{kind.capitalize()} head screw {name} x {L:g}, {std}. Origin under the head, shank along +z")


def screw_st_csk(d, L, dk, k):
    key = f"screw_st{d:g}x{L:g}_csk".replace(".", "p")
    dr = ROOT_D[d]
    return hw(key, [cone((0, 0, 0), dk / 2, dr / 2, k, op="new", name="Head", body="Screw"),
                    cyl((0, 0, k), dr / 2, L - k, op="join", name="Shank")], "Screw", "Steel, black",
              f"HW-CSK-ST{d:g}x{L:g}", f"Countersunk self-tapping screw for plastic, {d:g} x {L:g}. Origin on the head's top face, shank along +z")


def shoulder_screw(L):
    """Precision shoulder screw, 4 mm shoulder, M3 thread 4 long, ultra-low head 6 x 1.3.
    Origin at the end of the shoulder (the seat), shoulder and head along +z, thread along -z."""
    key = f"shoulder_screw_d4x{L:g}_m3"
    return hw(key, [cyl((0, 0, 0), SH_D / 2, L, name="Shoulder", body="Shoulder screw"),
                    cyl((0, 0, L), SH_HEAD[0] / 2, SH_HEAD[1], op="join", name="Head"),
                    cyl((0, 0, -4), 1.25, 4, op="join", name="Thread")], "Shoulder screw", "Steel, plain",
              f"HW-SHS-4x{L:g}", f"Shoulder screw, 4 mm shoulder x {L:g}, M3 thread x 4, ultra-low head 6 x 1.3. Origin at the shoulder seat, head along +z")


def bushing():
    b = BUSH
    return hw("bushing_gfm_0405_03", [cyl((0, 0, 0), b["d3"] / 2, b["b2"], name="Flange", body="Bushing"),
                                      cyl((0, 0, b["b2"]), b["d2"] / 2, b["b1"] - b["b2"], op="join", name="Sleeve"),
                                      cyl((0, 0, -0.5), b["d1"] / 2, b["b1"] + 1, op="cut", name="Bore")], "Bushing", "iglidur G",
              "HW-GFM-0405-03", "igus iglidur G flanged bushing GFM-0405-03: 4 x 5.5 x 3, flange 9.5 x 0.75. Origin on the flange face, sleeve along +z")


def ring(key, d_in, d_out, h, mat, pn, desc, body="Ring"):
    return hw(key, [cyl((0, 0, 0), d_out / 2, h, name="Ring", body=body), cyl((0, 0, -0.5), d_in / 2, h + 1, op="cut", name="Bore")],
              body, mat, pn, desc + ". Origin on one face, axis +z", vol=math.pi / 4 * (d_out ** 2 - d_in ** 2) * h)


washer_m3 = lambda: ring("washer_m3_shim_1p0", 3.0, 6.0, 1.0, "Steel, plain", "HW-SHIM-3x6x1", "Shim ring 3 x 6 x 1.0, DIN 988", "Washer")
washer_m3_half = lambda: ring("washer_m3_shim_0p5", 3.0, 6.0, 0.5, "Steel, plain", "HW-SHIM-3x6x0.5", "Shim ring 3 x 6 x 0.5, DIN 988", "Washer")
spacer_d = lambda: ring("spacer_m4_d6x4", 4.3, 6.0, 4.0, "Steel, plain", "HW-SPC-6x4.3x4", "Round spacer 6 OD x 4.3 bore x 4 long", "Spacer")
bearing = lambda: ring("bearing_6704_2rs", BRG["d"], BRG["D"], BRG["B"], "Steel, plain", "HW-6704-2RS", "Thin-section ball bearing 6704-2RS, 20 x 27 x 4", "Bearing")
nut_m3 = lambda: ring("nut_m3", 3.0, 5.5, 2.4, "Steel, black", "HW-NUT-M3", "Hex nut M3, ISO 4032 (drawn round, 5.5 across flats)", "Nut")
nut_m2 = lambda: ring("nut_m2", 2.0, 4.0, 1.6, "Steel, black", "HW-NUT-M2", "Hex nut M2, ISO 4032 (drawn round, 4 across flats)", "Nut")
nut_m25 = lambda: ring("nut_m2p5", 2.5, 5.0, 2.0, "Steel, black", "HW-NUT-M2.5", "Hex nut M2.5, ISO 4032 (drawn round, 5 across flats)", "Nut")


def standoff(d, L, thread, mat="Steel, stop", tag=""):
    key = f"standoff_m{thread:g}_d{d:g}x{L:g}".replace(".", "p")
    return ring(key, thread, d, L, mat, f"HW-STO-M{thread:g}x{L:g}{tag}", f"Round standoff, M{thread:g} female both ends, {d:g} across x {L:g} long", "Standoff")


CSK3 = lambda L: screw_csk(3, L, 6.0, std="ISO 10642 (head drawn 6.0)")
CSK2 = lambda L: screw_csk(2, L, 3.8)
CSK25 = lambda L: screw_csk(2.5, L, 4.7)
BTN3 = lambda L: screw_head(3, L, 5.7, 1.65)
PAN25 = lambda L: screw_head(2.5, L, 4.5, 1.5, kind="pan", std="ISO 7045")
PAN3 = lambda L: screw_head(3, L, 5.6, 2.4, kind="pan", std="ISO 7045")


# ------------------------------------------------------------------ flat (laser-cut) part builder
def flat_part(body, t, adds, cuts):
    """A plate lying on XY, z = 0..t.  adds: ("slot", p0, p1, w) | ("disc", (x, y), r) | ("poly", pts) | ("rect", p0, p1)
    cuts: ("hole", (x, y), d) | ("csk", (x, y), d, dk, face) with face 0 (z = 0) or 1 (z = t) | ("rect", p0, p1)
          | ("slot", p0, p1, w) | ("arc", centre, start, sweep, w) | ("poly", pts)"""
    cm, first = [], True
    for a in adds:
        op, bn = ("new", body) if first else ("join", None)
        if a[0] == "disc":
            cm.append(cyl((a[1][0], a[1][1], 0), a[2], t, op=op, name=uniq("Disc"), body=bn))
        elif a[0] == "rect":
            cm.append(box(a[1][0], a[2][0], a[1][1], a[2][1], 0, t, op=op, name=uniq("Plate"), body=bn))
        else:
            sk = Sketch(uniq("Outline"))
            sk.slot(a[1], a[2], a[3]) if a[0] == "slot" else sk.poly(a[1])
            cm += sk.done() + [ext(sk.name, t, uniq("Blank"), op=op, body=bn)]
        first = False
    for q in cuts:
        if q[0] == "hole":
            cm.append(hole(q[1][0], q[1][1], q[2], 0, t))
        elif q[0] == "csk":
            cm.append(hole(q[1][0], q[1][1], q[2], 0, t))
            cm.append(csk(q[1][0], q[1][1], t if q[4] else 0, -1 if q[4] else 1, q[2], q[3]))
        elif q[0] == "rect":
            cm.append(box(q[1][0], q[2][0], q[1][1], q[2][1], -0.5, t + 0.5, op="cut", name=uniq("Window")))
        else:
            sk = Sketch(uniq("Cut outline"))
            if q[0] == "slot": sk.slot(q[1], q[2], q[3])
            elif q[0] == "arc": sk.arc_slot(q[1], q[2], q[3], q[4])
            else: sk.poly(q[1])
            cm += sk.done() + [ext(sk.name, t, uniq("Cut"), op="cut")]
    return cm


M3C, M3TAP, M3CSK = 3.4, 2.5, 6.3          # M3 clearance hole, tap drill, countersink diameter
BUSH_BORE = BUSH["d2"]

# Where the body's screws go (body frame x, z on the side plates; y, z on the end plates)
SERVO_AX = {"knee": (0.0, -1), "hip": (BX, +1)}             # output axis x, and which way the case runs
TRAY_SCREWS = [(-20.0, 10.0), (60.0, 10.0)]
COVER_SCREWS = [(-25.0, 67.0), (10.0, 67.0), (50.0, 67.0)]
POST_X, POST_Y = -56.0, 34.25
POST_SIDE_Z, POST_REAR_Z = (20.0, 56.0), (10.0, 44.0)
FASCIA_TRAY = [(-18.0, 10.0), (18.0, 10.0)]
FASCIA_COVER = [(12.0, 68.0), (30.0, 68.0)]
NOSE_SCREWS = [(-8.0, 12.0), (8.0, 12.0)]
TOF_C, TOF_TILT = (70.0, -16.5, 49.4), 15.0                 # ToF board centre and tilt (top forward)
CAM_Y, CAM_Z = 19.5, 47.0                                    # colour camera lens axis
CAM_HOLES = [(CAM_Y - 10.5, CAM_Z), (CAM_Y + 10.5, CAM_Z), (CAM_Y - 10.5, CAM_Z + 12.5), (CAM_Y + 10.5, CAM_Z + 12.5)]


def servo_holes(which):
    ax, s = SERVO_AX[which]
    return [(ax + s * hx, HIPZ + sg * hy) for hx, hy in SV["holes"] for sg in (1, -1)]


def side_plate(hand):
    """hand 'left' or 'right'. The two plates share one outline; the countersinks are on opposite faces.
    Local x = body x, local y = body z. Local z = 0 is the outer face of the left plate and the inner face of the right one."""
    out, inn = (0, 1) if hand == "left" else (1, 0)
    prof = [(XR, 8), (XR + 8, 0), (XF - 8, 0), (XF, 8), (XF, 40), (XF + 4, TOP - 2), (XF + 2, TOP), (XR + 8, TOP), (XR, TOP - 8)]
    cuts = []
    for which, (ax, s) in SERVO_AX.items():
        b0, b1, bw = SV["bump"][0] - 1.5, SV["bump"][1] + 0.6, SV["bump"][2] + 0.6
        cuts.append(("hole", (ax, HIPZ), SV["horn_d"] + 1.8))                       # the horn turns in the plate
        cuts.append(("rect", (min(ax + s * b0, ax + s * b1), HIPZ - bw), (max(ax + s * b0, ax + s * b1), HIPZ + bw)))  # label bump
        cuts += [("csk", h, 2.2, 3.9, out) for h in servo_holes(which)]
    cuts += [("csk", h, M3C, M3CSK, out) for h in TRAY_SCREWS + COVER_SCREWS + [(POST_X, z) for z in POST_SIDE_Z]]
    cuts += [("csk", s_, M3C, M3CSK, inn) for s_ in (S_LO, S_HI)]
    return flat_part("Side plate", T, [("poly", prof)], cuts)


for hand, pn in (("left", "CG-101L"), ("right", "CG-101R")):
    part(f"side_plate_{hand}", "laser_al", side_plate(hand) + finish(["Side plate"], AL3, pn,
         f"Side plate, {hand}. One outline for both hands; countersinks on the outer face (servo, structure) and inner face (hip stops). Local x = body x, local y = body z", "laser cut, countersunk"),
         pn, f"Side plate, {hand}")

part("rear_plate", "laser_al", flat_part("Rear plate", 2, [("rect", (-YI, 2), (YI, TOP - 3))], [
     ("rect", (-17.1, CZ - 13.1), (17.1, CB1 + 0.3)),                                           # pocket, and room for the bottom hook's lobe
     ("rect", (PY - PWD / 2 - 0.2, CZ - PL / 2 - 0.2), (PY + PWD / 2 + 0.2, CZ + PL / 2 + 0.2)),  # link connector
     ("rect", (-8, CT0 - 0.3), (8, TOP)),                                                        # roof lock pin and top hook
     ] + [("hole", (s * POST_Y, z), M3C) for s in (1, -1) for z in POST_REAR_Z])
     + finish(["Rear plate"], AL2, "CG-102", "Rear plate. Local x = body y, local y = body z, local z = 0 is the outer face", "laser cut"),
     "CG-102", "Rear plate")

_notch_y1 = TOF_C[1] + 19 + 1.0
part("front_fascia", "laser_al", flat_part("Front fascia", 2, [("rect", (-YI, 2), (YI, TOP))], [
     ("rect", (-YI - 0.5, 40), (_notch_y1, TOP + 0.5)),                                          # the depth camera looks out through this notch
     ("rect", (_notch_y1 - 1, TOP - 3.1), (8.3, TOP + 0.5)),                                      # the roof tab passes over the fascia
     ("hole", (CAM_Y, CAM_Z), 12.5)]
     + [("hole", h, M3C) for h in FASCIA_TRAY + NOSE_SCREWS + FASCIA_COVER]
     + [("csk", h, 2.2, 3.9, 1) for h in CAM_HOLES])
     + finish(["Front fascia"], AL2, "CG-103", "Front fascia, full height, with the depth camera notch and the colour camera holes. Local x = body y, local y = body z, local z = 0 is the inner face", "laser cut, countersunk"),
     "CG-103", "Front fascia")

TAB_X0 = 54.0                                              # rear end of the roof tab
TAB_SCREWS = [(x - PIN_X, y) for x in (58.0, 66.0) for y in (-4.5, 4.5)]
part("top_tab", "laser_al", flat_part("Top tab", 3, [("rect", (TAB_X0 - PIN_X, -8), (5, 8))],
     [("hole", (0, 0), P["latch_pin_d"])] + [("csk", h, M3C, M3CSK, 1) for h in TAB_SCREWS])
     + finish(["Top tab"], RED, "CG-104", "Roof tab. The roof lock pin presses into the 5 mm hole. Origin on the pin axis, under the tab", "laser cut, countersunk"),
     "CG-104", "Roof tab")


# ---- latch yoke: two hook plates, drawn as they stand when locked (the corrected yoke of latch_fix_check.py)
def hook_plate(body, t, csk_face, horn_face):
    lk = PHI_LOCK
    lobe = [pol((0, 0), r, a) for r, aa in ((14.0, range(125, 179, 6)), (10.0, range(178, 124, -6))) for a in [x + lk for x in aa]]
    arm_dir = 270 + lk
    ux, uy = math.cos(math.radians(arm_dir)), math.sin(math.radians(arm_dir))
    arm = [(-2.5 * -uy, -2.5 * ux), (2.5 * -uy, 2.5 * ux), (2.5 * -uy + 21.5 * ux, 2.5 * ux + 21.5 * uy), (-2.5 * -uy + 21.5 * ux, -2.5 * ux + 21.5 * uy)]
    seat, mouth = 180.0, 180.0 + (PHI_LOCK - PHI_OPEN)                        # the pin sits at 180 deg when locked
    rp = abs(RP)
    horn = [pol((0, 0), LS["horn_pcd"] / 2, a) for a in (-45, 0, 45, 90)]
    return flat_part(body, t, [("disc", (0, 0), 11.0), ("poly", lobe), ("poly", arm)], [
        ("arc", (0, 0), pol((0, 0), rp, seat), mouth - seat, 5.8),                                # the pin's path as the yoke turns
        ("slot", pol((0, 0), rp, mouth), pol((0, 0), rp + 7.8, mouth), 5.8),                      # the mouth it enters by when open
        ("hole", (0, 0), 6.0),
        ("csk", pol((0, 0), SPINE_R, arm_dir), M3C, M3CSK, csk_face) if csk_face is not None else ("hole", pol((0, 0), SPINE_R, arm_dir), M3C),
        ] + [("csk", h, 2.2, 3.9, horn_face) for h in horn])


part("yoke_bottom", "laser_al", hook_plate("Bottom hook", 3, 0, 0) + finish(["Bottom hook"], ORG, "CG-105",
     "Latch yoke, bottom hook: catches the wedge's lock pin. Drawn locked. Origin on the latch axis, bottom face", "laser cut, countersunk"), "CG-105", "Latch hook, bottom")
part("yoke_top", "laser_al", hook_plate("Top hook", 2, None, 1) + finish(["Top hook"], "Al 5052 2 mm, orange anodised", "CG-106",
     "Latch yoke, top hook: catches the roof lock pin. Drawn locked. Origin on the latch axis, bottom face", "laser cut, countersunk"), "CG-106", "Latch hook, top")

SPINE_SLOT = (270 + PHI_OPEN, 270 + PHI_LOCK)                 # the spine's travel: the slot ends are the latch's end stops
LSP_X = (XR + 2, -36.0)
part("latch_servo_plate", "laser_al", flat_part("Latch servo plate", 2, [("rect", (LSP_X[0], -YI), (LSP_X[1], YI))], [
     ("hole", (SX, 0), LS["horn_d"] + 2.0),
     ("arc", (SX, 0), pol((SX, 0), SPINE_R, SPINE_SLOT[0]), SPINE_SLOT[1] - SPINE_SLOT[0], 6.6),
     ] + [("csk", (SX + hx, hy), 2.2, 3.9, 1) for hx, hy in LS["holes"]] + [("hole", (POST_X, s * POST_Y), M3C) for s in (1, -1)])
     + finish(["Latch servo plate"], AL2, "CG-107", "Latch servo plate: the servo hangs under it, and the arc slot's ends stop the yoke open and locked. Body x and y; local z = 0 is the underside", "laser cut, countersunk"),
     "CG-107", "Latch servo plate")

# ---- leg links
A1L = pol((0, 0), P["hip_arm"], ARM_OFF)                       # on the thigh, from the hip
KSL = pol((P["thigh"], 0), KS_R, KS_BETA)                      # knee stop screw, on the thigh
part("thigh", "laser_al", flat_part("Thigh", 3, [("slot", (0, 0), (P["thigh"], 0), 16), ("disc", (0, 0), BRG["D"] / 2 + 2.0),
     ("disc", (P["thigh"], 0), 12.5), ("slot", (0, 0), A1L, 9)],
     [("hole", (0, 0), BRG["D"]), ("hole", A1L, M3TAP), ("hole", (P["thigh"], 0), M3TAP), ("hole", KSL, M3TAP)])
     + finish(["Thigh"], AL3, "CG-201", "Thigh. 27 mm bore for the hip bearing; tapped M3 at the hip link pin, the knee and the knee stop. Origin at the hip, +x to the knee", "laser cut, tapped"),
     "CG-201", "Thigh")
_ks0 = KS_BETA - KNEE_RHO[1]
part("shank", "laser_al", flat_part("Shank", 3, [("slot", (0, 0), (P["shank"], 0), 14), ("disc", (0, 0), 13.0), ("disc", (P["shank"], 0), 13.0)],
     [("hole", (0, 0), BUSH_BORE), ("arc", (0, 0), pol((0, 0), KS_R, _ks0), KNEE_RHO[1] - KNEE_RHO[0], KS_SLOT), ("hole", (P["lever"], 0), M3TAP)]
     + [("hole", pol((P["shank"], 0), P["wheel_pcd"] / 2, a), 3.2) for a in (0, 120, 240)])
     + finish(["Shank"], AL3, "CG-202", "Shank. Bushing bore and knee stop slot at the knee, tapped M3 for the push rod pin, three holes for the wheel. Origin at the knee, +x to the wheel", "laser cut, tapped"),
     "CG-202", "Shank")
_h45 = [pol((0, 0), SV["horn_pcd"] / 2, a) for a in (45, 135, 225, 315)]
_h90 = [pol((0, 0), SV["horn_pcd"] / 2, a) for a in (0, 90, 180, 270)]
part("crank", "laser_al", flat_part("Crank", 3, [("slot", (0, 0), (P["crank"], 0), 10), ("disc", (0, 0), 11.0)],
     [("csk", h, M3C, M3CSK, 0) for h in _h45] + [("hole", (P["crank"], 0), M3TAP)])
     + finish(["Crank"], ORG, "CG-203", "Knee crank. Four countersunk holes clamp it onto the knee column; tapped M3 for the push rod pin. Origin on the hip axis, +x to the push rod, local z = 0 outboard", "laser cut, countersunk, tapped"),
     "CG-203", "Knee crank")
part("push_rod", "laser_al", flat_part("Push rod", 3, [("slot", (0, 0), (ROD, 0), 10)], [("hole", (0, 0), BUSH_BORE), ("hole", (ROD, 0), BUSH_BORE)])
     + finish(["Push rod"], ORG, "CG-204", "Knee push rod, a bushing bore at each end. Origin at the crank pin, +x to the shank pin", "laser cut, reamed"), "CG-204", "Knee push rod")
part("hip_link", "laser_al", flat_part("Hip link", 3, [("slot", (0, 0), (BX, 0), LINK_WAIST), ("disc", (0, 0), 5.0), ("disc", (BX, 0), 5.0)],
     [("hole", (0, 0), BUSH_BORE), ("hole", (BX, 0), BUSH_BORE)])
     + finish(["Hip link"], ORG, "CG-205", "Hip drive link, waisted to pass the knee column, a bushing bore at each end. Origin at the thigh pin, +x to the horn arm pin", "laser cut, reamed"), "CG-205", "Hip drive link")
part("hip_arm", "laser_al", flat_part("Hip arm", 3, [("disc", (0, 0), 10.0), ("slot", (0, 0), (P["hip_arm"], 0), 10)],
     [("hole", (0, 0), 6.5)] + [("csk", h, M3C, M3CSK, 0) for h in _h45] + [("hole", (P["hip_arm"], 0), M3TAP)])
     + finish(["Hip arm"], ORG, "CG-206", "Hip drive arm: bolts onto the hip servo's horn, tapped M3 for the link pin. Origin on the servo axis, +x to the link pin, local z = 0 outboard", "laser cut, countersunk, tapped"),
     "CG-206", "Hip drive arm")
part("horn_adapter", "laser_al", flat_part("Horn adapter", 3, [("disc", (0, 0), COL_D / 2)],
     [("hole", (0, 0), 6.5)] + [("csk", h, M3C, M3CSK, 0) for h in _h90] + [("hole", h, M3TAP) for h in _h45])
     + finish(["Horn adapter"], "Steel 3 mm", "CG-207", "Horn adapter, 3 mm steel: four countersunk screws hold it on the knee servo's horn, four tapped M3 holes take the knee column's screws. Local z = 0 outboard", "laser cut, countersunk, tapped"),
     "CG-207", "Horn adapter")

# ---- turned parts of the knee column (local z = 0 sits on the horn adapter, +z outboard)
HUB_BODY = (PC[0] + PC[1]) / 2 - BRG["B"] / 2 - 1.0 - PA[1]       # up to the shoulder under the bearing
HUB_TOP = PA[1] + HUB_BODY + 1.0 + BRG["B"]                        # p of the bearing's outer face
part("knee_hub", "machined", [cyl((0, 0, 0), COL_D / 2, HUB_BODY, name="Body", body="Knee hub"),
     cyl((0, 0, HUB_BODY), 11.5, 1.0, op="join", name="Shoulder"),
     cyl((0, 0, HUB_BODY + 1.0), BRG["d"] / 2, BRG["B"] - 0.05, op="join", name="Bearing journal"),
     hole(0, 0, 7.0, 0, HUB_BODY + 1 + BRG["B"], "Centre bore")] + [hole(h[0], h[1], M3C, 0, HUB_BODY + 1 + BRG["B"], "Screw hole") for h in _h45]
     + finish(["Knee hub"], "Al 6061", "CG-401", "Knee hub, turned: carries the hip bearing between the knee servo's horn and the crank. Journal 20 g6. Local z = 0 on the horn adapter", "turned, drilled"),
     "CG-401", "Knee hub")
part("hub_cap", "machined", [cyl((0, 0, 0), 10.75, PE[0] - HUB_TOP, name="Ring", body="Hub cap"),
     hole(0, 0, 7.0, 0, PE[0] - HUB_TOP, "Centre bore")] + [hole(h[0], h[1], M3C, 0, PE[0] - HUB_TOP, "Screw hole") for h in _h45]
     + finish(["Hub cap"], "Al 6061", "CG-402", "Hub cap, turned ring: clamps the hip bearing's inner ring under the crank. Local z = 0 on the bearing", "turned, drilled"),
     "CG-402", "Hub cap")


# ------------------------------------------------------------------ printed parts (drawn in body position)
INS3, INS3S = 4.0, 5.0                     # heat-set insert M3: hole diameter; hole depth for the short (4 mm) insert
INS3L = 6.7                                # hole depth for the standard 5.7 mm insert
PI_C, PI_TOP = (16.5, 0.0), TOP - 3 - 20.0                 # Pi 5 board centre; its top face hangs 20 mm under the cover
PI_HOLES = [(PI_C[0] - 42.5 + dx, dy) for dx in (3.5, 61.5) for dy in (-24.5, 24.5)]
IMU_C = (20.0, 0.0)
TOFB_SCREWS = [(65.0, -10.0), (65.0, -19.0)]


def yhole(x, z, y_from, depth, d, name):
    """Hole along y, drilled from the face at y_from towards the centre plane."""
    s = -1 if y_from > 0 else 1
    return cyl((x, y_from - s * 0.01, z), d / 2, depth, axis=[0, s, 0], op="cut", name=uniq(name))


def xhole(y, z, x_from, into, depth, d, name):
    return cyl((x_from - into * 0.01, y, z), d / 2, depth, axis=[into, 0, 0], op="cut", name=uniq(name))


def zhole(x, y, z_from, into, depth, d, name):
    return cyl((x, y, z_from - into * 0.01), d / 2, depth, axis=[0, 0, into], op="cut", name=uniq(name))


cover = [box(XR + 2, XF - 2, -YI, YI, TOP - 3, TOP, name="Cover", body="Top cover"),
         box(-34, -31, -20, 20, TOP - 4, TOP + 1, op="cut", name="Vent"),
         c("solid.pattern.rectangular", features=["Vent"], dir1=[1, 0, 0], count1=6, spacing1=7, name="Vents"),
         box(XR + 1.9, XR + 13, -9, 9, TOP - 3.1, TOP + 0.1, op="cut", name="Latch notch"),
         box(SX - 10, SX + 10, -25, -14, TOP - 3.1, TOP - 1.2, op="cut", name="Spine screw pocket"),
         box(-34, 56, 32, YI, 64, TOP - 3, op="join", name="Left rib"), box(-34, 56, -YI, -32, 64, TOP - 3, op="join", name="Right rib"),
         box(TAB_X0 - 2, XF - 2, -22, 34, 64, TOP - 3, op="join", name="Front boss"),
         box(TAB_X0 - 0.1, XF - 1.9, -8.2, 8.2, TOP - 3.05, TOP + 0.1, op="cut", name="Roof tab recess"),
         box(XF - 3, XF - 1.9, -22.1, TOF_C[1] + 20, 63.9, TOP - 3, op="cut", name="Depth camera relief")]
cover += [cyl((IMU_C[0], s * 7.0, TOP - 6), 3.0, 3.0, op="join", name=uniq("IMU boss")) for s in (1, -1)]
cover += [zhole(IMU_C[0], s * 7.0, TOP - 6, 1, 3.0, 2.1, "IMU screw pilot") for s in (1, -1)]
for (x, y) in PI_HOLES:
    cover += [hole(x, y, 2.7, TOP - 3, TOP, "Pi standoff hole"), csk(x, y, TOP, -1, 2.7, 5.0, "Pi screw countersink")]
cover += [yhole(x, z, s * YI, INS3S, INS3, "Side insert hole") for (x, z) in COVER_SCREWS for s in (1, -1)]
cover += [zhole(PIN_X + x, y, TOP - 3, -1, INS3L, INS3, "Tab insert hole") for (x, y) in TAB_SCREWS]
cover += [xhole(y, z, XF - 2, -1, INS3L, INS3, "Fascia insert hole") for (y, z) in FASCIA_COVER]
cover += [zhole(x, y, 64, 1, INS3S, INS3, "Bracket insert hole") for (x, y) in TOFB_SCREWS]
part("top_cover", "printed", cover + finish(["Top cover"], PETG, "CG-301",
     "Top cover: side ribs and front boss with heat-set inserts; carries the Pi 5, the IMU and the depth camera bracket. Body position", "FDM print, inserts"), "CG-301", "Top cover")

tray = [box(-31.4, XF - 2, -YI, YI, 0, 21, name="Tray", body="Belly tray"), box(-29.4, XF - 4, -YI + 2, YI - 2, 2, 21.1, op="cut", name="Hollow")]
for (x, z) in TRAY_SCREWS:
    for s in (1, -1):
        y0, y1 = (32.5, 36.05) if s > 0 else (-36.05, -32.5)
        tray += [box(x - 4, x + 4, y0, y1, z - 4, z + 4, op="join", name=uniq("Side boss")), yhole(x, z, s * YI, INS3S, INS3, "Side insert hole")]
for (y, z) in FASCIA_TRAY:
    tray += [box(63.5, XF - 3.95, y - 4, y + 4, z - 4, z + 4, op="join", name=uniq("Front boss")), xhole(y, z, XF - 2, -1, 6.4, INS3, "Front insert hole")]
tray += [xhole(y, z, XF - 2, -1, 3.0, M3C, "Nose screw hole") for (y, z) in NOSE_SCREWS]
part("belly_tray", "printed", tray + finish(["Belly tray"], PETG, "CG-302",
     "Belly tray for the 5S pack: the lower cross member, with inserts for the side plates and the fascia. Body position", "FDM print, inserts"), "CG-302", "Belly tray")


def frustum_sketches(tag, x0, length, grow):
    a = Sketch(f"{tag} mouth", plane="YZ", offset=x0).rect((-(BY + grow) / 2, CZ - (BZ + grow) / 2), ((BY + grow) / 2, CZ + (BZ + grow) / 2)).done()
    b = Sketch(f"{tag} tip", plane="YZ", offset=x0 + length).rect((-(TY + grow) / 2, CZ - (TZ + grow) / 2), ((TY + grow) / 2, CZ + (TZ + grow) / 2)).done()
    return a + b


POST = (XR + 2, -52.0, 30.5, YI)             # x0, x1, |y| inner, |y| outer of each rear corner post
rear = [box(XR + 2, -31.6, -YI + 0.2, YI - 0.2, 0, 2.4, name="Floor", body="Rear module"),
        box(XR, XR + TL + 2, -17, 17, CZ - 13, CZ + 11, op="join", name="Socket block"),
        box(XR + 2, XR + TL + 2, -17, 17, 2.4, CZ - 13, op="join", name="Socket foot"),
        box(POST[0], POST[1], POST[2], POST[3], 2.4, LZ1, op="join", name="Left post"),
        box(POST[0], POST[1], -POST[3], -POST[2], 2.4, LZ1, op="join", name="Right post")]
rear += frustum_sketches("Pocket", XR - 0.1, TL + 0.3, 0.6)
rear += [c("solid.loft", sections=[{"sketch": "Pocket mouth"}, {"sketch": "Pocket tip"}], operation="cut", name="Wedge pocket"),
         box(XR - 0.1, XR + TL / 2 + 3.2, -3.0, 3.0, CZ + TZ / 2 - 1, CZ + 11.1, op="cut", name="Lock pin slot")]
for s in (1, -1):
    rear += [yhole(POST_X, z, s * YI, INS3L, INS3, "Side insert hole") for z in POST_SIDE_Z]
    rear += [xhole(s * POST_Y, z, XR + 2, 1, INS3L, INS3, "Rear insert hole") for z in POST_REAR_Z]
    rear.append(zhole(POST_X, s * POST_Y, LZ1, -1, INS3L, INS3, "Top insert hole"))
part("rear_module", "printed", rear + finish(["Rear module"], PETG, "CG-303",
     "Rear module: coupler pocket, rear floor and two corner posts with inserts for the side plates, rear plate and latch servo plate. Body position. TPU lip not modelled", "FDM print, inserts"),
     "CG-303", "Rear module")

part("pogo_pedestal", "printed", [box(XF, FACE - PD_, PY - 5, PY + 5, CZ - 12, CZ + 12, name="Pedestal", body="Pogo pedestal")]
     + finish(["Pogo pedestal"], PETG, "CG-304", "Pedestal under the male link connector, bonded to the fascia. Body position", "FDM print"), "CG-304", "Pogo pedestal", vol=480.0)
part("bumpers", "printed", [box(XF + 0.05, XF + 2.5, -YP, -15, 0, 6, name="Front right", body="Bumper front right"),
     box(XF + 0.05, XF + 2.5, 15, 22, 0, 6, name="Front left", body="Bumper front left"),
     box(XR - 2.5, XR - 0.05, -YP, YP, 0, 6, name="Rear", body="Bumper rear")]
     + finish(["Bumper front right", "Bumper front left", "Bumper rear"], TPU, "CG-305", "Three bumper strips, bonded on. Body position", "FDM print"),
     "CG-305", "Bumper set", bodies=3)
MS = 18.0
aruco = [box(-0.5, 0, -MS, MS, -MS, MS, name="White field", body="Marker white"),
         box(-0.8, -0.5, -MS + 2, MS - 2, -MS + 2, MS - 2, name="Black field", body="Marker black")]
for i, (cy, cz_) in enumerate(((0, 8), (8, 0), (-8, -8), (0, -8))):
    aruco.append(box(-1, -0.5, cy - 4, cy + 4, cz_ - 4, cz_ + 4, op="cut", name=f"Cell {i + 1}", targets=["Marker black"]))
aruco += [c("material.create", name="Marker white", density_g_cm3=1.25, color="#f7f7f7"), c("material.assign", bodies=["Marker white"], material="Marker white"),
          c("material.create", name="Marker black", density_g_cm3=1.25, color="#1a1c21"), c("material.assign", bodies=["Marker black"], material="Marker black"),
          c("document.metadata.set", values=dict(project="Conga", part_number="CG-306", revision=REV, description="ArUco docking marker, 36 mm, bonded to the rear plate. Origin at the centre of its back face, normal along -x", material="Printed marker", finish="print"))]
part("aruco_marker", "printed", aruco, "CG-306", "ArUco marker", bodies=2)

# depth camera bracket: hangs under the cover's front boss; a rail and two bars behind the tilted board
_ct, _st = math.cos(math.radians(TOF_TILT)), math.sin(math.radians(TOF_TILT))
tof_xz = lambda n, u: (TOF_C[0] + n * _ct + u * _st, TOF_C[2] + u * _ct - n * _st)     # board frame (n forward, u up) -> body x, z
TOF_BACK = -1.67 / 2                                                                     # the board's back face
TOFB_GAP, TOFB_T = 1.0, 2.0                                                              # pad height off the board, bar thickness


def tof_bar(name, u0, u1, y0, y1, gap=TOFB_GAP, t=TOFB_T, op="join"):
    n0, n1 = TOF_BACK - gap - t, TOF_BACK - gap
    sk = Sketch(uniq(name + " outline"), plane="XZ", offset=y0)
    sk.poly([(x, -z) for (x, z) in (tof_xz(n0, u0), tof_xz(n1, u0), tof_xz(n1, u1), tof_xz(n0, u1))])
    return sk.done() + [ext(sk.name, r6(y1 - y0), uniq(name), op=op)]


def tof_pad(u, v, gap=TOFB_GAP):
    x, z = tof_xz(TOF_BACK - gap - 0.01, u)
    return [cyl((x, TOF_C[1] + v, z), 3.0, gap + 0.01, axis=[_ct, 0, -_st], op="join", name=uniq("Pad")),
            cyl((x - 2.0 * _ct, TOF_C[1] + v, z + 2.0 * _st), 1.05, gap + 2.1, axis=[_ct, 0, -_st], op="cut", name=uniq("Screw pilot"))]


_yl = TOF_C[1] - 15.0
TOP_GAP = 3.4                                              # the ribbon connector on the back of the board is 3 mm deep
tofb = [box(60, XF - 4, _yl - 3.5, TOF_C[1] + 18.5, 61, 64, name="Flange", body="ToF bracket"),          # stops short of the ribbon connector
        box(XF - 4, XF - 0.5, _yl - 3.5, _yl + 3.5, 61, 64, op="join", name="Flange finger")]
tofb += tof_bar("Rail", -17.5, 18.0, _yl - 3.5, _yl + 3.5)
tofb += tof_bar("Bottom bar", -18.0, -12.0, _yl - 3.5, TOF_C[1] + 18.5)
TOF_MOUNT = [(-15.0, -15.0), (-15.0, 15.0), (15.0, -15.0)]     # (u, v) of the three board holes used; the fourth is behind the ribbon connector
for (u, v) in TOF_MOUNT:
    tofb += tof_pad(u, v)
tofb += [hole(x, y, M3C, 61, 64, "Screw hole") for (x, y) in TOFB_SCREWS]
part("tof_bracket", "printed", tofb + finish(["ToF bracket"], PETG, "CG-307",
     "Depth camera bracket: screws up into the cover's front boss and holds the board tilted 15 degrees on three of its four holes. Body position", "FDM print"), "CG-307", "Depth camera bracket")

_wsp = [cyl((0, 0, 0), WH["boss_d"] / 2, WSP, name="Disc", body="Wheel spacer"), hole(0, 0, 13.5, 0, WSP, "Axle nut bore"),
        box(-13, 0, -4.5, 4.5, -0.5, WSP + 0.5, op="cut", name="Cable slot")]
_wsp += [hole(*pol((0, 0), P["wheel_pcd"] / 2, a), 3.2, 0, WSP, "Screw hole") for a in (0, 120, 240)]
part("wheel_spacer", "printed", _wsp + finish(["Wheel spacer"], PETG, "CG-308",
     "Wheel spacer, 5 mm: stands the hub wheel off the shank so the push rod passes behind the tyre; the slot lets the motor cable out towards the knee. Local z = 0 on the shank, +x to the wheel side away from the knee", "FDM print, solid"),
     "CG-308", "Wheel spacer")
COL_H = (LZ0 - LS["horn_proud"]) - CB1
_colh = [pol((0, 0), LS["horn_pcd"] / 2, a) for a in (-45, 0, 45, 90)]
part("latch_column", "printed", [cyl((0, 0, 0), LS["horn_d"] / 2, COL_H, name="Column", body="Latch column"), hole(0, 0, 6.0, 0, COL_H, "Centre bore")]
     + [hole(h[0], h[1], 2.2, 0, COL_H, "Screw hole") for h in _colh]
     + finish(["Latch column"], PETG, "CG-309", "Latch column: spaces the bottom hook down from the latch servo's output horn. Local z = 0 on the hook", "FDM print, solid"),
     "CG-309", "Latch column")

# ------------------------------------------------------------------ machined
nose = [box(XF, XF + P["gap"], -BY / 2, BY / 2, CZ - BZ / 2, CZ + BZ / 2, name="Collar", body="Nose cone")]
nose += frustum_sketches("Wedge", XF + P["gap"], TL, 0.0)
_pz0 = CZ + (BZ + TZ) / 4 - 0.5
nose += [c("solid.loft", sections=[{"sketch": "Wedge mouth"}, {"sketch": "Wedge tip"}], operation="join", name="Wedge"),
         cyl((PIN_X, 0, _pz0), P["latch_pin_d"] / 2, CZ + 13.6 - _pz0, op="join", name="Wedge lock pin")]
nose += [xhole(y, z, XF, 1, 8.0, M3TAP, "Tapped hole") for (y, z) in NOSE_SCREWS]
part("nose_cone", "machined", nose + finish(["Nose cone"], "Al 6061, red anodised", "CG-403",
     "Coupler wedge with lock pin; two tapped M3 holes in the back face. Body position", "machined"), "CG-403", "Nose cone")


# ------------------------------------------------------------------ bought parts (own datum frames)
def bought(key, cmds, bodies, mat, mass, vol, col, pn, desc, folder="purchased", nb=None):
    part(key, folder, cmds + finish(bodies, mat, pn, desc, "bought", mass_g=mass, volume=vol, colour=col), pn, desc.split(". ")[0], bodies=nb or len(bodies))


BLK, GRY, BLU = "#1a1c21", "#80878f", "#3359cc"
_sv = [box(-SV["near"], SV["far"], -SV["half_w"], SV["half_w"], -SV["boss"] - SV["body"], -SV["boss"], name="Case", body="Servo"),
       cyl((0, 0, -SV["boss"]), SV["near"] - 0.01, SV["ring_h"], op="join", name="Output ring"),
       box(SV["bump"][0], SV["bump"][1], -SV["bump"][2], SV["bump"][2], -SV["boss"], -SV["boss"] + SV["bump"][3], op="join", name="Label bump"),
       cyl((0, 0, -SV["boss"] - SV["body"] - SV["stub_len"]), SV["stub_d"] / 2, SV["stub_len"], op="join", name="Rear stub")]
_sv += [cyl((hx, s * hy, -SV["boss"]), 1.75, SV["boss"], op="join", name=uniq("Mounting boss")) for hx, hy in SV["holes"] for s in (1, -1)]
_sv += [zhole(hx, sg * hy, 0, -1, 8.0, 1.6, "Mounting pilot hole") for hx, hy in SV["holes"] for sg in (1, -1)]
_sv += [cyl((0, 0, -SV["boss"] - 0.5), 6.5, SV["ring_h"] + 1.0, op="cut", name="Output recess"),
        cyl((0, 0, -SV["boss"]), 2.95, SV["boss"] + 2.0, op="join", name="Output shaft")]
bought("servo_st3215", _sv, ["Servo"], "ST3215, lumped", SV["mass"], 44800.0, BLK, "CG-501",
       "Feetech ST3215 servo. Origin on the output axis at the top of the four mounting bosses, output along +z, case along +x. Mounts by four 2 mm self-tapping screws into the bosses")
_hn = [cyl((0, 0, -SV["horn_t"]), SV["horn_d"] / 2, SV["horn_t"], name="Disc", body="Horn"),
       cyl((0, 0, -4.5), SV["horn_hub_d"] / 2, 4.5 - SV["horn_t"], op="join", name="Hub"),
       hole(0, 0, 6.0, -4.5, 0, "Spline bore"), cyl((0, 0, -0.3), 1.5, 0.3, op="join", name="Screw seat"),
       cyl((0, 0, 0), 2.75, 2.0, op="join", name="Centre screw head")]
_hn += [hole(*pol((0, 0), SV["horn_pcd"] / 2, a), M3TAP, -SV["horn_t"], 0, "Tapped hole") for a in (0, 90, 180, 270)]
bought("servo_horn_st3215", _hn, ["Horn"], "ST3215 horn, lumped", 4.0, 850.0, GRY, "CG-501",
       "Metal horn supplied with the ST3215: 19.2 mm disc, four M3 holes on a 14 mm circle, held by the M3 x 6 centre screw. Origin on the axis at the horn's top face, hub along -z")
_lx, _ly, _lz = LS["size"]
bought("latch_servo_hd1910", [box(-_lx / 2, _lx / 2, -LS["axis_from_end"], _ly - LS["axis_from_end"], -_lz, 0, name="Case", body="Latch servo"),
       cyl((0, 0, 0), 2.5, 2.5, op="join", name="Idler boss"), cyl((0, 0, -_lz - 2.5), 2.45, 2.5, op="join", name="Output shaft")]
       + [zhole(hx, hy, 0, -1, 4.5, 1.6, "Mounting pilot hole") for hx, hy in LS["holes"]],
       ["Latch servo"], "HD-1910, lumped", LS["mass"] - 2, _lx * _ly * _lz, BLK, "CG-502",
       "Feetech HD-1910-C001 dual-shaft servo. Origin on the axis at the idler-side case face, idler boss along +z, output shaft down. Mounts by four 2 mm self-tapping screws on a 16 x 30 pattern")
bought("latch_servo_horn", [cyl((0, 0, 0), LS["horn_d"] / 2, LS["horn_proud"], name="Disc", body="Latch horn"), hole(0, 0, 5.0, 0, LS["horn_proud"], "Bore")]
       + [hole(*pol((0, 0), LS["horn_pcd"] / 2, a), 1.6, 0, LS["horn_proud"], "Tapped hole") for a in range(0, 360, 45)],
       ["Latch horn"], "HD-1910 horn, lumped", 1.0, 560.0, GRY, "CG-502",
       "Horn of the HD-1910 (two per servo, drive and idler): 16 mm disc, eight M2 holes on a 12 mm circle. Origin on the axis at the face against the case, +z away from the case")
bought("wheel_ddsm210_stator", [cyl((0, 0, 0), WH["boss_d"] / 2, WH["boss_h"], name="Mounting boss", body="Wheel stator"),
       cyl((0, 0, WH["boss_h"]), 11.5, 3.8, op="join", name="Core")]
       + [zhole(*pol((0, 0), P["wheel_pcd"] / 2, a), 0, 1, WH["hole_depth"], WH["hole_d"], "Screw hole") for a in (0, 120, 240)],
       ["Wheel stator"], "DDSM210 stator, lumped", 20.0, math.pi * (12.5 ** 2 * WH["boss_h"] + 11.5 ** 2 * 3.8), GRY, "CG-503",
       "Waveshare DDSM210 hub wheel, fixed side: the 25 mm mounting boss with three 2.3 mm holes, 6 deep, on an 18 mm circle, and the cable socket (not drawn). Origin on the mounting face, axle along +z")
bought("wheel_ddsm210_rotor", [cyl((0, 0, WH["boss_h"]), WH["cover_d"] / 2, WH["step"] - WH["boss_h"], name="Side cover", body="Wheel rotor"),
       cyl((0, 0, WH["step"]), RW, WH["tyre_w"], op="join", name="Tyre and motor"),
       cyl((0, 0, WH["boss_h"] - 0.1), 12.0, 4.4, op="cut", name="Stator bore")],
       ["Wheel rotor"], "DDSM210 rotor, lumped", WH["mass"] - 20.0, math.pi * (32.75 ** 2 * 0.8 + RW ** 2 * 20), BLK, "CG-503",
       "Waveshare DDSM210 hub wheel, turning side (same bought part as the stator). Origin on the mounting face, axle along +z")
bought("battery_5s", [cyl(((i - 2) * 18.5, -32.5, 0), 9.25, 65, axis="Y", name=f"Cell {i + 1}", body=f"Cell {i + 1}") for i in range(5)],
       [f"Cell {i + 1}" for i in range(5)], "18650 pack, lumped", 265, 5 * 17472.2, "#2e8c57", "CG-504", "5S 18650 pack, cells across the body. Origin at the pack centre")
bought("pi5_with_cooler", [box(-42.5, 42.5, -28, 28, -1.6, 0, name="Board", body="Pi 5"), box(-28.5, 35.0, -21.25, 21.25, 0, 10, op="join", name="Cooler")]
       + [hole(-42.5 + dx, dy, 2.7, -1.6, 0, "Mounting hole") for dx in (3.5, 61.5) for dy in (-24.5, 24.5)],
       ["Pi 5"], "Pi 5 with cooler, lumped", 66, 85 * 56 * 1.6 + 63.5 * 42.5 * 10, "#1a8040", "CG-505",
       "Raspberry Pi 5 with Active Cooler, hung component side up. Origin at the board centre, top face. Four 2.7 mm holes on 58 x 49")
_tofc = [box(-0.835, 0.835, -19, 19, -19, 19, name="Board", body="ToF camera"), box(0.835, 5.395, -10, 10, -6.15, 6.15, op="join", name="Lens holder"),
         box(-3.835, -0.835, -11, 11, 10.3, 19.8, op="join", name="CSI connector"), box(-4.6, -0.835, 12.8, 18.8, 3.6, 9.6, op="join", name="Power connector")]
_tofc += [cyl((-1.0, sv_, su_), 1.25, 2.0, axis="X", op="cut", name=uniq("Mounting hole")) for su_ in (15, -15) for sv_ in (15, -15)]
bought("tof_camera", _tofc, ["ToF camera"], "ToF camera, lumped", 12, 38 * 38 * 1.67 + 4.56 * 20 * 12.3 + 3 * 22 * 9.5 + 3.765 * 36, "#0d1a59", "CG-506",
       "Arducam ToF camera B0410. Origin at the board centre, looks along +x, ribbon connector at the top. Four 2.5 mm holes on 30 x 30")
bought("colour_camera", [box(-1, 0, -12.5, 12.5, -9.5, 14.5, name="Board", body="Colour camera"), box(0, 5, -4.25, 4.25, -4.25, 4.25, op="join", name="Lens"),
       box(-3.7, -1, -10.5, 10.5, -9.5, -4, op="join", name="Ribbon connector")]
       + [cyl((-1.2, dy, dz), 1.1, 1.4, axis="X", op="cut", name=uniq("Mounting hole")) for dy in (-10.5, 10.5) for dz in (0, 12.5)],
       ["Colour camera"], "5 MP camera, lumped", 3, 25 * 24 + 5 * 72.25 + 2.7 * 21 * 5.5, "#733399", "CG-507",
       "5 MP OV5647 camera board, 25 x 24. Origin at the lens centre on the board's front face, looks along +x. Four 2 mm holes on 21 x 12.5")
bought("imu", [box(-7.5, 7.5, -10, 10, -3, 0, name="Board", body="IMU")] + [hole(0, sg * 7.0, 2.7, -3, 0, "Mounting hole") for sg in (1, -1)], ["IMU"], "IMU breakout, lumped", 3, 900.0, "#733399", "CG-508",
       "IMU breakout, hung under the cover. Origin at the board centre, top face. Hole pattern assumed 14 mm: check the board")
for key, mass, pn, nm in (("buck_12v", 22, "CG-509", "12 V 8 A buck converter"), ("buck_5v", 18, "CG-510", "5 V 5 A buck converter")):
    bought(key, [box(-8, 8, -11, 11, 0, 13, name="Module", body="Buck converter")], ["Buck converter"], nm + ", lumped", mass, 4576.0, BLU, pn,
           nm + ", bonded to the rear floor. Origin at the centre of the underside")
bought("pogo_female", [box(0, PD_, -PWD / 2, PWD / 2, -PL / 2, PL / 2, name="Housing", body="Pogo female")],
       ["Pogo female"], "Pogo 4P female, lumped", 2, 320.0, BLU, "CG-511", "4-pin magnetic link connector, female. Origin at the centre of the mating face, which faces -x")
bought("pogo_male", [box(-PD_, 0, -PWD / 2, PWD / 2, -PL / 2, PL / 2, name="Housing", body="Pogo male")]
       + [cyl((-0.5, 0, (i - 1.5) * P["pogo_pitch"]), 0.45, 1.5, axis="X", op="join", name=f"Pin {i + 1}") for i in range(4)],
       ["Pogo male"], "Pogo 4P male, lumped", 2, 322.5, BLU, "CG-512", "4-pin magnetic link connector, male. Origin at the centre of the mating face, which faces +x")


# ------------------------------------------------------------------ placements
I3 = ((1, 0, 0), (0, 1, 0), (0, 0, 1))
mul = lambda A, B: tuple(tuple(sum(A[i][k] * B[k][j] for k in range(3)) for j in range(3)) for i in range(3))
app = lambda A, v: tuple(sum(A[i][k] * v[k] for k in range(3)) for i in range(3))
SY = ((1, 0, 0), (0, -1, 0), (0, 0, 1))


def flat_xz(ang):       # flat part standing in the leg's plane: local x -> (cos, 0, sin), local y -> (-sin, 0, cos), local z -> -y
    co, si = math.cos(math.radians(ang)), math.sin(math.radians(ang))
    return ((co, -si, 0), (0, 0, -1), (si, co, 0))


def axial_xz(ang):      # turned part on a leg axis: local z -> +y, local x -> (cos, 0, sin)
    co, si = math.cos(math.radians(ang)), math.sin(math.radians(ang))
    return ((co, si, 0), (0, 0, 1), (si, -co, 0))


def zto(d):
    """Rotation taking local z to the unit vector d (any roll): for screws, pins and other round parts."""
    d = tuple(float(v) for v in d)
    h = (1.0, 0.0, 0.0) if abs(d[0]) < 0.9 else (0.0, 1.0, 0.0)
    x = (h[1] * d[2] - h[2] * d[1], h[2] * d[0] - h[0] * d[2], h[0] * d[1] - h[1] * d[0])
    n = math.sqrt(sum(v * v for v in x)); x = tuple(v / n for v in x)
    y = (d[1] * x[2] - d[2] * x[1], d[2] * x[0] - d[0] * x[2], d[0] * x[1] - d[1] * x[0])
    return tuple((x[i], y[i], d[i]) for i in range(3))


XP, XN, YPOS, YNEG, ZP, ZN = (1, 0, 0), (-1, 0, 0), (0, 1, 0), (0, -1, 0), (0, 0, 1), (0, 0, -1)
ROT_PLATE_X = ((0, 0, 1), (1, 0, 0), (0, 1, 0))  # local x -> y, local y -> z, local z -> x
ROT_SIDE = ((1, 0, 0), (0, 0, -1), (0, 1, 0))    # side plate: local x -> x, local y -> z, local z -> -y


def mirror(Rm, t, M, m=(0, 0, 0)):
    """Right-hand placement of a part whose local symmetry is p -> M p + m."""
    return mul(mul(SY, Rm), M), app(SY, tuple(a + b for a, b in zip(app(Rm, m), t)))


M_FLAT = lambda th: (((1, 0, 0), (0, 1, 0), (0, 0, -1)), (0, 0, th))     # plain plate: alike from both faces
M_REV = (((-1, 0, 0), (0, 1, 0), (0, 0, 1)), (0, 0, 0))                  # round part
M_Y = (((1, 0, 0), (0, -1, 0), (0, 0, 1)), (0, 0, 0))                    # part symmetric about its own x axis: turn it over


def mat12(Rm, t):
    return [float(v) for i in range(3) for v in (*Rm[i], t[i])]      # full precision: the rotation must stay rigid


class Asm:
    def __init__(self, name):
        self.name, self.cmds, self.count, self.occ, self.bom = name, [], {}, [], {}

    def add(self, key, Rm=I3, t=(0, 0, 0), comp=None):
        comp = comp or key
        n = self.count.get(comp, 0) + 1
        self.count[comp] = n
        p = dict(path=PARTS[key]["path"], matrix=mat12(Rm, t))
        p.update({"name": comp} if n == 1 else {"reuse": True})
        self.cmds.append(c("component.insert_design", **p))
        self.bom[key] = self.bom.get(key, 0) + 1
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
    return c("document.metadata.set", values=dict(project="Conga", part_number=pn, revision=REV, description=desc))


ASMS = {}
RIDES = list(range(60, 166, 5))                            # study step = ride height - 60; cruise (120) is step 60
HIP_KEYS = [[r - 60, r6(pose(r)["thigh"] - CR["thigh"])] for r in RIDES]
KNEE_KEYS = [[r - 60, r6(pose(r)["shank"] - CR["shank"])] for r in RIDES]
RIDE_KEYS = [[r - 60, r - RIDE] for r in RIDES]

# ---- chassis: structure, coupler, electronics (body frame)
ch = Asm("chassis")
fx = []                                                     # everything that does not move


def put(key, Rm=I3, t=(0, 0, 0), comp=None, grp=None):
    o = ch.add(key, Rm, t, comp)
    (fx if grp is None else grp).append(o)
    return o


def both(key, Rm, t, sym=M_REV, comp=None, grp=None):
    """A left-hand placement and its mirror image on the right."""
    put(key, Rm, t, comp, grp)
    put(key, *mirror(Rm, t, *sym), comp=comp, grp=grp)


put("side_plate_left", ROT_SIDE, (0, YP, 0))
put("side_plate_right", ROT_SIDE, (0, -YI, 0))
put("rear_plate", ROT_PLATE_X, (XR, 0, 0))
put("front_fascia", ROT_PLATE_X, (XF - 2, 0, 0))
for k in ("top_cover", "belly_tray", "rear_module", "bumpers", "nose_cone", "pogo_pedestal", "tof_bracket"):
    put(k)
put("top_tab", I3, (PIN_X, 0, TOP - 3))
# the roof lock pin stops 0.5 mm above the leader's latch servo horn, so it is 5 long, not rev G's 6
DOWEL = hw("dowel_pin_d5x5", [cyl((0, 0, 0), 2.5, 5.0, name="Pin", body="Pin")], "Pin", "Steel, stop", "HW-DOW-5x5", "Dowel pin 5 m6 x 5, ISO 8734: the roof lock pin, pressed into the roof tab. Axis +z from the origin")
put(DOWEL, I3, (PIN_X, 0, TOP - 5))
put("pogo_female", I3, (XR, PY, CZ))
put("pogo_male", I3, (FACE, PY, CZ))
put("aruco_marker", I3, (XR, 0, 50.0))
put("battery_5s", I3, (-20.1 + 2 * 18.5, 0, 2.3 + 9.25))
put("buck_12v", I3, (-39.6, 25, 2.4))
put("buck_5v", I3, (-39.6, -25, 2.4))
# structure screws
for z in POST_SIDE_Z:
    both(CSK3(8), zto(YNEG), (POST_X, YP, z))
for (x, z) in TRAY_SCREWS + COVER_SCREWS:
    both(CSK3(6), zto(YNEG), (x, YP, z))
for s in (1, -1):
    for z in POST_REAR_Z:
        put(BTN3(8), zto(XP), (XR, s * POST_Y, z))
    put(BTN3(8), zto(ZN), (POST_X, s * POST_Y, LZ1 + 2))
for (y, z) in FASCIA_TRAY + FASCIA_COVER:
    put(BTN3(8), zto(XN), (XF, y, z))
for (y, z) in NOSE_SCREWS:
    put(PAN3(12), zto(XP), (XF - 4, y, z))
for (x, y) in TAB_SCREWS:
    put(CSK3(8), zto(ZN), (PIN_X + x, y, TOP))
# hip stops: round standoffs on the side plates, screwed from inside
STOP = standoff(STOP_D, 12, 3)
for s_ in (S_LO, S_HI):
    both(STOP, zto(YPOS), (s_[0], YP, s_[1]))
    both(CSK3(8), zto(YPOS), (s_[0], YI, s_[1]))
# electronics on the cover
put("pi5_with_cooler", I3, (PI_C[0], PI_C[1], PI_TOP))
PI_STO = standoff(5, 20, 2.5, mat="Brass, plain")
for (x, y) in PI_HOLES:
    put(PI_STO, I3, (x, y, PI_TOP))
    put(CSK25(6), zto(ZN), (x, y, TOP))
    put(PAN25(5), zto(ZP), (x, y, PI_TOP - 1.6))
put("imu", I3, (IMU_C[0], IMU_C[1], TOP - 6))
for s in (1, -1):
    put(PAN25(6), zto(ZP), (IMU_C[0], s * 7.0, TOP - 9))
R_TOF = ((_ct, 0, _st), (0, 1, 0), (-_st, 0, _ct))
put("tof_camera", R_TOF, TOF_C)
for (u, v) in TOF_MOUNT:
    x, z = tof_xz(1.67 / 2, u)
    put(PAN25(5), zto((-_ct, 0, _st)), (x, TOF_C[1] + v, z))
for (x, y) in TOFB_SCREWS:
    put(BTN3(6), zto(ZP), (x, y, 61))
put("colour_camera", I3, (XF - 5, CAM_Y, CAM_Z))
CAM_SP = ring("spacer_m2_d4x3", 2.2, 4.0, 3.0, "Brass, plain", "HW-SPC-4x2.2x3", "Round spacer 4 OD x 2.2 bore x 3 long", "Spacer")
for (y, z) in CAM_HOLES:
    put(CAM_SP, zto(XP), (XF - 5, y, z))
    put(CSK2(8), zto(XN), (XF, y, z))
    put(nut_m2(), zto(XN), (XF - 6, y, z))
# latch: servo under its plate, and the yoke that turns on it (drawn locked)
put("latch_servo_plate", I3, (0, 0, LZ1))
o_ls = put("latch_servo_hd1910", I3, (SX, 0, LZ1))
ST2C = lambda L: screw_st_csk(2, L, 3.8, 0.9)
for hx, hy in LS["holes"]:
    put(ST2C(6), zto(ZN), (SX + hx, hy, LZ1 + 2))
yk = []
put("latch_servo_horn", I3, (SX, 0, LZ1), grp=yk)                              # idler horn, under the top hook
put("latch_servo_horn", zto(ZN), (SX, 0, LZ0), grp=yk)                         # output horn, over the latch column
o_yoke = put("yoke_bottom", I3, (SX, 0, CB0), grp=yk)
put("latch_column", I3, (SX, 0, CB1), grp=yk)
put("yoke_top", I3, (SX, 0, CT0), grp=yk)
_sp = pol((SX, 0), SPINE_R, 270 + PHI_LOCK)
put(standoff(6, r6(CT0 - CB1), 3, mat="Steel, plain", tag="-spine"), I3, (_sp[0], _sp[1], CB1), grp=yk)
put(CSK3(6), zto(ZP), (_sp[0], _sp[1], CB0), grp=yk)
put(BTN3(6), zto(ZN), (_sp[0], _sp[1], CT1), grp=yk)
for a in (-45, 0, 45, 90):
    hx, hy = pol((SX, 0), LS["horn_pcd"] / 2, a)
    put(CSK2(14), zto(ZP), (hx, hy, CB0), grp=yk)
    put(CSK2(4), zto(ZN), (hx, hy, CT1), grp=yk)
ch.cmds += [c("joint.rigid_group", occurrences=fx), c("joint.rigid_group", occurrences=yk),
            rev("Latch", o_ls, o_yoke, (SX, 0, CB0), axis=(0, 0, 1), limits=(PHI_OPEN - PHI_LOCK, 0.0)),
            asm_props("CG-A10", "Chassis: plates, covers, coupler, battery and electronics, with their fasteners. Body frame. Latch drawn locked; 0 is locked, -38 deg is open")]
ASMS["chassis"] = ch


# ---- legs (body frame, cruise pose)
def leg(side):
    """One leg module. Component names carry the side (thigh_L, shank_R ...), so the robot assembly can name
    a part of either leg without an occurrence path."""
    L = side == "L"
    a = Asm("leg_left" if L else "leg_right")
    H, K, W, C, D = CR["H"], CR["K"], CR["W"], CR["C"], CR["D"]
    ac, at = CR["shank"], TDIR                                # crank (= shank) direction, thigh direction
    G = dict(body=[], col=[], arm=[], thigh=[], shank=[], link=[], rod=[])

    def put(key, Rm, t, sym, grp, comp=None):
        if PARTS[key]["folder"] == "hardware": comp = None        # one component per hardware file: its placements are numbered
        comp = f"{comp or key}_{side}"
        o = a.add(key, Rm, t, comp=comp) if L else a.add(key, *mirror(Rm, t, *sym), comp=comp)
        G[grp].append(o)
        return o

    Y = lambda p: YP + p
    flat = lambda key, p, ang, plane, grp, sym=None, comp=None: put(key, flat_xz(ang), (p[0], Y(plane[1]), p[1]), sym or M_FLAT(3), grp, comp)
    rnd = lambda key, p, y, d, grp, comp=None: put(key, zto(d), (p[0], y, p[1]), M_REV, grp, comp)
    # servos, held by four self-tapping screws each through the side plate
    ks = put("servo_st3215", ((-1, 0, 0), (0, 0, 1), (0, 1, 0)), (0, YI, HIPZ), M_Y, "body", "knee_servo")
    hs = put("servo_st3215", ((1, 0, 0), (0, 0, 1), (0, -1, 0)), (BX, YI, HIPZ), M_Y, "body", "hip_servo")
    for which in ("knee", "hip"):
        for h in servo_holes(which):
            rnd(ST2C(8), h, YP, YNEG, "body", "servo_screw")
    # hip drive arm on the hip servo's horn (the horn is clocked so its four holes meet the arm's)
    put("servo_horn_st3215", axial_xz(AL + 45), (BX, Y(PA[0]), HIPZ), M_Y, "arm", "hip_horn")
    arm = flat("hip_arm", BH, AL, PA, "arm", M_Y)
    for k in range(4):
        rnd(CSK3(6), pol(BH, SV["horn_pcd"] / 2, AL + 45 + 90 * k), Y(PA[1]), YNEG, "arm", "arm_screw")
    # knee column on the knee servo's horn: adapter, hub, bearing, cap, crank
    put("servo_horn_st3215", axial_xz(ac), (0, Y(PA[0]), HIPZ), M_Y, "col", "knee_horn")
    col = flat("horn_adapter", H, ac, PA, "col", M_Y)
    for k in range(4):
        rnd(CSK3(6), pol(H, SV["horn_pcd"] / 2, ac + 90 * k), Y(PA[1]), YNEG, "col", "adapter_screw")
        rnd(CSK3(20), pol(H, SV["horn_pcd"] / 2, ac + 45 + 90 * k), Y(PE[1]), YNEG, "col", "column_screw")
    put("knee_hub", axial_xz(ac), (0, Y(PA[1]), HIPZ), M_Y, "col")
    put("hub_cap", axial_xz(ac), (0, Y(HUB_TOP), HIPZ), M_Y, "col")
    cr = flat("crank", H, ac, PE, "col", M_Y)
    th = flat("thigh", H, at, PC, "thigh")
    rnd(bearing(), H, Y(HUB_TOP - BRG["B"]), YPOS, "thigh", "hip_bearing")
    hl = flat("hip_link", A1, 0.0, PB, "link")
    sh = flat("shank", K, ac, PD, "shank")
    pr = flat("push_rod", C, math.degrees(math.atan2(D[1] - C[1], D[0] - C[0])), PF, "rod")
    put("wheel_spacer", axial_xz(ac), (W[0], Y(PD[1]), W[1]), M_Y, "shank")
    put("wheel_ddsm210_stator", axial_xz(ac), (W[0], Y(PW), W[1]), M_Y, "shank", "wheel_stator")
    wh = put("wheel_ddsm210_rotor", zto(YPOS), (W[0], Y(PW), W[1]), M_REV, "body", "wheel")
    G["body"].remove(wh)
    WSCREW = screw_head(2.9, 13, 5.6, 2.2, kind="pan", std="ISO 7049", tag="st")
    for k in range(3):
        rnd(WSCREW, pol(W, P["wheel_pcd"] / 2, ac + 120 * k), Y(PD[0]), YPOS, "shank", "wheel_screw")

    def pivot(name, p, seat, d, carrier, rotor, shim=None, shoulder=4, bush=True, spacer=False):
        """Shoulder screw tapped into the carrier plate; the rotor plate turns on it in a flanged bushing.
        seat: plane position of the shoulder's end; d: +1 outboard or -1 inboard, the way the shoulder points."""
        dv = YPOS if d > 0 else YNEG
        if shim:
            rnd(shim, p, Y(seat - d * (1.0 if shim == washer_m3() else 0.5)), dv, carrier, name + "_shim")
        rnd(shoulder_screw(shoulder), p, Y(seat), dv, carrier, name + "_screw")
        s0 = seat
        if spacer:
            rnd(spacer_d(), p, Y(s0), dv, carrier, name + "_spacer")
            s0 = seat + d * 4.0
        if bush:
            rnd(bushing(), p, Y(s0), dv, rotor, name + "_bushing")

    pivot("hip_link_pin_arm", A2, PA[1] + 1.0, +1, "arm", "link", shim=washer_m3())
    pivot("hip_link_pin_thigh", A1, PC[0] - 1.0, -1, "thigh", "link", shim=washer_m3())
    pivot("knee_pin", K, PC[1] + 1.0, +1, "thigh", "shank", shim=washer_m3())
    KS = pol(K, KS_R, at + KS_BETA)
    pivot("knee_stop", KS, PC[1] + 1.0, +1, "thigh", "shank", shim=washer_m3(), bush=False)
    pivot("rod_pin_crank", C, PE[1] + 0.5, +1, "col", "rod", shim=washer_m3_half())
    pivot("rod_pin_shank", D, PD[1], +1, "shank", "rod", shoulder=8, spacer=True)
    s = 1 if L else -1
    y = lambda p: s * (YP + p)
    a.cmds += [c("joint.rigid_group", occurrences=G[k]) for k in ("body", "col", "arm", "thigh", "shank", "link", "rod")]
    a.cmds += [
        # hip: the servo turns the thigh 1:1 through the arm and the hip link; the stops on the side plate act on the thigh
        rev(f"Hip pivot {side}", ks, th, (0, y(PC[0]), HIPZ), limits=HIP_LIM),
        rev(f"Hip servo {side}", hs, arm, (BX, y(PA[0]), HIPZ), limits=HIP_LIM),
        rev(f"Hip link at arm {side}", arm, hl, (A2[0], y(PB[0]), A2[1])),
        rev(f"Hip link at thigh {side}", hl, th, (A1[0], y(PB[1]), A1[1])),
        # knee: the servo turns the shank 1:1 through the column, crank and push rod; the stop is at the knee
        rev(f"Knee servo {side}", ks, col, (0, y(PA[0]), HIPZ)),
        rev(f"Knee {side}", th, sh, (K[0], y(PD[0]), K[1]), limits=KNEE_LIM),
        rev(f"Rod at crank {side}", cr, pr, (C[0], y(PF[0]), C[1])),
        rev(f"Rod at shank {side}", pr, sh, (D[0], y(PF[0]), D[1])),
        rev(f"Wheel {side}", sh, wh, (W[0], y(PW), W[1])),
        c("motion.study", name=f"Ride height {side}", steps=105, keys=[dict(joint=f"Hip servo {side}", points=HIP_KEYS), dict(joint=f"Knee servo {side}", points=KNEE_KEYS)]),
        asm_props("CG-A20" if L else "CG-A21", f"{'Left' if L else 'Right'} leg module: hip and knee servos, linkage, pivots and hub wheel, with their fasteners. Body frame, cruise pose"),
    ]
    return a


ASMS["leg_left"], ASMS["leg_right"] = leg("L"), leg("R")
apath = lambda k: os.path.join(ROOT, "assemblies", k + ".sc")
WY = YP + PW                                                # wheel mounting face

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
            asm_props("CG-A00", "Conga robot, one unit, rev H. Ground at z = 0, cruise ride height 120 mm")]
ASMS["conga_robot"] = rb

# ---- two robots, nose to tail: both stand on the same floor, and the wedge seated in the pocket makes the bodies one
# A joint to a part inside a subassembly that is placed twice needs that part's path of occurrence ids. They are read
# from the pair itself by find_pair_ids.py (the `b` and `b_inside` of each `Ride height` in joint.list) into
# scripts/_pair_ids.json; run it after conga_robot is rebuilt, then run this generator again.
_ids = os.path.join(SCRIPTS, "_pair_ids.json")
PAIR_IDS = json.load(open(_ids)) if os.path.exists(_ids) else dict(robot_1=2, robot_2=3, chassis=4)
SEAT = pt(FACE, 0, RIDE + CZ)                               # centre of the leader's pocket mouth
pr2 = Asm("conga_pair")
pr2.cmds += [c("component.insert_design", path=apath("conga_robot"), name="conga_robot", translate=[0, 0, 0], structure=True, flexible=True),
             c("component.insert_design", path=apath("conga_robot"), reuse=True, translate=[PITCH, 0, 0], flexible=True),
             c("occurrence.ground", occurrence="conga_robot:2", grounded=True),
             c("joint.create", type="rigid", name="Coupler lock", flip=True, quiet=True,
               a=dict(occurrence=PAIR_IDS["chassis"], path=[PAIR_IDS["robot_1"], PAIR_IDS["chassis"]], point=SEAT, z=[1, 0, 0]),
               b=dict(occurrence=PAIR_IDS["chassis"], path=[PAIR_IDS["robot_2"], PAIR_IDS["chassis"]], point=SEAT, z=[1, 0, 0])),
             c("motion.study", name="Chain ride height", steps=105, keys=[dict(joint="Ride height", points=RIDE_KEYS)]),
             asm_props("CG-A01", "Two Conga robots linked nose to tail at 140 mm pitch. conga_robot:1 follows, conga_robot:2 leads")]
ASMS["conga_pair"] = pr2

# ------------------------------------------------------------------ write
if __name__ == "__main__":
    for f in os.listdir(SCRIPTS):
        if f.startswith(("part_", "asm_")): os.remove(os.path.join(SCRIPTS, f))
    for key, p in PARTS.items():
        os.makedirs(os.path.dirname(p["path"]), exist_ok=True)
        cm = [c("file.new", name=key)] + p["cmds"] + [c("file.save", path=p["path"], overwrite=True)]
        json.dump({"commands": cm}, open(os.path.join(SCRIPTS, f"part_{key}.json"), "w"), indent=1)
    os.makedirs(os.path.join(ROOT, "assemblies"), exist_ok=True)
    for key, a in ASMS.items():
        cm = [c("file.new", name=key)] + a.cmds + [c("file.save", path=apath(key), overwrite=True)]
        json.dump({"commands": cm}, open(os.path.join(SCRIPTS, f"asm_{key}.json"), "w"), indent=1)
    per_robot = {}
    for k in ("chassis", "leg_left", "leg_right"):
        for key, n in ASMS[k].bom.items():
            per_robot[key] = per_robot.get(key, 0) + n
    info = dict(parts={k: dict(pn=p["pn"], desc=p["desc"], folder=p["folder"], vol=p["vol"], bodies=p["bodies"], qty=per_robot.get(k, 0)) for k, p in PARTS.items()},
                kin=dict(ROD=ROD, TDIR=TDIR, ARM_OFF=ARM_OFF, HIP_LIM=HIP_LIM, KNEE_LIM=KNEE_LIM, KNEE_RHO=KNEE_RHO, LATCH=(PHI_OPEN - PHI_LOCK, 0.0),
                         cruise=CR, A1=A1, A2=A2, S_LO=S_LO, S_HI=S_HI, planes=dict(A=PA, B=PB, C=PC, D=PD, E=PE, F=PF, wheel_face=PW),
                         width=2 * (YP + PW + WH["step"] + WH["tyre_w"]), poses={r: pose(r) for r in (60, 90, 120, 150, 165)}))
    info["occurrences"] = {k: a.occ for k, a in ASMS.items() if a.occ}
    # a point on the top face of each laser-cut part, clear of its holes: export_all.py projects that face to DXF
    info["dxf"] = {"side_plate_left": (-50, 62, 3), "side_plate_right": (-50, 62, 3), "rear_plate": (0, 60, 2), "front_fascia": (30, 30, 2),
                   "top_tab": (-10, 6.5, 3), "yoke_bottom": (0, 9.5, 3), "yoke_top": (0, 9.5, 2), "latch_servo_plate": (-58.5, 0, 2),
                   "thigh": (40, 5, 3), "shank": (45, 3, 3), "crank": (14, 3, 3), "push_rod": (40, 0, 3), "hip_link": (13, 0, 3),
                   "hip_arm": (12, 3, 3), "horn_adapter": (7.95, 3.29, 3)}
    json.dump(info, open(os.path.join(SCRIPTS, "_info.json"), "w"), indent=1)
    print(len(PARTS), "parts,", len(ASMS), "assemblies ->", SCRIPTS)
