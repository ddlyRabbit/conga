# mech_conga: Conga robot mechanical CAD, rev H (buildable)

SolidCraft model of one Conga robot and of two robots linked nose to tail. Rev H keeps the rev G architecture and
leg kinematics (`reference/conga_robot_cad_revG.zip`) and details it so it can be built: every pivot has a pin, a
bearing and a retainer, every part has a way of being fastened, and the bought parts are drawn from their makers'
drawings. One robot is 42 designed or bought part types and 167 drawn fasteners and
bearings.

![One robot](exports/conga_robot.png)

The leg, from outboard: [exports/leg_left_pivots.png](exports/leg_left_pivots.png). Two robots linked:
[exports/conga_pair.png](exports/conga_pair.png).

## Layout

```
mech_conga/
  assemblies/        conga_pair, conga_robot, chassis, leg_left, leg_right
  parts/
    laser_al/        15 laser-cut plates (aluminium; the horn adapter is 3 mm steel)
    printed/         9 printed parts
    machined/        3 turned or machined parts
    purchased/       15 bought components
    hardware/        28 screws, bearings, bushings, spacers
  exports/
    dxf/             one DXF per laser-cut part (outline on layer OUTLINE, holes on layer CUT, mm)
    stl/             one STL per printed part
    step/            STEP of the turned parts, the robot and the pair
    bom_conga_robot.csv, pictures, ride-height animation
  build/             generator, headless build, checks and exports (see "Rebuilding")
  reference/         the rev G pack this started from
```

Assemblies link the part files by relative path, so the folder can be moved as a whole.

## Frames

- x forward, y left, z up, millimetres.
- **Body frame**: origin on the hip axis, on the centre plane, at the body floor. `chassis`, `leg_left` and `leg_right` are in it.
- **Robot frame**: ground at z = 0; the body frame sits at (0, 0, ride height). Cruise ride height is 120 mm.
- Laser-cut parts are drawn flat on XY. Printed and machined body parts are drawn in body position.
- Bought parts and hardware have their own datum; each file's description says where its origin is.

## How the leg is built

The leg is a stack of flat plates outboard of the side plate. `p` is the distance from the side plate's outer face.

| Plane | p (mm) | What is in it |
|---|---|---|
| A | 0.4 to 3.4 | hip drive arm (on the hip servo's horn); horn adapter of the knee column |
| B | 5.15 to 8.15 | hip link |
| C | 9.9 to 12.9 | thigh |
| D | 14.65 to 17.65 | shank |
| E | 18.2 to 21.2 | knee crank |
| F | 22.45 to 25.45 | push rod |
| wheel | 22.65 | the wheel's mounting face, on a 5 mm spacer off the shank |

**Pin joints** (hip link at both ends, knee, push rod at both ends). One standard:

- A precision **shoulder screw, 4 mm shoulder, M3 thread** with an ultra-low head (6 x 1.3), screwed into a tapped M3
  hole in one plate (the carrier). The shoulder seats on the carrier, on a shim ring where the table says so.
- The other plate (the rotor) carries an **igus GFM-0405-03 flanged bushing** (4 x 5.5 x 3, flange 9.5 x 0.75)
  pressed into a 5.5 mm H7 bore. Its flange is the thrust face between the two plates; the screw head keeps the
  rotor on.
- Shoulder 4 mm = flange 0.75 + plate 3.0 + 0.25 play. Take the play down to 0.1 to 0.2 with 0.2 mm shim rings.
- The screw's thread ends flush inside the carrier, so nothing sticks into the next plane.

| Joint | Carrier (tapped) | Rotor (bushing) | Shim under the shoulder | Shoulder |
|---|---|---|---|---|
| Hip link at the arm | hip arm (A) | hip link (B) | 3 x 6 x 1.0 | 4 |
| Hip link at the thigh | thigh (C) | hip link (B) | 3 x 6 x 1.0 | 4 |
| Knee | thigh (C) | shank (D) | 3 x 6 x 1.0 | 4 |
| Push rod at the crank | crank (E) | push rod (F) | 3 x 6 x 0.5 | 4 |
| Push rod at the shank | shank (D) | push rod (F) | none; a 6 x 4.3 x 4 spacer rides on the shoulder across plane E | 8 |

**Hip pivot and knee drive (the knee column).** The knee servo sits on the hip axis. On its horn, in order:

1. `horn_adapter`, 3 mm steel, held to the horn's four M3 holes by four M3 x 6 countersunk screws. It has four
   more tapped M3 holes, 45 degrees round.
2. `knee_hub`, turned: a 20 mm body, a 23 mm shoulder and a 20 mm g6 journal.
3. A **6704-2RS bearing** (20 x 27 x 4) on the journal. The thigh's 27 mm bore sits on its outer ring (retaining
   compound). This is the hip pivot.
4. `hub_cap`, a turned ring that clamps the bearing's inner ring.
5. `crank`, clamped on top by four **M3 x 20 countersunk** screws that run through cap and hub into the adapter.

So the knee servo turns adapter, hub, cap and crank as one, and the thigh turns freely round them on the bearing.
The hip servo, 26 mm ahead, carries `hip_arm` on its horn (four M3 x 6 countersunk) and turns the thigh through
the hip link. Hip loads pass through the knee servo's output bearing, as in rev G.

**Wheel.** The DDSM210's fixed boss has three plain 2.3 mm holes on an 18 mm circle. Three self-tapping screws
(2.9 x 13) go from the shank's inner face through the 5 mm `wheel_spacer` into the boss. The spacer puts the tyre
clear of the push rod and has a slot towards the knee for the motor cable.

**End stops.**

- Knee: a sixth shoulder screw in the thigh, 9 mm from the knee, rides in an arc slot in the shank's knee hub.
  Range -80.7 to 52.8 deg from cruise.
- Hip: two 6 mm round standoffs on each side plate, 30 mm from the hip, held by an M3 countersunk screw from
  inside. The thigh's edge meets them. Range -59.9 to 45.1 deg from cruise.

**Servos.** The ST3215 has no ears and no machine threads: it mounts by four 2 mm self-tapping screws into
plastic bosses on its output face. Each servo sits against the inside of the side plate on those bosses, with
four countersunk 2 x 8 screws from outside. The plate has a 21 mm hole for the horn and a window for the raised
label on the servo's face.

## How the body is held together

Everything screws into heat-set M3 inserts in three printed cross members; all screws through the side plates are
countersunk flush, because the hip arm turns 0.4 mm off the plate and the thigh, and the next robot's knee, sweep past it.

| Joint | Screws | Into |
|---|---|---|
| Side plates to `belly_tray` | 2 per side, M3 x 6 countersunk | short inserts in bosses beside the cells |
| Side plates to `top_cover` | 3 per side, M3 x 6 countersunk | short inserts in the cover's side ribs |
| Side plates to `rear_module` | 2 per side, M3 x 8 countersunk | inserts in the corner posts |
| `rear_plate` to `rear_module` | 4, M3 x 8 button | inserts in the corner posts |
| `front_fascia` to `belly_tray` and `top_cover` | 2 + 2, M3 x 8 button | inserts in the tray's front wall and the cover's front boss |
| `nose_cone` | 2, M3 x 12 pan, from inside the tray | tapped holes in the wedge; they clamp the fascia between tray and wedge |
| `top_tab` to `top_cover` | 4, M3 x 8 countersunk | inserts in the cover's front boss |
| `latch_servo_plate` to `rear_module` | 2, M3 x 8 button | inserts in the post tops |

The Pi 5 hangs under the cover on four M2.5 x 20 standoffs; the IMU screws to two bosses under the cover; the
depth camera sits on `tof_bracket`, which screws up into the cover's front boss. So the cover lifts off with the
electronics on it. The colour camera is on the fascia on four 3 mm spacers. Buck converters, markers, bumpers and
the link connectors are bonded on.

## Coupler and latch

The latch is the corrected yoke that `latch_fix_check.py` of the rev G pack checks: each hook has an arc slot
along the pin's path and a mouth, so the yoke turns with the pins in place.

- The latch servo (Feetech HD-1910) hangs under `latch_servo_plate` by four self-tapping screws.
- `yoke_bottom` hangs from the servo's output horn on the printed `latch_column`; `yoke_top` sits on the idler
  horn. A 6 mm standoff (the spine) joins the two hooks.
- The spine runs in an arc slot in the servo plate. The slot's ends are the latch's end stops: 0 is locked,
  -38 deg is open.
- The follower's wedge pin goes into the bottom hook and its roof lock pin (a 5 x 5 dowel pressed into `top_tab`)
  into the top hook.

## Assembly structure and motion

```
conga_pair
  conga_robot:1   follower, at x = 0, standing on the floor
  conga_robot:2   leader, at x = 140, standing on the same floor
                  joint "Coupler lock" (rigid) between the two chassis, at the wedge seat
conga_robot
  chassis:1       joint "Ride height": the body slides on z from the floor, 60 to 165 mm
  leg_left:1      servos rigid to the chassis; "Ground contact L" holds the wheel axle over its contact point
  leg_right:1     same, "Ground contact R"
```

| Where | Joint | What it is | Range, from cruise |
|---|---|---|---|
| leg | `Hip pivot L/R` | thigh on the body | -59.9 to 45.1 deg |
| leg | `Hip servo L/R` | hip arm on its servo; turns the thigh 1:1 | same |
| leg | `Knee servo L/R` | knee column and crank on the servo; turns the shank 1:1 | no stop of its own |
| leg | `Knee L/R` | shank on the thigh | -80.7 to 52.8 deg |
| leg | `Hip link at arm`, `Hip link at thigh`, `Rod at crank`, `Rod at shank` | the other pins of the two four-bar loops | free |
| leg | `Wheel L/R` | wheel rotor on the shank | free |
| robot | `Ride height` | body on the floor (slider) | -60 to +45 mm |
| robot | `Ground contact L/R` | wheel axle over its contact point | free |
| chassis | `Latch` | yoke on the latch servo | -38 (open) to 0 (locked) |
| pair | `Coupler lock` | leader's chassis on the follower's | rigid |

Studies: `Ride height` in `conga_robot`, `Chain ride height` in `conga_pair`, `Ride height L/R` in the leg files
(body fixed, both servos keyed). Step = ride height - 60.

## Parts to make

| Part no. | File (under parts/) | Qty | Made by | What it is |
|---|---|---|---|---|
| CG-101L | `laser_al/side_plate_left.sc` | 1 | laser cut | Side plate, left |
| CG-101R | `laser_al/side_plate_right.sc` | 1 | laser cut | Side plate, right |
| CG-102 | `laser_al/rear_plate.sc` | 1 | laser cut | Rear plate |
| CG-103 | `laser_al/front_fascia.sc` | 1 | laser cut | Front fascia |
| CG-104 | `laser_al/top_tab.sc` | 1 | laser cut | Roof tab |
| CG-105 | `laser_al/yoke_bottom.sc` | 1 | laser cut | Latch hook, bottom |
| CG-106 | `laser_al/yoke_top.sc` | 1 | laser cut | Latch hook, top |
| CG-107 | `laser_al/latch_servo_plate.sc` | 1 | laser cut | Latch servo plate |
| CG-201 | `laser_al/thigh.sc` | 2 | laser cut | Thigh |
| CG-202 | `laser_al/shank.sc` | 2 | laser cut | Shank |
| CG-203 | `laser_al/crank.sc` | 2 | laser cut | Knee crank |
| CG-204 | `laser_al/push_rod.sc` | 2 | laser cut | Knee push rod |
| CG-205 | `laser_al/hip_link.sc` | 2 | laser cut | Hip drive link |
| CG-206 | `laser_al/hip_arm.sc` | 2 | laser cut | Hip drive arm |
| CG-207 | `laser_al/horn_adapter.sc` | 2 | laser cut | Horn adapter |
| CG-401 | `machined/knee_hub.sc` | 2 | turned / machined | Knee hub |
| CG-402 | `machined/hub_cap.sc` | 2 | turned / machined | Hub cap |
| CG-301 | `printed/top_cover.sc` | 1 | 3D print | Top cover |
| CG-302 | `printed/belly_tray.sc` | 1 | 3D print | Belly tray |
| CG-303 | `printed/rear_module.sc` | 1 | 3D print | Rear module |
| CG-304 | `printed/pogo_pedestal.sc` | 1 | 3D print | Pogo pedestal |
| CG-305 | `printed/bumpers.sc` | 1 | 3D print | Bumper set |
| CG-306 | `printed/aruco_marker.sc` | 1 | 3D print | ArUco marker |
| CG-307 | `printed/tof_bracket.sc` | 1 | 3D print | Depth camera bracket |
| CG-308 | `printed/wheel_spacer.sc` | 2 | 3D print | Wheel spacer |
| CG-309 | `printed/latch_column.sc` | 1 | 3D print | Latch column |
| CG-403 | `machined/nose_cone.sc` | 1 | turned / machined | Nose cone |

## Parts to buy

| Part no. | File (under parts/) | Qty | What it is |
|---|---|---|---|
| CG-501 | `purchased/servo_st3215.sc` | 4 | Feetech ST3215 servo |
| CG-501 | `purchased/servo_horn_st3215.sc` | 4 | Metal horn supplied with the ST3215: 19.2 mm disc, four M3 holes on a 14 mm circle, held by the M3 x 6 centre screw |
| CG-502 | `purchased/latch_servo_hd1910.sc` | 1 | Feetech HD-1910-C001 dual-shaft servo |
| CG-502 | `purchased/latch_servo_horn.sc` | 2 | Horn of the HD-1910 (two per servo, drive and idler): 16 mm disc, eight M2 holes on a 12 mm circle |
| CG-503 | `purchased/wheel_ddsm210_stator.sc` | 2 | Waveshare DDSM210 hub wheel, fixed side: the 25 mm mounting boss with three 2.3 mm holes, 6 deep, on an 18 mm circle, and the cable socket (not drawn) |
| CG-503 | `purchased/wheel_ddsm210_rotor.sc` | 2 | Waveshare DDSM210 hub wheel, turning side (same bought part as the stator) |
| CG-504 | `purchased/battery_5s.sc` | 1 | 5S 18650 pack, cells across the body |
| CG-505 | `purchased/pi5_with_cooler.sc` | 1 | Raspberry Pi 5 with Active Cooler, hung component side up |
| CG-506 | `purchased/tof_camera.sc` | 1 | Arducam ToF camera B0410 |
| CG-507 | `purchased/colour_camera.sc` | 1 | 5 MP OV5647 camera board, 25 x 24 |
| CG-508 | `purchased/imu.sc` | 1 | IMU breakout, hung under the cover |
| CG-509 | `purchased/buck_12v.sc` | 1 | 12 V 8 A buck converter, bonded to the rear floor |
| CG-510 | `purchased/buck_5v.sc` | 1 | 5 V 5 A buck converter, bonded to the rear floor |
| CG-511 | `purchased/pogo_female.sc` | 1 | 4-pin magnetic link connector, female |
| CG-512 | `purchased/pogo_male.sc` | 1 | 4-pin magnetic link connector, male |

## Fasteners, bearings and spacers (per robot)

| Part no. | File (under parts/) | Qty | What it is |
|---|---|---|---|
| HW-DOW-5x5 | `hardware/dowel_pin_d5x5.sc` | 1 | Dowel pin 5 m6 x 5, ISO 8734: the roof lock pin, pressed into the roof tab |
| HW-CSK-M3x8 | `hardware/screw_m3x8_csk.sc` | 12 | Countersunk socket screw M3 x 8, ISO 10642 (head drawn 6.0) |
| HW-CSK-M3x6 | `hardware/screw_m3x6_csk.sc` | 27 | Countersunk socket screw M3 x 6, ISO 10642 (head drawn 6.0) |
| HW-BUT-M3x8 | `hardware/screw_m3x8_button.sc` | 10 | Button head screw M3 x 8, ISO 7380-1 |
| HW-PAN-M3x12 | `hardware/screw_m3x12_pan.sc` | 2 | Pan head screw M3 x 12, ISO 7045 |
| HW-STO-M3x12 | `hardware/standoff_m3_d6x12.sc` | 4 | Round standoff, M3 female both ends, 6 across x 12 long |
| HW-STO-M2.5x20 | `hardware/standoff_m2p5_d5x20.sc` | 4 | Round standoff, M2.5 female both ends, 5 across x 20 long |
| HW-CSK-M2.5x6 | `hardware/screw_m2p5x6_csk.sc` | 4 | Countersunk socket screw M2.5 x 6, ISO 10642 |
| HW-PAN-M2.5x5 | `hardware/screw_m2p5x5_pan.sc` | 7 | Pan head screw M2.5 x 5, ISO 7045 |
| HW-PAN-M2.5x6 | `hardware/screw_m2p5x6_pan.sc` | 2 | Pan head screw M2.5 x 6, ISO 7045 |
| HW-BUT-M3x6 | `hardware/screw_m3x6_button.sc` | 3 | Button head screw M3 x 6, ISO 7380-1 |
| HW-SPC-4x2.2x3 | `hardware/spacer_m2_d4x3.sc` | 4 | Round spacer 4 OD x 2.2 bore x 3 long |
| HW-CSK-M2x8 | `hardware/screw_m2x8_csk.sc` | 4 | Countersunk socket screw M2 x 8, ISO 10642 |
| HW-NUT-M2 | `hardware/nut_m2.sc` | 4 | Hex nut M2, ISO 4032 (drawn round, 4 across flats) |
| HW-CSK-ST2x6 | `hardware/screw_st2x6_csk.sc` | 4 | Countersunk self-tapping screw for plastic, 2 x 6 |
| HW-STO-M3x38.2-spine | `hardware/standoff_m3_d6x38p2.sc` | 1 | Round standoff, M3 female both ends, 6 across x 38.2 long |
| HW-CSK-M2x14 | `hardware/screw_m2x14_csk.sc` | 4 | Countersunk socket screw M2 x 14, ISO 10642 |
| HW-CSK-M2x4 | `hardware/screw_m2x4_csk.sc` | 4 | Countersunk socket screw M2 x 4, ISO 10642 |
| HW-CSK-ST2x8 | `hardware/screw_st2x8_csk.sc` | 16 | Countersunk self-tapping screw for plastic, 2 x 8 |
| HW-CSK-M3x20 | `hardware/screw_m3x20_csk.sc` | 8 | Countersunk socket screw M3 x 20, ISO 10642 (head drawn 6.0) |
| HW-6704-2RS | `hardware/bearing_6704_2rs.sc` | 2 | Thin-section ball bearing 6704-2RS, 20 x 27 x 4 |
| HW-PAN-ST2.9x13 | `hardware/screw_st2p9x13_pan.sc` | 6 | Pan head screw ST2.9 self-tapping x 13, ISO 7049 |
| HW-SHIM-3x6x1 | `hardware/washer_m3_shim_1p0.sc` | 8 | Shim ring 3 x 6 x 1.0, DIN 988 |
| HW-SHS-4x4 | `hardware/shoulder_screw_d4x4_m3.sc` | 10 | Shoulder screw, 4 mm shoulder x 4, M3 thread x 4, ultra-low head 6 x 1.3 |
| HW-GFM-0405-03 | `hardware/bushing_gfm_0405_03.sc` | 10 | igus iglidur G flanged bushing GFM-0405-03: 4 x 5.5 x 3, flange 9.5 x 0.75 |
| HW-SHIM-3x6x0.5 | `hardware/washer_m3_shim_0p5.sc` | 2 | Shim ring 3 x 6 x 0.5, DIN 988 |
| HW-SHS-4x8 | `hardware/shoulder_screw_d4x8_m3.sc` | 2 | Shoulder screw, 4 mm shoulder x 8, M3 thread x 4, ultra-low head 6 x 1.3 |
| HW-SPC-6x4.3x4 | `hardware/spacer_m4_d6x4.sc` | 2 | Round spacer 6 OD x 4.3 bore x 4 long |

`exports/bom_conga_robot.csv` has all of the above with quantities for the pair, plus what is needed but not drawn:
30 heat-set inserts, 0.2 mm shims, threadlocker, bearing retaining compound and foam tape. Screws are drawn with
their shank at the thread's root diameter, and hex nuts as round.

## Bought-part data: where it came from, and what to check on the real part

| Part | Source | Not confirmed: check before cutting |
|---|---|---|
| ST3215 servo | Feetech spec sheet ST-3215-C018 and Waveshare's 2D drawing and STEP model | depth of the mounting holes (drawn 8); horn diameter (19.2 on the drawing, 20 in one model) and thickness |
| DDSM210 wheel | Waveshare wiki and product drawings | **tyre diameter: 72.6 on one drawing, 74.5 (new tread) on the other; drawn 72.6**; screw size for the 2.3 mm holes (2.9 self-tapping assumed); where the cable socket sits on the boss |
| HD-1910 latch servo | Feetech product page and wiki STEP | the STEP's internal name is another model in the same case; thread of the 1.6 mm holes |
| Arducam ToF B0410 | Arducam's STEP model | hole positions are from the model only; board revision |
| OV5647 camera | community drawing and clone datasheet | hole diameter (2 or 2.2), lens height |
| Pi 5 and Active Cooler | Raspberry Pi mechanical drawings | height of the cooler above the board (drawn 10) |
| igus GFM-0405-03 | igus catalogue | whether b1 = 3 includes the flange (assumed yes) |
| IMU breakout | none: the board is not chosen | size and hole pattern are placeholders |

## Checks

Run on the files in this folder (`build/check_*.py`):

- `check_parts.py`: all 70 part files have the expected bodies and volumes.
- `check_static.py` on `conga_robot.sc`: 243 bodies, no overlap of 0.05 mm3 or more.
- `check_static.py` on `conga_pair.sc`: 486 bodies; the only overlap is the pogo pins pressing 1 mm into the
  leader's connector (2.5 mm3, by design). The same at ride heights 60, 90, 145 and 165 mm.
- `check_leg_sweep.py`: the left leg swept through a 7 x 7 grid of hip angle x knee angle from stop to stop, beside the chassis:
  no collision. (Rev G's leg collides near its forward hip stop: see below.)
- Ride height 60 and 165 mm: hip servo -30.0 and +32.7 deg, knee servo +18.5 and -27.6 deg, as the rev G
  kinematics give; wheels stay on z = 0.
- Leader's latch stepped from locked to open with the follower's pins seated: the hooks clear both pins all the way.

Not checked: the right leg's sweep (it is the mirror image; the static check covers it at cruise), strength,
tolerance stacks, and anything about cables.

## Changed from rev G

- **Overall width 176.3 mm** (rev G: 169.2). The leg stack is deeper: real pivots need room for flanges and
  screw heads, and the hip link moved inboard of the thigh. Length and height are unchanged.
- **Six leg planes instead of five.** In rev G the hip link's pin crosses the thigh's plane and the hip link shares
  a plane with the knee horn's hub; swept to its forward hip stop, rev G's hip arm runs 1.5 mm into the knee horn.
  Rev G only checked clashes at ride-height poses, which do not reach that far.
- **Forward hip stop at +45.1 deg**, not +59. The hip link's waist closes on the knee column as the thigh swings
  forward. This drops one corner of rev G's range: at ride height 165 mm the wheel reaches about 25 mm forward of
  the hip, not 40. Every other pose of rev G's range is inside the stops.
- **Knee stop moved from the hip to the knee** (a shoulder screw in the thigh, arc slot in the shank). At the hip
  it would have to sit inside the hip bearing.
- **Hip stops** are 6 mm standoffs screwed from inside the plate, not 4 mm pins.
- **Wheel**: three screws, not four; real boss and width; a spacer part.
- **Servo geometry**: output axis 10.11 mm from the case end (rev G 11.3); horn top 0.4 mm proud of the side plate.
- **Body**: full-height fascia with a notch for the depth camera; rear module replaces the socket funnel and
  adds the rear floor and posts; cover gains ribs and a front boss; roof tab is longer (35 mm) and 3 mm thick.
- **Latch**: corrected yoke; stops are the servo plate's slot ends, so the two stop pins are gone; latch servo
  2 mm lower; roof lock pin 5 mm long so it clears the leader's servo horn.
- **Depth camera** at x = 70.0 (rev G 69) and y = -16.5, colour camera at y = 19.5, so the real boards clear the
  servos behind them and the leader's marker in front.
- **Buck converters** turned 90 degrees and moved forward, clear of the rear posts.
- **Mass in CAD 1613 g** with fasteners drawn (rev G: 1573 g plus an estimated 90 g).

## Not designed yet

- Cable routes: the wheel cable from the spacer slot to the body, servo leads, camera ribbons.
- Battery hold-down, BMS and fuse; a cover over the cells.
- The TPU lip of the coupler pocket.
- Fits and tolerances beyond those named here; screw torques.
- Strength. Two things to look at first: the 3 mm tapped aluminium carriers of the shoulder screws at servo
  stall (about 150 N on an M3 thread), and the single-row hip bearing carrying the wheel's offset load.

## Assembly order, in short

1. Press bushings into the hip links, push rods and shanks; bond a 6704 into each thigh; tap the M3 holes.
2. Screw each servo to its side plate. Fit horns, the hip arms and the knee columns (adapter, hub, thigh on its
   bearing, cap, crank).
3. Fit the links with their shoulder screws and shims; set the end play. Fit wheel spacers and wheels.
4. Fit the hip stops. Join the side plates with the belly tray and rear module; fit rear plate, fascia and nose.
5. Build the latch on its plate (servo, column, hooks, spine) and screw the plate to the posts.
6. Fit Pi, IMU and depth camera to the cover; close the cover; fit the roof tab.

## Rebuilding

```
python3 build/build_all.py           # generate scripts, build every part and assembly headlessly
python3 build/check_parts.py
python3 build/check_static.py assemblies/conga_robot.sc
python3 build/check_leg_sweep.py . left 7      # about 15 minutes
python3 build/export_all.py          # DXF, STL, STEP
python3 build/write_bom.py
```

`build/gen_conga.py` holds every dimension; change it there and rebuild. `build/revG/` keeps the rev G generator.
The pair's coupler joint names the two chassis by occurrence id; `build_all.py` reads the ids from the built
robot and writes them to `build/scripts/_pair_ids.json` before it builds the pair.

## Working live in SolidCraft

The SolidCraft control server may only read and write its own temp folder unless it is started with
`--allow-path /home/roy/Conga`. Without that, a live session works on a copy. Open the files in this folder
through File > Open, or start the server with the option, so that saves land here.

## Change log

- **2026-12-09, rev G rebuild.** 38 part files and 5 assemblies from the rev G pack; every body matched its STEP.
- **2026-12-09, constraints and end stops.** Pair grounded and coupled chassis to chassis; wheels held on the
  floor; end stops modelled where they act.
- **2026-12-09, rev H.** Detailed to be buildable, as this file describes.
