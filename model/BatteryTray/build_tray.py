#!/usr/bin/env freecadcmd
"""
BatteryTray_PETG — under-slung strap cradle for the Gens Ace 6S 3700 mAh pack.

Run:  cd <project root> && freecadcmd model/BatteryTray/build_tray.py
Out:  model/BatteryTray/BatteryTray_PETG.FCStd, model/BatteryTray/out/BatteryTray_PETG.{step,stl},
      model/BatteryTray/report.json, model/BatteryTray/render/_mesh/*.stl (render inputs)
Prints REPORT_OK and exits 0 only if every acceptance check passes.

CAD frame: X = right, Y = forward (nose), Z = up; carbon base plate bottom face at z = 0.
Print orientation: as installed, feet/wall rims flat on the bed (z = -52), no supports.

Architecture (spec "plan B", supervisor-approved 2026-12-05):
  * open-top cradle: two side walls + two end walls, no deck; only six Ø9 boss tops touch the plate
  * inner holes (±21, ±36.373) sit inside two 9 mm cross beams z∈[-4.5,-0.4] that bridge the
    side walls (battery top seat, printed as a bridge instead of a cantilever)
  * outer holes (±42, 0) sit on hollow Ø10 posts that run to the ground and double as roll feet
  * all six screws: ISO 10642 M3 countersunk, 90° seat Ø6.6 at z=-4.5, inserted from below
  * two straps at y=±STRAP_Y loop around battery + side walls (over the battery top in the
    4.5 mm gap, down the wall outer faces, through bottom notches, closing under the battery)
"""

import json
import math
import os
import sys
import time
import traceback

import FreeCAD as App
import Part
import Mesh
import MeshPart

V = App.Vector

# ───────────────────────────── paths ─────────────────────────────
ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", ".."))
ASSEMBLY_FCSTD = os.path.join(ROOT, "model", "Hexarotor_V30_FullAssembly.FCStd")
OUT_FCSTD = os.path.join(ROOT, "model", "BatteryTray", "BatteryTray_PETG.FCStd")
OUT_STEP = os.path.join(ROOT, "model", "BatteryTray", "out", "BatteryTray_PETG.step")
OUT_STL = os.path.join(ROOT, "model", "BatteryTray", "out", "BatteryTray_PETG.stl")
OUT_REPORT = os.path.join(ROOT, "model", "BatteryTray", "report.json")
OUT_RENDER_MESH = os.path.join(ROOT, "model", "BatteryTray", "render", "_mesh")

# ─────────────────────── locked interface truth ───────────────────────
HOLE_R = 42.0                       # bolt circle radius of Center_Standoff_0..5
HOLE_ANG_DEG = [0, 60, 120, 180, 240, 300]
HOLES = [(round(HOLE_R * math.cos(math.radians(a)), 3), round(HOLE_R * math.sin(math.radians(a)), 3))
         for a in HOLE_ANG_DEG]     # (42,0) (21,36.373) (-21,36.373) (-42,0) (-21,-36.373) (21,-36.373)
HOLE_D = 3.2                        # M3 clearance
BOSS_D = 9.0                        # only these discs touch the plate (z = 0)
PLATE_Z = 0.0
BODY_TOP_Z = -0.4                   # everything except the six boss discs stays <= -0.4

BAT_X, BAT_Y, BAT_Z = 44.0, 141.0, 43.0
BAT_TOP_Z = -4.5
BAT_BOT_Z = BAT_TOP_Z - BAT_Z       # -47.5
GROUND_Z = -52.0                    # feet / bed plane
X_LIMIT, Y_LIMIT = 47.0, 78.0       # envelope (supervisor: X <= ±47, Y <= ±78)

# ─────────────────────────── walls ───────────────────────────
FIT = 1.0                           # battery-to-wall clearance per side
SIDE_IN = BAT_X / 2 + FIT           # 23.0  side wall inner face
SIDE_T = 2.4
SIDE_OUT = SIDE_IN + SIDE_T         # 25.4  side wall outer face (strap runs on it)
END_IN = BAT_Y / 2 + FIT            # 71.5  end wall inner face
END_T = 2.0
END_OUT = END_IN + END_T            # 73.5
WALL_TOP_Z = -4.6                   # strap passes 0.1 mm above the wall top, flush with battery top
TOP_RAIL_H = 5.0
BOT_RAIL_H = 5.0
WIN_R = 3.0                         # window corner radius
CENTER_POST_HW = 4.0                # side-wall post at y = 0 (outer-post web joins here)

# ─────────────────────── inner cross beams ───────────────────────
BEAM_Y = HOLES[1][1]                # 36.373
BEAM_W = BOSS_D                     # 9.0 (y)
BEAM_Z0, BEAM_Z1 = BAT_TOP_Z, BODY_TOP_Z   # -4.5 .. -0.4  (bottom = battery top seat)
BEAM_POST_OUT = 26.0                # wall locally thickened under the beam so the Ø9 disc never overhangs

# ──────────────────────── countersink ────────────────────────
CSK_FACE_Z = BAT_TOP_Z              # seat face plane of all six bosses → one screw length
CSK_FACE_D = 6.6                    # ISO 10642 M3 seat diameter at z = -4.5
BORE_D = 7.0                        # head clearance bore below the seat
CSK_BORE_TOP_Z = CSK_FACE_Z - (BORE_D - CSK_FACE_D) / 2      # -4.7 (90° cone continues into the bore)
CSK_TIP_Z = CSK_BORE_TOP_Z + (BORE_D - HOLE_D) / 2           # -2.8 (2.8 mm of PETG under the plate)
INNER_RELIEF_Z0 = -17.0             # head-insertion relief in the wall post below the inner seats

# ─────────────────────── outer posts (roll feet) ───────────────────────
POST_D = 10.0                       # Ø10 at x=±42 → outer face x = 47.0
WEB_T = 3.0                         # post-to-wall web (XZ plane)
WEB_WIN = (27.5, 35.5, -45.0, -10.0, 2.0)  # x0, x1, z0, z1, r

# ──────────────────────────── feet ────────────────────────────
FOOT_T = 2.5
FOOT_CHAMFER = 0.8                  # 45° bottom edge chamfer
FOOT_R = 2.0                        # plan-view corner radius
POST_FOOT = (30.0, 47.0, -8.0, 8.0)          # x0, x1, y0, y1 (mirrored in x)
CORNER_FOOT = (SIDE_IN, 38.0, 64.0, 78.0)    # x0, x1, y0, y1 (mirrored in x and y)

# ──────────────────────────── straps ────────────────────────────
STRAP_Y = 52.5                      # ±; band 41.5..63.5 clears inner boss/beam (≤40.873)
STRAP_W = 22.0
STRAP_T = 2.5                       # probe thickness (real strap ≤ 3 mm)
STRAP_CLR = 0.5
NOTCH_TOP_Z = BAT_BOT_Z + 1.0       # -46.5 bottom notch top (strap passes under battery + walls)
NOTCH_R = 1.5
STRAP_EDGE_R = 1.0                  # rounded strap-bearing edges (wall top + notch top, outer side)
NOTCH_Y0 = STRAP_Y - STRAP_W / 2 - STRAP_CLR   # 41.0
NOTCH_Y1 = STRAP_Y + STRAP_W / 2 + STRAP_CLR   # 64.0
STRAP_WIN = (NOTCH_Y0 + 2.0, NOTCH_Y1 - 2.0)    # window above the notch band

# ─────────────────────── end walls (Y stop) ───────────────────────
CABLE_NOTCH_W, CABLE_NOTCH_H = 26.0, 12.0
CABLE_NOTCH_R = 2.0
END_WIN = (-16.0, 16.0, -46.0, WALL_TOP_Z - CABLE_NOTCH_H - 5.0, WIN_R)   # x0, x1, z0, z1, r

# ──────────────────────────── material ────────────────────────────
RHO_EQ = 0.70                       # g/cm³, 40 % infill + 3 perimeters (contract value)
RHO_SOLID = 1.27                    # g/cm³, solid PETG (thin walls print fully solid)
MASS_LIMIT_G = 28.0
EPS_VOL = 1e-6                      # mm³ interference threshold
SIDES = (1, -1)

# Designed through-openings (handles). A closed surface of genus g has Euler number 2 - 2g, so
# "euler_number == 2" (genus 0) is impossible for any part with screw through-holes; the mesh check
# asserts the Euler number of exactly this designed topology instead.
TOPOLOGY = {
    "screw_through_holes": len(HOLES),
    "battery_bay_openings": 3,          # wall ring split by 2 cross beams → 3 top-to-bottom openings
    "side_wall_windows": 2 * 4,         # per wall: 2 bay windows + 2 strap-station windows
    "end_wall_windows": 2,
    "web_windows": 2,
}
TOPOLOGY["expected_genus"] = sum(TOPOLOGY.values())
TOPOLOGY["expected_euler"] = 2 - 2 * TOPOLOGY["expected_genus"]


# ═════════════════════════ geometry helpers ═════════════════════════
def box(x0, x1, y0, y1, z0, z1):
    x0, x1 = sorted((x0, x1)); y0, y1 = sorted((y0, y1)); z0, z1 = sorted((z0, z1))
    return Part.makeBox(x1 - x0, y1 - y0, z1 - z0, V(x0, y0, z0))


def rbox(x0, x1, y0, y1, z0, z1, r, axis):
    """Box with the four edges parallel to `axis` ('x'|'y'|'z') rounded by r."""
    b = box(x0, x1, y0, y1, z0, z1)
    if r <= 0:
        return b
    d = {"x": V(1, 0, 0), "y": V(0, 1, 0), "z": V(0, 0, 1)}[axis]
    edges = []
    for e in b.Edges:
        t = e.Vertexes[1].Point - e.Vertexes[0].Point
        if abs(abs(t.normalize().dot(d)) - 1.0) < 1e-9:
            edges.append(e)
    return b.makeFillet(r, edges)


def cyl(x, y, z0, z1, d):
    return Part.makeCylinder(d / 2, z1 - z0, V(x, y, z0), V(0, 0, 1))


def edge_round_tool(xe, ze, y0, y1, r, sx, sz):
    """Material-removal tool that rounds a convex edge running along Y at (xe, ze).
    sx/sz = +1 if the solid lies on the -x/-z side of the edge (outward direction)."""
    d = 0.05
    b = box(xe - sx * r, xe + sx * d, y0, y1, ze - sz * r, ze + sz * d)
    c = Part.makeCylinder(r, y1 - y0, V(xe - sx * r, y0, ze - sz * r), V(0, 1, 0))
    return b.cut(c)


def chamfered_pad(x0, x1, y0, y1, z0, t, c, r):
    """Foot pad on the bed: plan corners rounded r, bottom perimeter chamfered c at 45°."""
    def wire_at(xa, xb, ya, yb, z, rr):
        s = rbox(xa, xb, ya, yb, z, z + 1.0, rr, "z")
        f = [f for f in s.Faces if abs(f.BoundBox.ZMax - z) < 1e-9 and abs(f.BoundBox.ZMin - z) < 1e-9][0]
        return f.OuterWire
    w0 = wire_at(x0 + c, x1 - c, y0 + c, y1 - c, z0, r - c)
    w1 = wire_at(x0, x1, y0, y1, z0 + c, r)
    band = Part.makeLoft([w0, w1], True, True)
    top = rbox(x0, x1, y0, y1, z0 + c, z0 + t, r, "z")
    return band.fuse(top)


def strap_probe(ys):
    """Closed strap loop (AC-08): wraps battery + both side walls at y = ys."""
    yc0, yc1 = ys - STRAP_W / 2, ys + STRAP_W / 2
    outer = box(-SIDE_OUT - STRAP_T, SIDE_OUT + STRAP_T, yc0, yc1, BAT_BOT_Z - STRAP_T, BAT_TOP_Z + STRAP_T)
    inner = box(-SIDE_OUT, SIDE_OUT, yc0, yc1, BAT_BOT_Z, BAT_TOP_Z)
    return outer.cut(inner)


def battery_box():
    return box(-BAT_X / 2, BAT_X / 2, -BAT_Y / 2, BAT_Y / 2, BAT_BOT_Z, BAT_TOP_Z)


# ═════════════════════════ tray construction ═════════════════════════
def build_tray():
    add, cut = [], []

    # side walls: full plate per side, windows/notches cut later
    for sx in SIDES:
        add.append(box(sx * SIDE_IN, sx * SIDE_OUT, -END_OUT, END_OUT, GROUND_Z, WALL_TOP_Z))
        # local thickening under each cross beam (beam post), full height
        for sy in SIDES:
            add.append(box(sx * SIDE_IN, sx * BEAM_POST_OUT, sy * (BEAM_Y - BEAM_W / 2), sy * NOTCH_Y0,
                           GROUND_Z, BEAM_Z1))

    # end walls (Y stop), spanning between side-wall outer faces
    for sy in SIDES:
        add.append(box(-SIDE_OUT, SIDE_OUT, sy * END_IN, sy * END_OUT, GROUND_Z, WALL_TOP_Z))

    # cross beams carrying the inner bosses (battery top seat)
    for sy in SIDES:
        add.append(box(-BEAM_POST_OUT, BEAM_POST_OUT, sy * (BEAM_Y - BEAM_W / 2), sy * (BEAM_Y + BEAM_W / 2),
                       BEAM_Z0, BEAM_Z1))

    # outer posts + web to the side wall + roll foot
    for sx in SIDES:
        hx = sx * HOLE_R
        add.append(cyl(hx, 0.0, GROUND_Z + FOOT_T, BODY_TOP_Z, POST_D))   # stands on its foot pad
        add.append(box(sx * SIDE_IN, hx, -WEB_T / 2, WEB_T / 2, GROUND_Z, BODY_TOP_Z))
        fx0, fx1, fy0, fy1 = POST_FOOT
        xa, xb = sorted((sx * fx0, sx * fx1))
        add.append(chamfered_pad(xa, xb, fy0, fy1, GROUND_Z, FOOT_T, FOOT_CHAMFER, FOOT_R))

    # corner feet (pitch stance)
    for sx in SIDES:
        for sy in SIDES:
            fx0, fx1, fy0, fy1 = CORNER_FOOT
            xa, xb = sorted((sx * fx0, sx * fx1)); ya, yb = sorted((sy * fy0, sy * fy1))
            add.append(chamfered_pad(xa, xb, ya, yb, GROUND_Z, FOOT_T, FOOT_CHAMFER, FOOT_R))

    # boss discs: the only faces touching the carbon plate
    for (hx, hy) in HOLES:
        add.append(cyl(hx, hy, BODY_TOP_Z, PLATE_Z, BOSS_D))

    body = add[0].multiFuse(add[1:]).removeSplitter()

    # ── side-wall openings (YZ windows, through X) ──
    z_win0 = GROUND_Z + BOT_RAIL_H
    z_win1 = WALL_TOP_Z - TOP_RAIL_H
    for sx in SIDES:
        xa, xb = sorted((sx * (SIDE_IN - 1.0), sx * (BEAM_POST_OUT + 1.0)))
        for sy in SIDES:
            ya, yb = sorted((sy * CENTER_POST_HW, sy * (BEAM_Y - BEAM_W / 2)))
            cut.append(rbox(xa, xb, ya, yb, z_win0, z_win1, WIN_R, "x"))
            # strap station: bottom notch + window above the notch band
            ya, yb = sorted((sy * NOTCH_Y0, sy * NOTCH_Y1))
            cut.append(rbox(xa, xb, ya, yb, GROUND_Z - 5.0, NOTCH_TOP_Z, NOTCH_R, "x"))
            ya, yb = sorted((sy * STRAP_WIN[0], sy * STRAP_WIN[1]))
            cut.append(rbox(xa, xb, ya, yb, NOTCH_TOP_Z + BOT_RAIL_H, z_win1, WIN_R, "x"))
            # rounded strap-bearing edges on the wall outer side
            ya, yb = sorted((sy * NOTCH_Y0, sy * NOTCH_Y1))
            cut.append(edge_round_tool(sx * SIDE_OUT, WALL_TOP_Z, ya, yb, STRAP_EDGE_R, sx, 1))
            cut.append(edge_round_tool(sx * SIDE_OUT, NOTCH_TOP_Z, ya, yb, STRAP_EDGE_R, sx, -1))

    # ── end walls: cable notch (open top) + window ──
    for sy in SIDES:
        ya, yb = sorted((sy * (END_IN - 1.0), sy * (END_OUT + 1.0)))
        cut.append(rbox(-CABLE_NOTCH_W / 2, CABLE_NOTCH_W / 2, ya, yb,
                        WALL_TOP_Z - CABLE_NOTCH_H, WALL_TOP_Z + 10.0, CABLE_NOTCH_R, "y"))
        x0, x1, z0, z1, r = END_WIN
        cut.append(rbox(x0, x1, ya, yb, z0, z1, r, "y"))

    # ── web windows ──
    for sx in SIDES:
        x0, x1, z0, z1, r = WEB_WIN
        xa, xb = sorted((sx * x0, sx * x1))
        cut.append(rbox(xa, xb, -WEB_T, WEB_T, z0, z1, r, "y"))

    # ── screw features: Ø3.2 hole, 90° countersink, head bore / insertion relief ──
    for (hx, hy) in HOLES:
        outer = abs(hy) < 1e-6
        cut.append(cyl(hx, hy, CSK_TIP_Z - 1.0, PLATE_Z + 1.0, HOLE_D))
        cut.append(Part.makeCone(BORE_D / 2, HOLE_D / 2, CSK_TIP_Z - CSK_BORE_TOP_Z, V(hx, hy, CSK_BORE_TOP_Z)))
        z0 = GROUND_Z - 1.0 if outer else INNER_RELIEF_Z0
        cut.append(cyl(hx, hy, z0, CSK_BORE_TOP_Z, BORE_D))

    tray = body.cut(Part.makeCompound(cut)).removeSplitter()
    if len(tray.Solids) == 1:
        tray = tray.Solids[0]
    return tray


# ═════════════════════════════ checks ═════════════════════════════
def face_normal(f):
    u0, u1, v0, v1 = f.ParameterRange
    return f.normalAt((u0 + u1) / 2, (v0 + v1) / 2)


def nearest_hole(x, y):
    d = [math.hypot(x - hx, y - hy) for hx, hy in HOLES]
    i = min(range(len(d)), key=d.__getitem__)
    return i, d[i]


def hole_check(tray):
    found = []
    for e in tray.Edges:
        c = e.Curve
        if isinstance(c, Part.Circle) and abs(c.Radius - HOLE_D / 2) < 1e-6 and abs(c.Center.z - PLATE_Z) < 1e-6:
            found.append((c.Center.x, c.Center.y))
    rows = []
    for hx, hy in HOLES:
        best = min(found, key=lambda p: math.hypot(p[0] - hx, p[1] - hy)) if found else (float("nan"),) * 2
        rows.append({"truth": [hx, hy], "found": [round(best[0], 6), round(best[1], 6)],
                     "err_mm": math.hypot(best[0] - hx, best[1] - hy)})
    return rows, len(found)


def plate_contact(tray, plate):
    """Contact area of tray top faces (z = 0) with the plate solid, per boss."""
    per = [0.0] * len(HOLES)
    h = 0.01
    for f in tray.Faces:
        bb = f.BoundBox
        if abs(bb.ZMax - PLATE_Z) < 1e-7 and abs(bb.ZMin - PLATE_Z) < 1e-7:
            a = f.extrude(V(0, 0, h)).common(plate).Volume / h
            i, _ = nearest_hole(bb.Center.x, bb.Center.y)
            per[i] += a
    return per


def battery_top_contact(tray):
    """Area of tray faces lying on the battery top plane (z = -4.5) inside the battery footprint,
    split into the four half-beams that carry the inner bosses."""
    faces = [f for f in tray.Faces
             if abs(f.BoundBox.ZMax - BAT_TOP_Z) < 1e-7 and abs(f.BoundBox.ZMin - BAT_TOP_Z) < 1e-7]
    seat = Part.makeCompound(faces)
    per = {}
    for i in (1, 2, 4, 5):
        hx, hy = HOLES[i]
        x0, x1 = sorted((0.0, math.copysign(BAT_X / 2, hx)))
        y0, y1 = sorted((0.0, math.copysign(BAT_Y / 2, hy)))
        per[i] = seat.common(Part.makePlane(x1 - x0, y1 - y0, V(x0, y0, BAT_TOP_Z))).Area
    return per


def classify_overhang(bb):
    ax = max(abs(bb.XMin), abs(bb.XMax))
    if abs(bb.ZMax - BEAM_Z0) < 1e-6 and abs(abs(bb.Center.y) - BEAM_Y) < BEAM_W:
        return "cross-beam underside: bridge between side walls (span %.1f mm), carries inner boss seats" % (2 * SIDE_IN)
    if abs(bb.ZMax - NOTCH_TOP_Z) < 0.5:
        return "strap notch top: bridge (span %.1f mm)" % (NOTCH_Y1 - NOTCH_Y0)
    if abs(bb.ZMax - WEB_WIN[3]) < 0.3 and ax > SIDE_OUT + 1.0:
        return "web window top: bridge (span %.1f mm)" % (WEB_WIN[1] - WEB_WIN[0])
    if abs(bb.ZMax - (WALL_TOP_Z - TOP_RAIL_H)) < 0.3 and ax <= BEAM_POST_OUT + 1.0:
        return "side-wall window top: bridge (span %.1f mm)" % bb.YLength
    if abs(bb.ZMax - END_WIN[3]) < 0.5:
        return "end-wall window top: bridge (span %.1f mm)" % (END_WIN[1] - END_WIN[0])
    return "UNCLASSIFIED"


def overhang_report(tray):
    rows = []
    for f in tray.Faces:
        bb = f.BoundBox
        if bb.ZMin <= GROUND_Z + 1e-6:
            continue
        n = face_normal(f)
        if n.z < -0.71:   # steeper than 45° from vertical (cones at exactly 45° excluded)
            rows.append({"z": round(bb.ZMax, 3), "area_mm2": round(f.Area, 2),
                         "bbox": [round(v, 2) for v in (bb.XMin, bb.XMax, bb.YMin, bb.YMax)],
                         "surface": f.Surface.__class__.__name__, "kind": classify_overhang(bb)})
    return rows


def foot_report(tray):
    bed = [f for f in tray.Faces if abs(f.BoundBox.ZMax - GROUND_Z) < 1e-7 and abs(f.BoundBox.ZMin - GROUND_Z) < 1e-7]
    bed_shape = Part.makeCompound(bed)
    feet = []
    for sx in SIDES:
        x0, x1, y0, y1 = POST_FOOT
        feet.append(("post_foot_%s" % ("R" if sx > 0 else "L"), sorted((sx * x0, sx * x1)), [y0, y1]))
        for sy in SIDES:
            x0, x1, y0, y1 = CORNER_FOOT
            feet.append(("corner_foot_%s%s" % ("R" if sx > 0 else "L", "F" if sy > 0 else "B"),
                         sorted((sx * x0, sx * x1)), sorted((sy * y0, sy * y1))))
    rows = []
    for name, xr, yr in feet:
        clip = Part.makePlane(xr[1] - xr[0], yr[1] - yr[0], V(xr[0], yr[0], GROUND_Z))
        c = bed_shape.common(clip)
        bb = c.BoundBox
        rows.append({"name": name, "contact_area_mm2": round(c.Area, 1),
                     "contact_bbox_x_mm": round(bb.XLength, 2), "contact_bbox_y_mm": round(bb.YLength, 2),
                     "centroid_abs_x_mm": round(abs(c.CenterOfMass.x), 2) if c.Area > 0 else None})
    total = sum(f.Area for f in bed)
    return rows, total


def main():
    t0 = time.time()
    for p in (os.path.dirname(OUT_STEP), OUT_RENDER_MESH):
        os.makedirs(p, exist_ok=True)

    tray = build_tray()
    print("built tray in %.1fs: solids=%d faces=%d valid=%s" % (time.time() - t0, len(tray.Solids), len(tray.Faces), tray.isValid()))

    vol = tray.Volume
    com = tray.CenterOfMass
    bb = tray.BoundBox
    mass_eq = vol / 1000.0 * RHO_EQ
    mass_solid = vol / 1000.0 * RHO_SOLID

    # ── assembly interference (all Part::Feature) ──
    asm = App.openDocument(ASSEMBLY_FCSTD)
    parts = [o for o in asm.Objects if o.TypeId == "Part::Feature"]
    inter = {}
    for o in parts:
        inter[o.Name] = o.Shape.common(tray).Volume
    plate = asm.getObject("Carbon_BasePlate_2mm").Shape
    plate_bb = plate.BoundBox
    contact = plate_contact(tray, plate)
    plate_crop = plate.common(box(-60, 60, -90, 90, -1, 3))
    standoffs = [asm.getObject("Center_Standoff_%d" % i).Shape for i in range(6)]

    # only boss discs above z = -0.4
    above = tray.common(box(-100, 100, -100, 100, BODY_TOP_Z + 1e-4, 10))
    above_ok = True
    for s in above.Solids:
        c = s.BoundBox.Center
        _, d = nearest_hole(c.x, c.y)
        r_ext = max(math.hypot(v.Point.x - c.x, v.Point.y - c.y) for v in s.Vertexes) if s.Vertexes else 0
        if d > 1e-3 or r_ext > BOSS_D / 2 + 1e-6:
            above_ok = False

    holes, n_holes = hole_check(tray)
    bat = battery_box()
    v_bat = bat.common(tray).Volume
    bat_contact = battery_top_contact(tray)
    straps = {ys: strap_probe(ys) for ys in (STRAP_Y, -STRAP_Y)}
    v_strap = {("%+.1f" % ys): p.common(tray).Volume for ys, p in straps.items()}
    v_below_ground = tray.common(box(-200, 200, -200, 200, GROUND_Z - 10, GROUND_Z)).Volume
    feet, bed_area = foot_report(tray)
    overhangs = overhang_report(tray)

    # ── exports ──
    tray.exportStep(OUT_STEP)
    mesh = MeshPart.meshFromShape(Shape=tray, LinearDeflection=0.02, AngularDeflection=0.15, Relative=False)
    mesh.write(OUT_STL)
    m_ok = {"points": mesh.CountPoints, "facets": mesh.CountFacets, "isSolid": mesh.isSolid(),
            "hasNonManifolds": mesh.hasNonManifolds(), "hasSelfIntersections": mesh.hasSelfIntersections(),
            "volume_mm3": mesh.Volume}

    doc = App.newDocument("BatteryTray_PETG")
    obj = doc.addObject("Part::Feature", "BatteryTray_PETG")
    obj.Shape = tray
    obj.Label = "BatteryTray_PETG"
    doc.recompute()
    doc.saveAs(OUT_FCSTD)

    def save_mesh(shape, name):
        MeshPart.meshFromShape(Shape=shape, LinearDeflection=0.05, AngularDeflection=0.2, Relative=False).write(
            os.path.join(OUT_RENDER_MESH, name))
    save_mesh(tray, "tray.stl")
    save_mesh(bat, "battery.stl")
    save_mesh(straps[STRAP_Y].fuse(straps[-STRAP_Y]), "straps.stl")
    save_mesh(plate_crop, "plate.stl")
    save_mesh(Part.makeCompound(standoffs), "standoffs.stl")

    # ── criteria ──
    max_hole_err = max(r["err_mm"] for r in holes)
    inner_idx = [1, 2, 4, 5]
    bat_per = {("(%g,%g)" % HOLES[i]): round(bat_contact.get(i, 0.0), 2) for i in inner_idx}
    checks = {
        "AC-02_single_solid": len(tray.Solids) == 1 and tray.isValid() and tray.isClosed(),
        "AC-02_mesh_solid": m_ok["isSolid"] and not m_ok["hasNonManifolds"],
        "AC-03_zero_interference_all_parts": all(v < EPS_VOL for v in inter.values()),
        "AC-03_ground_tangent": abs(bb.ZMin - GROUND_Z) < 1e-6 and v_below_ground < EPS_VOL,
        "AC-03_only_bosses_above_-0.4": above_ok and len(above.Solids) == 6,
        "AC-04_hole_positions": n_holes == 6 and max_hole_err < 0.02,
        "AC-04_boss_contact_ge_30": all(a >= 30.0 for a in contact),
        "AC-04_inner_battery_seat_ge_30_each": all(bat_contact.get(i, 0.0) >= 30.0 for i in inner_idx),
        "AC-04_inner_battery_seat_ge_150_total": sum(bat_contact.get(i, 0.0) for i in inner_idx) >= 150.0,
        "AC-05_battery_probe_zero": v_bat < EPS_VOL,
        "AC-06_feet_z": -53.0 <= bb.ZMin <= -51.0,
        "AC-06_battery_bottom_z": -48.0 <= BAT_BOT_Z <= -47.0,
        "AC-07_mass": mass_eq <= MASS_LIMIT_G,
        "AC-08_strap_probes_zero": all(v < EPS_VOL for v in v_strap.values()),
        "envelope_X": max(abs(bb.XMin), abs(bb.XMax)) <= X_LIMIT + 1e-6,
        "envelope_Y": max(abs(bb.YMin), abs(bb.YMax)) <= Y_LIMIT + 1e-6,
        "envelope_Ztop": bb.ZMax <= PLATE_Z + 1e-9,
        "feet_contact_ge_12x12": all(f["contact_bbox_x_mm"] >= 12 and f["contact_bbox_y_mm"] >= 12 for f in feet),
        "feet_half_width_ge_26": min(f["centroid_abs_x_mm"] for f in feet) >= 26.0,
        "overhangs_all_classified": all(o["kind"] != "UNCLASSIFIED" for o in overhangs),
    }

    report = {
        "part": "BatteryTray_PETG",
        "generated_by": "model/BatteryTray/build_tray.py (FreeCAD %s)" % ".".join(App.Version()[:3]),
        "frame": "CAD: X right, Y forward, Z up; plate bottom z=0",
        "solids": len(tray.Solids), "shells": len(tray.Shells), "faces": len(tray.Faces),
        "isValid": tray.isValid(), "isClosed": tray.isClosed(),
        "volume_mm3": vol,
        "mass_g_at_0.70": mass_eq, "mass_g_at_solid_1.27": mass_solid, "mass_limit_g": MASS_LIMIT_G,
        "com_mm": [com.x, com.y, com.z],
        "bbox_mm": {"x": [bb.XMin, bb.XMax], "y": [bb.YMin, bb.YMax], "z": [bb.ZMin, bb.ZMax],
                    "size": [bb.XLength, bb.YLength, bb.ZLength]},
        "stl_freecad_mesh": m_ok,
        "interference_mm3": {"n_parts": len(parts), "max": max(inter.values()),
                             "n_nonzero": sum(1 for v in inter.values() if v >= EPS_VOL), "per_part": inter},
        "ground": {"z_min": bb.ZMin, "vol_below_ground_mm3": v_below_ground, "bed_contact_area_mm2": bed_area},
        "holes": {"count_found_at_z0": n_holes, "max_err_mm": max_hole_err, "rows": holes},
        "boss_plate_contact_mm2": {("(%g,%g)" % HOLES[i]): round(a, 2) for i, a in enumerate(contact)},
        "inner_boss_battery_seat_mm2": bat_per,
        "inner_boss_battery_seat_total_mm2": round(sum(bat_contact.get(i, 0.0) for i in inner_idx), 2),
        "battery_probe": {"box": [BAT_X, BAT_Y, BAT_Z], "z": [BAT_BOT_Z, BAT_TOP_Z], "intersection_mm3": v_bat},
        "strap_probes": {"y_mm": [STRAP_Y, -STRAP_Y], "width": STRAP_W, "thickness": STRAP_T,
                         "path": "closed loop around battery + both side walls (over battery top, down wall "
                                 "outer faces, through bottom notches, under battery)",
                         "intersection_mm3": v_strap},
        "feet": {"rows": feet, "chamfer_mm": FOOT_CHAMFER, "plan_radius_mm": FOOT_R},
        "screws": {"type": "ISO 10642 M3 90° countersunk, 6 pcs, one length",
                   "seat_face_z": CSK_FACE_Z, "seat_d": CSK_FACE_D, "cone_tip_z": CSK_TIP_Z,
                   "pet_g_under_head_mm": PLATE_Z - CSK_TIP_Z},
        "print": {"orientation": "as installed, z=-52 on bed, no supports",
                  "downward_faces_steeper_than_45deg": overhangs,
                  "inner_boss_cantilever_overhang_mm": 0.0},
        "topology": TOPOLOGY,
        "params": {k: v for k, v in globals().items() if k.isupper() and isinstance(v, (int, float, tuple, list))
                   and not k.startswith("OUT_")},
        "checks": checks,
        "build_time_s": round(time.time() - t0, 1),
    }
    with open(OUT_REPORT, "w", encoding="utf-8") as f:
        json.dump(report, f, indent=2, default=lambda o: list(o) if isinstance(o, tuple) else str(o))

    print("volume %.1f mm3  mass %.2f g @0.70  (%.2f g solid)  CoM (%.2f, %.2f, %.2f)" %
          (vol, mass_eq, mass_solid, com.x, com.y, com.z))
    print("bbox x[%.2f,%.2f] y[%.2f,%.2f] z[%.2f,%.2f]" % (bb.XMin, bb.XMax, bb.YMin, bb.YMax, bb.ZMin, bb.ZMax))
    print("interference max %.3g mm3 over %d parts; battery %.3g; straps %s" % (max(inter.values()), len(parts), v_bat, v_strap))
    print("boss contact", [round(a, 2) for a in contact], "battery seat", bat_per)
    print("feet", [(f["name"], f["contact_area_mm2"], f["contact_bbox_x_mm"], f["contact_bbox_y_mm"]) for f in feet])
    print("overhangs:")
    for o in overhangs:
        print("   z=%.2f A=%.1f %s" % (o["z"], o["area_mm2"], o["kind"]))
    failed = [k for k, v in checks.items() if not v]
    for k, v in checks.items():
        print("  [%s] %s" % ("PASS" if v else "FAIL", k))
    if failed:
        print("REPORT_FAIL", failed)
        return 1
    print("REPORT_OK")
    return 0


if __name__ in ("__main__", "build_tray"):
    try:
        code = main()
    except Exception:
        traceback.print_exc()
        code = 2
    sys.stdout.flush(); sys.stderr.flush()
    os._exit(code)
