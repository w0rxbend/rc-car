"""Wheel corner: motor inside the wheel, printed bushing carries the load.

Corner frame: X forward, Y outboard, Z up, origin at the wheel centre.
Every part except the tire and wheel is Z-symmetric, so one STL serves left and right.
"""
import math

import cadquery as cq
from . import params as p

# --- Private to this file ---
RIM_RELIEF_Y = (-16.5, 10.0)    # inside of the barrel, thinned to RIM_WALL between two beads
GROOVE_HALF, GROOVE_T = 4.0, 1.0    # tire groove in the rim
WEB_T = 4.2                 # axial thickness of the 45 deg spoke cone
WINDOW_R = (20.6, 33.3)     # radial extent of the rim windows
SPOKE_W = (9.0, 6.5)        # six bold spokes, tapering from hub to lip
RIB_T = 1.4                 # ribs inside the tire
WINDOW_FILLET = 3.5         # sharp corners here had stress peaks
RING_R = (34.6, 37.6)       # accent ring on the rim lip; its outer edge holds the tire bead
RING_T = 1.6
LEG_R, LEG_W, LEG_Y0 = (35.0, 37.0), 6.0, 11.0      # ring legs: half in the rim, half in the tire
LEG_BARB = 0.6              # snaps into the soft tire bead
PLATE_FLARE_Y = 11.6        # drive plate: full width up to here, so the screw heads have a seat
SCREW_DEG = tuple(i * 360 / p.PLATE_SCREW_N for i in range(p.PLATE_SCREW_N))


def cyl(d, y0, y1, x=0.0, z=0.0):
    """Cylinder along Y from y0 to y1."""
    return cq.Workplane("XZ", origin=(x, y0, z)).circle(d / 2).extrude(-(y1 - y0))


def box(sx, sz, y0, y1):
    return cq.Workplane("XY").box(sx, y1 - y0, sz).translate((0, (y0 + y1) / 2, 0))


def block(x, y, z):
    """Box from three (min, max) pairs."""
    return cq.Workplane("XY").box(x[1] - x[0], y[1] - y[0], z[1] - z[0], centered=False).translate(
        (x[0], y[0], z[0]))


def vcyl(d, x, y, z0, z1):
    return cq.Workplane("XY", origin=(x, y, z0)).circle(d / 2).extrude(z1 - z0)


def spin(points):
    """Revolve an (r, y) polygon around the wheel axis."""
    return cq.Workplane("XY").polyline(points).close().revolve(360, (0, 0, 0), (0, 1, 0))


def turn(shape, deg):
    """Rotate around the wheel axis."""
    return shape.rotate((0, 0, 0), (0, 1, 0), deg)


def d_shaft(y0, y1, clear=0.0):
    d = p.SHAFT_D + clear
    cut_z = p.SHAFT_FLAT + clear / 2 - p.SHAFT_D / 2
    keep = cq.Workplane("XY").box(10, y1 - y0, 10).translate(
        (0, (y0 + y1) / 2, cut_z - 5))
    return cyl(d, y0, y1).intersect(keep)


def motor():
    face = p.BRG_Y1
    back = face - p.GEARBOX_L
    gearbox = box(p.MOTOR_W, p.MOTOR_H, back, face)
    can = box(p.MOTOR_W, p.MOTOR_H, back - p.CAN_L, back).intersect(
        cyl(p.MOTOR_W, back - p.CAN_L, back))
    return gearbox.union(can).union(d_shaft(face, face + p.SHAFT_L))


def bearing():
    return cyl(p.BRG_OD, p.BRG_Y0, p.BRG_Y1).cut(cyl(p.BRG_ID, p.BRG_Y0, p.BRG_Y1))


def bushing():
    """Printed plain bearing, same envelope as the 6704.

    The core is clamped to the upright; the wheel slides on the outer surface.
    """
    c = p.BUSH_SIDE_CLEAR
    body = cyl(p.SHOULDER_D, p.BRG_Y0, p.BRG_Y1)
    body = body.union(cyl(p.BRG_OD + p.SEAT_CLEAR - p.BUSH_RUN_CLEAR, p.BRG_Y0 + c, p.BRG_Y1 - c))
    return body.cut(cyl(p.BRG_ID + 0.05, p.BRG_Y0, p.BRG_Y1))


def upright():
    # Tube stops 0.15 short so the cap clamps the bushing, not the plastic.
    tube_end, y_in = p.BRG_Y1 - 0.15, p.TUBE_Y_IN
    body = cyl(p.BRG_ID - p.SEAT_CLEAR, p.BRG_Y0, tube_end)
    body = body.union(cyl(p.SHOULDER_D, y_in, p.BRG_Y0))
    pillar = cq.Workplane("XY").box(10, 9, 2 * p.PIVOT_Z).edges("|Z").fillet(2)
    body = body.union(pillar.translate((0, p.PIVOT_Y, 0)))
    # 45 deg gussets: the pillars print without support, inboard end down.
    y_p = p.PIVOT_Y - 2.5
    drop = y_p - y_in
    for s in (1, -1):
        g = (cq.Workplane("YZ", origin=(-5, 0, 0))
             .polyline([(y_in, 0), (y_in, s * (p.PIVOT_Z - drop)), (y_p, s * p.PIVOT_Z), (y_p, 0)])
             .close().extrude(10))
        body = body.union(g)
    ax, ay = p.STEER_ARM
    arm = (cq.Workplane("XY", origin=(0, 0, -2.5))
           .polyline([(-6, -11), (ax - 3.5, ay + 2.8), (ax, y_in), (-6, y_in)])
           .close().extrude(5))
    body = body.union(arm).union(vcyl(9, ax, ay, -2.5, 2.5))

    back = p.BRG_Y1 - p.GEARBOX_L - p.CAN_L
    c = p.MOTOR_CLEAR
    body = body.cut(box(p.MOTOR_W + c, p.MOTOR_H + c, back, 10))
    body = body.cut(box(10, 7.5, y_in - 1, back + 1))   # terminals and wires
    # Strain relief: loop each wire out through its slot and back.
    for a in (150, -150):
        slot = block((3, 12), (y_in - 1, y_in + 3.0), (-1.1, 1.1))
        body = body.cut(turn(slot, a))
    for s in (1, -1):
        body = body.cut(cyl(1.6, tube_end - 8, tube_end + 1, z=s * p.CAP_SCREW_Z))
        z0, z1 = sorted((s * 11.0, s * (p.PIVOT_Z + 1)))
        body = body.cut(vcyl(p.PIVOT_PILOT, 0, p.PIVOT_Y, z0, z1))
    return body.cut(vcyl(p.PIVOT_PILOT, ax, ay, -5, 5))


def motor_cap():
    """Clamps the bushing. The recess leaves CAP_FLOAT over the motor face."""
    y0, y1 = p.BRG_Y1, p.BRG_Y1 + p.CAP_T
    cap = cyl(p.SHOULDER_D, y0, y1).cut(cyl(5, y0, y1))
    cap = cap.cut(box(p.MOTOR_W + 0.6, p.MOTOR_H + 0.6, y0 - 1, y0 + p.CAP_FLOAT))
    for s in (1, -1):
        cap = cap.cut(cyl(2.3, y0, y1, z=s * p.CAP_SCREW_Z))
    return cap


def _coupler_solid(grow, y0, y1):
    """Hub plus two lugs. A 45 deg gusset behind each lug makes it print without support."""
    r, lug_r, w = p.COUPLER_D / 2 + grow, p.COUPLER_LUG_R + grow, p.COUPLER_LUG_W + 2 * grow
    ly0, ly1 = p.COUPLER_LUG_Y
    body = cyl(2 * r, y0, y1)
    end = min(y1, ly1 + lug_r - r)
    lug = (cq.Workplane("XY", origin=(0, 0, -w / 2))
           .polyline([(-lug_r, ly0), (lug_r, ly0), (lug_r, ly1), (lug_r - (end - ly1), end),
                      (-lug_r + (end - ly1), end), (-lug_r, ly1)]).close().extrude(w))
    return body, lug


def coupler():
    """Floating coupler: slides on the D-shaft and turns the drive plate through two lugs."""
    y0, y1 = p.COUPLER_Y
    hub, lug = _coupler_solid(0.0, y0, y1)
    return hub.union(lug).cut(d_shaft(y0 - 1, y1 + 1, clear=0.12))


def _plate_holes(d, y0, y1):
    out = None
    for a in SCREW_DEG:
        h = turn(cyl(d, y0, y1, x=p.PLATE_SCREW_R), a)
        out = h if out is None else out.union(h)
    return out


def rim():
    """Print outboard face down: spokes are a 45 deg cone, support only under the housing."""
    w = p.WHEEL_W / 2
    hr, ri, ro = p.HOUSING_OD / 2, p.RIM_ID / 2, p.RIM_OD / 2
    ring = cyl(2 * ro, -w, w).cut(cyl(2 * ri, -w, w))
    # Groove that locks the tire sideways.
    g, gt = GROOVE_HALF, GROOVE_T
    ring = ring.cut(cyl(2 * ro, -g, g).cut(cyl(2 * (ro - gt), -g, g)))
    # Even wall behind it, with 45 deg steps so it prints without support.
    (y0, y1), r1 = RIM_RELIEF_Y, ro - p.RIM_WALL
    r0, e = r1 - gt, g + p.RIM_WALL
    ring = ring.cut(spin([(ri - 1, y0), (ri, y0), (r1, y0 + r1 - ri), (r1, -e), (r0, gt - e), (r0, e - gt), (r1, e),
                          (r1, y1 - r1 + ri), (ri, y1), (ri - 1, y1)]))
    c = w - ri - 0.5                      # outboard cone surface: y = r + c
    s1 = p.HOUSING_Y1
    web = spin([(hr - 0.5, s1), (s1 - c, s1), (ri + 0.5, w), (ri + 0.5, w - WEB_T),
                (hr - 0.5, hr - 0.5 + c - WEB_T)])
    # Six windows; the spokes between them line up with the screws.
    n = p.RIM_WINDOWS
    (r0, r1), (w0, w1) = WINDOW_R, SPOKE_W
    pts = []
    for r, sw, side in ((r0, w0, -1), (r1, w1, -1), (r1, w1, 1), (r0, w0, 1)):
        a = math.pi / n - math.asin(sw / 2 / r)
        pts.append((r * math.cos(a), side * r * math.sin(a)))
    window = (cq.Workplane("XZ").polyline(pts).close().extrude(40, both=True)
              .edges("|Y").fillet(WINDOW_FILLET))
    for i in range(n):
        web = web.cut(turn(window, 360 / n * (i + 0.5)))
    body = ring.union(web).union(cyl(2 * hr, p.BRG_Y0 - p.LIP_T, s1))
    body = body.cut(cyl(p.LIP_ID, -5, 20))
    body = body.cut(cyl(p.BRG_OD + p.SEAT_CLEAR, p.BRG_Y0, 20))
    for a in LEG_DEG:           # hidden by the ring
        body = body.cut(turn(_ring_leg(.15), a))
    body = body.cut(_kingpin_key())
    return body.cut(_plate_holes(p.M3_PILOT, p.BRG_Y0 - p.LIP_T - 1, s1 + 1))


def _kingpin_key():
    """Radial key hole on the steering axis, in a gap of the tread."""
    return vcyl(p.KINGPIN_KEY_D, 0, p.PIVOT_Y, p.RIM_ID / 2 - 2, p.TIRE_OD / 2 + 1)


def wheel_sweep():
    """Everything rim, tire and ring can touch at any spin angle: windows and tread filled in."""
    w, hr, ri, ro = p.WHEEL_W / 2, p.HOUSING_OD / 2, p.RIM_ID / 2, p.RIM_OD / 2
    c, face = w - ri - 0.5, w + RING_T
    lugs = _lug_outline(-1)[::-1] + _lug_outline(1)[1:]
    # The corners of a lug stand further out than the middle of its flat faces.
    tread = [(min(p.TIRE_OD / 2, r + .35), y) for r, y in lugs]
    return spin([(p.LIP_ID / 2, -p.LIP_T), (hr, -p.LIP_T), (hr, hr + c - WEB_T), (ri, ri + c - WEB_T), (ri, -w), (ro, -w),
                 (_tr(38.0), p.TIRE_Y[0]), *tread, (_bulge(.2), p.TIRE_Y[1]), (RING_R[1], face), (p.LIP_ID / 2, face)])


def drive_plate():
    """Prints outboard face down without support: a 45 deg cone with three screw lobes."""
    y0, y1 = p.HOUSING_Y1, p.HOUSING_Y1 + p.PLATE_T
    ro, top = (p.HOUSING_OD - 1.5) / 2, p.BOSS_Y1
    flare = PLATE_FLARE_Y
    body = spin([(0, y0), (ro, y0), (ro, flare), (ro - (top - flare), top), (0, top)])
    body = body.cut(cyl(25.0, top - .6, top + 1).cut(cyl(23.0, top - .6, top + 1)))      # fine line: a small centre cap
    # Spigot retains the bushing's outer race only.
    body = body.union(cyl(p.BRG_OD - 0.15, p.BRG_Y1, y0 + 0.1).cut(cyl(p.LIP_ID, p.BRG_Y1, y0 + 0.1)))
    # Pocket for the floating coupler, open inboard. It never touches the shaft.
    hub, lug = _coupler_solid(p.COUPLER_FLOAT, y0 - 1, p.COUPLER_Y[1] + 0.5)
    body = body.cut(hub).cut(lug).cut(
        block((-p.COUPLER_LUG_R - .4, p.COUPLER_LUG_R + .4), (y0 - 1, p.COUPLER_LUG_Y[1]),
              (-p.COUPLER_LUG_W / 2 - .4, p.COUPLER_LUG_W / 2 + .4)))
    body = body.cut(_plate_holes(p.M3_CLEAR, y0 - 1, top + 1))
    head = cyl(p.M3_CBORE_D, y1, top + 1, x=p.PLATE_SCREW_R).union(
        block((p.PLATE_SCREW_R, ro + 2), (y1, top + 1), (-p.M3_CBORE_D / 2, p.M3_CBORE_D / 2)))
    for a in SCREW_DEG:
        body = body.cut(turn(head, a))
    return body


# --- Tire and accent ring -------------------------------------------------------

PITCH = 360 / p.TIRE_LUGS
PHASE = .5                  # puts the key hole on +Z between two ribs and two inboard lugs
LUG_HALF = 4.9              # half width of the wide flat faces
LEG_DEG = tuple(PITCH * (2 * i + PHASE) for i in range(p.RING_LEGS))
_K = (p.TIRE_OD - p.RIM_OD) / 28, p.TIRE_W / 44     # the tire is drawn at 100 x 44 mm and scaled to TIRE_OD x TIRE_W


def _tr(r):
    ro = p.RIM_OD / 2
    return ro + (r - ro) * _K[0]


def _ty(y):
    """y from the middle of the tread."""
    return sum(p.TIRE_Y) / 2 + y * _K[1]


def _bulge(u):
    """Radius on the outboard sidewall: 0 beside the accent ring, 1 at the tread."""
    r = RING_R[1] + .3
    return r + u * (_tr(44) - r)


def _ring_leg(grow=0.0):
    (r0, r1), w = LEG_R, LEG_W / 2 + grow
    return block((r0 - grow, r1 + grow), (LEG_Y0 - 2 * grow, p.WHEEL_W / 2 + .5), (-w, w))


def _leg_barb(grow=0.0):
    r, y, w = LEG_R[1], LEG_Y0, LEG_W / 2 + grow
    b = LEG_BARB + grow
    return (cq.Workplane("XY", origin=(0, 0, -w)).polyline(
        [(r - .5, y - grow), (r + .1, y - grow), (r + b, y + .9 - grow), (r + b, y + 1.4), (r - .1, y + 1.5 + b), (r - .5, y + 2.1)])
        .close().extrude(2 * w))


def rim_ring():
    """Thin accent ring. Snaps on last, covers the edge of the tire bead and keys tire and rim together. Prints face down."""
    (r0, r1), y0 = RING_R, p.WHEEL_W / 2
    y1, e = y0 + RING_T, p.EDGE
    body = spin([(r0, y0), (r1, y0), (r1, y1 - e), (r1 - e, y1), (r0 + e / 2, y1), (r0, y1 - e / 2)])
    leg = _ring_leg().intersect(cyl(2 * LEG_R[1], 0, 30)).union(_leg_barb())
    for a in LEG_DEG:
        body = body.union(turn(leg, a))
    return body


def _lug_outline(side):
    """(r, y) of the outer faces of a shoulder lug, from the crown over the shoulder to the end on the sidewall."""
    top = math.sqrt((p.TIRE_OD / 2) ** 2 - LUG_HALF ** 2)         # flat faces: their corners touch TIRE_OD
    if side > 0:
        pts = [(49.0, 13.5), (46.6, 18.0), (44.4, 21.0), (43.2, 22.0), (41.6, 22.0)]
    else:                       # on the print bed: nothing flatter than 45 deg, ends in the flat first-layer ring
        pts = [(49.0, -13.8), (46.6, -17.8), (42.4, -22.0), (41.6, -22.0)]
    return [(top, _ty(0)), (top, _ty(side * 9.0))] + [(_tr(r), _ty(y)) for r, y in pts]


def _lug(points, r0, r1):
    """Faceted block: a polygon (tangent, y) with drafted sides and a bevelled top, standing on the carcass."""
    cx, cy = (sum(q[i] for q in points) / len(points) for i in (0, 1))
    wires = []
    for r, k in ((r0, 1.10), (r1 - 1.0, 1.0), (r1, .82)):
        # polygons lie across +X; tangent runs along Z
        pts = [cq.Vector(r, _ty(cy + (y - cy) * k), cx + (t - cx) * k) for t, y in points]
        wires.append(cq.Wire.makePolygon(pts, close=True))
    return cq.Workplane(obj=cq.Solid.makeLoft(wires, True))


# Outlines of the lugs on the outboard half, (tangent, y) in mm. Every edge that faces the print bed rises by 45 deg or more.
CENTRE_LUG = ((-6.2, 2.6), (0.0, -3.6), (6.0, 2.4), (6.0, 5.6), (1.4, 10.2))
SHOULDER_LUG = ((-5.1, 11.6), (-0.4, 6.8), (4.4, 11.6), (4.4, 15.0), (3.8, 23.0), (-3.8, 23.0), (-5.1, 15.0))


def _lugs():
    """One solid per lug: angular centre blocks in two interlocking rows, long lugs over both shoulders."""
    top = math.sqrt((p.TIRE_OD / 2) ** 2 - LUG_HALF ** 2)
    out = []
    for side in (1, -1):
        centre = _lug([(side * t, side * y) for t, y in CENTRE_LUG][::side], _tr(43), top)
        outline = _lug_outline(side)
        root = [(_tr(r), _ty(side * y)) for r, y in ((41.6, 20.0), (43.0, 14.0), (43.0, 0.0))]      # inside the carcass
        env = (cq.Workplane("XY", origin=(0, 0, -20)).polyline(outline + root)
               .close().extrude(40))
        long = _lug([(side * t, side * y) for t, y in SHOULDER_LUG][::side], _tr(38.5), top + 1.0).intersect(env)
        for i in range(p.TIRE_LUGS):
            # half a pitch apart left and right; the key hole on +Z lies between two inboard shoulder lugs
            half = PHASE + (.5 if side > 0 else 0.0)
            out += [turn(long, PITCH * (i + half)), turn(centre, PITCH * (i + half + .5))]
    return out


def tire():
    """Hollow TPU crawler tire. Prints on its inboard side without support; ribs under the tread carry the load to the rim."""
    ro, w = p.RIM_OD / 2, p.WHEEL_W / 2
    y0, y1 = p.TIRE_Y
    rc = _tr(44.0)
    # Round carcass: 45 deg off the bed, bulging past the rim outboard.
    q = lambda r, y: (_tr(r), _ty(y))
    body = (cq.Workplane("XY").moveTo(ro, -w).lineTo(_tr(38.0), y0).lineTo(*q(41.36, -22))
            .threePointArc(q(43.31, -19.08), q(44, -15.64)).lineTo(*q(44, 12.0))
            .threePointArc((_bulge(.79), _ty(17.4)), (_bulge(.35), _ty(20.5)))
            .threePointArc((_bulge(.14), _ty(20.4)), (_bulge(.06), _ty(19.2)))
            .lineTo(RING_R[1] + .3, w + .6).lineTo(RING_R[1] + .3, w).lineTo(ro, w).close().revolve(360, (0, 0, 0), (0, 1, 0)))
    # Hollow between two beads. Its outboard end is a 45 deg roof when printed.
    ri, t = rc - p.TIRE_WALL, p.TIRE_WALL
    bead = 3.6
    end = w - bead
    solid = spin([(ro - 1, -w + bead), (ro, -w + bead), (_tr(38.0) + .5, y0 + t), (_tr(41.0), y0 + t + .2), (ri, _ty(-15.4)),
                  (ri, end - ri + ro), (ro, end), (ro - 1, end)])
    # Ribs: thin ones, and a thick one round every leg of the ring. A tongue on each sits in the groove of the rim.
    for i in range(p.TIRE_LUGS):
        half = LEG_W / 2 + 1.3 if i % 2 == 0 else RIB_T / 2
        solid = solid.cut(turn(block((ro, rc), (y0, y1), (-half, half)), PITCH * (i + PHASE)))
        solid = solid.cut(turn(block((ro - 0.9, ro), (-3.8, 3.8), (-half, half)), PITCH * (i + PHASE)))
    body = body.union(cyl(p.RIM_OD, -3.8, 3.8).cut(cyl(p.RIM_OD - 1.8, -3.8, 3.8))).cut(solid)
    for a in LEG_DEG:
        body = body.cut(turn(_ring_leg(.1).union(_leg_barb(.1)), a))
    body = cq.Workplane(obj=body.val().fuse(*(s.val() for s in _lugs())).clean())
    return body.cut(_kingpin_key())


def bench_fork():
    """Fixture standing in for the wishbones: clamp it to a table and test."""
    back = -44.0
    plate = cq.Workplane("XY").box(36, 6, 76).translate((0, back - 3, 0))
    z0 = p.PIVOT_Z + 0.5
    body = plate
    for s in (1, -1):
        arm = (cq.Workplane("XY").box(10, p.PIVOT_Y - back, 5)
               .translate((0, (p.PIVOT_Y + back) / 2, s * (z0 + 2.5))))
        lo, hi = sorted((s * z0, s * (z0 + 5)))
        arm = arm.union(vcyl(10, 0, p.PIVOT_Y, lo, hi)).cut(
            vcyl(3.2, 0, p.PIVOT_Y, lo - 1, hi + 1))
        body = body.union(arm)
    for x in (12, -12):
        for z in (33, -33):
            body = body.cut(cyl(4.3, back - 7, back + 1, x, z))
    return body


# --- Print data ---------------------------------------------------------------

def on_bed(shape):
    return shape.translate((0, 0, -shape.val().BoundingBox().zmin))


def _y_up(shape):       # inboard end on the bed
    return on_bed(shape.rotate((0, 0, 0), (1, 0, 0), 90))


def _y_down(shape):     # outboard face on the bed
    return on_bed(shape.rotate((0, 0, 0), (1, 0, 0), -90))


PRINTED = {"upright": upright, "bushing": bushing, "motor_cap": motor_cap, "coupler": coupler,
           "rim": rim, "drive_plate": drive_plate, "rim_ring": rim_ring, "tire": tire,
           "bench_fork": bench_fork}
PRINT_POSE = {"upright": _y_up, "bushing": _y_up, "motor_cap": _y_down, "coupler": _y_down,
              "rim": _y_down, "drive_plate": _y_down, "rim_ring": _y_down, "tire": _y_up,
              "bench_fork": _y_up}
MATERIAL = {"upright": ("PETG", "charcoal"), "bushing": ("PETG", "charcoal"),
            "motor_cap": ("PETG", "charcoal"), "coupler": ("PETG", "charcoal"),
            "rim": ("PETG", "charcoal"), "drive_plate": ("PETG", "charcoal"),
            "rim_ring": ("PETG", "orange"), "tire": ("TPU", "black"),
            "bench_fork": ("PETG", "charcoal")}
QTY = {n: 4 for n in PRINTED} | {"bench_fork": 1}
BOUGHT = {"motor": motor}      # bearing() is an optional swap for the bushing
ROTATING = ("rim", "drive_plate", "coupler", "rim_ring", "tire")
STEERED = ("upright", "motor_cap", "motor", "bushing") + ROTATING


def parts():
    return {k: f() for k, f in {**PRINTED, **BOUGHT}.items()}


def steer(shape, deg):
    return shape.rotate((0, p.PIVOT_Y, 0), (0, p.PIVOT_Y, 1), deg)
