"""Printable wheel corner: motor inside the wheel, bushing carries the load."""
import cadquery as cq
from . import params as p


def cyl(d, y0, y1, x=0.0, z=0.0):
    """Cylinder along Y from y0 to y1."""
    return cq.Workplane("XZ", origin=(x, y0, z)).circle(d / 2).extrude(-(y1 - y0))


def box(sx, sz, y0, y1):
    return cq.Workplane("XY").box(sx, y1 - y0, sz).translate((0, (y0 + y1) / 2, 0))


def vcyl(d, x, y, z0, z1):
    return cq.Workplane("XY", origin=(x, y, z0)).circle(d / 2).extrude(z1 - z0)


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
    # Tube stops 0.15 short so the cap clamps the inner race, not the plastic.
    tube_end = p.BRG_Y1 - 0.15
    body = cyl(p.BRG_ID - p.SEAT_CLEAR, p.BRG_Y0, tube_end)
    body = body.union(cyl(p.SHOULDER_D, p.TUBE_Y_IN, p.BRG_Y0))
    pillar = cq.Workplane("XY").box(10, 9, 2 * p.PIVOT_Z).edges("|Z").fillet(2)
    body = body.union(pillar.translate((0, p.PIVOT_Y, 0)))
    ax, ay = p.STEER_ARM
    arm = (cq.Workplane("XY", origin=(0, 0, -2.5))
           .polyline([(-6, -13), (ax - 3.5, ay + 2), (ax + 2, ay - 3.5), (-6, -22)])
           .close().extrude(5))
    body = body.union(arm).union(vcyl(9, ax, ay, -2.5, 2.5))

    back = p.BRG_Y1 - p.GEARBOX_L - p.CAN_L
    c = p.MOTOR_CLEAR
    body = body.cut(box(p.MOTOR_W + c, p.MOTOR_H + c, back, 10))
    body = body.cut(box(10, 7.5, p.TUBE_Y_IN - 1, back + 1))   # terminals and wires
    for s in (1, -1):
        body = body.cut(cyl(1.6, tube_end - 8, tube_end + 1, z=s * p.CAP_SCREW_Z))
        z0, z1 = sorted((s * 11.0, s * (p.PIVOT_Z + 1)))
        body = body.cut(vcyl(p.PIVOT_PILOT, 0, p.PIVOT_Y, z0, z1))
    return body.cut(vcyl(p.PIVOT_PILOT, ax, ay, -5, 5))


def motor_cap():
    y0, y1 = p.BRG_Y1, p.BRG_Y1 + p.CAP_T
    cap = cyl(p.SHOULDER_D, y0, y1).cut(cyl(5, y0, y1))
    for s in (1, -1):
        cap = cap.cut(cyl(2.3, y0, y1, z=s * p.CAP_SCREW_Z))
    return cap


def _plate_holes(d, y0, y1):
    import math
    r = p.PLATE_SCREW_R * math.sqrt(0.5)
    out = None
    for x in (r, -r):
        for z in (r, -r):
            h = cyl(d, y0, y1, x, z)
            out = h if out is None else out.union(h)
    return out


def rim():
    w = p.WHEEL_W / 2
    hr, ri, ro = p.HOUSING_OD / 2, p.RIM_ID / 2, p.RIM_OD / 2
    ring = cyl(2 * ro, -w, w).cut(cyl(2 * ri, -w, w))
    # Groove that locks the tire sideways.
    ring = ring.cut(cyl(2 * ro, -4, 4).cut(cyl(2 * ro - 2, -4, 4)))
    # Conical web, workplane XY revolved around Y.
    web = (cq.Workplane("XY")
           .polyline([(hr - 2, 3), (ri + 1, 13.5), (ri + 1, w), (hr - 2, p.HOUSING_Y1)])
           .close().revolve(360, (0, 0, 0), (0, 1, 0)))
    housing = cyl(2 * hr, p.BRG_Y0 - p.LIP_T, p.HOUSING_Y1)
    web = web.cut(cyl(2 * hr - 1, p.HOUSING_Y1, w + 1))
    body = ring.union(web).union(housing)
    body = body.cut(cyl(p.LIP_ID, -5, 20))
    body = body.cut(cyl(p.BRG_OD + p.SEAT_CLEAR, p.BRG_Y0, 20))
    for i in range(6):
        body = body.cut(cyl(9, 0, 20, x=26.5).rotate((0, 0, 0), (0, 1, 0), 60 * i))
    return body.cut(_plate_holes(2.1, p.HOUSING_Y1 - 7, p.HOUSING_Y1 + 1))


def drive_plate():
    y0, y1 = p.HOUSING_Y1, p.HOUSING_Y1 + p.PLATE_T
    body = cyl(p.HOUSING_OD - 1.5, y0, y1).union(cyl(10, y0, p.BOSS_Y1))
    # Spigot retains the bearing's outer race only.
    spigot = cyl(p.BRG_OD - 0.15, p.BRG_Y1, y0).cut(cyl(p.LIP_ID, p.BRG_Y1, y0))
    body = body.union(spigot)
    body = body.cut(d_shaft(y0 - 1, p.BOSS_Y1 + 1, clear=0.15))
    return body.cut(_plate_holes(2.8, y0, y1))


def tire():
    """TPU tire with two staggered rows of chunky blocks."""
    w = p.WHEEL_W / 2
    base_d = p.TIRE_OD - 4
    body = cyl(base_d, -w, w).cut(cyl(p.RIM_OD, -w, w))
    body = body.union(cyl(p.RIM_OD, -3.8, 3.8).cut(cyl(p.RIM_OD - 1.8, -3.8, 3.8)))
    n = 16
    shell = cyl(p.TIRE_OD, -w, w).cut(cyl(base_d - 1, -w, w))
    blocks = None
    for i in range(n):
        for y0, y1, off in ((1.5, w, 0.0), (-w, -1.5, 0.5)):
            b = (cq.Workplane("XY").box(10, y1 - y0, 8)
                 .translate((0, (y0 + y1) / 2, p.TIRE_OD / 2 - 2))
                 .rotate((0, 0, 0), (0, 1, 0), 360 / n * (i + off)))
            blocks = b if blocks is None else blocks.add(b)
    return body.union(shell.intersect(blocks.combine()))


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


PRINTED = {"upright": upright, "bushing": bushing, "motor_cap": motor_cap, "rim": rim,
           "drive_plate": drive_plate, "tire": tire, "bench_fork": bench_fork}
BOUGHT = {"motor": motor}      # bearing() is an optional swap for the bushing
STEERED = ("upright", "motor_cap", "rim", "drive_plate", "tire", "motor", "bushing")


def parts():
    return {k: f() for k, f in {**PRINTED, **BOUGHT}.items()}


def steer(shape, deg):
    return shape.rotate((0, p.PIVOT_Y, 0), (0, p.PIVOT_Y, 1), deg)
