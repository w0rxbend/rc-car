"""Rough full-car concept for proportions and packaging. Not printable yet."""
import cadquery as cq
from . import params as p
from .corner import parts, steer, STEERED

COL = {"upright": "orange", "motor_cap": "dark", "rim": "light", "drive_plate": "orange",
       "tire": "black", "motor": "metal", "bearing": "metal", "bench_fork": "yellow"}


def rod(a, b, d):
    a, b = cq.Vector(*a), cq.Vector(*b)
    v = b - a
    return cq.Workplane(obj=cq.Solid.makeCylinder(d / 2, v.Length, a, v))


def block(sx, sy, sz, x, y, z):
    return cq.Workplane("XY").box(sx, sy, sz).translate((x, y, z))


def build(steer_deg=0.0):
    """Return a list of (name, colour, shape)."""
    out = []
    pr = parts()
    hub_y, hx = p.TRACK / 2, p.WHEELBASE / 2
    kp = hub_y + p.PIVOT_Y
    for end, x in (("front", hx), ("rear", -hx)):
        for side, s in (("left", 1), ("right", -1)):
            tag = f"{end}_{side}"
            for n in STEERED:
                sh = pr[n]
                if s < 0:                      # part is Z-symmetric: same STL both sides
                    sh = sh.rotate((0, 0, 0), (1, 0, 0), 180)
                if end == "front":
                    sh = sh.rotate((0, s * p.PIVOT_Y, 0), (0, s * p.PIVOT_Y, 1), steer_deg)
                out.append((f"{tag}_{n}", COL[n], sh.translate((x, s * hub_y, 0))))
            for z in (p.ARM_Z, -p.ARM_Z):
                for dx in (17, -17):
                    out.append((f"{tag}_arm", "orange",
                                rod((x, s * kp, z), (x + dx, s * p.ARM_INNER_Y, z), 5)))
            lo, hi = (x, s * 66, -p.ARM_Z + 4), (x, s * 28, 50)
            mid = tuple(l + (h - l) * 0.75 for l, h in zip(lo, hi))
            out.append((f"{tag}_shock", "metal", rod(lo, hi, 4)))
            out.append((f"{tag}_spring", "red", rod(lo, mid, 10)))
        out.append((f"{end}_bulkhead", "dark", block(42, 56, 54, x, 0, 0)))
        out.append((f"{end}_tower", "dark", block(5, 66, 30, x, 0, 41)))
    tub = block(176, 88, 40, 0, 0, 0).cut(block(170, 82, 40, 0, 0, 3))
    out.append(("tub", "light", tub))
    out.append(("battery", "green", block(*p.BATTERY, -10, 0, -6)))
    out.append(("esp32", "blue", block(63, 28, 5, -40, 22, 11)))
    for x in (0, 22):
        out.append((f"driver_{x}", "red", block(18, 21, 4, x, 24, 11)))
    out.append(("servo", "blue", block(23, 12, 23, 68, 0, 0)))
    cabin = (cq.Workplane("XY", origin=(-10, 0, 20)).rect(150, 88)
             .workplane(offset=34).center(-14, 0).rect(70, 46).loft())
    nose = (cq.Workplane("XY", origin=(70, 0, 27)).rect(84, 54)
            .workplane(offset=18).center(-16, 0).rect(46, 34).loft())
    out += [("cabin", "panel", cabin), ("nose", "panel", nose)]
    for s in (1, -1):
        pts = [(80, s * 30, 28), (18, s * 27, 60), (-60, s * 27, 60), (-112, s * 26, 56)]
        for a, b in zip(pts, pts[1:]):
            out.append(("cage", "dark", rod(a, b, 5)))
    return out
