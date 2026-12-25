"""Z-up CAD geometry for the four original, dimensioned spatial mechanisms."""

import math
from pathlib import Path
import sys

import numpy as np

from common import Scene

# spatial_cases imports its sibling bench_check. Both are local reference
# generators and have no dependency on the optional Gallery data files.
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "fusion360"))
try:
    from spatial_cases import scenes as references
finally:
    sys.path.pop(0)


_UP = np.array([0., 0., 1.])
_O = np.zeros(3)


def _cad(v):
    # Rotate around +X by 90 degrees. Preserve handedness and branch signs.
    x, y, z = v
    return np.array([x, -z, y])


def _unit(v):
    return v / np.linalg.norm(v)


def _bearing(s, p, n, floor):
    """A through bore and a stepped pillow block, including inclined shafts."""
    vertical = _unit(_UP - n[2] * n)
    side = np.cross(n, vertical)
    top = p - 16.5 * vertical
    foot = top.copy()
    foot[2] = floor
    s.cylinder(1, foot - 4 * _UP, foot + 4 * _UP, 25)
    s.cylinder(1, foot + 4 * _UP, foot + 11 * _UP, 14)
    s.cylinder(1, foot + 11 * _UP, top, 9)
    for sign in (-1, 1):
        screw = foot + 19 * sign * side
        s.cylinder(1, screw + 4 * _UP, screw + 7 * _UP, 3)
        s.tube(1, p + sign * 14 * n, p + sign * 17 * n, 15.5, 9.6)
    s.tube(1, p - 14 * n, p + 14 * n, 20, 9.6)
    return foot


def _flange(s, i, p, n):
    tangent = _unit(np.cross(n, _UP))
    radial = np.cross(n, tangent)
    s.cylinder(i, p - n * 8, p, 24)
    s.cylinder(i, p, p + n * 5, 12)
    for offset in (tangent, -tangent, radial, -radial):
        center = p + offset * 18
        s.cylinder(i, center, center + n * 3.5, 3.3)


def _shaft(s, i, n, start, bearing, floor):
    # The driving shaft and the trunnion radials share the center of the 4R.
    s.cylinder(i, start * n, (bearing + 23) * n, 9)
    s.cylinder(i, (bearing - 33) * n, (bearing - 20) * n, 13)
    _flange(s, i, (bearing + 31) * n, n)
    return _bearing(s, bearing * n, n, floor)


def _cardan(s, pivots):
    e, f = pivots[2][1], pivots[3][1]
    s.ball(3, _O, 12)
    feet = []
    for i, n, pivot in [(2, -pivots[1][1], e), (4, pivots[4][1], f)]:
        feet.append(_shaft(s, i, n, 51, 107, -65))
        back = n * 53
        s.cylinder(i, back - 33 * pivot, back + 33 * pivot, 10)
        s.cylinder(i, n * 47, n * 67, 14)
        for sign in (-1, 1):
            radial = pivot * sign
            # Keep the yoke ears outside the spider shoulders and leave the
            # bore clear all the way through for the cross shaft.
            s.tube(i, radial * 26, radial * 40, 12, 6.6)
            s.cylinder(i, radial * 33 + n * 8.5, radial * 33 + back, 7)
            s.ball(i, radial * 33 + back, 10)
            s.cylinder(3, radial * 6, radial * 24, 8.7)
            s.cylinder(3, radial * 24, radial * 41, 6.2)
            s.cylinder(3, radial * 41, radial * 44, 9)
    s.bar(1, *feet, 30, 8)


def _arc(s, i, a, b, radius):
    """Faceted spherical link between radial pins, with bored ends on link 3."""
    angle = math.acos(np.clip(a @ b, -1., 1.))
    tangent = _unit(b - (a @ b) * a)
    for v in (a, b):
        lo, hi = v * (radius - 9), v * (radius + 9)
        if i == 3:
            s.tube(i, lo, hi, 12, 6.4)
        else:
            s.cylinder(i, lo, hi, 12)
    # Stop inside the bearing rims without entering the trunnion bores.
    trim = math.asin(8.5 / radius)
    count = math.ceil(angle / math.radians(16))
    curve = [radius * (a * math.cos(t) + tangent * math.sin(t))
             for t in np.linspace(trim, angle - trim, count + 1)]
    for p, q in zip(curve, curve[1:]):
        s.cylinder(i, p, q, 7)
    for p in curve[1:-1]:
        s.ball(i, p, 7)


def _rocker(s, pivots):
    a, e, f, b = [pivots[i][1] for i in (1, 2, 3, 4)]
    # The two rocker arms move on the inner shell. The outer shell carries
    # the coupler. Radial pins join these shells at e and f.
    feet = []
    for i, base, tip in [(2, a, e), (4, b, f)]:
        _arc(s, i, base, tip, 85)
        feet.append(_shaft(s, i, base, 94, 151, -120))
        s.cylinder(i, tip * 94, tip * 103, 9)
        s.cylinder(i, tip * 103, tip * 125, 6)
        s.cylinder(i, tip * 125, tip * 129, 9)
    _arc(s, 3, e, f, 115)
    s.bar(1, *feet, 30, 8)


def _crank(s, i, p, tip, n):
    """Crank cheek behind the plane of the ball center."""
    offset = n * 24
    s.cylinder(i, p + offset, tip + offset, 7)
    s.cylinder(i, p + n * 15, p + n * 33, 14)
    s.cylinder(i, p + n * 11, p + n * 15, 8)
    s.cylinder(i, tip + n * 17, tip + n * 31, 11)
    s.cylinder(i, tip + n * 31, tip + n * 34, 6)
    s.cylinder(i, tip + n * 7, tip + n * 17, 4.5)
    s.ball(i, tip, 9.2)


def _rod(s, i, p, q, n, m):
    d = _unit(q - p)
    s.cylinder(i, p + d * 44, q - d * 44, 4.5)
    for point, direction, axis in [(p, d, n), (q, -d, m)]:
        s.tube(i, point - axis * 4, point + axis * 4, 13.5, 9.5)
        s.cylinder(i, point + 11 * direction, point + 24 * direction, 6.3)
        s.cylinder(i, point + 24 * direction, point + 39 * direction, 5)
        s.cylinder(i, point + 27 * direction, point + 32 * direction, 7.3)
        s.cylinder(i, point + 39 * direction, point + 44 * direction, 6)


def _linkages(s, pivots):
    dual = 5 in pivots
    origin, normal = pivots[1]
    # The original input axis is +Z (CAD -Y). On the dual mechanism the
    # shared bearing sits between the two spaced crank cheeks.
    if dual:
        s.cylinder(2, origin - normal * 36, origin + normal * 36, 9)
        support = origin
    else:
        s.cylinder(2, origin - normal * 95, origin - normal * 33, 9)
        _flange(s, 2, origin - normal * 103, -normal)
        support = origin - normal * 70
    base = _bearing(s, support, normal, -111)
    for j, rod, output, sign in ([(2, 3, 4, 1), (5, 5, 6, -1)] if dual
                                 else [(2, 3, 4, 1)]):
        tip, rocker = pivots[j][0], pivots[j + 1][0]
        p, axis = pivots[j + 2]
        n, m = -normal * sign, axis * sign
        center = origin + ((tip - origin) @ normal) * normal
        _crank(s, 2, center, tip, n)
        _rod(s, rod, tip, rocker, n, m)
        _crank(s, output, p, rocker, m)
        s.cylinder(output, p + 33 * m, p + 94 * m, 9)
        s.cylinder(output, p + 88 * m, p + 94 * m, 12)
        s.cylinder(output, p + 94 * m, p + 98 * m, 6)
        foot = _bearing(s, p + m * 68, m, -111)
        s.bar(1, base, foot, 30, 8)


_DESIGNS = {
    "cardan": ("cardan", "十字轴万向节", "驱动输入叉旋转一圈，观察夹角为 30° 的输出轴如何改变转速。",
               ("input_yoke", "spider", "output_yoke"), _cardan),
    "rocker": ("spherical-rocker", "球面四杆摇架", "四根转轴交于一点，外层弧形连杆带动内层摇臂摆动。",
               ("input_arm", "outer_coupler", "rocker"), _rocker),
    "rssr": ("skew-rssr", "异面轴球头连杆", "球头连杆在两根异面轴间传递摆动，连杆可绕自身轴线转动。",
             ("crank", "tie_rod", "rocker"), _linkages),
    "dual": ("dual-rssr", "双闭环球头联动", "共用曲轴的两只曲柄相位不同，一圈输入可带动两侧摇臂往复运动。",
             ("crankshaft", "right_rod", "right_rocker", "left_rod", "left_rocker"), _linkages),
}


def scenes():
    result = []
    for spec in references():
        slug, title, description, names, build = _DESIGNS[spec["key"]]
        s = Scene(slug, title, description)
        for i, name in enumerate(("frame", *names), 1):
            s.body(i, name)
        s.fixed(1)
        pivots = {}
        for joint in spec["pivots"]:
            j, a, b = joint["id"], joint["a"], joint["b"]
            p = 10 * _cad(joint["point"])  # cm to mm
            n = None if joint["axis"] is None else _cad(joint["axis"])
            if spec["key"] == "dual" and j != 1:
                # Offset each complete loop along the driving line. This keeps
                # link lengths and phase unchanged, with both crank cheeks
                # between the rods so neither rod crosses the central shaft.
                p += (30 if j < 5 else -30) * pivots[1][1]
            pivots[j] = p, n
            if n is None:
                s.spherical(j, a, b, p)
            else:
                s.revolute(j, a, b, p, n)
        build(s, pivots)
        s.drive(spec["drive"], "rotation", *map(math.radians, spec["safe"]))
        result.append(s)
    return result
