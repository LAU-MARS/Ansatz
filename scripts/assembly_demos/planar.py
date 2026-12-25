"""Six original bench mechanisms with layered links, reamed eyes and pivots.

The construction plane is XY, with positive Z towards the retaining caps.
All holes have clearance. The drive ranges are measured from the drawn pose.
"""
from math import hypot, tau

from common import Scene

Z = (0, 0, 1)
X = (1, 0, 0)
Y = (0, 1, 0)


def _disc(s, i, p, lo, hi, radius):
    s.cylinder(i, (*p, lo), (*p, hi), radius)


def _hole(s, i, p, lo, hi, radius):
    s.cut(i, (*p, lo - 1), (*p, hi + 1), radius)


def _pin(s, i, p, lo, hi):
    """Integral Ø8 pin on the lower part, free clearance for the upper eye."""
    _disc(s, i, p, lo, hi + 1.5, 4)
    _disc(s, i, p, hi + 1, hi + 3, 6.3)


def _link(s, i, a, b, z, width=13, vents=0):
    s.bar(i, (*a, z), (*b, z), width, 6)
    for p in a, b:
        _disc(s, i, p, z - 3, z + 3, 10)
    for n in range(1, vents + 1):
        t = n / (vents + 1)
        p = tuple(u + (v - u) * t for u, v in zip(a, b))
        _hole(s, i, p, z - 3, z + 3, width * .28)


def _rod(s, i, a, b, z=22, vents=3):
    _link(s, i, a, b, z, vents=vents)
    for p in a, b:
        _hole(s, i, p, z - 3, z + 3, 4.25)


def _mount(s, p, height=7, top=15):
    _disc(s, 1, p, -1, height, 13)
    _pin(s, 1, p, height - 1, top)


def _deck(s, x0, x1, width, y=0):
    s.box(1, ((x0 + x1) / 2, y, -3), (x1 - x0, width, 6))
    for x in x0 + 7, x1 - 7:
        for side in -1, 1:
            _hole(s, 1, (x, y + side * (width / 2 - 7)), -6, 0, 2.8)
    s.fixed(1)


def _wheel(s, hub, throw, opposed=False, pin_top=25):
    x, y = hub
    dx, dy = throw[0] - x, throw[1] - y
    radius = hypot(dx, dy)
    _mount(s, hub, top=14)
    _disc(s, 2, hub, 8, 14, radius + 8)
    _hole(s, 2, hub, 8, 14, 4.25)
    # Balance holes clear the crank pin(s) on either end of the diameter.
    for u in -.29, .29:
        for v in -.61, .61:
            _hole(s, 2, (x + u * dx - v * dy, y + u * dy + v * dx),
                  8, 14, .205 * radius)
    if opposed:
        # Opposed throws need different rod planes. An intermediate web
        # joins the two pins above the first rod, clear of both dead centres.
        second = (x - dx, y - dy)
        _disc(s, 2, throw, 13, 29, 4)
        _link(s, 2, throw, second, 31)
        _pin(s, 2, second, 33, 43)
    else:
        _pin(s, 2, throw, 13, pin_top)
    s.revolute(1, 1, 2, (*hub, 11), Z)
    s.drive(1, 'rotation', -tau, tau)


def _slider(opposed):
    if opposed:
        s = Scene('opposed-piston', '对置双活塞',
                  '双曲柄销相差 180°，同一飞轮经两根连杆同步驱动左右活塞。')
        extent, throw, reach = 150, (12, 22), 103
    else:
        s = Scene('slider-crank', '飞轮曲柄滑块',
                  '带减重孔的飞轮拉动连杆，十字头沿双导轨推动穿过导套的活塞杆。')
        extent, throw, reach = 168, (14, 28), 115
    s.body(1, 'GuideBed')
    s.body(2, 'Flywheel')
    _deck(s, -extent - 19 if opposed else -49, extent + 19, 57)
    _wheel(s, (0, 0), throw, opposed)
    for n, sign in enumerate((1, -1) if opposed else (1,)):
        rod = 3 + n * 2
        slide = rod + 1
        joint = 2 + n * 3
        p = tuple(v * sign for v in throw)
        q = (reach * sign, 0)
        suffix = 'Right' if sign == 1 else 'Left'
        s.body(rod, 'Rod' + suffix)
        s.body(slide, 'Crosshead' + suffix)
        for side in -1, 1:
            s.box(1, (sign * (extent + 45) / 2, side * 17, 6),
                  (extent - 45, 5, 14))
        s.box(1, (sign * extent, 0, 7.5), (12, 28, 17))
        s.cut(1, (sign * (extent - 7), 0, 8.5),
              (sign * (extent + 7), 0, 8.5), 5.8)
        z = 22 + 18 * n
        _rod(s, rod, p, q, z)
        s.box(slide, (*q, 8.5), (32, 28, 15))
        s.cylinder(slide, (q[0] + 15 * sign, 0, 8.5),
                   (q[0] + 112 * sign, 0, 8.5), 5.5)
        _pin(s, slide, q, 15, z + 3)
        s.revolute(joint, 2, rod, (*p, z), Z)
        s.revolute(joint + 1, rod, slide, (*q, z), Z)
        s.prismatic(joint + 2, 1, slide, (*q, 8.5), X)
    return s


def _rocker(six):
    # A-B-C-D is a Grashof four-bar. In the six-bar D-C-E forms a
    # triangular bell crank, transmitting the first loop to E-G-F-D.
    if six:
        s = Scene('six-bar', '双闭环六杆摆臂',
                  '三角形中间摇臂联接两个闭环，一根输入轴同时控制两个摇臂的摆角。')
    else:
        s = Scene('crank-rocker', '曲柄摇杆与描点臂',
                  '曲柄连续回转，右侧摇杆往复摆动。上连杆的第三个孔描出非圆轨迹。')
    a, b, c, d = (0, 0), (15, 22), (98, 69), (122, 0)
    e, g, f = (166, 25), (230, 64), (256, 0)
    for i, name in enumerate(('Pedestal', 'Crank', 'Coupler', 'BellCrank' if six else 'Rocker'), 1):
        s.body(i, name)
    _deck(s, -23, 279 if six else 145, 41)
    for p in (a, d, f) if six else (a, d):
        _mount(s, p)
    for i, root, tip in ((2, a, b), (4, d, c)):
        _link(s, i, root, tip, 12, 16)
        _pin(s, i, tip, 14, 25)
    if six:
        _rod(s, 3, b, c)
        s.body(5, 'TieRod')
        s.body(6, 'OutputRocker')
        _link(s, 4, d, e, 12, 15)
        _link(s, 4, c, e, 12, 11)
        _pin(s, 4, e, 14, 25)
        _link(s, 6, f, g, 12, 16, 2)
        _pin(s, 6, g, 14, 25)
        _rod(s, 5, e, g, vents=2)
        _hole(s, 6, f, 9, 15, 4.25)
        s.revolute(5, 4, 5, (*e, 22), Z)
        s.revolute(6, 5, 6, (*g, 22), Z)
        s.revolute(7, 1, 6, (*f, 12), Z)
    else:
        trace = (37, 86)
        _link(s, 3, b, c, 22, vents=3)
        _link(s, 3, b, trace, 22, 11)
        _link(s, 3, c, trace, 22, 11)
        for p in b, c, trace:
            _hole(s, 3, p, 19, 25, 4.25)
    for i, root in ((2, a), (4, d)):
        _hole(s, i, root, 9, 15, 4.25)
    s.revolute(1, 1, 2, (*a, 12), Z)
    s.revolute(2, 2, 3, (*b, 22), Z)
    s.revolute(3, 3, 4, (*c, 22), Z)
    s.revolute(4, 1, 4, (*d, 12), Z)
    s.drive(1, 'rotation', -tau, tau)
    return s


def _slotted():
    s = Scene('slotted-lever', '槽杆急回机构',
              '偏心销驱动滑枕沿长槽往复，摇杆的工作行程与回程对应不同的飞轮转角。')
    for i, name in enumerate(('Base', 'Eccentric', 'SlidingBlock', 'SlottedLever'), 1):
        s.body(i, name)
    _deck(s, -24, 132, 49)
    h, hub, pin = (0, 0), (80, 0), (80, 35)
    length = hypot(*pin)
    u, v = (x / length for x in pin)

    def along(x, y=0):
        return (u * x - v * y, v * x + u * y)

    _wheel(s, hub, pin, pin_top=31)
    _mount(s, h, height=18, top=31)
    s.bar(3, (*along(length - 10), 25), (*along(length + 10), 25), 16, 10)
    _hole(s, 3, pin, 20, 30, 4.25)
    # The slot runs from 29 to 130. The block's centre travels 45–115.
    for side in -11, 11:
        s.bar(4, (*along(18, side), 25), (*along(141, side), 25), 5.5, 12)
    for lo, hi in ((0, 29), (130, 166)):
        s.bar(4, (*along(lo), 25), (*along(hi), 25), 27.5, 12)
    for p in h, along(166):
        _disc(s, 4, p, 19, 31, 13.75)
        _hole(s, 4, p, 19, 31, 4.25)
    s.cylindrical(2, 2, 3, (*pin, 25), Z)
    s.cylindrical(3, 4, 3, (*pin, 25), (u, v, 0))
    s.revolute(4, 1, 4, (*h, 25), Z)
    return s


def _gripper():
    s = Scene('parallel-gripper', '对称平行夹爪',
              '驱动中间推块，分层连杆推动两爪沿垂直于输入的导轨对称开合，钳口始终平行。')
    s.body(1, 'GuidePlate')
    s.body(2, 'Actuator')
    _deck(s, -3, 114, 154)
    for sign in -1, 1:
        s.box(1, (31, sign * 17, 5.5), (61, 5, 13))
        s.box(1, (89 + sign * 17, 0, 4), (5, 150, 10))
    p = (29, 0)
    s.box(2, (*p, 8.5), (24, 28, 15))
    s.cylinder(2, (-35, 0, 8.5), (18, 0, 8.5), 6)
    _pin(s, 2, p, 15, 35)
    s.prismatic(1, 1, 2, (*p, 8.5), X)
    for n, sign in enumerate((1, -1)):
        rod, jaw, joint = 3 + 2 * n, 4 + 2 * n, 2 + 3 * n
        z = 22 + 10 * n
        q = (89, 40 * sign)
        suffix = 'Upper' if sign == 1 else 'Lower'
        s.body(rod, 'Tie' + suffix)
        s.body(jaw, 'Jaw' + suffix)
        _rod(s, rod, p, q, z, 2)
        s.box(jaw, (*q, 8.5), (28, 23, 15))
        s.box(jaw, (121, q[1], 13), (56, 17, 6))
        s.box(jaw, (145, q[1] - 4 * sign, 10), (16, 26, 18))
        _pin(s, jaw, q, 15, z + 3)
        s.revolute(joint, 2, rod, (*p, z), Z)
        s.revolute(joint + 1, rod, jaw, (*q, z), Z)
        s.prismatic(joint + 2, 1, jaw, (*q, 8.5), Y)
    s.drive(1, 'slide', -9.5, 15)
    return s


def scenes():
    return [_slider(False), _slider(True), _rocker(False), _rocker(True), _slotted(), _gripper()]
