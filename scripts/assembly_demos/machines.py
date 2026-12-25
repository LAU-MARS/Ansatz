"""Three spur transmissions, a four-axis SCARA and a slewing excavator.

All dimensions are millimetres. The gears have module 2, so their pitch
radii in this file are numerically equal to their tooth counts. Shafts,
bearings and housings that stay together are modelled as one rigid body.
"""
from math import cos, pi, radians, sin, tau

from common import Scene

Z = (0, 0, 1)
Y = (0, 1, 0)


def _post(s, i, p, z0, z1, r):
    s.cylinder(i, (*p, z0), (*p, z1), r)


def _drill(s, i, p, z0, z1, r):
    s.cut(i, (*p, z0 - 1), (*p, z1 + 1), r)


def _plate(s, x0, x1, y0, y1):
    s.box(1, ((x0+x1)/2, (y0+y1)/2, -3), (x1-x0, y1-y0, 6))
    for x in x0+7, x1-7:
        for y in y0+7, y1-7:
            _drill(s, 1, (x, y), -6, 0, 2.8)
    s.fixed(1)


def _journal(s, i, name, p, bottom=11, top=11):
    """Base-mounted Ø8 stub axle and a free hub with a 0.2 radial gap."""
    _post(s, 1, p, -1, bottom-6, 6.8)
    _post(s, 1, p, bottom-7, top+7, 4)
    _post(s, 1, p, top+6, top+8, 5.7)
    s.body(i, name)
    s.tube(i, (*p, bottom-5.5), (*p, top+5.5), 8, 4.2)
    s.revolute(99+i, 1, i, (*p, bottom), Z)


def _gear(s, i, p, teeth, phase=0, z=11):
    # The first spoke has a smaller port to distinguish wheel phase in motion.
    s.gear(i, (*p, z), teeth, 2, 8, 6.5, phase)
    r = (teeth+5.5)/2
    for n in range(5):
        angle = n*tau/5 + phase
        center = (p[0]+r*cos(angle), p[1]+r*sin(angle))
        _drill(s, i, center, z-4, z+4, (teeth-10.5)*(.19 if n == 0 else .34))


def _pair():
    s = Scene('spur-pair', '外啮合直齿轮副',
              '模数 2 的 20 齿主动轮驱动 40 齿从动轮，中心距 60 mm。观察小孔标记的反向半速转动。')
    s.body(1, 'BearingPlate')
    _plate(s, -26, 106, -42, 42)
    a, b = (0, 0), (60, 0)
    _journal(s, 2, 'Pinion20', a)
    _journal(s, 3, 'Wheel40', b)
    _gear(s, 2, a, 20)
    _gear(s, 3, b, 40, pi/40)
    s.transmission(201, 101, 102, -20/40)
    s.drive(101, 'rotation', -2.8, 2.8)
    return s


def _compound():
    s = Scene('compound-reducer', '双层复合齿轮减速器',
              '下层 18 齿带动 36 齿，中间轴上的 20 齿再带动上层 30 齿。输出与输入同向，转速为输入的三分之一。')
    s.body(1, 'BearingPlate')
    _plate(s, -25, 142, -43, 43)
    a, b, c = (0, 0), (54, 0), (104, 0)
    _journal(s, 2, 'Input18', a)
    _journal(s, 3, 'Compound36x20', b, 11, 28)
    _journal(s, 4, 'Output30', c, 28, 28)
    _gear(s, 2, a, 18)
    _gear(s, 3, b, 36, pi/36)
    _gear(s, 3, b, 20, z=28)
    _gear(s, 4, c, 30, pi/30, 28)
    s.transmission(201, 101, 102, -18/36)
    s.transmission(202, 102, 103, -20/30)
    s.drive(101, 'rotation', -2.8, 2.8)
    return s


def _idler():
    s = Scene('offset-idler', '折线布置的惰轮传动',
              '20 齿惰轮改变传动路径。输入轮与 24 齿输出轮同向，输出转速为输入的六分之五。')
    s.body(1, 'BearingPlate')
    _plate(s, -27, 100, -31, 50)
    # Both contact rays at the idler run through gaps. Each neighbouring
    # pinion presents a tooth, including at the non-horizontal second mesh.
    angle = pi/5
    a, b = (0, 0), (40*cos(angle), 40*sin(angle))
    c = (b[0]+44*cos(angle), b[1]-44*sin(angle))
    _journal(s, 2, 'Driver20', a)
    _journal(s, 3, 'Idler20', b)
    _journal(s, 4, 'Follower24', c)
    _gear(s, 2, a, 20)
    _gear(s, 3, b, 20, pi/20)
    _gear(s, 4, c, 24, pi-angle)
    s.transmission(201, 101, 102, -20/20)
    s.transmission(202, 102, 103, -20/24)
    s.drive(101, 'rotation', -2.8, 2.8)
    return s


def _scara():
    s = Scene('scara-pick-place', '四轴 SCARA 搬运机械臂',
              '两级水平回转带动升降主轴，末端夹叉可绕主轴独立转向。四个输入依次为肩、肘、升降和腕部。')
    for i, name in enumerate(('Column', 'UpperArm', 'Forearm', 'Quill', 'Gripper'), 1):
        s.body(i, name)
    p, q, r = (0, 0), (110, 0), (182, 72)
    _plate(s, -36, 36, -36, 36)
    _post(s, 1, p, -1, 10, 28)
    _post(s, 1, p, 9, 40, 21)
    _post(s, 1, p, 39, 68, 9)
    _post(s, 1, p, 67, 71, 13)
    s.bar(2, (*p, 54), (*q, 54), 29, 16)
    for point, radius in ((p, 22), (q, 18)):
        _post(s, 2, point, 41, 66, radius)
        _drill(s, 2, point, 41, 66, 9.2)
    for x in (37, 56, 75):
        _drill(s, 2, (x, 0), 46, 62, 6)
    _post(s, 3, q, 37, 90, 9)
    _post(s, 3, q, 36, 40, 12)
    _post(s, 3, q, 68, 99, 18)
    s.bar(3, (*q, 85), (*r, 85), 25, 15)
    _post(s, 3, r, 68, 104, 14)
    _drill(s, 3, r, 68, 104, 6.2)
    _post(s, 4, r, 42, 142, 6)
    _post(s, 4, r, 137, 144, 9)
    _post(s, 4, r, 35, 46, 10)
    _drill(s, 4, r, 35, 46, 4.25)
    _post(s, 5, r, 29, 46.5, 4)
    _post(s, 5, r, 29, 34, 12)
    s.box(5, (*r, 27), (36, 14, 6))
    for dx in (-15, 15):
        s.box(5, (r[0]+dx, r[1], 18), (5, 12, 16))
    s.revolute(101, 1, 2, (*p, 54), Z)
    s.revolute(102, 2, 3, (*q, 54), Z)
    s.prismatic(103, 3, 4, (*r, 85), Z)
    s.revolute(104, 4, 5, (*r, 40), Z)
    s.drive(101, 'rotation', -1.45, 1.45)
    s.drive(102, 'rotation', -1.5, 1.35)
    s.drive(103, 'slide', -18, 18)
    s.drive(104, 'rotation', -2.6, 2.6)
    return s


def _axle(s, i, p, radius, half):
    x, z = p
    s.cylinder(i, (x, -half, z), (x, half, z), radius)


def _bore(s, i, p, radius):
    x, z = p
    s.cut(i, (x, -23, z), (x, 23, z), radius)


def _excavator():
    s = Scene('crawler-excavator', '履带式挖掘机工作装置',
              '回转平台、双板动臂、斗杆和带齿铲斗构成四轴串联机构。履带底盘固定，直接驱动各销轴。')
    for i, name in enumerate(('CrawlerBase', 'SlewDeck', 'Boom', 'Stick', 'Bucket'), 1):
        s.body(i, name)
    # Rigid undercarriage, with two track shoes and three visible rollers per side.
    s.box(1, (0, 0, 14), (65, 53, 11))
    for side in (-1, 1):
        y = 28*side
        s.box(1, (0, y, 12), (73, 15, 24))
        for x in (-36, 36):
            s.cylinder(1, (x, y-7.5, 12), (x, y+7.5, 12), 12)
        for x in (-36, 0, 36):
            s.cylinder(1, (x, y+6*side, 12), (x, y+10*side, 12), 8)
    _post(s, 1, (0, 0), 18, 27, 19)
    _post(s, 1, (0, 0), 26, 37, 9)
    s.fixed(1)
    p, q, r = (14, 53), (136, 150), (171, 58)
    s.box(2, (-6, 0, 33), (76, 53, 10))
    s.box(2, (-27, 0, 46), (30, 48, 18))
    s.box(2, (-25, -13, 65), (25, 20, 25))
    _drill(s, 2, (0, 0), 28, 38, 9.2)
    s.box(2, (14, 0, 45), (16, 10, 17))
    _axle(s, 2, p, 8, 5)
    _axle(s, 2, p, 4, 15)
    # Two cheeks straddle both pivot bosses. The cross-tie clears the dipper.
    for side in (-1, 1):
        y = side*9
        start, knee, end = (p[0], y, p[1]), (70, y, 134), (q[0], y, q[1])
        s.bar(3, start, knee, 6, 16)
        s.bar(3, knee, end, 6, 16)
        for x, _, z in (start, knee, end):
            s.cylinder(3, (x, y-3, z), (x, y+3, z), 10)
    _bore(s, 3, p, 4.2)
    _axle(s, 3, q, 4, 14)
    _axle(s, 3, (70, 134), 6, 10)
    s.bar(4, (q[0], 0, q[1]), (r[0], 0, r[1]), 10, 15)
    _axle(s, 4, q, 10, 5)
    _bore(s, 4, q, 4.2)
    _axle(s, 4, r, 9, 5)
    _axle(s, 4, r, 4, 14)
    # A three-tooth scoop with vertical cheek plates and two bearing ears.
    s.box(5, (186, 0, 42), (5, 38, 27))
    s.box(5, (167, 0, 30), (39, 38, 5))
    for side in (-1, 1):
        y = side*9
        s.box(5, (178, y, 54), (16, 6, 12))
        s.cylinder(5, (171, y-3, 58), (171, y+3, 58), 7)
        s.box(5, (170, side*17, 38), (31, 4, 16))
    for y in (-14, 0, 14):
        s.box(5, (145, y, 29), (13, 5, 4))
    _bore(s, 5, r, 4.2)
    s.revolute(101, 1, 2, (0, 0, 33), Z)
    for j, point in enumerate((p, q, r), 102):
        s.revolute(j, j-100, j-99, (point[0], 0, point[1]), Y)
    s.drive(101, 'rotation', -1.25, 1.25)
    s.drive(102, 'rotation', radians(-14), radians(6))
    s.drive(103, 'rotation', radians(-17), radians(12))
    s.drive(104, 'rotation', radians(-16), radians(18))
    return s


def scenes():
    return [_pair(), _compound(), _idler(), _scara(), _excavator()]
