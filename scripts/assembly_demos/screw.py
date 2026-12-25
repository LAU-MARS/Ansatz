"""Original, dimensioned screw drives, linear stages and orientation mechanisms."""
from math import pi, tau

from common import Scene

X, Y, Z = (1, 0, 0), (0, 1, 0), (0, 0, 1)


def assembly(slug, title, description, *names):
    s = Scene(slug, title, description)
    for i, name in enumerate(names, 1):
        s.body(i, name)
    s.fixed(1)
    return s


def base(s, width, depth):
    s.box(1, (0, 0, 4), (width, depth, 8))
    for x in (-width/2+7, width/2-7):
        for y in (-depth/2+7, depth/2-7):
            s.cut(1, (x, y, -1), (x, y, 9), 3)


def clamp():
    s = assembly('screw-clamp', '螺旋压紧夹具',
                 '右旋丝杆每圈前进 3 mm。转动带球头的横柄，压盘随丝杆平移并可独立转动。',
                 'Bridge', 'Spindle', 'SwivelPad')
    s.box(1, (-65, 0, 0), (17, 24, 128))
    for z in (-57, 57):
        s.box(1, (-34, 0, z), (65, 24, 14))
    s.cylinder(1, (0, 0, -65), (0, 0, -48), 17)
    s.cylinder(1, (0, 0, 42), (0, 0, 70), 15)
    s.cut(1, (0, 0, 41), (0, 0, 71), 7.2)
    s.cylinder(2, (0, 0, -5), (0, 0, 128), 6.8)
    s.cylinder(2, (0, 0, 113), (0, 0, 134), 11)
    s.cylinder(2, (-49, 0, 124), (49, 0, 124), 3.5)
    for x in (-49, 49):
        s.ball(2, (x, 0, 124), 5.6)
    s.cylinder(3, (0, 0, -15), (0, 0, -9), 16)
    s.cylinder(3, (0, 0, -11), (0, 0, 0), 10)
    s.cut(3, (0, 0, -6), (0, 0, 1), 7.1)
    s.helical(1, 1, 2, (0, 0, 57), Z, 3)
    s.revolute(2, 2, 3, (0, 0, -3), Z)
    s.drive(1, 'rotation', -10*tau, 9*tau)
    s.drive(1, 'slide', -30, 27)
    return s


def lift():
    s = assembly('screw-lift', '双导柱丝杆升降台',
                 '左旋丝杆、止推轴承与移动副构成闭环。丝杆转动，升降台沿两根导柱运动。',
                 'Columns', 'Leadscrew', 'Table')
    base(s, 148, 94)
    for x in (-52, 52):
        s.cylinder(1, (x, 0, 7), (x, 0, 147), 6)
        s.cylinder(1, (x, 0, 7), (x, 0, 15), 12)
        s.cylinder(1, (x, 0, 144), (x, 0, 150), 10)
    s.cylinder(1, (0, 0, 7), (0, 0, 20), 15)
    s.cut(1, (0, 0, 6), (0, 0, 21), 8.5)
    s.cylinder(2, (0, 0, 12), (0, 0, 158), 8)
    s.cylinder(2, (0, 0, 155), (0, 0, 168), 13)
    s.cylinder(2, (0, -40, 162), (0, 40, 162), 3)
    s.ball(2, (0, 40, 162), 6)
    s.box(3, (0, 0, 75), (132, 68, 9))
    s.cylinder(3, (0, 0, 59), (0, 0, 85), 14)
    s.cut(3, (0, 0, 58), (0, 0, 86), 8.4)
    for x in (-52, 52):
        s.tube(3, (x, 0, 62), (x, 0, 88), 10, 6.3)
        s.cut(3, (x, 0, 60), (x, 0, 89), 6.3)
        for y in (-24, 24):
            s.cut(3, (x, y, 69), (x, y, 81), 3.2)
    s.revolute(1, 1, 2, (0, 0, 15), Z)
    s.helical(2, 2, 3, (0, 0, 75), Z, -6)
    s.prismatic(3, 1, 3, (-52, 0, 75), Z)
    s.drive(1, 'rotation', -5*tau, 7*tau)
    s.drive(3, 'slide', -30, 42)
    return s


def cross_slide():
    s = assembly('xy-stage', '十字滑台与分度盘',
                 '两层正交导轨叠加旋转分度盘。三个驱动可独立定位，也可在同一会话中依次保持目标。',
                 'Base', 'XSlide', 'YSaddle', 'IndexPlate')
    base(s, 220, 132)
    for y in (-42, 42):
        s.box(1, (0, y, 14), (204, 13, 12))
        for dx in (-31, 31):
            s.box(2, (dx, y, 23), (22, 19, 6))
    s.box(2, (0, 0, 29), (90, 165, 6))
    for x in (-31, 31):
        s.box(2, (x, 0, 37), (13, 158, 10))
        s.box(3, (x, 0, 45), (20, 64, 6))
    s.box(3, (0, 0, 52), (96, 78, 8))
    s.cylinder(3, (0, 0, 56), (0, 0, 62), 18)
    s.cylinder(4, (0, 0, 62), (0, 0, 74), 38)
    s.cut(4, (0, 0, 61), (0, 0, 76), 9)
    for x in (-19, 19):
        for y in (-19, 19):
            s.cut(4, (x, y, 61), (x, y, 75), 4)
    s.box(4, (0, 25, 75), (5, 18, 2))
    s.prismatic(1, 1, 2, (0, -42, 20), X)
    s.prismatic(2, 2, 3, (-31, 0, 42), Y)
    s.revolute(3, 3, 4, (0, 0, 62), Z)
    s.drive(1, 'slide', -54, 54)
    s.drive(2, 'slide', -44, 44)
    s.drive(3, 'rotation', -pi, pi)
    return s


def gimbal():
    s = assembly('optical-gimbal', '三轴光学云台',
                 '底座回转、外框俯仰和镜筒滚转三个转轴相交。观察偏置标记的空间姿态。',
                 'Stand', 'Yoke', 'TiltRing', 'Camera')
    base(s, 126, 98)
    s.cylinder(1, (0, 0, 8), (0, 0, 16), 41)
    s.cylinder(2, (0, 0, 16), (0, 0, 25), 40)
    s.box(2, (0, 0, 28), (120, 25, 10))
    for sign in (-1, 1):
        x = sign * 55
        s.box(2, (x, 0, 62), (10, 25, 69))
        s.cylinder(2, (x-5, 0, 96), (x+5, 0, 96), 12.5)
        s.cut(2, (x-6, 0, 96), (x+6, 0, 96), 5.3)
        s.cylinder(3, (sign*39, 0, 96), (sign*63, 0, 96), 5)
    s.tube(3, (0, -7, 96), (0, 7, 96), 44, 35)
    s.tube(4, (0, -15, 96), (0, 15, 96), 34, 20)
    s.tube(4, (0, -36, 96), (0, -14, 96), 25, 20)
    s.cylinder(4, (0, 12, 96), (0, 23, 96), 26)
    s.box(4, (0, -21, 121), (6, 10, 4))
    p = (0, 0, 96)
    for j, axis, angle in [(1, Z, pi), (2, X, 1.1), (3, Y, pi)]:
        s.revolute(j, j, j+1, p, axis)
        s.drive(j, 'rotation', -angle, angle)
    return s


def column():
    s = assembly('radial-drill', '摇臂钻床',
                 '圆柱副同时支持立柱升降与摆动。钻头座沿悬臂滑动，主轴独立进给。',
                 'Column', 'SwingArm', 'DrillHead', 'Quill')
    base(s, 230, 140)
    s.cylinder(1, (-81, 0, 8), (-81, 0, 18), 24)
    s.cylinder(1, (-81, 0, 15), (-81, 0, 184), 13)
    s.cylinder(1, (-81, 0, 182), (-81, 0, 190), 17)
    s.tube(2, (-81, 0, 89), (-81, 0, 141), 22, 13.5)
    s.box(2, (19, 0, 115), (170, 18, 20))
    s.box(2, (19, 0, 126), (170, 23, 3))
    s.box(3, (42, -24, 117), (40, 24, 42))
    s.box(3, (42, -2, 132), (40, 30, 8))
    s.box(3, (42, -12, 117), (40, 5, 27))
    s.cylinder(3, (42, -29, 85), (42, -29, 142), 15)
    s.cut(3, (42, -29, 84), (42, -29, 143), 7.5)
    s.cylinder(4, (42, -29, 70), (42, -29, 165), 7)
    s.cylinder(4, (42, -29, 61), (42, -29, 76), 10)
    s.cylinder(4, (42, -29, 34), (42, -29, 62), 3)
    s.cylindrical(1, 1, 2, (-81, 0, 100), Z)
    s.prismatic(2, 2, 3, (42, 0, 115), X)
    s.prismatic(3, 3, 4, (42, -29, 120), Z)
    s.drive(1, 'slide', -8, 34)
    s.drive(1, 'rotation', -1.25, 1.25)
    s.drive(2, 'slide', -56, 38)
    s.drive(3, 'slide', -14, 7)
    return s


def scenes():
    return [clamp(), lift(), cross_slide(), gimbal(), column()]
