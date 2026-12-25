"""Small assembly description shared by the CAD exporter and solver checks."""
from math import isfinite, hypot
import re


def vec(p):
    v = tuple(map(float, p))
    if len(v) != 3 or not all(map(isfinite, v)):
        raise ValueError(p)
    return v


def xyz(p):
    return dict(zip("xyz", vec(p)))


def identity():
    return dict(translation=xyz((0, 0, 0)), rotation=dict(vector=[0, 0, 0]))


class Scene:
    """All part geometry and joint frames use the same assembled zero, in mm."""

    def __init__(self, slug, title, description):
        if not re.fullmatch(r"[a-z0-9]+(-[a-z0-9]+)*", slug):
            raise ValueError(slug)
        self.slug, self.title, self.description = slug, title, description
        self.parts = {}
        self.constraints = []
        self.drives = []

    def body(self, i, name):
        if i in self.parts or name in [p["name"] for p in self.parts.values()]:
            raise ValueError((self.slug, i, name))
        self.parts[i] = dict(name=name, ops=[])

    def _add(self, i, kind, *args):
        self.parts[i]["ops"].append((kind, args))

    def cylinder(self, i, a, b, radius):
        self._add(i, 'cylinder', vec(a), vec(b), radius)

    def tube(self, i, a, b, outer, inner):
        if not 0 < inner < outer:
            raise ValueError((inner, outer))
        self._add(i, 'tube', vec(a), vec(b), outer, inner)

    def box(self, i, center, size):
        self._add(i, 'box', vec(center), vec(size))

    def bar(self, i, a, b, width, thickness):
        self._add(i, 'bar', vec(a), vec(b), width, thickness)

    def ball(self, i, center, radius):
        self._add(i, 'ball', vec(center), radius)

    def cut(self, i, a, b, radius):
        self._add(i, 'cut', vec(a), vec(b), radius)

    def gear(self, i, center, teeth, module, thickness, bore, phase_radians=0):
        self._add(i, 'gear', vec(center), teeth, module, thickness, bore, phase_radians)

    def _joint(self, j, kind, **args):
        if any(c["id"] == j for c in self.constraints):
            raise ValueError((self.slug, j))
        self.constraints.append(dict(id=j, kind=dict(type=kind, **args)))

    def fixed(self, i):
        self._joint(9000 + i, 'fixed', a=i)

    def _axial(self, kind, j, a, b, point, axis, **kwargs):
        length = hypot(*axis)
        line = dict(origin=xyz(point), direction=xyz(x / length for x in axis))
        self._joint(j, kind, a=a, b=b, a_axis=line, b_axis=line, **kwargs)

    def revolute(self, j, a, b, point, axis):
        self._axial("revolute", j, a, b, point, axis)

    def cylindrical(self, j, a, b, point, axis):
        self._axial("cylindrical", j, a, b, point, axis)

    def prismatic(self, j, a, b, point, axis):
        self._axial("prismatic", j, a, b, point, axis)

    def helical(self, j, a, b, point, axis, lead):
        self._axial("helical", j, a, b, point, axis, lead=lead)

    def spherical(self, j, a, b, point):
        self._joint(j, "spherical", a=a, b=b, a_point=xyz(point), b_point=xyz(point))

    def transmission(self, j, a, b, ratio):
        self._joint(j, "transmission", joint_a=a, joint_b=b, ratio=ratio)

    def drive(self, j, coordinate, low, high):
        if coordinate not in ('rotation', 'slide') or not low <= 0 <= high or low == high:
            raise ValueError((j, coordinate, low, high))
        self.drives.append(dict(joint_id=j, coordinate=coordinate, min=low, max=high))

    def tracking(self):
        kinds = {c['id']: c['kind']['type'] for c in self.constraints}
        entities = [dict(id=i, geometry=dict(type="rigid3", pose=identity()))
                    for i in sorted(self.parts)]
        limits = []
        for d in self.drives:
            limit = d.copy()
            if kinds[d['joint_id']] not in ('cylindrical', 'helical'):
                del limit['coordinate']
            limits.append(limit)
        return dict(model=dict(entities=entities, constraints=self.constraints), limits=limits)
