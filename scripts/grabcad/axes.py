"""Extract unoriented translation candidates from analytic STEP features.

The three world axes always come first. Try both signs of each output axis
against *all* parts. IDs identify geometric support only. Even coaxial surfaces
can be interference fits or unrelated features, so every path needs checking.
"""

import argparse
from collections import defaultdict
from concurrent.futures import ProcessPoolExecutor
from dataclasses import dataclass, field
from hashlib import sha256
import json
import math

from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.GeomAbs import GeomAbs_Cylinder, GeomAbs_Plane
from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED
from OCP.TopExp import TopExp_Explorer
from OCP.TopoDS import TopoDS

from export_meshes import SAMPLE, area, leaves

WORLD = ((1., 0., 0.), (0., 1., 0.), (0., 0., 1.))
MAX_EXTRA = 12
PARALLEL = 1e-7     # unit-vector chord length
LINE_MM = 1e-4     # ranking only, independent of motion tolerances


def unit_axis(direction):
    """Choose the same representative for a line in either orientation."""
    v = [x if abs(x) > 1e-12 else 0. for x in direction]
    scale = math.copysign(math.hypot(*v), max(v, key=abs))
    return tuple(x / scale if x else 0. for x in v)


@dataclass
class Cylinder:
    part: int
    center: tuple
    radius: float
    inner: bool
    low: float
    high: float

    @classmethod
    def from_surface(cls, part, axis, face, surf):
        cyl = surf.Cylinder()
        origin = cyl.Location().Coord()
        projection = sum(a * b for a, b in zip(axis, origin))
        center = tuple(x - a * projection for x, a in zip(origin, axis))
        sign = sum(a * b for a, b in zip(axis, cyl.Axis().Direction().Coord()))
        ends = [projection + t * sign for t in (surf.FirstVParameter(), surf.LastVParameter())]
        inner = (face.Orientation() == TopAbs_REVERSED) == cyl.Direct()
        return cls(part, center, cyl.Radius(), inner, min(ends), max(ends))

    def matches(self, other):
        # Tangency, actual engagement, thread form and fit are not implied.
        return (self.part != other.part and self.inner != other.inner
                and min(self.high, other.high) > max(self.low, other.low) + LINE_MM
                and min(self.radius, other.radius) >= 0.7 * max(self.radius, other.radius)
                and math.dist(self.center, other.center) <= LINE_MM)


@dataclass
class Features:
    axis: tuple
    world: bool = False
    cylinders: list = field(default_factory=list)
    support: dict = field(default_factory=lambda: defaultdict(float))
    pairs: set = field(default_factory=set)

    def observe(self, part, face, surf, fraction):
        self.support[part] += fraction
        if surf.GetType() == GeomAbs_Cylinder:
            cyl = Cylinder.from_surface(part, self.axis, face, surf)
            for other in self.cylinders:
                if cyl.matches(other):
                    self.pairs.add(tuple(sorted((part, other.part))))
            self.cylinders.append(cyl)

    def rank(self):
        # Count distinct instances instead of split faces, then weight areas
        # relative to each part so a small pin can compete with a large plate.
        return (-len(self.pairs), -sum(self.support.values()), self.axis)

    def record(self):
        if self.world:
            kind, ids = "world", self.support.keys()
        elif self.pairs:
            kind, ids = "coaxial", {i for pair in self.pairs for i in pair}
        elif self.cylinders:
            kind, ids = "cylinder", {c.part for c in self.cylinders}
        else:
            kind, ids = "plane", self.support.keys()
        return dict(axis=self.axis, kind=kind, ids=sorted(ids))


def extract(path, parts):
    groups = [Features(axis, world=True) for axis in WORLD]
    for part, (info, solid) in zip(parts, leaves(path), strict=True):
        if part["occurrence"] != info["occurrence"]:
            raise ValueError(f"{path}: occurrence mismatch for {part['id']}")
        surface_area = abs(area(solid, False))
        if not math.isfinite(surface_area) or surface_area <= 0:
            raise ValueError(f"{path}: invalid surface area for {part['id']}")
        faces = TopExp_Explorer(solid, TopAbs_FACE)
        while faces.More():
            face = TopoDS.Face_s(faces.Current())
            faces.Next()
            surf = BRepAdaptor_Surface(face, True)
            if surf.GetType() == GeomAbs_Cylinder:
                if surf.LastUParameter() - surf.FirstUParameter() < math.pi / 2 - PARALLEL:
                    continue
                feature = surf.Cylinder()
            elif surf.GetType() == GeomAbs_Plane:
                feature = surf.Plane()
            else:
                continue
            axis = unit_axis(feature.Axis().Direction().Coord())
            opposite = tuple(-a for a in axis)
            group = next((g for g in groups if math.dist(g.axis, axis) <= PARALLEL
                          or math.dist(g.axis, opposite) <= PARALLEL), None)
            if group is None:
                group = Features(axis)
                groups.append(group)
            group.observe(part["id"], face, surf, abs(area(face, False)) / surface_area)

    # Suppress incidental chamfers and small decorative details. Never
    # suppress a cylinder pair because its area is small.
    candidates = [g for g in groups[3:] if g.pairs or sum(g.support.values()) >= .015]
    return groups[:3] + sorted(candidates, key=Features.rank)[:MAX_EXTRA]


def export(item):
    code = item["id"]
    path = SAMPLE / "step" / f"{code}.step"
    if sha256(path.read_bytes()).hexdigest() != item["sha256"]:
        raise ValueError(f"Changed STEP file {path}")
    parts = json.loads((SAMPLE / "parts" / f"{code}.json").read_text(encoding="utf-8"))
    groups = extract(path, parts)
    output = SAMPLE / "axes" / f"{code}.json"
    output.write_text(json.dumps([g.record() for g in groups], allow_nan=False, indent=2) + "\n",
                      encoding="utf-8")
    pairs = [(k, sorted(g.pairs)) for k, g in enumerate(groups) if g.pairs]
    print(code, len(groups), pairs, flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("ids", nargs="*")
    parser.add_argument("--jobs", type=int, default=4)
    args = parser.parse_args()
    manifest = json.loads((SAMPLE / "manifest.json").read_text(encoding="utf-8"))
    models = {item["id"]: item for item in manifest["items"]}
    (SAMPLE / "axes").mkdir(exist_ok=True)
    with ProcessPoolExecutor(args.jobs) as pool:
        list(pool.map(export, [models[code] for code in args.ids or models]))
