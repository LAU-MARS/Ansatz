"""Original, dimensioned reference assemblies, independent of Gallery data.

Each pivot uses the world frame of the assembled seed. A revolute has an
oriented line, a spherical joint has just a center. Lengths in cm, Y up.
The model contains no drive curves, stops or precomputed output poses.
"""

import argparse
import json
import math
from pathlib import Path

import numpy as np

from bench_check import rotation

ROOT = Path(__file__).resolve().parents[2]
OUTPUT = ROOT / "target/fusion360/spatial"
ORIGIN = (0., 0., 0.)
Z_AXIS = (0., 0., 1.)


def _unit(v):
    return np.asarray(v, dtype=float) / np.linalg.norm(v)


def _joint(i, a, b, point, axis=None):
    return dict(id=i, a=a, b=b, point=np.asarray(point, dtype=float).tolist(),
                axis=None if axis is None else _unit(axis).tolist())


def _xyz(p):
    return dict(zip("xyz", p))


def _constraint(j):
    kind = dict(a=j["a"], b=j["b"])
    p = _xyz(j["point"])
    if j["axis"] is not None:
        axis = dict(origin=p, direction=_xyz(j["axis"]))
        kind.update(type="revolute", a_axis=axis, b_axis=axis)
    else:
        kind.update(type="spherical", a_point=p, b_point=p)
    return dict(id=j["id"], kind=kind)


def _scene(key, pivots, safe, *, holdout=False):
    if holdout:
        # A different world frame also moves the centers of all spherical
        # four-bars off the origin. Body IDs remain stable for an A/B audit.
        r = rotation([.49, -.38, .61])
        for j in pivots:
            j["point"] = (r @ j["point"] + [3., -2., 5.]).tolist()
            if j["axis"] is not None:
                j["axis"] = (r @ j["axis"]).tolist()
        key += "-holdout"
    fixed = dict(id=90, kind=dict(type="fixed", a=1))
    bodies = sorted({j[k] for j in pivots for k in ("a", "b")})
    pose = dict(translation=_xyz(ORIGIN), rotation=dict(vector=list(ORIGIN)))
    model = dict(entities=[dict(id=i, geometry=dict(type="rigid3", pose=pose)) for i in bodies],
                 constraints=[fixed] + [_constraint(j) for j in pivots])
    lo, hi = (-180., 180.) if safe[1] < 180 else (-360., 360.)
    return dict(key=key, input=dict(model=model), drive=1, min=lo, max=hi, safe=list(safe), pivots=pivots)


def _four_bar(key, axes, safe, holdout):
    joints = [_joint(i, a, b, ORIGIN, axis) for i, (a, b), axis in
              zip((1, 2, 3, 4), ((1, 2), (2, 3), (3, 4), (1, 4)), axes)]
    return _scene(key, joints, safe, holdout=holdout)


def _linkage(first, center, input_tip, output_center, output_axis, radial):
    """Input crank, two ball joints and a rocker turning on a skew axis."""
    if abs(np.dot(radial, output_axis)) > 1e-10:
        raise ValueError("rocker radius must lie in its plane of rotation")
    rod = 3 if first == 2 else 5
    return [_joint(first, 2, rod, np.add(center, input_tip)),
            _joint(first+1, rod, rod+1, np.add(output_center, radial)),
            _joint(first+2, 1, rod+1, output_center, output_axis)]


def scenes(*, holdout=False):
    """Four distinct assemblies, each with one legal undriven seed."""
    bend = math.radians(42 if holdout else 30)
    cardan = _four_bar("cardan", [(1, 0, 0), (0, 1, 0), Z_AXIS, (math.cos(bend), math.sin(bend), 0)],
                       (-360, 360), holdout)
    pin = (.63, .75, .21) if holdout else (.65, .73, .20)
    rocker = _four_bar("rocker", [(-1, 0, 0), (-.5, math.sqrt(.75), 0), pin, (.5, 0, math.sqrt(.75))],
                       (-85, 30), holdout)

    pitch = 26. if holdout else 24.
    radius = 4.75 if holdout else 5.
    support = (-pitch / 2, 0., 0.)
    right = (0, -.6, .8)
    left = (0, .6, .8)
    h = math.sqrt(8.**2 - 5.**2)
    single = [_joint(1, 1, 2, support, Z_AXIS)]
    single.extend(_linkage(2, support, (0, radius, 0), (pitch / 2, 0., 0.), right, (-5., .8*h, .6*h)))

    # Opposed outputs with two different throws on one rigid shaft.
    dual = [_joint(1, 1, 2, ORIGIN, Z_AXIS)]
    dual.extend(_linkage(2, (0., 0., 3.5), (0, radius, 0), (pitch, 0., 3.5), right, (0., 6.4, 4.8)))
    h = math.sqrt(8.**2 - 4.**2)
    dual.extend(_linkage(5, (0., 0., -3.5), (4, -3, 0), (-pitch, 0., -3.5), left, (4., .8*h, -.6*h)))
    return [cardan, rocker, _scene("rssr", single, (-90, 32), holdout=holdout),
            _scene("dual", dual, (-360, 360), holdout=holdout)]


def narrow_gap():
    """An auxiliary skew RSSR with two valid endpoints in a single 5° step."""
    # At 2.137° the input points directly away from the output origin.
    # The shortest distance to its circle is 24 + 5 - 8 = 21 cm. Choose
    # the connecting rod just shorter, then assemble the seed at 0°.
    witness = 2.137
    p, q = np.array([-12., 0., 0.]), np.array([12., 0., 0.])
    b = np.array([0., -.6, .8])
    e = p + rotation([0., 0., -math.radians(witness)]) @ [-5., 0., 0.]
    v = e-q
    d = v - b*(v@b)
    u = _unit(d)
    length = 21. - 5e-7
    x = (v@v + 8.**2 - length**2) / (2*np.linalg.norm(d))
    radial = x*u + math.sqrt(8.**2-x**2)*np.cross(b, u)
    pivots = [_joint(1, 1, 2, p, Z_AXIS)] + _linkage(2, p, e-p, q, b, radial)
    scene = _scene("narrow-rssr", pivots, (-2., 1.5))
    # Close to tangency, small residuals imply much larger output errors.
    scene["input"]["model"]["params"] = dict(tolerance=1e-11)
    scene.update(witness=witness, challenge=5., min=-5., max=5.)
    return scene


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=OUTPUT)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    for scene in scenes() + [narrow_gap()]:
        path = args.output / (scene["key"] + ".json")
        path.write_text(json.dumps(scene["input"], indent=2, allow_nan=False) + "\n", encoding="utf-8")
        print(path)


if __name__ == "__main__":
    main()
