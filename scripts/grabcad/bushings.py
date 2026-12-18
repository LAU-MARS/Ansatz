"""Verify +Y withdrawal of the two guide bushings in GrabCAD sample 16.

Applies only after the die has been reduced to plate 5 and bushings 8/10.
The contacts are nominal at STEP precision. No force, press fit or elastic
behaviour can be inferred from the surface geometry. Lengths are in mm.
"""

import json
import math

import OCP
from OCP.BOPAlgo import BOPAlgo_COMMON, BOPAlgo_CUT, BOPAlgo_FUSE

from check_path import translated
from die_threads import Y, feature, tube, y_cylinders
from fit import boolean
from interference import SAMPLE, bounds, checked_parts, guarded


PLATE = 5
BUSHINGS = (8, 10)


def withdrawal(i, solids):
    bushing = solids[i]
    plate = solids[PLATE]
    profiles = list(y_cylinders(i, bushing))
    stem = feature(profiles, False, 18.)
    shoulder = feature(profiles, False, 20., stem.center)
    bore = feature(y_cylinders(PLATE, plate), True, 18., stem.center)
    if min(stem.high, bore.high) <= max(stem.low, bore.low):
        raise ValueError(f"Expected cylindrical engagement on #{i}")
    box, seat = bounds(bushing), bounds(plate)
    face = shoulder.low
    if abs(face - seat[4]) > 1e-6 or abs(box[1] - seat[1]) > 1e-6:
        raise ValueError(f"Unexpected shoulder or end face on #{i}")
    release = round(face - box[1], 6)
    travel = release + 1.
    if release <= 0 or box[1] + travel <= seat[4]:
        raise ValueError(f"Insufficient travel for #{i}")

    # A single R18 separator would cut the shoulder fillet. The plate's
    # 1 mm chamfer has opened to R18.4 at y = face - 0.6. The bushing's
    # fillet starts at face - 0.5 and reaches R18.2. Choose R18.3 between
    # them and test containment on actual solids, including both fillets.
    bands = [(box[1] - 1., face - .6, 18.),
             (face - .6, face, 18.3),
             (face, box[4] + travel + 1., 20.)]
    # The bushing starts inside the union. Radius is nondecreasing in Y
    # and the last band extends beyond the final pose. Every point of the
    # translated bushing therefore remains inside this same union.
    envelope = tube(stem.center, 1, *bands[0])
    for band in bands[1:]:
        envelope = boolean(envelope, tube(stem.center, 1, *band), BOPAlgo_FUSE)
        if envelope is None:
            raise ValueError(f"Empty stepped envelope for #{i}")
    if boolean(bushing, envelope, BOPAlgo_CUT) is not None:
        raise ValueError(f"Bushing #{i} extends beyond the stepped envelope")
    others = sorted(set(solids) - {i})
    for j in others:
        if boolean(solids[j], envelope, BOPAlgo_COMMON) is not None:
            raise ValueError(f"Unresolved envelope for #{i} vs #{j}")

    # Independent spot checks cover the transition from the shoulder and
    # the final release. A negative control must actually hit the shoulder.
    def sample(dy):
        row = guarded(translated(bushing, Y, dy), plate, 30.)
        return dict(dy_mm=dy, **row)

    reverse = sample(-.1)
    if reverse["status"] != "overlap":
        raise ValueError(f"Expected obstruction in -Y for #{i}")
    poses = []
    for dy in (0., .001, .05, .25, .5, 1., 2., release/3, 2*release/3,
               release - 2., release - 1., release, travel):
        row = sample(dy)
        if row["status"] != "clear":
            raise ValueError(f"Unresolved +Y pose for #{i}: {row}")
        poses.append(row)
    return dict(ids=[i], axis=Y, distance=travel, offset=[0., travel, 0.],
                center=stem.center, mate=PLATE, release_mm=release,
                nominal_radial_gap_mm=0., axis_error_mm=math.dist(stem.center, bore.center),
                radius_error_mm=abs(stem.radius - bore.radius), checked_against=others,
                bands_y_min_max_radius_mm=bands, poses=poses, reverse=reverse)


def main():
    items = json.loads((SAMPLE / "manifest.json").read_text(encoding="utf-8"))["items"]
    item = next(item for item in items if item["id"] == "16")
    parts, invalid = checked_parts(item)
    remaining = [PLATE, *BUSHINGS]
    if set(remaining).intersection(invalid):
        raise ValueError("Invalid die or bushing")
    solids = {i: parts[i-1][1] for i in remaining}
    steps = [withdrawal(i, solids) for i in BUSHINGS]
    report = dict(id="16", sha256=item["sha256"], ocp=OCP.__version__,
                  remaining=remaining, steps=steps)
    path = SAMPLE / "threads/bushings.json"
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(".tmp")
    tmp.write_text(json.dumps(report, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    tmp.replace(path)
    print(f"{path}: confirmed +Y strokes {[step['distance'] for step in steps]}")


if __name__ == "__main__":
    main()
