"""Build self-contained dsh-cad feature documents and matching Ansatz models."""
import argparse
import json
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
OUTPUT = ROOT / "target/assembly-demos"


def write(path, value):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(value, ensure_ascii=False, separators=(',', ':'),
                               allow_nan=False) + '\n', encoding='utf8', newline='\n')


def gear_points(center, count, module, phase):
    """Polygonal approximation of 20 degree involute teeth with tip clearance."""
    pitch = module * count / 2
    root, tip = pitch - 1.25 * module, pitch + .96 * module
    alpha = math.radians(20)
    base = pitch * math.cos(alpha)
    flank = []
    for t in (0, .45, .75, 1):
        r = max(base, root) * (1 - t) + tip * t
        a = math.acos(min(1., base / r))
        half = .48 * math.pi / count + math.tan(alpha) - alpha - (math.tan(a) - a)
        flank.append((r, half))
    if root < base:
        flank.insert(0, (root, flank[0][1]))
    points = []
    for i in range(count):
        angle = phase + math.tau * i / count
        for side, samples in ((-1, flank), (1, reversed(flank))):
            for r, h in samples:
                points.extend((round(center[0] + r * math.cos(angle + side*h), 7),
                               round(center[1] + r * math.sin(angle + side*h), 7)))
    return points


def cylinder(a, b, radius, extra=0):
    length = math.dist(a, b)
    unit = [(y-x)/length for x, y in zip(a, b)]
    return dict(kind='create_prim', prim='cylinder',
                params=dict(at=[p - extra*u for p, u in zip(a, unit)],
                            radius=radius, height=length + 2*extra, axis=unit))


def box(center, size):
    return dict(kind='create_prim', prim='box',
                params=dict(at=[x - d/2 for x, d in zip(center, size)],
                            dx=size[0], dy=size[1], dz=size[2]))


def feature_ops(part, target):
    """Create solids in local part space. Boolean tools are consumed by the worker."""
    ops = []
    for n, (kind, args) in enumerate(part['ops']):
        body = f'{target}p{n}' if n else target
        extra, hole = [], None
        if kind == 'box':
            op = box(*args)
        elif kind == 'bar':
            a, b, w, h = args
            length = math.dist(a, b)
            if length <= 0:
                raise ValueError((target, args))
            dx, dy, dz = (v-u for u, v in zip(a, b))
            yz = -math.degrees(math.atan2(dz, math.hypot(dx, dy)))
            az = math.degrees(math.atan2(dy, dx))
            op = box((length/2, 0, 0), (length, w, h))
            extra = [dict(kind='transform', target=body, rotate=[0, yz, az]),
                     dict(kind='transform', target=body, translate=a)]
        elif kind == 'ball':
            op = dict(kind='create_prim', prim='sphere', params=dict(at=args[0], radius=args[1]))
        elif kind in ('cylinder', 'cut'):
            op = cylinder(*args)
        elif kind == 'tube':
            a, b, r, bore = args
            op = cylinder(a, b, r)
            hole = cylinder(a, b, bore, .1)
        elif kind == 'gear':
            center, teeth, module, thickness, bore, phase = args
            z = center[2] - thickness/2
            op = dict(kind='extrude_profile', base=z, height=thickness,
                      points=gear_points(center, teeth, module, phase))
            if bore:
                hole = cylinder((*center[:2], z), (*center[:2], z+thickness), bore, .1)
        else:
            raise ValueError(kind)
        ops.append(dict(op, bodyId=body, name=part['name'] if not n else body))
        ops.extend(extra)
        if hole:
            ops.append(dict(hole, bodyId=body+'h'))
            ops.append(dict(kind='boolean', target=body, op='cut', tools=[body+'h']))
        if n:
            ops.append(dict(kind='boolean', target=target, op='cut' if kind == 'cut' else 'fuse',
                            tools=[body]))
    return ops


def export(scene, out, group):
    ops, bindings, bodies = [], [], []
    for i, part in sorted(scene.parts.items()):
        body, instance = f'b{i}', f'a{i}'
        bodies.append(dict(bodyId=body, name=part['name']))
        ops.extend(feature_ops(part, body))
        bindings.append(dict(id=i, instance=instance))
    for b, e in zip(bodies, bindings):
        ops.append(dict(kind='assembly_insert', instanceId=e['instance'], **b,
                        rotate=[0, 0, 0], translate=[0, 0, 0]))
    ops.append(dict(kind='constraints', model=dict(entities=bindings, constraints=scene.constraints)))
    doc = dict(header=dict(format='dcprt', version=1, units='mm', upAxis='Z'),
               docId=scene.slug, version=len(ops), bodies=bodies, features=ops)
    tracking = scene.tracking()
    by_id = {c['id']: c['kind']['type'] for c in scene.constraints}
    drives = []
    for d in scene.drives:
        channel = d['coordinate']
        named = by_id[d['joint_id']] in ('cylindrical', 'helical')
        drive = str(d['joint_id']) + ('.' + channel if named else '')
        drives.append(dict(d, cli=drive, named=named,
                           unit='rad' if channel == 'rotation' else 'mm'))
    if not drives:
        raise ValueError(scene.slug)
    base = out / 'demos' / scene.slug
    write(base / (scene.slug+'.dcprt'), doc)
    write(base / 'tracking.json', tracking)
    write(base / 'demo.json', dict(id=scene.slug, title=scene.title, description=scene.description,
                                   group=group, drives=drives, parts=[dict(e, **b)
                                       for e, b in zip(bindings, bodies)]))
    print(scene.slug, len(bodies), len(scene.constraints), len(ops))


if __name__ == '__main__':
    import importlib
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', type=Path, default=OUTPUT)
    parser.add_argument('groups', nargs='*', default=['screw', 'planar', 'machines', 'spatial'])
    args = parser.parse_args()
    seen = set()
    for group in args.groups:
        for s in importlib.import_module(group).scenes():
            if s.slug in seen:
                raise ValueError(s.slug)
            seen.add(s.slug)
            export(s, args.out, group)
