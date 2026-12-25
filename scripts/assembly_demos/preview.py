"""Generate thumbnails from the zero-pose meshes exported by cad.mjs.

Run after CAD replay, optionally passing a list of slugs to rerender.
Requires NumPy and Pillow. No display server, GPU or font download needed.
"""
import argparse
import json
from math import ceil, cos, radians, sin
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFilter, ImageFont


ROOT = Path(__file__).resolve().parents[2]
SOURCE = ROOT / "target/assembly-preview"
OUT = ROOT / "target/assembly-demos"
SIZE = (720, 450)
AA = 2
COLORS = [
    (81, 108, 139), (229, 130, 57), (28, 161, 153), (184, 79, 69),
    (224, 172, 65), (58, 121, 178), (141, 101, 171), (102, 169, 92),
]
# Camera yaw and elevation in degrees, measured from the negative Y axis.
VIEWS = {
    'slider-crank': (29, 45), 'opposed-piston': (-27, 50),
    'crank-rocker': (20, 55), 'six-bar': (-23, 56),
    'slotted-lever': (14, 58), 'parallel-gripper': (24, 57),
    'cardan': (25, 24), 'spherical-rocker': (-22, 22),
    'skew-rssr': (-16, 29), 'dual-rssr': (9, 27),
    'spur-pair': (-19, 52), 'compound-reducer': (18, 43),
    'offset-idler': (11, 56), 'scara-pick-place': (11, 27),
    'crawler-excavator': (-22, 22), 'optical-gimbal': (29, 20),
    'radial-drill': (22, 20), 'screw-clamp': (28, 19),
    'screw-lift': (33, 22), 'xy-stage': (-31, 31),
}


def _triangles(path):
    yaw, elevation = map(radians, VIEWS.get(path.stem, (27, 31)))
    ex = np.array([cos(yaw), sin(yaw), 0.])
    ez = np.array([sin(yaw)*cos(elevation), -cos(yaw)*cos(elevation), sin(elevation)])
    camera = np.stack([ex, np.cross(ez, ex), ez], axis=1)
    triangles, ids = [], []
    for mesh in json.loads(path.read_text(encoding='utf8')):
        positions = np.array(mesh['positions'], dtype=np.float64).reshape((-1, 3))
        faces = np.array(mesh['indices'], dtype=np.int64).reshape((-1, 3))
        if not np.isfinite(positions).all() or faces.min() < 0 or faces.max() >= len(positions):
            raise ValueError(path)
        triangles.append((positions @ camera)[faces])
        ids.extend([int(mesh['bodyId'][1:]) - 1] * len(faces))
    t = np.concatenate(triangles)
    bounds = t.min(axis=(0, 1)), t.max(axis=(0, 1))
    center = (bounds[0] + bounds[1]) / 2
    scale = .875 * AA * min(np.array(SIZE) / (bounds[1] - bounds[0])[:2])
    t = (t - center) * scale
    t[:, :, :2] += AA * np.array(SIZE) * [.5, .49]
    normal = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0])
    visible = normal[:, 2] > 1e-8
    normal = normal[visible]
    normal /= np.linalg.norm(normal, axis=1, keepdims=True)
    return t[visible], normal, np.asarray(ids)[visible]


def _raster(t):
    """Orthographic barycentric depth test. Keep face IDs for deferred shading."""
    w, h = SIZE[0]*AA, SIZE[1]*AA
    indices = np.full((h, w), -1, dtype=np.int32)
    depth = np.full((h, w), -10000, dtype=np.float32)
    coords = np.arange(max(w, h)) + .5
    bounds0 = np.floor(t[:, :, :2].min(axis=1)).astype(int)
    bounds1 = np.ceil(t[:, :, :2].max(axis=1)).astype(int)
    for i, ((x, y, z), (u, v, a), (r, s, b)) in enumerate(t):
        x0, y0 = bounds0[i]
        x1, y1 = bounds1[i]
        u, v, r, s = u-x, v-y, r-x, s-y
        det = u*s - v*r
        dx, dy = coords[x0:x1] - x, coords[y0:y1, None] - y
        p, q = dx*s - dy*r, dy*u - dx*v
        inside = (p >= -1e-8) & (q >= -1e-8) & (p + q <= det + 1e-8)
        if not inside.any():
            continue
        section = np.s_[y0:y1, x0:x1]
        d = z + (p*(a-z) + q*(b-z)) / det
        win = inside & (d > depth[section])
        indices[section][win] = i
        depth[section][win] = d[win]
    return indices, depth


def _shade(t, normal, ids):
    faces, depth = _raster(t)
    # Cool rim light and a broad studio softbox above the mechanism.
    nx, ny, nz = normal.T
    key = np.maximum(0, -.42*nx + .68*ny + .60*nz)
    rim = np.maximum(0, .78*nx + .42*ny - .46*nz)
    power = .59 + .52*key + .24*rim
    gloss = 52*np.maximum(0, -.22*nx + .46*ny + .86*nz)**26
    gloss += 29*(1-nz)**3 + 22*np.maximum(0, .78*nx + .55*nz)**10
    pigment = np.asarray(COLORS)[ids % len(COLORS)]
    palette = pigment*power[:, None] + gloss[:, None]
    # Bound peak memory on workstations running a CAD worker in parallel.
    mask = Image.fromarray((faces >= 0).astype(np.uint8)*255)
    shadow = np.array(mask.filter(ImageFilter.GaussianBlur(AA*8)), dtype=np.float32)
    shadow = np.roll(shadow, (-AA*8, AA*3), axis=(0, 1)) / 255
    grad = np.linspace(0., 1., len(depth), dtype=np.float32)[:, None]
    image = np.empty((*depth.shape, 3), dtype=np.uint8)
    for ch, (bottom, ramp, dark) in enumerate([(236,14,45), (241,11,39), (246,8,33)]):
        image[:, :, ch] = bottom + ramp*grad - dark*shadow
    del mask, shadow
    for y0 in range(0, len(depth), 40):
        y, x = np.nonzero(faces[y0:y0 + 40] >= 0)
        if len(x):
            y += y0
            image[y, x] = _pixels(y, x, faces, depth, normal, palette)
    hi_res = Image.fromarray(image[::-1])
    return hi_res.resize(SIZE, Image.Resampling.LANCZOS)


def _pixels(y, x, faces, depth, normal, palette):
    face = faces[y, x]
    color = palette[face].astype(np.float32)
    dz = depth[y, x]
    shade = np.zeros_like(dz)
    highlight = np.zeros_like(dz)
    n = normal[face].astype(np.float32)
    for dx, dy in [(1, 0), (0, 1), (-1, 0), (0, -1)]:
        near = faces[y+dy, x+dx]
        gap = dz - depth[y+dy, x+dx]
        corner = np.sum(n * normal[near], axis=1) < .78
        edge = (gap > 3) | (corner & (gap >= 0))
        highlight += edge * (32 + (dy > 0 or dx < 0)*32)
        shade += (gap < -3)*.15
        # Sample slopes at multiple scales for a contact shadow. Reject
        # continuous planes, including inclined surfaces with steep gradients.
        for distance, weight in ((AA*3, .11), (AA*10, .09)):
            behind = depth[y+distance*dy, x+distance*dx] - dz
            occluder = (behind*n[:, 2] + distance*(dx*n[:, 0] + dy*n[:, 1]))
            shade += weight*np.clip(occluder / distance, 0, 1) * np.clip(1-behind/260, 0, 1)
    color *= np.maximum(.40, 1-shade)[:, None]
    color += np.minimum(highlight, 66)[:, None]
    return np.clip(color, 0, 255).astype(np.uint8)


def _font(size):
    for name in ('DejaVuSans.ttf', 'segoeuisb.ttf', 'Arial.ttf'):
        try:
            return ImageFont.truetype(name, size)
        except OSError:
            pass
    return ImageFont.load_default(size=size)


def overview(paths):
    w, h, margin, label = 376, 235, 24, 40
    font = _font(20)
    sheet = Image.new('RGB', ((w + margin)*4 + margin,
                              (h + label + margin)*ceil(len(paths)/4) + margin), 'white')
    draw = ImageDraw.Draw(sheet)
    for i, path in enumerate(paths):
        x, y = margin + i%4*(w + margin), margin + i//4*(h + label + margin)
        with Image.open(path) as image:
            sheet.paste(image.resize((w, h), Image.Resampling.LANCZOS), (x, y))
        draw.text((x + w//2, y + h + label//2), path.parent.name,
                  anchor='mm', fill='#23415b', font=font)
    sheet.save(OUT / 'overview.png')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('slugs', nargs='*', help='Default to all meshes')
    args = parser.parse_args()
    files = {p.stem: p for p in sorted(SOURCE.glob('*.json'))}
    if not files:
        parser.error(f'no previews in {SOURCE}, run cad.mjs first')
    for slug in args.slugs or files:
        path = OUT / 'demos' / slug / 'preview.png'
        image = _shade(*_triangles(files[slug]))
        path.parent.mkdir(parents=True, exist_ok=True)
        image.save(path)
        print(slug, path.stat().st_size, flush=True)
    overview([p for name in files if (p := OUT / 'demos' / name / 'preview.png').exists()])


if __name__ == '__main__':
    main()
