"""STEP geometry and axial extraction checks for the GrabCAD rotary table.

The two bearing holders are separate examples. Pass just one holder's parts
to blockers(). Coordinates and lengths stay in the STEP world frame (mm).
"""

from pathlib import Path

import numpy as np
from OCP.Bnd import Bnd_Box
from OCP.BRep import BRep_Tool
from OCP.BRepBndLib import BRepBndLib
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.IFSelect import IFSelect_RetDone
from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.TCollection import TCollection_ExtendedString
from OCP.TDataStd import TDataStd_Name
from OCP.TDF import TDF_Label, TDF_LabelSequence
from OCP.TDocStd import TDocStd_Document
from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED
from OCP.TopExp import TopExp_Explorer
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS
from OCP.XCAFDoc import XCAFDoc_DocumentTool


# Zero-based solid IDs from the pinned STEP export. The source contains one
# solid per component in each of these two subassemblies.
HOLDERS = {"TischACHalterL": range(29, 38), "TischACHalterR": range(38, 51)}
GRID_MM = 0.25
CONTACT_MM = 0.025


def _name(label):
    attr = TDataStd_Name()
    if not label.FindAttribute(TDataStd_Name.GetID_s(), attr):
        raise ValueError("STEP component lacks a product name")
    return attr.Get().ToExtString()


def _children(tool, label):
    seq = TDF_LabelSequence()
    tool.GetComponents_s(label, seq, False)
    for index in range(1, seq.Length() + 1):
        instance, product = seq.Value(index), TDF_Label()
        if not tool.GetReferredShape_s(instance, product):
            raise ValueError("expected a STEP assembly instance")
        yield instance, product


def _mesh(name, shape):
    box = Bnd_Box()
    BRepBndLib.AddOptimal_s(shape, box, False, False)
    bounds = box.Get()
    if not BRepMesh_IncrementalMesh(shape, 0.02, False, 0.30, False).IsDone():
        raise ValueError(f"tessellation failed for {name}")
    positions, indices = [], []
    faces = TopExp_Explorer(shape, TopAbs_FACE)
    while faces.More():
        face, loc = TopoDS.Face_s(faces.Current()), TopLoc_Location()
        mesh = BRep_Tool.Triangulation_s(face, loc)
        if mesh is None:
            raise ValueError(f"missing triangulation in {name}")
        transform = loc.Transformation()
        offset = len(positions) // 3 - 1  # OCCT indices are one-based
        for i in range(1, mesh.NbNodes() + 1):
            positions.extend(mesh.Node(i).Transformed(transform).Coord())
        reverse = face.Orientation() == TopAbs_REVERSED
        for i in range(1, mesh.NbTriangles() + 1):
            a, b, c = mesh.Triangle(i).Get()
            if reverse:
                b, c = c, b
            indices.extend((offset + a, offset + b, offset + c))
        faces.Next()
    return dict(name=name, positions=positions, indices=indices,
                min=list(bounds[:3]), max=list(bounds[3:]),
                center=[(bounds[i] + bounds[i + 3]) / 2 for i in range(3)])


def load(step_path: Path) -> dict[int, dict]:
    """Read the two holder assemblies, preserving world transforms and names."""
    doc = TDocStd_Document(TCollection_ExtendedString("rotary-table"))
    reader = STEPCAFControl_Reader()
    reader.SetNameMode(True)
    if reader.ReadFile(str(step_path)) != IFSelect_RetDone or not reader.Transfer(doc):
        raise ValueError(f"could not import {step_path}")
    tool = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    roots = TDF_LabelSequence()
    tool.GetFreeShapes(roots)
    if roots.Length() != 1 or _name(roots.Value(1)) != "ABC-Table-BG":
        raise ValueError("expected ABC-Table-BG STEP assembly")
    parts = {}
    for holder, product in _children(tool, roots.Value(1)):
        ids = HOLDERS.get(_name(product))
        if ids is None:
            continue
        transform = tool.GetLocation_s(holder)
        for part_id, (instance, ref) in zip(ids, _children(tool, product), strict=True):
            parts[part_id] = _mesh(_name(ref), tool.GetShape_s(instance).Moved(transform))
    if set(parts) != set(range(29, 51)):
        raise ValueError("expected both bearing holders of ABC-Table-BG")
    return parts


def _heights(part, lo, hi, sign):
    """Rasterize the upper surface in signed Z on a shared XY grid."""
    heights = np.full(tuple(hi - lo), -np.inf)
    vertices = np.asarray(part["positions"], dtype=float).reshape(-1, 3)
    triangles = vertices[np.asarray(part["indices"]).reshape(-1, 3)]
    triangles[:, :, :2] /= GRID_MM
    triangles[:, :, 2] *= sign
    start = np.maximum(lo, np.ceil(triangles[:, :, :2].min(axis=1)).astype(int))
    stop = np.minimum(hi, np.floor(triangles[:, :, :2].max(axis=1)).astype(int) + 1)
    for i in np.flatnonzero((stop > start).all(axis=1)):
        a, b, c = triangles[i]
        bx, by, bz = b - a
        cx, cy, cz = c - a
        det = bx * cy - by * cx
        if abs(det) < 1e-10:
            continue
        x = np.arange(start[i, 0], stop[i, 0])[:, None] - a[0]
        y = np.arange(start[i, 1], stop[i, 1])[None, :] - a[1]
        u = (x * cy - y * cx) / det
        v = (y * bx - x * by) / det
        region = heights[tuple(slice(l, h) for l, h in zip(start[i] - lo, stop[i] - lo))]
        np.maximum(region, a[2] + u * bz + v * cz, out=region,
                   where=(u >= -1e-9) & (v >= -1e-9) & (u + v <= 1 + 1e-9))
    return heights


# Smooth M4 shanks penetrate the modeled minor diameters in their tapped holes.
# Exempt only withdrawal along the intended thread axis. The right foot screws
# (47–50) do not reach the housing in the source and get no such exception.
THREADS = {
    (32, 29): 1, (33, 29): 1, (35, 29): -1, (36, 29): -1, (37, 29): -1,
    (41, 38): 1, (42, 38): 1, (43, 38): 1, (44, 38): 1,
}


def blockers(parts: dict[int, dict], part_id: int, sign: int) -> list[int]:
    """Estimate obstructions for translation to infinity along sign * Z.

    At a sampled XY, any fixed surface ahead of the moving part's trailing
    surface obstructs withdrawal. Require a 2×2 patch to reject tessellation
    noise at cylindrical fits. Thin obstacles can be missed. Screw rotation,
    paths after withdrawal and mutual motion are outside this sampled test.
    """
    if sign not in (-1, 1):
        raise ValueError("sign must be +1 or -1")
    moving = parts[part_id]
    front, back = ("max", "min") if sign > 0 else ("min", "max")
    hits = []
    for other_id, fixed in sorted(parts.items()):
        if other_id == part_id:
            continue
        if sign * (fixed[front][2] - moving[back][2]) <= CONTACT_MM:
            continue
        lo = np.ceil(np.maximum(moving["min"][:2], fixed["min"][:2]) / GRID_MM).astype(int)
        hi = np.floor(np.minimum(moving["max"][:2], fixed["max"][:2]) / GRID_MM).astype(int) + 1
        if np.any(hi - lo < 2):
            continue
        overlap = _heights(moving, lo, hi, -sign) + _heights(fixed, lo, hi, sign) > CONTACT_MM
        if (THREADS.get((part_id, other_id)) == sign or
                THREADS.get((other_id, part_id)) == -sign):
            # Limit the exception to the M4 thread envelope, retaining any
            # obstructions at the screw head or outside the tapped bore.
            screw = moving if (part_id, other_id) in THREADS else fixed
            x, y, _ = screw["center"]
            dx = np.arange(lo[0], hi[0])[:, None] * GRID_MM - x
            dy = np.arange(lo[1], hi[1])[None, :] * GRID_MM - y
            overlap &= dx**2 + dy**2 > 2.0**2
        if np.any(overlap[:-1, :-1] & overlap[:-1, 1:] & overlap[1:, :-1] & overlap[1:, 1:]):
            hits.append(other_id)
    return hits
