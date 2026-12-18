"""Export display meshes for the frozen local GrabCAD sample.

Run from the repository root with Python, NumPy and OCP.
Optional two-digit sample IDs restrict the export.

Each .bin is a concatenation of little-endian records in part ID order:
uint32 ID, vertex count and index count, followed by float32 XYZ in the
assembled world frame (mm) and zero-based uint32 triangle indices.
The co-generated planning files use float64 XYZ and the same topology.
"""

import argparse
from hashlib import sha256
from io import BytesIO
import json
from pathlib import Path
import struct

import numpy as np
from OCP.Bnd import Bnd_Box
from OCP.BRep import BRep_Tool
from OCP.BRepBndLib import BRepBndLib
from OCP.BRepBuilderAPI import BRepBuilderAPI_Copy
from OCP.BRepGProp import BRepGProp
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.GProp import GProp_GProps
from OCP.IFSelect import IFSelect_RetDone
from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.TCollection import TCollection_ExtendedString
from OCP.TDF import TDF_LabelSequence
from OCP.TDocStd import TDocStd_Document
from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED, TopAbs_SOLID
from OCP.TopExp import TopExp_Explorer
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS
from OCP.XCAFDoc import XCAFDoc_DocumentTool

from geometry import _children

ROOT = Path(__file__).resolve().parents[2]
SAMPLE = ROOT / "local-data/grabcad/sample20"
DEFAULT_OUTPUT = ROOT / "target/grabcad-lab/meshes"
ANGLE = 0.24


def leaves(path):
    """Match the sample's one-based occurrence paths, including nested placements."""
    doc = TDocStd_Document(TCollection_ExtendedString("GrabCAD"))
    reader = STEPCAFControl_Reader()
    if reader.ReadFile(str(path)) != IFSelect_RetDone or not reader.Transfer(doc):
        raise ValueError(f"Cannot import {path}")
    tool = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    roots = TDF_LabelSequence()
    tool.GetFreeShapes(roots)
    if roots.Length() != 1:
        raise ValueError(f"Expected one root in {path}")

    def walk(product, placement, indices):
        if tool.IsAssembly_s(product):
            for index, (instance, child) in enumerate(_children(tool, product), 1):
                yield from walk(child, placement.Multiplied(tool.GetLocation_s(instance)), indices + [index])
            return
        solids = TopExp_Explorer(tool.GetShape_s(product).Moved(placement), TopAbs_SOLID)
        if not solids.More():
            raise ValueError(f"Missing solid in {path} at {indices}")
        solid = solids.Current()
        solids.Next()
        if solids.More():
            raise ValueError(f"Multi-solid leaf in {path} at {indices}")
        bounds = Bnd_Box()
        BRepBndLib.AddOptimal_s(solid, bounds, False, False)
        coords = bounds.Get()
        yield dict(occurrence=indices, min=coords[:3], max=coords[3:]), solid

    yield from walk(roots.Value(1), TopLoc_Location(), [])


def area(face, triangulated):
    props = GProp_GProps()
    BRepGProp.SurfaceProperties_s(face, props, False, triangulated)
    return abs(props.Mass())


def triangulation(face, deflection):
    # Small trimmed faces on the exhaust can fail or span the wrong region.
    # Retry isolated copies, checking for gross area errors before accepting.
    expected = area(face, False)
    best = None, None, True
    error = float("inf")
    for tolerance in (None, deflection, 0.01, 0.001, 0.0003, 0.0001):
        candidate = face
        if tolerance is not None:
            candidate = TopoDS.Face_s(BRepBuilderAPI_Copy(face).Shape())
            BRepMesh_IncrementalMesh(candidate, tolerance, False, ANGLE, False)
        location = TopLoc_Location()
        mesh = BRep_Tool.Triangulation_s(candidate, location)
        if mesh is None or not mesh.NbTriangles():
            continue
        delta = abs(area(candidate, True) - expected)
        if delta < error:
            best, error = (mesh, location, tolerance is not None), delta
            if delta <= 0.5 * expected:
                break
    return best


def write_part(stream, part_id, shape, deflection, planning):
    BRepMesh_IncrementalMesh(shape, deflection, False, ANGLE, False)
    vertices, triangles = [], []
    retried, missing = 0, []
    faces = TopExp_Explorer(shape, TopAbs_FACE)
    face_id = 0
    while faces.More():
        face = TopoDS.Face_s(faces.Current())
        faces.Next()
        face_id += 1
        mesh, location, retry = triangulation(face, deflection)
        retried += retry
        if mesh is None:
            missing.append(face_id)
            continue
        # Keep face boundaries split for normal generation in Three.js.
        transform = location.Transformation()
        offset = len(vertices) - 1
        vertices.extend(mesh.Node(i).Transformed(transform).Coord()
                        for i in range(1, mesh.NbNodes() + 1))
        flip = (face.Orientation() == TopAbs_REVERSED) != transform.IsNegative()
        for j in range(1, mesh.NbTriangles() + 1):
            a, b, c = mesh.Triangle(j).Get()
            if flip:
                b, c = c, b
            triangles.append((a + offset, b + offset, c + offset))

    xyz = np.asarray(vertices, dtype="<f8")
    indices = np.asarray(triangles, dtype="<u4")
    if not triangles or not np.isfinite(xyz).all() or indices.max() >= len(xyz):
        raise ValueError(f"Invalid display mesh for part {part_id}")
    for fp, data in ((stream, xyz.astype("<f4")), (planning, xyz)):
        fp.write(struct.pack("<III", part_id, len(xyz), indices.size))
        fp.write(data.tobytes())
        fp.write(indices.tobytes())
    return len(triangles), retried, missing


def export(item, output):
    code = item["id"]
    step = SAMPLE / "step" / f"{code}.step"
    if sha256(step.read_bytes()).hexdigest() != item["sha256"]:
        raise ValueError(f"Changed source {step}")
    parts = json.loads((SAMPLE / "parts" / f"{code}.json").read_text(encoding="utf-8"))
    span = np.max(np.max([p["max"] for p in parts], axis=0) -
                  np.min([p["min"] for p in parts], axis=0))
    deflection = min(0.4, max(0.01, span * 0.00035))
    stream, planning = BytesIO(), BytesIO()
    total = 0
    retries, gaps = {}, {}
    for i, (part, (info, shape)) in enumerate(zip(parts, leaves(step), strict=True), 1):
        if (i != part["id"] or info["occurrence"] != part["occurrence"] or
                any(not np.allclose(info[k], part[k], rtol=0, atol=1e-6) for k in ("min", "max"))):
            raise ValueError(f"STEP occurrence mismatch in {code} part {i}")
        count, retried, missing = write_part(stream, i, shape, deflection, planning)
        total += count
        if retried:
            retries[i] = retried
        if missing:
            gaps[i] = missing
    if gaps:
        raise ValueError(f"{code}: uncovered STEP faces {gaps}")
    (output / f"{code}.bin").write_bytes(stream.getbuffer())
    (SAMPLE / "meshes64" / f"{code}.bin").write_bytes(planning.getbuffer())
    print(f"{code}: {len(parts)} parts, {total} triangles, {stream.tell()} bytes, "
          f"retried face counts {retries}, missing face IDs {gaps}", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=DEFAULT_OUTPUT)
    parser.add_argument("ids", nargs="*")
    args = parser.parse_args()
    manifest = json.loads((SAMPLE / "manifest.json").read_text(encoding="utf-8"))
    items = {item["id"]: item for item in manifest["items"]}
    args.output.mkdir(parents=True, exist_ok=True)
    (SAMPLE / "meshes64").mkdir(exist_ok=True)
    for code in args.ids or items:
        if code not in items or len(code) != 2 or not code.isdecimal():
            parser.error(f"Unknown sample ID {code}")
        export(items[code], args.output)


if __name__ == "__main__":
    main()
