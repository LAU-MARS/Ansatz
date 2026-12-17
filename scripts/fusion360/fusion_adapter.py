"""Fusion Assembly v1 snapshot adapter. Geometry uses cm, angles use radians.

A body frame has identity orientation at the exported pose. Mesh vertices must
first be transformed by the Fusion occurrence transform into world coordinates,
then translated by minus the chosen group's initial translation. The adapter
does not infer constraints from mesh contact or folder membership.
"""

import math
import re

import numpy as np


def vec(point):
    return np.array([point[k] for k in "xyz"], dtype=float)


def xyz(v):
    return dict(zip("xyz", v.tolist()))


def records(source):
    return [j for key in ("joints", "as_built_joints") for j in (source.get(key) or {}).values()]


def joint_type(record):
    return record["joint_motion"]["joint_type"].removesuffix("JointType")


def groups(nodes, edges):
    """Deterministic smallest-ID representatives, independent of edge order."""
    parent = {i: i for i in nodes}

    def find(x):
        while x != parent[x]:
            parent[x] = parent[parent[x]]
            x = parent[x]
        return x

    for a, b in edges:
        x, y = find(a), find(b)
        parent[max(x, y)] = min(x, y)
    return {i: find(i) for i in nodes}


def frame(geometry, rotations, owner):
    # Gallery stores the anchor position in world space but orientation
    # vectors in the referenced occurrence's axes. Fusion Z is primary.
    rotation = rotations[geometry.get("entity_one", {}).get("occurrence", owner)]
    axes = {}
    for label, kind in zip("XYZ", ("secondary", "tertiary", "primary")):
        v = rotation @ vec(geometry[kind + "_axis_vector"])
        length = np.linalg.norm(v)
        if not length > 1e-12:
            raise ValueError(f"degenerate joint {label} axis")
        axes[label] = v / length
    return vec(geometry["origin"]), axes


def read_joint(source, record, rotations, issues, warnings):
    name = record["name"]
    motion = record["joint_motion"]
    kind = joint_type(record)
    key = motion.get("rotation_axis") or motion.get("slide_direction") or motion.get("normal_direction")
    label = key[0] if key else "Z"
    evidence = dict(method="assumed_zero")
    if "joint_geometry" in record:
        point, axes = frame(record["joint_geometry"], rotations, "root")
    else:
        def end(side):
            g = record["geometry_or_origin_" + side]
            if g.get("type") == "JointOrigin":
                g = source["joint_origins"][g["joint_origin"]]["joint_geometry"]
                warnings.append(f"{name}: used underlying JointOrigin geometry")
            return frame(g, rotations, record.get("occurrence_" + side) or "root")

        p, first = end("one")
        q, second = end("two")
        # Zero is the snapshot. Axial installation offsets are baked into
        # the local anchors. Flag discrepant source geometry before rebasing.
        offset = record.get("offset", {}).get("value", 0)
        delta = p - q
        normal = second["Z"]
        dir_error = np.linalg.norm(np.cross(first["Z"], normal))
        remainder = delta - offset * normal
        if kind == "Revolute" and label == "Z":
            # Signed phase at the exported pose, relative to the installation
            # angle. One principal value can represent several turns.
            first_x, second_x = first["X"], second["X"]
            phase = math.atan2(np.cross(second_x, first_x) @ normal, second_x @ first_x)
            evidence = dict(method="frame_phase", phase=phase,
                            mounting=record.get("angle", {}).get("value", 0),
                            flipped=bool(record.get("is_flipped")))
        elif kind == "Revolute":
            # The inter-frame rotation need not preserve Z if the 1-DOF
            # motion is about X or Y. Include the mounting rotation.
            angle = record.get("angle", {}).get("value", 0)
            x = first["X"] * np.cos(angle) - first["Y"] * np.sin(angle)
            y = first["Y"] * np.cos(angle) + first["X"] * np.sin(angle)
            first = dict(first, X=x, Y=y)
            dir_error = np.linalg.norm(np.cross(first[label], second[label]))
        elif kind == "Slider":
            along = second[label]
            evidence = dict(method="projected_gap", gap=float(delta @ along),
                            mounting=float(offset * (normal @ along)))
            remainder = remainder - np.dot(remainder, along) * along
        elif kind == "Cylindrical":
            remainder = remainder - np.dot(remainder, second[label]) * second[label]
            # Both source intervals refer to occurrence_two's installation
            # frame. The solver measures both coordinates about occurrence_one.
            # Do not infer a winding, mounting datum or direction from a single
            # exported frame, or use the scalar assumed-zero fallback here.
            if motion.get("rotation_axis") == "ZAxisJointDirection":
                aligned = float(first["Z"] @ normal)
                first_x, second_x = first["X"], second["X"]
                phase = math.atan2(np.cross(second_x, first_x) @ normal, second_x @ first_x)
                if (abs(first_x @ first["Z"]) <= 1e-5 and abs(second_x @ normal) <= 1e-5
                        and ("is_flipped" not in record or record["is_flipped"] == (aligned < 0))):
                    evidence = dict(method="cylinder_frames", sign=1 if aligned > 0 else -1,
                                    gap=float(delta @ normal), phase=phase,
                                    offset=record.get("offset", {}).get("value"),
                                    angle=record.get("angle", {}).get("value"))
        elif kind == "Planar":
            remainder = np.dot(remainder, normal) * normal
        elif kind == "Ball":
            remainder = delta - (-offset if record.get("is_flipped") else offset) * first["Z"]
            dir_error = 0
        elif kind == "PinSlot":
            dir_error = 0
        if dir_error > 1e-5 or np.linalg.norm(remainder) > 1e-5:
            evidence = dict(method="assumed_zero")
            issues.append(dict(name=name, axisSin=float(dir_error),
                               positionCm=float(np.linalg.norm(remainder))))
        # Rotations follow occurrence one. Translation follows the mating
        # frame (occurrence two). Do not conflate flipped and codirected axes.
        point, axes = (p, first) if kind in ("Revolute", "Cylindrical") else (q, second)
        if record["geometry_or_origin_one"].get("type") == "JointOrigin":
            point = q
    axis = axes[label]
    # Strip machine noise from aligned cardinal axes.
    axis[np.abs(axis) < 1e-14] = 0
    return point, axis, axes, evidence


def rebase_limits(lo, hi, evidence):
    """Translate source bounds into deviations from the snapshot.

    If frame evidence is insufficient, keep the explicit zero assumption.
    Never choose an arbitrary winding when several integers would fit.
    """
    eps = 1e-8
    evidence = dict(evidence, sourceMin=lo, sourceMax=hi)
    value = None
    if evidence["method"] == "projected_gap":
        value = evidence["gap"] - evidence["mounting"]
    elif evidence["method"] == "frame_phase" and lo is not None and hi is not None:
        angle = evidence["phase"] - evidence["mounting"]
        first = math.ceil((lo - angle - eps) / math.tau)
        last = math.floor((hi - angle + eps) / math.tau)
        if first == last:
            value = angle + first * math.tau
            evidence["winding"] = first
    if value is None:
        evidence["method"] = "assumed_zero"
        value = 0.
    for edge in (0., lo, hi):
        if edge is not None and abs(edge - value) < eps:
            value = edge
            break
    evidence["snapshotValue"] = value
    return dict(min=None if lo is None else lo - value,
                max=None if hi is None else hi - value, limitSource=evidence)


def cylinder_limits(bounds, evidence):
    """Resolve all enabled axes together or leave the joint explicitly unmapped."""
    if evidence["method"] != "cylinder_frames":
        return None
    output = {}
    for field, spec in bounds.items():
        lo = spec["minimum_value"] if spec.get("is_minimum_value_enabled") else None
        hi = spec["maximum_value"] if spec.get("is_maximum_value_enabled") else None
        if any(v is not None and not math.isfinite(v) for v in (lo, hi)):
            return None
        if field == "slide_limits":
            datum = dict(method="projected_gap", mounting=evidence["offset"], gap=evidence["gap"])
        elif field == "rotation_limits":
            datum = dict(method="frame_phase", mounting=evidence["angle"], phase=evidence["phase"])
        else:
            return None
        if datum["mounting"] is None or not math.isfinite(datum["mounting"]):
            return None
        mapped = rebase_limits(lo, hi, datum)
        source = mapped["limitSource"]
        if (source["method"] == "assumed_zero" or not math.isfinite(source["snapshotValue"])
                or (mapped["min"] is not None and mapped["min"] > 0)
                or (mapped["max"] is not None and mapped["max"] < 0)):
            return None
        source["axisSign"] = evidence["sign"]
        if evidence["sign"] < 0:
            mapped["min"], mapped["max"] = (None if v is None else -v
                                              for v in (mapped["max"], mapped["min"]))
        output[field.removesuffix("_limits")] = mapped
    return output


def constraint(joint, reps, centers):
    a, b = reps[joint["a"]], reps[joint["b"]]
    kind = dict(type=joint["type"], a=a, b=b)
    axis = np.array(joint["axis"])
    point = np.array(joint["origin"])
    pa, pb = xyz(point - centers[a]), xyz(point - centers[b])
    if kind["type"] == "mate":
        kind.update(a_plane=dict(origin=pa, normal=xyz(axis)),
                    b_plane=dict(origin=pb, normal=xyz(-axis)))
    elif kind["type"] == "spherical":
        kind.update(a_point=pa, b_point=pb)
    else:
        kind.update(a_axis=dict(origin=pa, direction=xyz(axis)),
                    b_axis=dict(origin=pb, direction=xyz(axis)))
        if kind["type"] == "revolute":
            ref = xyz(np.eye(3)[np.argmin(np.abs(axis))])
            kind.update(a_ref=ref, b_ref=ref)
    return dict(id=joint["id"], kind=kind)


def make_model(centers, reps, fixed, joints):
    entities = []
    for i in sorted(set(reps.values())):
        pose = dict(translation=xyz(centers[i]), rotation=dict(vector=[0., 0., 0.]))
        entities.append(dict(id=i, geometry=dict(type="rigid3", pose=pose)))
    constraints = [dict(id=100000 + i, kind=dict(type="fixed", a=i))
                   for i in sorted({reps[k] for k in fixed})]
    constraints.extend(constraint(j, reps, centers) for j in joints if reps[j["a"]] != reps[j["b"]])
    return dict(entities=entities, constraints=constraints)


def occurrence_frames(source, ids):
    """World frames for the joint adapter and OBJ renderer, including nested parts."""
    os = source["occurrences"]
    centers, rotations = {}, {"root": np.eye(3)}

    def visit(tree, rotation, origin):
        for k, children in tree.items():
            transform = os[k]["transform"]
            centers[ids[k]] = origin + rotation @ vec(transform["origin"])
            rotations[k] = rotation @ np.column_stack([vec(transform[c + "_axis"]) for c in "xyz"])
            visit(children, rotations[k], centers[ids[k]])

    visit(source["tree"]["root"], np.eye(3), np.zeros(3))
    if "root" in ids:
        centers[ids["root"]] = np.zeros(3)
    return centers, rotations


COORDINATES = {"cylindrical": ("rotation", "slide"),
               "mate": ("u", "v", "rotation"), "spherical": ("rx", "ry", "rz")}


def convert(sample, source):
    recs = records(source)
    os = source["occurrences"]
    names = list(os)
    warnings, issues = [], []
    missing = {key for key in ("occurrence_one", "occurrence_two")
               if any(not j.get(key) for j in recs)}
    if missing:
        if any(not j.get("occurrence_one") and not j.get("occurrence_two") for j in recs):
            raise ValueError("both joint occurrences are missing")
        names.append("root")
        for key in sorted(missing):
            warnings.append(f"missing {key} treated as grounded root")
    if len(source["tree"]["root"]) != len(os):
        warnings.append("composed nested transforms, no implicit parent weld")
    ids = {key: i for i, key in enumerate(names, 1)}
    centers, rotations = occurrence_frames(source, ids)

    def endpoints(j):
        return [ids[j.get(key) or "root"] for key in ("occurrence_two", "occurrence_one")]

    welds = [endpoints(j) for j in recs if joint_type(j) == "Rigid"]
    active = [j for j in recs if joint_type(j) != "Rigid"]
    if any(j["parent_component"] != source["root"]["component"] for j in active):
        warnings.append("non-root joint contexts present")
    if any("joint_geometry" in j for j in active):
        warnings.append("as-built joint uses single exported frame")
    kinds = {"Revolute": "revolute", "Slider": "prismatic", "Ball": "spherical",
             "Cylindrical": "cylindrical", "Planar": "mate"}
    joints, used = [], set()
    for n, j in enumerate(active, 1):
        a, b = endpoints(j)
        point, axis, axes, evidence = read_joint(source, j, rotations, issues, warnings)
        motion = j["joint_motion"]
        suffix = re.search(r"(\d+)$", j["name"])
        number = int(suffix[1]) if suffix else None
        if not number or number >= 10000 or number in used:
            number = 10000 + n
        used.add(number)
        typ = joint_type(j)
        # Multi-axis source limits need a coordinate-specific datum, and
        # Fusion's ball angles need not coincide with our twist projections.
        # Never silently treat a bounded motion as an unrestricted probe.
        unsupported = {key: value for key, value in motion.items()
                       if key.endswith("_limits") and isinstance(value, dict)
                       and (value.get("is_minimum_value_enabled") or value.get("is_maximum_value_enabled"))
                       and typ in ("Cylindrical", "Ball", "Planar", "PinSlot")
                       and not (typ == "PinSlot" and key == "rotation_limits")}
        if typ == "PinSlot":
            # An explicit intermediate carriage (two 1-DOF joints). Which
            # side owns the slot is a modeling assumption, not source truth.
            carriage = len(centers) + 1
            centers[carriage] = point
            joints.append(dict(id=20000 + n, name=j["name"] + "/slide",
                               type="prismatic", a=a, b=carriage, origin=point.tolist(),
                               axis=axes[motion["slide_direction"][0]].tolist(), min=None, max=None))
            warnings.append(f"{j['name']}: virtual carriage, slot on occurrence_two")
            a, typ = carriage, "Revolute"
        limits = motion.get("slide_limits" if typ == "Slider" else "rotation_limits", {})
        lo = limits.get("minimum_value") if limits.get("is_minimum_value_enabled") else None
        hi = limits.get("maximum_value") if limits.get("is_maximum_value_enabled") else None
        result = dict(id=number, name=j["name"], type=kinds[typ], a=a, b=b,
                      origin=point.tolist(), axis=axis.tolist(), min=None, max=None)
        if typ == "Cylindrical" and unsupported:
            mapped = cylinder_limits(unsupported, evidence)
            if mapped:
                result["coordinateLimits"] = mapped
                unsupported = {}
        if unsupported:
            result["unmappedLimits"] = unsupported
            warnings.append(f"{j['name']}: unmapped travel limits {sorted(unsupported)}")
        if typ in ("Revolute", "Slider") and not unsupported and (lo is not None or hi is not None):
            result.update(rebase_limits(lo, hi, evidence))
            if result["limitSource"]["method"] == "assumed_zero":
                warnings.append(f"{j['name']}: snapshot value assumed zero for source limits")
        joints.append(result)

    group = groups(centers, welds)
    occurrences = {k: dict(id=v, group=group[v]) for k, v in ids.items()}
    for j in joints:
        j["internal"] = group[j["a"]] == group[j["b"]]
        if j["internal"]:
            warnings.append(f"{j['name']}: internal to a rigid group, omitted from merged model")
    # Anchor one reference per free connected assembly and freeze isolated
    # context. Record both separately to distinguish original vs assumed DOF.
    fixed = {ids[k] for k in names if k == "root" or os[k]["is_grounded"]}
    components = groups(centers, welds + [(j["a"], j["b"]) for j in joints])
    grounded = {components[k] for k in fixed}
    auto = []
    for j in joints:
        k = j["a"]
        if components[k] not in grounded:
            auto.append(k)
            grounded.add(components[k])
    context = sorted({group[k] for k in centers if components[k] not in grounded})
    if auto:
        warnings.append(f"reference bodies selected for {len(auto)} floating mechanisms")
    if context:
        warnings.append(f"{len(context)} groups without joints held as context")
    pinned = fixed.union(auto, context)
    stationary = {group[k] for k in pinned}
    for j in joints:
        available = not j["internal"] and not {group[j["a"]], group[j["b"]]} <= stationary
        # Keep the original scalar benchmark population stable. A named
        # coordinate is a candidate, subject to coupling with other joints.
        j["drivable"] = j["type"] in ("revolute", "prismatic") and available
        j["coordinates"] = list(COORDINATES.get(j["type"], ())) if available else []
    driver = next((j["id"] for j in joints if j["drivable"]), None)
    named = next((dict(id=j["id"], coordinate=j["coordinates"][0]) for j in joints
                  if j["coordinates"]), None)
    return dict(id=sample, occurrences=occurrences, welds=welds, joints=joints, driver=driver,
                coordinateDriver=named,
                rawModel=make_model(centers, {k: k for k in centers}, pinned, joints),
                model=make_model(centers, group, pinned, joints),
                grounded=sorted(fixed), references=auto, context=context,
                warnings=warnings, sourceIssues=issues,
                conventions=dict(zero="Exported placement. Limits are relative to this pose.",
                                 revolute="Axis from occurrence_one. Phase from occurrence_two Z "
                                          "and X to occurrence_one X minus mounting angle.",
                                 slider="Gap minus mounting offset projected on occurrence_two axis.",
                                 limits="limitSource records inferred datum, unverified in Fusion. "
                                        "Single-frame or ambiguous values assume zero."))
