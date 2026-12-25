# ansatz-wasm

[![CI](https://github.com/LAU-MARS/Ansatz/actions/workflows/ci.yml/badge.svg)](https://github.com/LAU-MARS/Ansatz/actions/workflows/ci.yml)
[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](https://github.com/LAU-MARS/Ansatz/blob/main/LICENSE)

> *Ansatz* — math term for a trial solution with undetermined parameters that
> constraints then pin down. Exactly what a geometric constraint solver does.

The [Ansatz](https://github.com/LAU-MARS/Ansatz) geometric constraint solver
core, compiled to WebAssembly for Node (wasm-pack `--target nodejs`).
Single-threaded — no SharedArrayBuffer / COOP-COEP required. Works the same in
Electron, plain Node, and bundlers.

**Structured diagnostics are a first-class citizen**: the solver never just
says "failed" — it reports degrees of freedom, conflicting constraint groups
(separately from consistent-but-redundant ones), per-constraint residuals,
machine-readable suggestions, and a `human_message` on every diagnostic entry,
written for humans *and* LLMs.

## Install

```bash
npm install ansatz-wasm
```

## Usage

```js
const { solve, solveJson, version } = require('ansatz-wasm')
// ESM: import { solve, solveJson, version } from 'ansatz-wasm'

// 1) structured: JS object in, envelope out — never throws
const model = {
  entities: [{ id: 1, geometry: { type: 'point2', x: 3, y: 4 } }],
  constraints: [{ id: 1, kind: { type: 'distance', a: 1, b: null, value: 10 } }],
}
const env = solve(model)
// env = { ok: true, result: { outcome: 'converged', entities: [...],
//         diagnostics: { dof_total: 2, dof_remaining: 1, suggestions: [...], ... } } }

// 2) string: same JSON envelope as the C ABI (ansatz_solve_json)
const s = solveJson(JSON.stringify(model))

// 3) solver version
version() // '0.6.0'
```

Envelope: `{ok:true, result: SolveReport} | {ok:false, error:{kind, message}}`.
`outcome` is `converged`, `inconsistent` (see `diagnostics.conflicts`), or
`not_converged`; remaining DOF and redundancy are separate diagnostics facts.
A solve-level failure is still `ok:true` with full diagnostics in `result` —
only tool errors (bad JSON, unknown entity, unsupported constraint) are
`ok:false`.

Model types (`AnsatzModel`, `SolveReport`, `Diagnostics`, `Suggestion`, ...)
are included at `ansatz-wasm/types/ansatz.d.ts`.

## Interactive assemblies in 0.6.0

Use `AssemblySession` for incremental edits or `MotionSession` to track
continuous motion with joint limits. A helical joint has one degree of
freedom. Its signed `lead` gives the axial travel per full turn.

```js
const { MotionSession } = require('ansatz-wasm')
const origin = { x: 0, y: 0, z: 0 }
const axis = { origin, direction: { x: 0, y: 0, z: 1 } }
const pose = { translation: origin, rotation: { vector: [0, 0, 0] } }
const session = new MotionSession({
  model: {
    entities: [1, 2].map(id => ({ id, geometry: { type: 'rigid3', pose } })),
    constraints: [
      { id: 1, kind: { type: 'fixed', a: 1 } },
      { id: 2, kind: { type: 'helical', a: 1, b: 2, a_axis: axis, b_axis: axis, lead: 1.5 } },
    ],
  },
  limits: [{ joint_id: 2, coordinate: 'slide', min: 0, max: 6 }],
})
try {
  const turn = session.driveCoordinate(2, 'rotation', 4 * Math.PI)
  if (!turn.ok) throw new Error(turn.error.message)
  if (!turn.result.reached) throw new Error(turn.result.stopped)
  console.log(session.coordinateValue(2, 'slide').result) // 3 length units
} finally {
  session.free()
}
```

If a limit stops motion, `result.reached` is false and `result.report`
contains the last accepted pose. See the
[assembly examples](https://github.com/LAU-MARS/Ansatz/tree/v0.6.0/scripts/fusion360)
for branch selection and an interactive C-clamp.

### Guarded helical motion

Use `session.driveCoordinateGuarded(jointId, coordinate, target, guard)`
for a grounded +Y screw with a coaxial cylindrical pad and a fixed, axis-aligned
workpiece. See `ScrewGuard` and `GuardedEnvelope` in `types/ansatz.d.ts`.
The guard is per call. Use it for each drive while the workpiece is present.
The ordinary drive methods only enforce the assembly constraints and limits.

On interception, `result.motion.stopped` is `"collision"` and
`result.motion.report` contains the solved pose at contact.
`result.contact` gives both IDs, a world-space point and normal, and
`toi` as a fraction of the limit-clipped travel. A separating drive is
allowed. Insert the workpiece with the clamp open to avoid initial overlap.

### Contact-driven slides

Use `ContactSession` to push passive slides with one grounded prismatic joint.
Supply one solid box per moving body, in body coordinates. Fixed bodies need
a box only when they should participate in contact. Reversing the driver
leaves a released follower in place. This model omits gravity, inertia and
friction.

```js
const { ContactSession } = require('ansatz-wasm')
const session = new ContactSession({ assembly: trackingInput, driver: 10, boxes })
try {
  for (const target of [10, 0]) {
    const response = session.drive(target)
    if (!response.ok) throw Error(response.error.message)
    const { report, reached, applied, stopped, blocking_pair } = response.result
    render(report.entities)
    if (!reached) console.log(applied, stopped, blocking_pair)
  }
} finally {
  session.free()
}
```

### Rotary contact

`RotarySession` accepts a serial chain of parallel shafts and external involute
spur gears. The last shaft may drive an eccentric cam or a ratchet. Use
`geometry()` once for the local profiles. Send absolute input angles in
radians to `drive()` and use the unwrapped angles in `poses`. The contact
model accounts for clearance and follower travel without integrating forces.

```js
const { RotarySession } = require('ansatz-wasm')
const session = new RotarySession({
  shafts: [{ body: 1, center: [0, 0] }], stages: [],
  load: {
    type: 'cam', z: 0, width: 6, return_mode: 'preloaded', max_lift: 6,
    cam: { radius: 14, eccentricity: 5, roller_radius: 3, offset: 0 }
  }
})
try {
  const result = session.drive(2 * Math.PI)
  if (!result.ok) throw Error(result.error.message)
  console.log(result.result.stopped, result.result.poses[1].lift)
} finally {
  session.free()
}
```

### Assembly mesh collision

Use `MeshMotionSession` for moving triangle surfaces, including two moving
parts. Each body supplies one local mesh with flat xyz positions and zero-based
index triples. All lengths, including `clearance`, use the model unit.

```js
const { MeshMotionSession } = require('ansatz-wasm')
const session = new MeshMotionSession(trackingInput, { meshes, exclude, clearance })
try {
  const response = session.drive(jointId, null, target) // scalar joint
  if (!response.ok) throw Error(response.error.message)
  const { motion, contact } = response.result
  render(motion.report.entities)
  if (motion.stopped === 'collision') console.log(contact.pair, contact.gap)
} finally {
  session.free()
}
```

Use a coordinate name in place of `null` for a named drive. A stopped drive
keeps the accepted prefix. Check `motion.reached` before continuing.
Construction rejects initial surface contacts within clearance, except for
welded groups or explicit `exclude` pairs. Exclusions persist for all drives.
Only supplied surfaces are tested. Initial solid containment, contact forces
and arbitrary paths between solved poses are outside this check. See
`MeshGuard`, `MeshContact` and `MeshEnvelope` in `types/ansatz.d.ts`.

### Assembly planning and playback

Use `plan(input)` for axial removal planning and `sequence(input)` to execute
drives, release constraints and move detached parts. Check
`response.ok` and `response.result.complete` before replaying the accepted
segments in reverse. See the [planning and playback contracts](https://github.com/LAU-MARS/Ansatz/blob/v0.6.0/docs/adr/0015-disassembly-planning-and-playback.md).

## Supported geometry

3D assembly constraints are implemented and solvable: `mate` (planar contact),
`coaxial`, anchored `distance`, `angle`, and `fixed` on 6-DOF rigid bodies
(`rigid3` entities) — **plus robotics primitives**: the joint family
(`revolute` / `cylindrical` / `helical` / `prismatic` / `spherical`), joint **drives**
(`drive` targets an absolute joint variable whose zero is defined by the
`a_ref` / `b_ref` body-frame references, so re-solving a result moves
nothing), per-joint state diagnostics (`diagnostics.joints`), and
**transmission coupling** `θ_b = ratio · θ_a` between two revolute joints
(gear ratios; external meshing is negative). Solved by Levenberg–Marquardt
with analytic SO(3) Jacobians and full diagnostics (DOF / conflict and
redundancy groups / residuals / suggestions). General 2D sketch
constraints (coincident/parallel/tangent...) are not yet implemented and
return a precise `unsupported_constraint` tool error. The JSON contract is
versioned in [`schema/`](https://github.com/LAU-MARS/Ansatz/tree/v0.6.0/schema).

Example — fully constrain a body onto a base (converges, 0 DOF remaining):

```js
solve({
  entities: [
    { id: 1, geometry: { type: 'rigid3', pose: { translation: { x: 0, y: 0, z: 0 }, rotation: { vector: [0, 0, 0] } } } },
    { id: 2, geometry: { type: 'rigid3', pose: { translation: { x: 0.5, y: 0.3, z: 1.2 }, rotation: { vector: [0.1, -0.2, 0.15] } } } },
  ],
  constraints: [
    { id: 90, kind: { type: 'fixed', a: 1 } },
    { id: 1, kind: { type: 'coaxial', a: 1, b: 2,
        a_axis: { origin: { x: 0, y: 0, z: 0 }, direction: { x: 0, y: 0, z: 1 } },
        b_axis: { origin: { x: 0.1, y: 0.2, z: 0.3 }, direction: { x: 0.1, y: 0.2, z: 1 } } } },
    { id: 2, kind: { type: 'distance', a: 2, b: 1, value: 2.0 } },
    { id: 3, kind: { type: 'angle', a: 1, b: 2, value: 1.5707963267948966,
        a_dir: { x: 1, y: 0, z: 0 }, b_dir: { x: 0, y: 1, z: 0 } } },
  ],
})
// -> { ok: true, result: { outcome: 'converged', entities: [...],
//      diagnostics: { dof_remaining: 0, ... } } }
```

## Numerical reproducibility

Same solver version + same input → bit-identical f64 output across x86-64 /
aarch64 / wasm32 (hex bit-pattern test framework in the repo). No `-ffast-math` equivalents, no FMA
contraction; transcendentals go through `libm`.

License: MIT.
