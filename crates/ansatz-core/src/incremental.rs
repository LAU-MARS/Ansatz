//! Incremental 3D assemblies. Weld frames are parallel at import. Fixed bodies
//! split independent mechanisms. A leaf body on a regular kinematic joint can
//! always follow its parent, so only the remaining coupled core needs a joint
//! nonlinear solve. Tree predictions are verified by the ordinary two-body
//! solver, which also handles initially misaligned geometry.
//!
//! Drive edits persist. Failed edits return the attempted frame and leave the
//! last converged pose, targets and component cache intact. No global cache.
//! In a grounded loop, temporary passive coordinates can span remaining
//! freedoms while replaying a drive. This
//! selects a continuous solution without changing the reported mobility.
//! This path retains the absolute, principal-angle semantics of [crate::solve].
//! Use the motion API for explicit phase tracking, continuation and limits.

mod axial;
mod basis;
mod passive;
mod probe;
mod repair;
use crate::assembly::coordinate::Drive;
pub use crate::assembly::coordinate::{Coordinate, CoordinateState};
use crate::graph::{decompose_graph, GraphBlock};
use crate::so3::{mat3_mul_vec, mat3_transpose, retract, rotation, v3};
use crate::{
    solve, Constraint, ConstraintKind as Kind, Entity, Geometry, JointState, Model, Pose3,
    SolveError, SolveOutcome, SolveParams, SolveReport, Vec3,
};
use alloc::collections::{BTreeMap, BTreeSet};
use alloc::{format, vec, vec::Vec};
pub use probe::DriveProbe;
pub(crate) use repair::Boundary;

#[derive(Debug, Clone, PartialEq)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[cfg_attr(
    feature = "serde",
    derive(serde::Serialize, serde::Deserialize),
    serde(deny_unknown_fields)
)]
pub struct AssemblyInput {
    pub model: Model,
    /// Entity ID pairs. Each weld freezes the initial relative translation.
    /// All members of welded groups must have zero initial rotation vectors.
    #[cfg_attr(feature = "serde", serde(default))]
    pub welds: Vec<[u32; 2]>,
}

#[derive(Debug, Clone, PartialEq, Default)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[cfg_attr(
    feature = "serde",
    derive(serde::Serialize, serde::Deserialize),
    serde(deny_unknown_fields)
)]
pub struct IncrementalStats {
    /// Body count after merging, including singletons and ground.
    pub rigid_groups: usize,
    /// Independent mechanisms, excluding fixed-only and isolated entities.
    pub components: usize,
    pub tree_components: usize,
    pub solved_components: usize,
    pub reused_components: usize,
    /// Tree edges evaluated. Each uses a two-body check with the parent fixed.
    pub propagated_joints: usize,
    /// Total nonlinear iterations during this call, including tree corrections.
    pub iterations: u32,
    /// Zero-based indices, in the order of the first free group in each component.
    pub affected_components: Vec<usize>,
    /// Original body IDs whose free group was evaluated, including weld members.
    pub affected_entities: Vec<u32>,
}

#[derive(Debug, Clone, PartialEq)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[cfg_attr(
    feature = "serde",
    derive(serde::Serialize, serde::Deserialize),
    serde(deny_unknown_fields)
)]
pub struct IncrementalReport {
    pub outcome: SolveOutcome,
    /// Welded groups expanded to the original entity IDs and input order.
    pub entities: Vec<Entity>,
    pub joints: Vec<JointState>,
    /// Actuated coordinates of multi-DOF joints, measured from solved poses.
    #[cfg_attr(
        feature = "serde",
        serde(default, skip_serializing_if = "Vec::is_empty")
    )]
    pub coordinates: Vec<CoordinateState>,
    /// Sum of free DOF in the reduced components and any floating groups.
    pub dof_remaining: u32,
    /// Local DOF after additionally enforcing zero-width travel intervals.
    /// One-sided stops are inequalities and do not count as bilateral locks.
    #[cfg_attr(
        feature = "serde",
        serde(default, skip_serializing_if = "Option::is_none")
    )]
    pub dof_with_locks: Option<u32>,
    /// Maximum absolute residual on the reduced model and invariant constraints.
    pub max_residual: f64,
    pub stats: IncrementalStats,
}

fn invalid(reason: &str) -> SolveError {
    SolveError::InvalidModel {
        reason: reason.into(),
    }
}

fn xyz(v: Vec3) -> [f64; 3] {
    [v.x, v.y, v.z]
}
fn vec3([x, y, z]: [f64; 3]) -> Vec3 {
    Vec3 { x, y, z }
}
fn pose(e: Entity) -> Pose3 {
    // Only reached on validated rigid models.
    match e.geometry {
        Geometry::Rigid3 { pose } => pose,
        _ => unreachable!(),
    }
}

fn fixed(id: u32, a: u32) -> Constraint {
    Constraint {
        id,
        kind: Kind::Fixed { a, sub: None },
        label: None,
    }
}

#[derive(Debug)]
struct Member {
    original: Entity,
    group: usize,
    offset: [f64; 3],
}

fn root(sets: &mut [usize], mut x: usize) -> usize {
    while sets[x] != x {
        sets[x] = sets[sets[x]];
        x = sets[x];
    }
    x
}

#[derive(Debug)]
struct Groups {
    initial: Vec<Entity>,
    members: Vec<Member>,
    by_id: BTreeMap<u32, usize>,
}

impl Groups {
    fn new(input: &AssemblyInput) -> Result<Self, SolveError> {
        let entities = &input.model.entities;
        if entities
            .iter()
            .any(|e| !matches!(e.geometry, Geometry::Rigid3 { .. }))
        {
            return Err(invalid("Incremental assemblies require rigid3 entities."));
        }
        let by_id: BTreeMap<_, _> = entities
            .iter()
            .enumerate()
            .map(|(i, e)| (e.id, i))
            .collect();
        let mut sets: Vec<_> = (0..entities.len()).collect();
        for &[a, b] in &input.welds {
            let lookup = |id| {
                by_id
                    .get(&id)
                    .copied()
                    .ok_or_else(|| invalid(&format!("Unknown weld member {id}.")))
            };
            let (a, b) = (lookup(a)?, lookup(b)?);
            if a == b {
                return Err(invalid("A weld must reference two different entities."));
            }
            if [a, b]
                .iter()
                .any(|&i| pose(entities[i]).rotation.vector != [0.; 3])
            {
                return Err(invalid(
                    "Use world-aligned initial frames for welded bodies.",
                ));
            }
            let a = root(&mut sets, a);
            let b = root(&mut sets, b);
            sets[a.max(b)] = a.min(b);
        }
        let mut initial = Vec::new();
        let mut members: Vec<Member> = Vec::new();
        for (i, &e) in entities.iter().enumerate() {
            let r = root(&mut sets, i);
            let group = if i == r {
                initial.push(e);
                initial.len() - 1
            } else {
                members[r].group
            };
            let offset = v3::sub(
                xyz(pose(e).translation),
                xyz(pose(initial[group]).translation),
            );
            if !offset.iter().all(|x| x.is_finite()) {
                return Err(invalid("Weld offset exceeds f64 range."));
            }
            members.push(Member {
                original: e,
                group,
                offset,
            });
        }
        Ok(Self {
            initial,
            members,
            by_id,
        })
    }

    fn expand(
        &self,
        bodies: &[Entity],
        previous: &[Entity],
        dirty: &[bool],
        stats: &mut IncrementalStats,
    ) -> Result<Vec<Entity>, SolveError> {
        let mut entities = Vec::with_capacity(self.members.len());
        for (i, m) in self.members.iter().enumerate() {
            if dirty[m.group] {
                stats.affected_entities.push(m.original.id);
            } else if let Some(&cached) = previous.get(i) {
                entities.push(cached);
                continue;
            }
            let e = bodies[m.group];
            if e.geometry == self.initial[m.group].geometry {
                entities.push(m.original);
            } else if e.id == m.original.id {
                entities.push(e);
            } else {
                let mut pose = pose(e);
                let p = v3::add(
                    xyz(pose.translation),
                    mat3_mul_vec(&rotation(pose.rotation.vector), m.offset),
                );
                if !p.iter().all(|x| x.is_finite()) {
                    return Err(invalid("Expanded weld pose exceeds f64 range."));
                }
                pose.translation = vec3(p);
                entities.push(Entity {
                    id: m.original.id,
                    geometry: Geometry::Rigid3 { pose },
                });
            }
        }
        Ok(entities)
    }

    /// Shift each body-local point to its representative's frame. Directions
    /// and joint reference vectors are unchanged in parallel frames.
    fn remap(&self, c: &mut Constraint) -> Result<Vec<usize>, SolveError> {
        let mut groups = Vec::new();
        let cid = c.id;
        let mut endpoint = |id: &mut u32, pt: Option<&mut Vec3>| -> Result<(), SolveError> {
            let i = self.by_id.get(id).ok_or(SolveError::UnknownEntity {
                constraint_id: cid,
                entity_id: *id,
            })?;
            let m = &self.members[*i];
            groups.push(m.group);
            let root_id = self.initial[m.group].id;
            if root_id != *id {
                if let Some(p) = pt {
                    *p = vec3(v3::add(xyz(*p), m.offset));
                }
                *id = root_id;
            }
            Ok(())
        };
        let zero = vec3([0.; 3]);
        match &mut c.kind {
            Kind::Fixed { a, .. } => endpoint(a, None)?,
            Kind::Mate {
                a,
                b,
                a_plane,
                b_plane,
            } => {
                endpoint(a, Some(&mut a_plane.origin))?;
                endpoint(b, Some(&mut b_plane.origin))?;
            }
            Kind::Revolute {
                a,
                b,
                a_axis,
                b_axis,
                ..
            }
            | Kind::Prismatic {
                a,
                b,
                a_axis,
                b_axis,
                ..
            }
            | Kind::Coaxial {
                a,
                b,
                a_axis,
                b_axis,
            }
            | Kind::Helical {
                a,
                b,
                a_axis,
                b_axis,
                ..
            }
            | Kind::Cylindrical {
                a,
                b,
                a_axis,
                b_axis,
                ..
            } => {
                endpoint(a, Some(&mut a_axis.origin))?;
                endpoint(b, Some(&mut b_axis.origin))?;
            }
            Kind::Spherical {
                a,
                b,
                a_point,
                b_point,
            } => {
                endpoint(a, Some(a_point))?;
                endpoint(b, Some(b_point))?;
            }
            Kind::Distance {
                a,
                b: Some(b),
                a_anchor,
                b_anchor,
                ..
            } => {
                endpoint(a, Some(a_anchor.get_or_insert(zero)))?;
                endpoint(b, Some(b_anchor.get_or_insert(zero)))?;
            }
            Kind::Angle { a, b: Some(b), .. } => {
                endpoint(a, None)?;
                endpoint(b, None)?;
            }
            Kind::Transmission { .. } => {}
            other => {
                return Err(SolveError::UnsupportedConstraint {
                    constraint_id: cid,
                    constraint_kind: other.kind_name().into(),
                    reason: "Expected a supported 3D assembly constraint.".into(),
                })
            }
        }
        Ok(groups)
    }
}

#[derive(Debug, Clone)]
struct Summary {
    outcome: SolveOutcome,
    dof: u32,
    residual: f64,
    joints: Vec<JointState>,
}

impl Default for Summary {
    fn default() -> Self {
        Self {
            outcome: SolveOutcome::Converged,
            dof: 0,
            residual: 0.,
            joints: Vec::new(),
        }
    }
}

impl Summary {
    fn from_report(report: SolveReport, stats: &mut IncrementalStats) -> Self {
        let d = report.diagnostics;
        stats.iterations = stats.iterations.saturating_add(d.iterations);
        Self {
            outcome: report.outcome,
            dof: d.dof_remaining,
            residual: d.max_residual.map_or(0., |r| r.residual.abs()),
            joints: d.joints,
        }
    }

    fn merge(&mut self, other: &Self) {
        if other.outcome == SolveOutcome::Inconsistent || self.outcome == SolveOutcome::Converged {
            self.outcome = other.outcome;
        }
        self.residual = self.residual.max(other.residual);
        self.dof += other.dof;
        self.joints.extend_from_slice(&other.joints);
    }
}

#[derive(Debug, Clone)]
struct Edge {
    parent: usize,
    child: usize,
    joint: Constraint,
    summary: Summary,
}

fn follows(parent: Pose3, next: Pose3, child: Pose3) -> Pose3 {
    if parent == next {
        return child;
    }
    if parent.rotation == next.rotation {
        return Pose3 {
            translation: vec3(v3::add(
                xyz(child.translation),
                v3::sub(xyz(next.translation), xyz(parent.translation)),
            )),
            ..child
        };
    }
    let old = parent.rotation.vector;
    let new = next.rotation.vector;
    let local = mat3_mul_vec(
        &mat3_transpose(&rotation(old)),
        v3::sub(xyz(child.translation), xyz(parent.translation)),
    );
    let mut p = child;
    p.translation = vec3(v3::add(
        xyz(next.translation),
        mat3_mul_vec(&rotation(new), local),
    ));
    p.rotation.vector = retract(new, retract(old.map(|x| -x), child.rotation.vector));
    p
}

impl Edge {
    /// Relative delta for a single edit. The upstream body is held in its
    /// cached pose. Rotating around its axis preserves a nonzero axial offset.
    fn apply_delta(&self, parent: Entity, child: &mut Pose3, target: f64) {
        let (a, aa, bb, revolute) = match self.joint.kind {
            Kind::Revolute {
                a, a_axis, b_axis, ..
            } => (a, a_axis, b_axis, true),
            Kind::Prismatic {
                a, a_axis, b_axis, ..
            } => (a, a_axis, b_axis, false),
            _ => return,
        };
        let Some(state) = self.summary.joints.first() else {
            return;
        };
        let sign = if parent.id == a { 1. } else { -1. };
        let axis = if parent.id == a { aa } else { bb };
        let direction = xyz(axis.direction);
        let scale = direction.iter().fold(0f64, |m, x| m.max(x.abs()));
        let d = direction.map(|x| x / scale);
        let p = pose(parent);
        let r = rotation(p.rotation.vector);
        let world = mat3_mul_vec(&r, v3::scale(d, sign / v3::norm(d)));
        let t = xyz(child.translation);
        if revolute {
            let angle = libm::fmod(target, core::f64::consts::TAU) - state.value;
            if angle == 0.0 {
                return;
            }
            let step = v3::scale(world, angle);
            let pivot = v3::add(xyz(p.translation), mat3_mul_vec(&r, xyz(axis.origin)));
            child.translation = vec3(v3::add(
                pivot,
                mat3_mul_vec(&rotation(step), v3::sub(t, pivot)),
            ));
            child.rotation.vector = retract(step, child.rotation.vector);
        } else {
            child.translation = vec3(v3::add(t, v3::scale(world, target - state.value)));
        }
    }
}

/// A coupled core (possibly empty) and the trees that depend on it.
#[derive(Debug, Clone)]
struct Component {
    drives: Vec<Drive>,
    slots: Vec<usize>,
    core: Vec<Constraint>,
    summary: Summary,
    edges: Vec<Edge>,
    /// Never included in the model, diagnostics or published drive targets.
    passive: Option<Vec<passive::Hold>>,
    regular_dof: Option<u32>,
}

fn can_propagate(kind: &Kind) -> bool {
    matches!(
        kind,
        Kind::Revolute { .. }
            | Kind::Prismatic { .. }
            | Kind::Helical { .. }
            | Kind::Cylindrical { .. }
            | Kind::Mate { .. }
            | Kind::Coaxial { .. }
            | Kind::Spherical { .. }
    )
}

fn target_mut(joint: &mut Constraint) -> Option<&mut Option<f64>> {
    match &mut joint.kind {
        Kind::Revolute { drive, .. } | Kind::Prismatic { drive, .. } => Some(drive),
        _ => None,
    }
}

struct Layout {
    constraints: Vec<Constraint>,
    blocks: Vec<GraphBlock>,
    free: Vec<bool>,
    indices: BTreeMap<u32, usize>,
}

impl Layout {
    /// Include the revolute definitions referenced by transmissions. A joint
    /// between two fixed bodies may occur in both the ground and a local model.
    fn local_model(&self, indices: &BTreeSet<usize>) -> (Vec<usize>, Vec<Constraint>) {
        let mut ids = indices.clone();
        for &i in indices {
            if let Kind::Transmission {
                joint_a, joint_b, ..
            } = self.constraints[i].kind
            {
                ids.insert(self.indices[&joint_a]);
                ids.insert(self.indices[&joint_b]);
            }
        }
        let slots: BTreeSet<_> = ids
            .iter()
            .flat_map(|&i| self.blocks[i].entities.iter().copied())
            .collect();
        ids.extend(self.constraints.iter().enumerate().filter_map(|(i, c)| {
            (matches!(c.kind, Kind::Fixed { .. }) && slots.contains(&self.blocks[i].entities[0]))
                .then_some(i)
        }));
        (
            slots.into_iter().collect(),
            ids.into_iter()
                .map(|i| self.constraints[i].clone())
                .collect(),
        )
    }

    fn split(&self, blocks: &[usize]) -> Component {
        let mut active: BTreeSet<_> = blocks.iter().copied().collect();
        let mut links = vec![BTreeSet::new(); self.free.len()];
        let mut leaves = BTreeSet::new();
        for &k in blocks {
            for &i in &self.blocks[k].entities {
                if self.free[i] {
                    links[i].insert(k);
                }
            }
        }
        for (i, row) in links.iter().enumerate() {
            if row.len() == 1 {
                leaves.insert(i);
            }
        }
        // Only regular joints can be peeled. In particular, a transmission
        // keeps both of its revolute edges in the same coupled core.
        let mut edges = Vec::new();
        while let Some(child) = leaves.pop_first() {
            let Some(&k) = links[child].first() else {
                continue;
            };
            if !can_propagate(&self.constraints[k].kind) {
                continue;
            }
            let ids = &self.blocks[k].entities;
            let parent = if ids[0] == child { ids[1] } else { ids[0] };
            edges.push(Edge {
                child,
                parent,
                joint: self.constraints[k].clone(),
                summary: Summary::default(),
            });
            links[child].remove(&k);
            links[parent].remove(&k);
            active.remove(&k);
            if links[parent].len() == 1 {
                leaves.insert(parent);
            }
        }
        edges.reverse();
        let (slots, core) = self.local_model(&active);
        let mut summary = Summary::default();
        // A completely floating tree retains its unanchored base pose.
        if core.is_empty() && self.free[edges[0].parent] {
            summary.dof = 6;
        }
        Component {
            slots,
            core,
            summary,
            edges,
            drives: Vec::new(),
            passive: None,
            regular_dof: None,
        }
    }
}

#[derive(Clone, Copy)]
struct Edit {
    id: u32,
    target: f64,
    added: bool,
    channel: Option<Coordinate>,
    seeded: bool,
}

struct Frame<'a> {
    params: SolveParams,
    phases: Option<&'a BTreeMap<u32, f64>>,
    previous: &'a [Entity],
    bodies: &'a mut [Entity],
    dirty: &'a mut [bool],
    stats: &'a mut IncrementalStats,
}

impl Component {
    fn update(&mut self, frame: &mut Frame<'_>, edit: Option<Edit>) -> Result<(), SolveError> {
        let id = edit.map(|e| e.id);
        let core_changed = id.is_none() || self.core.iter().any(|c| Some(c.id) == id);
        if !self.core.is_empty() && core_changed {
            let model = Model {
                entities: self.slots.iter().map(|&i| frame.bodies[i]).collect(),
                constraints: self.core.clone(),
                params: frame.params,
            };
            let report = if let Some(e) = edit {
                self.solve_loop(&model, e, frame)?
            } else {
                crate::assembly::solve_component(&model, None, &self.drives)?
            };
            for (&i, &e) in self.slots.iter().zip(report.entities.iter()) {
                if !self
                    .core
                    .iter()
                    .any(|c| matches!(c.kind,Kind::Fixed{a,..} if a==e.id))
                {
                    frame.bodies[i] = e;
                    frame.dirty[i] = true;
                }
            }
            self.summary = Summary::from_report(report, frame.stats);
        }
        for edge in &mut self.edges {
            let is_edit = id == Some(edge.joint.id);
            if edit.is_some() && !is_edit && !frame.dirty[edge.parent] {
                continue;
            }
            let parent = frame.bodies[edge.parent];
            let mut child = frame.bodies[edge.child];
            let mut next = follows(pose(frame.previous[edge.parent]), pose(parent), pose(child));
            if let Some(Edit {
                id: joint_id,
                target,
                channel,
                ..
            }) = edit.filter(|_| is_edit)
            {
                if let Some(channel) = channel {
                    if let Some(d) = self
                        .drives
                        .iter()
                        .find(|d| d.id == joint_id && d.coordinate == channel)
                    {
                        d.predict(parent.id, pose(parent), &mut next);
                    }
                } else {
                    edge.apply_delta(parent, &mut next, target);
                }
            }
            child.geometry = Geometry::Rigid3 { pose: next };
            let model = Model {
                entities: vec![parent, child],
                constraints: vec![fixed(edge.joint.id ^ 1, parent.id), edge.joint.clone()],
                params: frame.params,
            };
            let report = if self.drives.iter().any(|d| d.id == edge.joint.id) {
                crate::solver::validate(&model)?;
                crate::assembly::solve_with_drives(&model, None, &self.drives)?
            } else {
                solve(&model)?
            };
            frame.stats.propagated_joints += 1;
            frame.bodies[edge.child] = report.entities[1];
            frame.dirty[edge.child] = true;
            edge.summary = Summary::from_report(report, frame.stats);
        }
        Ok(())
    }
}

/// Active cache. Compile again for any topology, frame or geometry changes.
#[derive(Debug)]
pub struct CompiledAssembly {
    groups: Groups,
    params: SolveParams,
    bodies: Vec<Entity>,
    ground: Summary,
    components: Vec<Component>,
    drivers: BTreeMap<u32, usize>,
    order: BTreeMap<u32, usize>,
    current: IncrementalReport,
}

impl CompiledAssembly {
    /// Validates, merges, partitions and solves the initial state. Inspect
    /// `snapshot().outcome` before applying drives.
    pub fn compile(input: AssemblyInput) -> Result<Self, SolveError> {
        crate::solver::validate(&input.model)?;
        let groups = Groups::new(&input)?;
        let mut layout = Layout {
            constraints: input.model.constraints.clone(),
            blocks: Vec::new(),
            indices: input
                .model
                .constraints
                .iter()
                .enumerate()
                .map(|(i, c)| (c.id, i))
                .collect(),
            free: vec![true; groups.initial.len()],
        };
        let params = input.model.params;
        let mut stats = IncrementalStats {
            rigid_groups: groups.initial.len(),
            ..Default::default()
        };
        let mut ground = Summary::default();
        for (i, c) in layout.constraints.iter_mut().enumerate() {
            let mut entities = groups.remap(c)?;
            if matches!(c.kind, Kind::Fixed { .. }) {
                layout.free[entities[0]] = false;
            } else if entities.len() == 2 && entities[0] == entities[1] {
                // Intra-weld constraints are invariant under any subsequent
                // rigid motion. Verify them once on the original two bodies.
                let original = input.model.constraints[i].clone();
                let (a, b) = match original.kind {
                    Kind::Mate { a, b, .. }
                    | Kind::Revolute { a, b, .. }
                    | Kind::Prismatic { a, b, .. }
                    | Kind::Helical { a, b, .. }
                    | Kind::Cylindrical { a, b, .. }
                    | Kind::Spherical { a, b, .. }
                    | Kind::Coaxial { a, b, .. }
                    | Kind::Distance { a, b: Some(b), .. }
                    | Kind::Angle { a, b: Some(b), .. } => (a, b),
                    _ => unreachable!(),
                };
                let model = Model {
                    entities: vec![
                        input.model.entities[groups.by_id[&a]],
                        input.model.entities[groups.by_id[&b]],
                    ],
                    constraints: vec![fixed(c.id ^ 1, a), fixed(c.id ^ 2, b), original],
                    params,
                };
                ground.merge(&Summary::from_report(solve(&model)?, &mut stats));
                entities.clear();
            }
            layout.blocks.push(GraphBlock {
                block_idx: i,
                entities,
                rows: 1,
            });
        }
        for (i, c) in layout.constraints.iter().enumerate() {
            if let Kind::Transmission {
                joint_a, joint_b, ..
            } = c.kind
            {
                let mut ids = Vec::new();
                for id in [joint_a, joint_b] {
                    let Some(&j) = layout.indices.get(&id) else {
                        return Err(invalid("Unknown transmission joint."));
                    };
                    if !matches!(layout.constraints[j].kind, Kind::Revolute { .. })
                        || layout.blocks[j].entities.is_empty()
                    {
                        return Err(invalid(
                            "Transmission requires two revolute joints between distinct groups.",
                        ));
                    }
                    ids.extend_from_slice(&layout.blocks[j].entities);
                }
                layout.blocks[i].entities = ids;
            }
        }
        let graph = decompose_graph(groups.initial.len(), &layout.free, &layout.blocks);
        let (slots, constraints) = layout.local_model(&graph.ground_blocks.into_iter().collect());
        if !slots.is_empty() {
            let model = Model {
                entities: slots.iter().map(|&i| groups.initial[i]).collect(),
                constraints,
                params,
            };
            ground.merge(&Summary::from_report(solve(&model)?, &mut stats));
        }
        ground.dof += graph.isolated_free_entities.len() as u32 * 6;
        let mut bodies = groups.initial.clone();
        let mut dirty = vec![false; bodies.len()];
        let mut components = Vec::new();
        let mut drivers = BTreeMap::new();
        stats.components = graph.components.len();
        for (n, comp) in graph.components.iter().enumerate() {
            for &k in &comp.blocks {
                if matches!(
                    layout.constraints[k].kind,
                    Kind::Revolute { .. }
                        | Kind::Prismatic { .. }
                        | Kind::Spherical { .. }
                        | Kind::Helical { .. }
                        | Kind::Cylindrical { .. }
                        | Kind::Mate { .. }
                ) {
                    drivers.insert(layout.constraints[k].id, n);
                }
            }
            let mut part = layout.split(&comp.blocks);
            if part.core.is_empty() {
                stats.tree_components += 1;
            }
            stats.affected_components.push(n);
            part.update(
                &mut Frame {
                    phases: None,
                    previous: &groups.initial,
                    bodies: &mut bodies,
                    dirty: &mut dirty,
                    stats: &mut stats,
                    params,
                },
                None,
            )?;
            components.push(part);
        }
        let mut compiled = Self {
            groups,
            params,
            bodies,
            ground,
            components,
            drivers,
            order: layout.indices,
            current: IncrementalReport {
                outcome: SolveOutcome::Converged,
                entities: Vec::new(),
                joints: Vec::new(),
                coordinates: Vec::new(),
                dof_remaining: 0,
                dof_with_locks: None,
                max_residual: 0.,
                stats: IncrementalStats::default(),
            },
        };
        compiled.current = compiled.report(&compiled.bodies, &dirty, stats)?;
        Ok(compiled)
    }

    pub fn snapshot(&self) -> IncrementalReport {
        self.current.clone()
    }

    /// Look up a body from the validated source model.
    pub(crate) fn group_of(&self, id: u32) -> usize {
        self.groups.members[self.groups.by_id[&id]].group
    }

    fn report(
        &self,
        bodies: &[Entity],
        dirty: &[bool],
        mut stats: IncrementalStats,
    ) -> Result<IncrementalReport, SolveError> {
        let mut coordinates = Vec::new();
        let mut total = self.ground.clone();
        for part in &self.components {
            for d in &part.drives {
                coordinates.push(d.state(
                    pose(bodies[self.group_of(d.a)]),
                    pose(bodies[self.group_of(d.b)]),
                )?);
            }
            total.merge(&part.summary);
            for edge in &part.edges {
                total.merge(&edge.summary);
            }
        }
        total.joints.sort_by_key(|j| self.order[&j.constraint_id]);
        total.joints.dedup_by_key(|j| j.constraint_id);
        stats.solved_components = stats.affected_components.len();
        stats.reused_components = stats.components - stats.solved_components;
        Ok(IncrementalReport {
            outcome: total.outcome,
            entities: self
                .groups
                .expand(bodies, &self.current.entities, dirty, &mut stats)?,
            joints: total.joints,
            coordinates,
            dof_remaining: total.dof,
            dof_with_locks: None,
            max_residual: total.residual,
            stats,
        })
    }

    /// Set an absolute drive in radians or model length units. Existing
    /// drive targets on other joints are retained, even on the same tree.
    pub fn drive(
        &mut self,
        constraint_id: u32,
        target: f64,
    ) -> Result<IncrementalReport, SolveError> {
        self.drive_checked(constraint_id, None, target, None, None, |_| true)
    }

    /// Set one scalar coordinate. Helical slide and rotation address a single
    /// freedom, so switching units replaces the previous target on that joint.
    pub fn drive_coordinate(
        &mut self,
        id: u32,
        coordinate: Coordinate,
        target: f64,
    ) -> Result<IncrementalReport, SolveError> {
        self.drive_checked(id, Some(coordinate), target, None, None, |_| true)
    }

    /// Read a named coordinate, using the accepted target as turn reference.
    pub fn coordinate_value(&self, id: u32, coordinate: Coordinate) -> Result<f64, SolveError> {
        if let Some(state) = self
            .current
            .coordinates
            .iter()
            .find(|s| s.joint_id == id && s.coordinate == coordinate)
        {
            return Ok(state.value);
        }
        let part = self
            .drivers
            .get(&id)
            .map(|&i| &self.components[i])
            .ok_or_else(|| invalid("No editable joint."))?;
        let joint = part
            .core
            .iter()
            .chain(part.edges.iter().map(|e| &e.joint))
            .find(|c| c.id == id)
            .ok_or_else(|| invalid("Unknown joint."))?;
        let d = Drive::new(joint, coordinate, 0.)?;
        Ok(d.state(
            pose(self.bodies[self.group_of(d.a)]),
            pose(self.bodies[self.group_of(d.b)]),
        )?
        .value)
    }

    /// Save only the edited loop in merged-body coordinates.
    pub(crate) fn loop_seed(&self, id: u32) -> Option<BTreeMap<usize, Pose3>> {
        let part = &self.components[*self.drivers.get(&id)?];
        part.core.iter().any(|c| c.id == id).then(|| {
            part.slots
                .iter()
                .map(|&i| (i, pose(self.bodies[i])))
                .collect()
        })
    }

    /// The motion guard sees a converged, expanded candidate before any
    /// state is committed. Only the edited component needs a rollback copy.
    pub(crate) fn drive_checked(
        &mut self,
        constraint_id: u32,
        channel: Option<Coordinate>,
        target: f64,
        phases: Option<&BTreeMap<u32, f64>>,
        prediction: Option<&BTreeMap<usize, Pose3>>,
        accept: impl FnOnce(&IncrementalReport) -> bool,
    ) -> Result<IncrementalReport, SolveError> {
        if self.current.outcome != SolveOutcome::Converged {
            return Err(invalid("Solve the initial assembly before driving it."));
        }
        if !target.is_finite() {
            return Err(invalid("Drive must be finite."));
        }
        let &index = self
            .drivers
            .get(&constraint_id)
            .ok_or_else(|| invalid("Expected a joint with a free body."))?;
        let mut part = self.components[index].clone();
        let joint = part
            .core
            .iter_mut()
            .chain(part.edges.iter_mut().map(|e| &mut e.joint))
            .find(|c| c.id == constraint_id)
            .ok_or_else(|| invalid("No editable joint for the requested drive."))?;
        let mut stats = IncrementalStats {
            rigid_groups: self.bodies.len(),
            components: self.components.len(),
            tree_components: self.current.stats.tree_components,
            ..Default::default()
        };
        let previous_target = if let Some(coordinate) = channel {
            if matches!(joint.kind, Kind::Helical { .. }) {
                // Work only on the trial component. An unsuccessful change
                // must leave the preceding drive and its units intact.
                part.drives
                    .retain(|d| d.id != constraint_id || d.coordinate == coordinate);
            }
            // At an exact half-turn all defined twists must also be
            // half-turns. Never approximate an undefined coordinate by
            // solving just inside the residual tolerance.
            if matches!(coordinate, Coordinate::Rx | Coordinate::Ry | Coordinate::Rz) {
                let half = |t: f64| libm::cos(t / 2.).abs() <= 1e-12;
                if part.drives.iter().any(|d| {
                    d.id == constraint_id
                        && d.coordinate != coordinate
                        && half(d.target) != half(target)
                }) {
                    return Err(invalid("Incompatible twist coordinates at a half-turn."));
                }
            }
            if let Some(d) = part
                .drives
                .iter_mut()
                .find(|d| d.id == constraint_id && d.coordinate == coordinate)
            {
                Some(core::mem::replace(&mut d.target, target))
            } else {
                let drive = Drive::new(joint, coordinate, target)?;
                // Reject an undefined initial twist before changing the session.
                self.coordinate_value(constraint_id, coordinate)?;
                part.drives.push(drive);
                None
            }
        } else {
            target_mut(joint)
                .ok_or_else(|| invalid("Expected a single-axis joint or a named coordinate."))?
                .replace(target)
        };
        if previous_target == Some(target) && prediction.is_none() {
            stats.reused_components = stats.components;
            let mut report = self.snapshot();
            report.stats = stats;
            if accept(&report) {
                self.current.stats = report.stats.clone();
            }
            return Ok(report);
        }
        let added = previous_target.is_none();
        if added && part.core.iter().any(|c| c.id == constraint_id) {
            part.passive = None;
            part.regular_dof = None;
        }
        stats.affected_components.push(index);
        let mut bodies = self.bodies.clone();
        if let Some(seed) = prediction {
            // Only seed free slots of the edited core. The ordinary solve
            // verifies the full model including any extra constraints.
            for &i in &part.slots {
                if let Some(&pose) = seed.get(&i) {
                    if !part
                        .core
                        .iter()
                        .any(|c| matches!(c.kind, Kind::Fixed { a, .. } if a==bodies[i].id))
                    {
                        bodies[i].geometry = Geometry::Rigid3 { pose };
                    }
                }
            }
        }
        let mut dirty = vec![false; bodies.len()];
        part.update(
            &mut Frame {
                params: self.params,
                phases,
                previous: &self.bodies,
                bodies: &mut bodies,
                dirty: &mut dirty,
                stats: &mut stats,
            },
            Some(Edit {
                id: constraint_id,
                target,
                added,
                channel,
                seeded: prediction.is_some(),
            }),
        )?;
        let previous = core::mem::replace(&mut self.components[index], part);
        let trial = self.report(&bodies, &dirty, stats);
        match &trial {
            Ok(report) if report.outcome == SolveOutcome::Converged && accept(report) => {
                self.current = report.clone();
                self.bodies = bodies;
            }
            _ => self.components[index] = previous,
        }
        trial
    }
}
