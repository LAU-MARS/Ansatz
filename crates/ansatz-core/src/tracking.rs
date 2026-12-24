//! Continuous drives on a compiled assembly. A rejected candidate must leave
//! both the component cache and the unwrapped joint coordinates untouched.
//! Limits are sampled at accepted poses, not a swept-volume guarantee.

mod history;
mod limits;
pub use crate::spatial::{BranchKind, BranchState};
use crate::{
    assembly::lift_near,
    incremental::{AssemblyInput, CompiledAssembly, Coordinate, IncrementalReport},
    motion::JointPhase,
    so3::{mat3_mul_mat, mat3_transpose, rotation, v3},
    spatial::{Linkages, Rings},
    Entity, Geometry, Model, SolveError, SolveOutcome,
};
use alloc::{collections::BTreeMap, vec::Vec};
use core::f64::consts::PI;
use limits::{Key, Limits};

pub(crate) const MAX_ROTATION: f64 = PI / 18.; // per accepted step, bodies and revolute joints
const MAX_STEPS: u32 = 1024;
// A full spindle stroke can span dozens of turns. Keep the same angular
// resolution and bounded retries, granting only a longer accepted path.
const MAX_HELICAL_STEPS: u32 = 4096;
const MAX_TRIALS: u32 = 2048;
const MAX_BACKTRACKS: u32 = 12;
const MAX_LIMIT_REFINEMENTS: u32 = 28;
const MAX_GUARD_RETRIES: u32 = 96;

struct Hooks<A, G> {
    accept: A,
    guard: G,
}

#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[cfg_attr(
    feature = "serde",
    derive(serde::Serialize, serde::Deserialize),
    serde(deny_unknown_fields)
)]
pub struct JointLimit {
    pub joint_id: u32,
    /// Required for cylindrical or helical rotation or slide. Omit for scalar joints.
    #[cfg_attr(
        feature = "serde",
        serde(default, skip_serializing_if = "Option::is_none")
    )]
    pub coordinate: Option<Coordinate>,
    pub min: Option<f64>,
    pub max: Option<f64>,
}

impl JointLimit {
    fn clamp(&self, value: f64) -> f64 {
        value
            .max(self.min.unwrap_or(f64::NEG_INFINITY))
            .min(self.max.unwrap_or(f64::INFINITY))
    }
}

#[derive(Debug, Clone, PartialEq)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[cfg_attr(
    feature = "serde",
    derive(serde::Serialize, serde::Deserialize),
    serde(deny_unknown_fields)
)]
pub struct TrackingInput {
    pub model: Model,
    #[cfg_attr(feature = "serde", serde(default))]
    pub welds: Vec<[u32; 2]>,
    /// Active and passive travel in continuous radians or model length units.
    #[cfg_attr(feature = "serde", serde(default))]
    pub limits: Vec<JointLimit>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[cfg_attr(
    feature = "serde",
    derive(serde::Serialize, serde::Deserialize),
    serde(rename_all = "snake_case")
)]
pub enum TrackingStop {
    JointLimit,
    /// A geometric guard shortened the drive before committing it.
    Collision,
    /// The coordinate is invariant under the recognized linkage geometry.
    LockedCoordinate,
    Singular,
    BranchChange,
    StepTooLarge,
    NotConverged,
    Budget,
}

#[derive(Debug, Clone, PartialEq)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[cfg_attr(
    feature = "serde",
    derive(serde::Serialize, serde::Deserialize),
    serde(deny_unknown_fields)
)]
pub struct TrackedReport {
    #[cfg_attr(
        feature = "serde",
        serde(default, skip_serializing_if = "Option::is_none")
    )]
    pub coordinate: Option<Coordinate>,
    /// Last accepted frame. Stats describe that frame, not all retries.
    pub report: IncrementalReport,
    pub requested: f64,
    pub applied: f64,
    /// True only if the original target was reached without truncation.
    pub reached: bool,
    pub stopped: Option<TrackingStop>,
    pub blocking_joint: Option<u32>,
    #[cfg_attr(
        feature = "serde",
        serde(default, skip_serializing_if = "Option::is_none")
    )]
    pub blocking_coordinate: Option<Coordinate>,
    pub steps: u32,
    pub retries: u32,
    /// Accepted steps initialized from earlier poses on this same drive.
    #[cfg_attr(feature = "serde", serde(default, skip_serializing_if = "is_zero"))]
    pub reversal_seeds: u32,
    /// Optional tangent evidence at the last accepted pose after a stop.
    #[cfg_attr(
        feature = "serde",
        serde(default, skip_serializing_if = "Option::is_none")
    )]
    pub drive_probe: Option<crate::incremental::DriveProbe>,
    /// Ordered joint IDs on the independent path proving fixed axial travel.
    #[cfg_attr(
        feature = "serde",
        serde(default, skip_serializing_if = "Vec::is_empty")
    )]
    pub axial_lock_path: Vec<u32>,
    /// Ordered [support pivot, moving pivot, rail, opposite pivot] circuit.
    #[cfg_attr(
        feature = "serde",
        serde(default, skip_serializing_if = "Option::is_none")
    )]
    pub slider_circuit: Option<[u32; 4]>,
    /// (input, preceding DOF, new DOF) after activation of the drive.
    #[cfg_attr(
        feature = "serde",
        serde(default, skip_serializing_if = "Vec::is_empty")
    )]
    pub mobility_changes: Vec<(f64, u32, u32)>,
    /// Largest rigid body rotation between consecutive accepted poses, radians.
    pub max_rotation: f64,
    pub phases: Vec<JointPhase>,
    #[cfg_attr(feature = "serde", serde(default))]
    pub branches: Vec<BranchState>,
}

#[derive(Debug, Clone, PartialEq)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[cfg_attr(
    feature = "serde",
    derive(serde::Serialize, serde::Deserialize),
    serde(deny_unknown_fields)
)]
pub struct TrackingFrame {
    #[cfg_attr(feature = "serde", serde(default))]
    pub branches: Vec<BranchState>,
    pub applied: f64,
    pub report: IncrementalReport,
}

#[derive(Debug, Clone, PartialEq)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[cfg_attr(
    feature = "serde",
    derive(serde::Serialize, serde::Deserialize),
    serde(deny_unknown_fields)
)]
pub struct TrackedPath {
    pub result: TrackedReport,
    pub frames: Vec<TrackingFrame>,
}

#[cfg(feature = "serde")]
fn is_zero(n: &u32) -> bool {
    *n == 0
}

fn invalid(reason: &str) -> SolveError {
    SolveError::InvalidModel {
        reason: reason.into(),
    }
}

type Coordinates = BTreeMap<u32, f64>;

fn phases(report: &IncrementalReport, previous: &Coordinates) -> Coordinates {
    unwrap_angles(report, previous, false)
}

fn named_phases(report: &IncrementalReport, previous: &Coordinates) -> Coordinates {
    unwrap_angles(report, previous, true)
}

fn unwrap_angles(report: &IncrementalReport, previous: &Coordinates, named: bool) -> Coordinates {
    report
        .joints
        .iter()
        .filter_map(|j| {
            let id = j.constraint_id;
            // The helical angle already includes the turn number measured
            // from the axial offset. Re-lifting it would hide full-turn jumps.
            if named && j.joint_kind == "helical" {
                return Some((id, j.value));
            }
            (j.joint_kind == if named { "cylindrical" } else { "revolute" }).then(|| {
                (
                    id,
                    previous
                        .get(&id)
                        .map_or(j.value, |&p| lift_near(j.value, p)),
                )
            })
        })
        .collect()
}

fn coordinate(report: &IncrementalReport, angles: &Coordinates, id: u32) -> Option<f64> {
    angles.get(&id).copied().or_else(|| {
        report
            .joints
            .iter()
            .find(|j| j.constraint_id == id && j.joint_kind == "prismatic")
            .map(|j| j.value)
    })
}

// With a second twist fixed, a half-turn of this coordinate forces
// quaternion w=0. The other twist is then undefined or also a half-turn.
// Test the entire unwrapped interval before sampling any intermediate pose.
fn crosses_twist_singularity(
    report: &IncrementalReport,
    id: u32,
    channel: Option<Coordinate>,
    start: f64,
    goal: f64,
) -> bool {
    let Some(axis @ (Coordinate::Rx | Coordinate::Ry | Coordinate::Rz)) = channel else {
        return false;
    };
    if start == goal
        || !report
            .coordinates
            .iter()
            .any(|c| c.joint_id == id && c.coordinate != axis)
    {
        return false;
    }
    let (lo, hi) = (start.min(goal), start.max(goal));
    let tau = core::f64::consts::TAU;
    let first = PI + tau * libm::ceil((lo - PI - 1e-12) / tau);
    first <= hi + 1e-12
}

fn rotation_step(before: &[Entity], after: &[Entity]) -> f64 {
    fn vector(e: &Entity) -> [f64; 3] {
        let Geometry::Rigid3 { pose } = e.geometry else {
            unreachable!()
        };
        pose.rotation.vector
    }
    before
        .iter()
        .zip(after)
        .filter(|(a, b)| a != b)
        .map(|(a, b)| {
            let r = mat3_mul_mat(&rotation(vector(b)), &mat3_transpose(&rotation(vector(a))));
            let skew = [r[2][1] - r[1][2], r[0][2] - r[2][0], r[1][0] - r[0][1]];
            libm::atan2(v3::norm(skew), r[0][0] + r[1][1] + r[2][2] - 1.)
        })
        .fold(0., f64::max)
}

/// A coaxial surface of revolution translating along a grounded screw.
/// Positions are in world coordinates. Travel is clipped to both named limits.
#[derive(Clone, Copy, Debug)]
pub struct ScrewTravel {
    pub origin: [f64; 3],
    pub direction: [f64; 3],
    pub lead: f64,
    pub start: f64,
    pub end: f64,
}

pub struct MotionSession {
    assembly: CompiledAssembly,
    graph: Linkages,
    // Identify circuits in the converged, immutable seed. Near tolerance a
    // fresh line-intersection test on a moving pose can lose a whole guard.
    reference: Vec<Entity>,
    selected: Option<Vec<Entity>>,
    started: bool,
    history: history::History,
    limits: Limits,
    locks: Vec<crate::incremental::Boundary>,
    angles: Coordinates,
    // Keep cylinder and screw turns across passive motion without accepting the
    // ambiguous unqualified ID as a revolute drive or travel limit.
    named_angles: Coordinates,
    tolerance: f64,
}

impl MotionSession {
    /// Compile once and measure initial principal angles. As with incremental
    /// drives, changing the driven joint retains previously set targets.
    pub fn compile(input: TrackingInput) -> Result<Self, SolveError> {
        Self::compile_with_phases(input, &Coordinates::new(), &Coordinates::new())
    }

    /// Rebuild after removing constraints at the current pose. Surviving
    /// revolute and cylindrical IDs must refer to the same axes and references.
    /// Keep their turn counts when checking limits and interpreting absolute
    /// targets. Previous temporary drives, loop seeds and branch selections
    /// are scoped to the old topology.
    pub fn recompile_after_release(&self, input: TrackingInput) -> Result<Self, SolveError> {
        Self::compile_with_phases(input, &self.angles, &self.named_angles)
    }

    fn compile_with_phases(
        mut input: TrackingInput,
        previous: &Coordinates,
        previous_named: &Coordinates,
    ) -> Result<Self, SolveError> {
        let tolerance = input.model.params.tolerance;
        input.model.params.max_iterations = input.model.params.max_iterations.min(256);
        let limits = limits::collect(&input.model, input.limits)?;
        let assembly = limits::admit(
            &AssemblyInput {
                model: input.model.clone(),
                welds: input.welds,
            },
            &limits,
            previous,
            previous_named,
        )?;
        let locks = limits
            .iter()
            .filter_map(|(&(id, axis), l)| match (l.bound.min, l.bound.max) {
                (Some(a), Some(b)) if a == b => Some((id, axis, a)),
                _ => None,
            })
            .collect();
        let report = assembly.snapshot();
        let angles = phases(&report, previous);
        let graph = Linkages::new(&input.model, &assembly);
        Ok(Self {
            assembly,
            graph,
            named_angles: named_phases(&report, previous_named),
            reference: report.entities,
            selected: None,
            started: false,
            history: history::History::default(),
            limits,
            locks,
            angles,
            tolerance,
        })
    }

    pub fn snapshot(&self) -> IncrementalReport {
        let mut r = self.assembly.snapshot();
        r.dof_with_locks = self.assembly.dof_with_locks(&self.locks);
        r
    }

    /// Weld group per entity, in snapshot order. Group IDs are session-local.
    pub fn weld_groups(&self) -> impl Iterator<Item = usize> + '_ {
        self.reference.iter().map(|e| self.assembly.group_of(e.id))
    }

    /// Assemble a chosen combination at the measured initial input. Signs
    /// follow lexicographic circuit joint IDs. This discrete initialization
    /// is never a motion step. Invalid combinations leave the session intact.
    pub fn select_branches(&mut self, id: u32, sides: &[i8]) -> Result<TrackedReport, SolveError> {
        if self.started {
            return Err(invalid(
                "Select assembly branches in a fresh session before driving.",
            ));
        }
        let current = self.snapshot();
        let start = *self
            .angles
            .get(&id)
            .ok_or_else(|| invalid("Branch selection requires a revolute drive."))?;
        let tol = self.tolerance;
        let rings = self
            .graph
            .rings(id, &self.reference, tol)
            .ok_or_else(|| invalid("Circuit search budget exhausted."))?;
        let initial = rings.states(&current.entities, tol);
        if sides.is_empty()
            || sides.len() != initial.len()
            || sides.iter().any(|&v| !matches!(v, -1 | 1))
        {
            return Err(invalid(
                "Expected one sign (-1 or 1) per detected spatial circuit.",
            ));
        }
        if initial.iter().any(|state| state.side == 0) {
            return Err(invalid("A singular initial pose has no distinct branch."));
        }
        let seed = rings
            .predict(
                &self.graph,
                &current.entities,
                &self.reference,
                0.,
                Some(sides),
                tol,
            )
            .ok_or_else(|| {
                invalid(
                    "Branch initialization requires a fixed base and independent spatial outputs.",
                )
            })?;
        let mut accepted = None;
        let report = self
            .assembly
            .drive_checked(id, None, start, None, Some(&seed), |report| {
                let next = phases(report, &Coordinates::new());
                let branches = rings.states(&report.entities, tol);
                if branches.iter().map(|b| b.side).ne(sides.iter().copied())
                    || !matches!(limits::violations(&self.limits,report,&next,
                        &named_phases(report, &Coordinates::new()),tol),Ok(h) if h.is_empty())
                {
                    return false;
                }
                accepted = Some((next, branches));
                true
            })?;
        let (next, branches) = accepted.ok_or_else(|| {
            invalid("Selected assembly could not be verified against constraints and limits.")
        })?;
        self.angles = next;
        self.started = true;
        self.named_angles = named_phases(&report, &Coordinates::new());
        self.selected = Some(report.entities.clone());
        let mut report = report;
        report.dof_with_locks = self.assembly.dof_with_locks(&self.locks);
        Ok(TrackedReport {
            coordinate: None,
            report,
            requested: start,
            applied: start,
            reached: true,
            stopped: None,
            blocking_joint: None,
            blocking_coordinate: None,
            steps: 0,
            retries: 0,
            reversal_seeds: 0,
            drive_probe: None,
            axial_lock_path: Vec::new(),
            slider_circuit: None,
            mobility_changes: Vec::new(),
            max_rotation: 0.,
            branches,
            phases: self
                .angles
                .iter()
                .map(|(&constraint_id, &value)| JointPhase {
                    constraint_id,
                    value,
                })
                .collect(),
        })
    }

    pub fn drive(&mut self, id: u32, target: f64) -> Result<TrackedReport, SolveError> {
        self.drive_observed(id, None, target, |_, _, _| {})
    }

    pub fn coordinate_value(&self, id: u32, channel: Coordinate) -> Result<f64, SolveError> {
        if channel == Coordinate::Rotation {
            if let Some(&value) = self.named_angles.get(&id) {
                return Ok(value);
            }
        }
        self.assembly.coordinate_value(id, channel)
    }

    /// Preview a grounded screw drive without advancing the cache or turn history.
    /// The guarded part may be any member of the follower's welded group.
    pub fn screw_travel(
        &self,
        id: u32,
        moving: u32,
        channel: Coordinate,
        target: f64,
    ) -> Result<ScrewTravel, SolveError> {
        if !target.is_finite() || !self.reference.iter().any(|e| e.id == moving) {
            return Err(invalid("Expected a finite target and a known moving body."));
        }
        let hinge = self
            .graph
            .grounded_screw(id, self.assembly.group_of(moving))
            .ok_or_else(|| invalid("Expected a grounded helical joint and its moving follower."))?;
        let lead = self.graph.screws[&id].lead;
        let (goal, _) = limits::target(&self.limits, (id, Some(channel)), target, Some(lead));
        let end = match channel {
            Coordinate::Slide => goal,
            Coordinate::Rotation => crate::assembly::screw_slide(goal, lead),
            _ => return Err(invalid("A screw is driven by slide or rotation.")),
        };
        let start = self.coordinate_value(id, Coordinate::Slide)?;
        let (origin, direction) = hinge.world(&self.reference);
        Ok(ScrewTravel {
            origin,
            direction,
            lead,
            start,
            end,
        })
    }

    pub fn drive_coordinate(
        &mut self,
        id: u32,
        channel: Coordinate,
        target: f64,
    ) -> Result<TrackedReport, SolveError> {
        self.drive_observed(id, Some(channel), target, |_, _, _| {})
    }

    /// Opt-in trace includes every accepted pose; rejected trials never escape.
    pub fn drive_traced(&mut self, id: u32, target: f64) -> Result<TrackedPath, SolveError> {
        self.trace(id, None, target)
    }

    pub fn drive_coordinate_traced(
        &mut self,
        id: u32,
        channel: Coordinate,
        target: f64,
    ) -> Result<TrackedPath, SolveError> {
        self.trace(id, Some(channel), target)
    }

    fn trace(
        &mut self,
        id: u32,
        channel: Option<Coordinate>,
        target: f64,
    ) -> Result<TrackedPath, SolveError> {
        let mut frames = Vec::new();
        let result = self.drive_observed(id, channel, target, |applied, report, branches| {
            frames.push(TrackingFrame {
                branches: branches.to_vec(),
                applied,
                report: report.clone(),
            })
        })?;
        Ok(TrackedPath { result, frames })
    }

    /// Stream accepted substeps without retaining a full report for every frame.
    /// A stopped drive may have emitted a legal prefix. Check `reached` before
    /// committing an action that requires the entire path.
    pub fn drive_observed(
        &mut self,
        id: u32,
        channel: Option<Coordinate>,
        target: f64,
        accept: impl FnMut(f64, &IncrementalReport, &[BranchState]),
    ) -> Result<TrackedReport, SolveError> {
        self.drive_with_hooks(id, channel, target, accept, |_, _, _| true)
    }

    /// Check each solved interval before committing any component, phase or
    /// reversal seed. The guard receives both poses and the largest angular
    /// change of any body, in radians, including bodies without geometry.
    /// A false result asks for a smaller interval. Repeated
    /// rejection stops at the last accepted pose with `Collision`.
    pub fn drive_guarded(
        &mut self,
        id: u32,
        channel: Option<Coordinate>,
        target: f64,
        guard: impl FnMut(&IncrementalReport, &IncrementalReport, f64) -> bool,
    ) -> Result<TrackedReport, SolveError> {
        self.drive_with_hooks(id, channel, target, |_, _, _| {}, guard)
    }

    fn drive_with_hooks(
        &mut self,
        id: u32,
        channel: Option<Coordinate>,
        target: f64,
        accept: impl FnMut(f64, &IncrementalReport, &[BranchState]),
        guard: impl FnMut(&IncrementalReport, &IncrementalReport, f64) -> bool,
    ) -> Result<TrackedReport, SolveError> {
        if !target.is_finite() {
            return Err(invalid("Expected a finite target."));
        }
        let report = self.snapshot();
        let start = if let Some(axis) = channel {
            self.coordinate_value(id, axis)?
        } else {
            coordinate(&report, &self.angles, id)
                .ok_or_else(|| invalid("Unknown tracking drive."))?
        };
        let lead = self.graph.screws.get(&id).map(|s| s.lead);
        let (goal, limiting_axis) = limits::target(&self.limits, (id, channel), target, lead);
        let distance = goal - start;
        let step = if let (Some(lead), Some(Coordinate::Slide)) = (lead, channel) {
            // Slide must be sampled by angle too. A whole turn is invisible
            // in a rigid body's endpoint orientation.
            (lead.abs() / 72.).min(1.)
        } else if channel.is_some_and(Coordinate::angular) || self.angles.contains_key(&id) {
            PI / 36.
        } else {
            1.
        };
        let count = libm::ceil(distance.abs() / step).max(1.);
        let mut result = TrackedReport {
            coordinate: channel,
            report,
            requested: target,
            applied: start,
            reached: false,
            stopped: None,
            blocking_joint: None,
            blocking_coordinate: None,
            steps: 0,
            retries: 0,
            reversal_seeds: 0,
            drive_probe: None,
            axial_lock_path: Vec::new(),
            slider_circuit: None,
            mobility_changes: Vec::new(),
            max_rotation: 0.,
            phases: Vec::new(),
            branches: Vec::new(),
        };
        let rings = self
            .graph
            .coordinate_rings(id, channel, &self.reference, self.tolerance);
        let stop = if let Some(rings) = rings {
            result.branches = rings.states(&result.report.entities, self.tolerance);
            if !distance.is_finite() || count > self.step_budget(id) as f64 {
                Some(TrackingStop::Budget)
            } else if let Some(path) = (distance.abs() > self.tolerance * 32.
                && (matches!(channel, Some(Coordinate::Slide | Coordinate::Rotation))
                    || (channel.is_none() && !self.angles.contains_key(&id))))
            .then(|| self.assembly.axial_lock(id, channel, &self.locks))
            .flatten()
            {
                result.axial_lock_path = path;
                Some(TrackingStop::LockedCoordinate)
            } else if let Some(ids) = self.graph.sliders.obstruction(
                id,
                &result.report.entities,
                distance,
                self.tolerance,
            ) {
                result.slider_circuit = Some(ids);
                Some(TrackingStop::Singular)
            } else if crosses_twist_singularity(&result.report, id, channel, start, goal) {
                Some(TrackingStop::Singular)
            } else if let Err(reason) =
                rings.sweep(&result.report.entities, distance, self.tolerance)
            {
                Some(reason)
            } else {
                self.follow(&mut result, id, goal, step, &rings, Hooks { accept, guard })?
            }
        } else {
            Some(TrackingStop::Budget)
        };
        result.stopped = stop.or_else(|| {
            if goal != target {
                result.blocking_joint = Some(id);
                result.blocking_coordinate = limiting_axis;
                Some(TrackingStop::JointLimit)
            } else {
                None
            }
        });
        result.reached = result.stopped.is_none();
        if matches!(
            result.stopped,
            Some(
                TrackingStop::NotConverged
                    | TrackingStop::Singular
                    | TrackingStop::LockedCoordinate
                    | TrackingStop::BranchChange
                    | TrackingStop::StepTooLarge
            )
        ) || (result.stopped == Some(TrackingStop::Budget) && result.retries > 0)
        {
            result.drive_probe = self.assembly.probe(id, channel, &self.locks);
        }
        result.phases = self
            .angles
            .iter()
            .map(|(&constraint_id, &value)| JointPhase {
                constraint_id,
                value,
            })
            .collect();
        Ok(result)
    }

    fn step_budget(&self, id: u32) -> u32 {
        if self.graph.screws.contains_key(&id) {
            MAX_HELICAL_STEPS
        } else {
            MAX_STEPS
        }
    }

    fn follow(
        &mut self,
        out: &mut TrackedReport,
        id: u32,
        goal: f64,
        step: f64,
        rings: &Rings,
        mut hooks: Hooks<
            impl FnMut(f64, &IncrementalReport, &[BranchState]),
            impl FnMut(&IncrementalReport, &IncrementalReport, f64) -> bool,
        >,
    ) -> Result<Option<TrackingStop>, SolveError> {
        let key = (id, out.coordinate);
        let max_steps = self.step_budget(id);
        let max_trials = MAX_TRIALS + (max_steps - MAX_STEPS);
        let tol = self.tolerance.min(1e-7);
        // Count unsuccessful numerical reductions across the request, even
        // when each nominal substep made a little progress. Keep the distinct
        // bisection budget for verified travel limits.
        let mut numerical_retries = 0;
        // A small translation on a carriage may rotate a passive screw many
        // turns. Preserve the reduced stride instead of retrying the entire
        // remaining travel after each accepted substep.
        let mut stride = f64::INFINITY;
        let next_trial = |from: f64, to: f64, cap: f64| {
            if (to - from).abs() > cap {
                from + cap.copysign(to - from)
            } else {
                to
            }
        };
        for nominal in self.history.targets(key, out.applied, goal, step, tol) {
            let retries_before = out.retries;
            let mut guard_retries = 0;
            let mut guard_step = f64::INFINITY;
            let mut trial = next_trial(out.applied, nominal, stride);
            let mut boundary: Option<(f64, Key)> = None;
            let mut confirming: Option<Key> = None;
            let mut halvings = 0;
            loop {
                if out.steps + out.retries >= max_trials
                    || out.steps >= max_steps
                    || numerical_retries >= 4 * MAX_BACKTRACKS
                    || out.retries - retries_before - guard_retries >= 4 * MAX_BACKTRACKS
                    || guard_retries >= MAX_GUARD_RETRIES
                {
                    return Ok(Some(TrackingStop::Budget));
                }
                let previous = self.assembly.loop_seed(id);
                let seed = self.history.prediction(key, out.applied, trial, tol);
                let prediction = rings.predict(
                    &self.graph,
                    &out.report.entities,
                    self.selected.as_deref().unwrap_or(&self.reference),
                    trial - out.applied,
                    None,
                    self.tolerance,
                );
                let mut verdict = Err((TrackingStop::NotConverged, None));
                let report = self.assembly.drive_checked(
                    id,
                    out.coordinate,
                    trial,
                    Some(&self.angles),
                    seed.or(prediction.as_ref()),
                    |report| {
                        verdict = Self::check(
                            &out.report,
                            report,
                            rings,
                            &self.angles,
                            &self.named_angles,
                            &self.limits,
                            self.tolerance,
                        );
                        if let Ok((_, rotation)) = &verdict {
                            if !(hooks.guard)(&out.report, report, *rotation) {
                                verdict = Err((TrackingStop::Collision, None));
                            }
                        }
                        verdict.is_ok()
                    },
                )?;
                match verdict {
                    Ok((next, rotation)) => {
                        confirming = None;
                        if seed.is_some() {
                            out.reversal_seeds += 1;
                        }
                        if self.history.same_drive(key)
                            && report.dof_remaining != out.report.dof_remaining
                        {
                            out.mobility_changes.push((
                                trial,
                                out.report.dof_remaining,
                                report.dof_remaining,
                            ));
                        }
                        self.history
                            .accepted(key, out.applied, trial, previous, tol);
                        self.named_angles = named_phases(&report, &self.named_angles);
                        self.angles = next;
                        out.max_rotation = out.max_rotation.max(rotation);
                        out.steps += 1;
                        out.report = report;
                        out.report.dof_with_locks = self.assembly.dof_with_locks(&self.locks);
                        out.applied = trial;
                        self.started = true;
                        out.branches = rings.states(&out.report.entities, self.tolerance);
                        (hooks.accept)(trial, &out.report, &out.branches);
                        if trial == nominal {
                            break;
                        }
                        if let Some((upper, joint)) = boundary {
                            // Refine the last legal pose from inside the interval.
                            trial += (upper - trial) * 0.5;
                            halvings += 1;
                            if trial == out.applied || halvings >= MAX_LIMIT_REFINEMENTS {
                                out.blocking_joint = Some(joint.0);
                                out.blocking_coordinate = joint.1;
                                return Ok(Some(TrackingStop::JointLimit));
                            }
                        } else {
                            // A coarser sweep can be ambiguous even when both
                            // half-intervals are safe. Allow the stride to grow.
                            guard_step *= 2.;
                            trial = next_trial(out.applied, nominal, stride.min(guard_step));
                            if trial == out.applied {
                                return Ok(Some(TrackingStop::StepTooLarge));
                            }
                            halvings = 0;
                        }
                    }
                    Err((TrackingStop::Collision, _)) => {
                        guard_retries += 1;
                        out.retries += 1;
                        guard_step = (trial - out.applied).abs() * 0.5;
                        let half = out.applied + (trial - out.applied) * 0.5;
                        if half == trial || half == out.applied || guard_step <= tol.min(1e-9) {
                            return Ok(Some(TrackingStop::Collision));
                        }
                        // Retry from the same committed pose. A more distant
                        // passive limit will be checked again if we pass here.
                        boundary = None;
                        confirming = None;
                        halvings = 0;
                        trial = half;
                    }
                    Err((reason, blocker)) => {
                        out.retries += 1;
                        if blocker.is_none() && boundary.is_none() {
                            numerical_retries += 1;
                        }
                        if let Some(mut joint) = blocker {
                            // A half-step can add a marginal violation on a
                            // different joint. Prefer the original blocker
                            // only if this trial independently confirms it.
                            if let Some(first) = confirming.take() {
                                let guard = &self.limits[&first];
                                if guard
                                    .value(
                                        &report,
                                        &phases(&report, &self.angles),
                                        &named_phases(&report, &self.named_angles),
                                    )
                                    .is_some_and(|v| {
                                        (v - guard.bound.clamp(v)).abs() > self.tolerance
                                    })
                                {
                                    joint = first;
                                }
                            }
                            let travel = &self.limits[&joint];
                            let limit = &travel.bound;
                            if let Some(current) =
                                travel.value(&out.report, &self.angles, &self.named_angles)
                            {
                                let next = travel
                                    .value(
                                        &report,
                                        &phases(&report, &self.angles),
                                        &named_phases(&report, &self.named_angles),
                                    )
                                    .unwrap_or(current);
                                if (next < current
                                    && limit.min.is_some_and(|v| current - v <= self.tolerance))
                                    || (next > current
                                        && limit.max.is_some_and(|v| v - current <= self.tolerance))
                                {
                                    // A distant proposal can choose a different solution.
                                    // Confirm an outward stop at a smaller displacement.
                                    let marginal =
                                        (next - limit.clamp(next)).abs() <= self.tolerance * 32.;
                                    if (halvings == 0 || (marginal && halvings < 6))
                                        && boundary.is_none()
                                        && (trial - out.applied).abs() > self.tolerance * 4.
                                    {
                                        confirming = Some(joint);
                                        trial = out.applied + (trial - out.applied) * 0.5;
                                        halvings += 1;
                                        continue;
                                    }
                                    out.blocking_joint = Some(joint.0);
                                    out.blocking_coordinate = joint.1;
                                    return Ok(Some(reason));
                                }
                            }
                            boundary = Some((trial, joint));
                        }
                        let limit = if boundary.is_some() {
                            MAX_LIMIT_REFINEMENTS
                        } else {
                            MAX_BACKTRACKS
                        };
                        let half = out.applied + (trial - out.applied) * 0.5;
                        halvings += 1;
                        if half == trial
                            || (half - out.applied).abs() <= self.tolerance
                            || halvings >= limit
                        {
                            out.blocking_joint = blocker.map(|k| k.0);
                            out.blocking_coordinate = blocker.and_then(|k| k.1);
                            return Ok(Some(reason));
                        }
                        if reason == TrackingStop::StepTooLarge
                            && boundary.is_none()
                            && report.joints.iter().any(|j| {
                                j.joint_kind == "helical"
                                    && self
                                        .named_angles
                                        .get(&j.constraint_id)
                                        .is_some_and(|v| (j.value - v).abs() > MAX_ROTATION)
                            })
                        {
                            stride = stride.min((half - out.applied).abs());
                        }
                        trial = half;
                    }
                }
            }
        }
        Ok(None)
    }

    fn check(
        from: &IncrementalReport,
        to: &IncrementalReport,
        rings: &Rings,
        angles: &Coordinates,
        named: &Coordinates,
        limits: &Limits,
        tolerance: f64,
    ) -> Result<(Coordinates, f64), (TrackingStop, Option<Key>)> {
        if to.outcome != SolveOutcome::Converged {
            return Err((TrackingStop::NotConverged, None));
        }
        rings
            .check(&from.entities, &to.entities, tolerance)
            .map_err(|reason| (reason, None))?;
        let next = phases(to, angles);
        let rotation = rotation_step(&from.entities, &to.entities);
        if rotation > MAX_ROTATION
            || next
                .iter()
                .any(|(id, v)| (v - angles[id]).abs() > MAX_ROTATION)
        {
            return Err((TrackingStop::StepTooLarge, None));
        }
        let lifted = named_phases(to, named);
        if lifted.iter().any(|(id, v)| {
            named
                .get(id)
                .is_some_and(|prev| (v - prev).abs() > MAX_ROTATION)
        }) {
            return Err((TrackingStop::StepTooLarge, None));
        }
        for (&key, travel) in limits {
            let Some(value) = travel.value(to, &next, &lifted) else {
                return Err((TrackingStop::NotConverged, None));
            };
            if (value - travel.bound.clamp(value)).abs() > tolerance {
                return Err((TrackingStop::JointLimit, Some(key)));
            }
        }
        Ok((next, rotation))
    }
}
