//! Continuous drives on a compiled assembly. A rejected candidate must leave
//! both the component cache and the unwrapped joint coordinates untouched.
//! Limits are sampled at accepted poses, not a swept-volume guarantee.

use crate::{
    assembly::lift_near,
    incremental::{AssemblyInput, CompiledAssembly, IncrementalReport},
    motion::{FourBar, Hinge, JointPhase},
    so3::{mat3_mul_mat, mat3_transpose, rotation, v3},
    ConstraintKind, Entity, Geometry, Model, SolveError, SolveOutcome,
};
use alloc::{collections::BTreeMap, vec::Vec};
use core::f64::consts::PI;

const MAX_ROTATION: f64 = PI / 18.; // per accepted step, bodies and revolute joints
const MAX_STEPS: u32 = 1024;
const MAX_TRIALS: u32 = 2048;
const MAX_BACKTRACKS: u32 = 12;
const MAX_LIMIT_REFINEMENTS: u32 = 28;

#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[cfg_attr(
    feature = "serde",
    derive(serde::Serialize, serde::Deserialize),
    serde(deny_unknown_fields)
)]
pub struct JointLimit {
    pub joint_id: u32,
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
    /// Last accepted frame. Stats describe that frame, not all retries.
    pub report: IncrementalReport,
    pub requested: f64,
    pub applied: f64,
    /// True only if the original target was reached without truncation.
    pub reached: bool,
    pub stopped: Option<TrackingStop>,
    pub blocking_joint: Option<u32>,
    pub steps: u32,
    pub retries: u32,
    /// Largest rigid body rotation between consecutive accepted poses, radians.
    pub max_rotation: f64,
    pub phases: Vec<JointPhase>,
}

#[derive(Debug, Clone, PartialEq)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[cfg_attr(
    feature = "serde",
    derive(serde::Serialize, serde::Deserialize),
    serde(deny_unknown_fields)
)]
pub struct TrackingFrame {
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

fn invalid(reason: &str) -> SolveError {
    SolveError::InvalidModel {
        reason: reason.into(),
    }
}

// The first link can be moving in world space. In its instantaneous frame
// the drive always turns the second link by +delta about the a-side axis.
// Keep raw hinge frames but traverse the quotient graph of welded groups.
#[derive(Default)]
struct Linkages {
    drives: BTreeMap<u32, (usize, usize, Hinge)>,
    neighbors: BTreeMap<usize, BTreeMap<usize, Vec<Hinge>>>,
}

impl Linkages {
    fn new(model: &Model, assembly: &CompiledAssembly) -> Self {
        let index: BTreeMap<_, _> = model
            .entities
            .iter()
            .enumerate()
            .map(|(i, e)| (e.id, i))
            .collect();
        let mut graph = Self::default();
        for c in &model.constraints {
            if let ConstraintKind::Revolute {
                a,
                b,
                a_axis,
                b_axis,
                ..
            } = c.kind
            {
                let (u, v) = (assembly.group_of(a), assembly.group_of(b));
                if u == v {
                    continue;
                }
                let first = Hinge {
                    body: index[&a],
                    axis: a_axis,
                };
                let second = Hinge {
                    body: index[&b],
                    axis: b_axis,
                };
                graph.drives.insert(c.id, (u, v, first));
                for (from, to, hinge) in [(u, v, first), (v, u, second)] {
                    graph
                        .neighbors
                        .entry(from)
                        .or_default()
                        .entry(to)
                        .or_default()
                        .push(hinge);
                }
            }
        }
        graph
    }

    /// Enumerate only four-edge cycles containing this input. Fail closed
    /// on a pathological multigraph instead of silently omitting guards.
    fn rings(&self, id: u32, entities: &[Entity], tolerance: f64) -> Option<Vec<FourBar>> {
        let mut rings = Vec::new();
        let Some(&(a, b, driver)) = self.drives.get(&id) else {
            return Some(rings);
        };
        let mut remaining = 16384_usize;
        for (&c, e) in &self.neighbors[&b] {
            if c == a {
                continue;
            }
            for (&d, base) in &self.neighbors[&a] {
                remaining = remaining.checked_sub(1)?;
                if d == b || d == c {
                    continue;
                }
                let Some(f) = self.neighbors[&c].get(&d) else {
                    continue;
                };
                for &input in e {
                    for &follower in f {
                        for &pivot in base {
                            remaining = remaining.checked_sub(1)?;
                            if let Some(loop_) =
                                FourBar::planar([driver, input, follower, pivot], entities, 1.)
                            {
                                if loop_.has_four_links(entities, tolerance) {
                                    rings.push(loop_);
                                }
                            }
                        }
                    }
                }
            }
        }
        Some(rings)
    }
}

type Coordinates = BTreeMap<u32, f64>;

fn phases(report: &IncrementalReport, previous: &Coordinates) -> Coordinates {
    report
        .joints
        .iter()
        .filter(|j| j.joint_kind == "revolute")
        .map(|j| {
            let id = j.constraint_id;
            (
                id,
                previous
                    .get(&id)
                    .map_or(j.value, |&p| lift_near(j.value, p)),
            )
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

pub struct MotionSession {
    assembly: CompiledAssembly,
    graph: Linkages,
    limits: BTreeMap<u32, JointLimit>,
    angles: Coordinates,
    tolerance: f64,
}

impl MotionSession {
    /// Compile once and measure initial principal angles. As with incremental
    /// drives, changing the driven joint retains previously set targets.
    pub fn compile(mut input: TrackingInput) -> Result<Self, SolveError> {
        let tolerance = input.model.params.tolerance;
        input.model.params.max_iterations = input.model.params.max_iterations.min(256);
        let assembly = CompiledAssembly::compile(AssemblyInput {
            model: input.model.clone(),
            welds: input.welds,
        })?;
        let report = assembly.snapshot();
        if report.outcome != SolveOutcome::Converged {
            return Err(invalid("Tracking requires a converged initial assembly."));
        }
        let angles = phases(&report, &Coordinates::new());
        let graph = Linkages::new(&input.model, &assembly);
        let mut limits = BTreeMap::new();
        for limit in input.limits {
            let start = coordinate(&report, &angles, limit.joint_id)
                .ok_or_else(|| invalid("Travel limits require a revolute or prismatic joint."))?;
            if limit.min.is_some_and(|v| !v.is_finite())
                || limit.max.is_some_and(|v| !v.is_finite())
                || matches!((limit.min,limit.max),(Some(a),Some(b)) if a>b)
                || limits.insert(limit.joint_id, limit).is_some()
            {
                return Err(invalid(
                    "Expected unique joint limits, finite bounds and min <= max.",
                ));
            }
            if (start - limit.clamp(start)).abs() > tolerance {
                return Err(invalid("Initial pose outside joint travel."));
            }
        }
        Ok(Self {
            assembly,
            graph,
            limits,
            angles,
            tolerance,
        })
    }

    pub fn snapshot(&self) -> IncrementalReport {
        self.assembly.snapshot()
    }

    pub fn drive(&mut self, id: u32, target: f64) -> Result<TrackedReport, SolveError> {
        self.advance(id, target, |_, _| {})
    }

    /// Opt-in trace includes every accepted pose; rejected trials never escape.
    pub fn drive_traced(&mut self, id: u32, target: f64) -> Result<TrackedPath, SolveError> {
        let mut frames = Vec::new();
        let result = self.advance(id, target, |applied, report| {
            frames.push(TrackingFrame {
                applied,
                report: report.clone(),
            })
        })?;
        Ok(TrackedPath { result, frames })
    }
    fn advance(
        &mut self,
        id: u32,
        target: f64,
        mut accept: impl FnMut(f64, &IncrementalReport),
    ) -> Result<TrackedReport, SolveError> {
        if !target.is_finite() {
            return Err(invalid("Expected a finite target."));
        }
        let report = self.snapshot();
        let start = coordinate(&report, &self.angles, id)
            .ok_or_else(|| invalid("Unknown tracking drive."))?;
        let goal = self.limits.get(&id).map_or(target, |l| l.clamp(target));
        let distance = goal - start;
        let step = if self.angles.contains_key(&id) {
            PI / 36.
        } else {
            1.
        };
        let count = libm::ceil(distance.abs() / step).max(1.);
        let mut result = TrackedReport {
            report,
            requested: target,
            applied: start,
            reached: false,
            stopped: None,
            blocking_joint: None,
            steps: 0,
            retries: 0,
            max_rotation: 0.,
            phases: Vec::new(),
        };
        let rings = self
            .graph
            .rings(id, &result.report.entities, self.tolerance);
        let stop = if !distance.is_finite() || count > MAX_STEPS as f64 || rings.is_none() {
            Some(TrackingStop::Budget)
        } else {
            let rings = rings.unwrap_or_default();
            let initial = &result.report.entities;
            if distance.abs() > self.tolerance
                && rings.iter().any(|ring| {
                    ring.side(initial, self.tolerance) == 0
                        || ring.crosses_toggle(initial, distance, self.tolerance)
                })
            {
                // Refuse an analytically known toggle crossing before moving.
                Some(TrackingStop::Singular)
            } else {
                self.follow(&mut result, id, goal, count as u32, &rings, &mut accept)?
            }
        };
        result.stopped = stop.or_else(|| {
            if goal != target {
                result.blocking_joint = Some(id);
                Some(TrackingStop::JointLimit)
            } else {
                None
            }
        });
        result.reached = result.stopped.is_none();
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

    fn follow(
        &mut self,
        out: &mut TrackedReport,
        id: u32,
        goal: f64,
        count: u32,
        rings: &[FourBar],
        accept: &mut impl FnMut(f64, &IncrementalReport),
    ) -> Result<Option<TrackingStop>, SolveError> {
        let start = out.applied;
        for n in 1..=count {
            let nominal = if n == count {
                goal
            } else {
                start + (goal - start) * (n as f64 / count as f64)
            };
            let mut trial = nominal;
            let mut boundary = None;
            let mut halvings = 0;
            loop {
                if out.steps + out.retries >= MAX_TRIALS || out.steps >= MAX_STEPS {
                    return Ok(Some(TrackingStop::Budget));
                }
                let mut verdict = Err((TrackingStop::NotConverged, None));
                let report =
                    self.assembly
                        .drive_checked(id, trial, Some(&self.angles), |report| {
                            verdict = Self::check(
                                &out.report,
                                report,
                                rings,
                                &self.angles,
                                &self.limits,
                                self.tolerance,
                            );
                            verdict.is_ok()
                        })?;
                match verdict {
                    Ok((next, rotation)) => {
                        self.angles = next;
                        out.max_rotation = out.max_rotation.max(rotation);
                        out.steps += 1;
                        out.report = report;
                        out.applied = trial;
                        accept(trial, &out.report);
                        if trial == nominal {
                            break;
                        }
                        if let Some((upper, joint)) = boundary {
                            // Refine the last legal pose from inside the interval.
                            trial += (upper - trial) * 0.5;
                            halvings += 1;
                            if trial == out.applied || halvings >= MAX_LIMIT_REFINEMENTS {
                                out.blocking_joint = Some(joint);
                                return Ok(Some(TrackingStop::JointLimit));
                            }
                        } else {
                            trial = nominal;
                            halvings = 0;
                        }
                    }
                    Err((reason, blocker)) => {
                        out.retries += 1;
                        if let Some(joint) = blocker {
                            if let Some(current) = coordinate(&out.report, &self.angles, joint) {
                                let limit = &self.limits[&joint];
                                let next =
                                    coordinate(&report, &phases(&report, &self.angles), joint)
                                        .unwrap_or(current);
                                if (next < current
                                    && limit.min.is_some_and(|v| current - v <= self.tolerance))
                                    || (next > current
                                        && limit.max.is_some_and(|v| v - current <= self.tolerance))
                                {
                                    out.blocking_joint = Some(joint);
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
                            out.blocking_joint = blocker;
                            return Ok(Some(reason));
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
        rings: &[FourBar],
        angles: &Coordinates,
        limits: &BTreeMap<u32, JointLimit>,
        tolerance: f64,
    ) -> Result<(Coordinates, f64), (TrackingStop, Option<u32>)> {
        if to.outcome != SolveOutcome::Converged {
            return Err((TrackingStop::NotConverged, None));
        }
        for ring in rings {
            let side = ring.side(&to.entities, tolerance);
            if side != ring.side(&from.entities, tolerance) {
                return Err((
                    if side == 0 {
                        TrackingStop::Singular
                    } else {
                        TrackingStop::BranchChange
                    },
                    None,
                ));
            }
        }
        let next = phases(to, angles);
        let rotation = rotation_step(&from.entities, &to.entities);
        if rotation > MAX_ROTATION
            || next
                .iter()
                .any(|(id, v)| (v - angles[id]).abs() > MAX_ROTATION)
        {
            return Err((TrackingStop::StepTooLarge, None));
        }
        for (&id, limit) in limits {
            let Some(value) = coordinate(to, &next, id) else {
                return Err((TrackingStop::NotConverged, None));
            };
            if (value - limit.clamp(value)).abs() > tolerance {
                return Err((TrackingStop::JointLimit, Some(id)));
            }
        }
        Ok((next, rotation))
    }
}
