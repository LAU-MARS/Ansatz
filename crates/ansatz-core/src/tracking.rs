//! Continuous drives on a compiled assembly. A rejected candidate must leave
//! both the component cache and the unwrapped joint coordinates untouched.
//! Limits are sampled at accepted poses, not a swept-volume guarantee.

pub use crate::spatial::{BranchKind, BranchState};
use crate::{
    assembly::lift_near,
    incremental::{AssemblyInput, CompiledAssembly, IncrementalReport},
    motion::JointPhase,
    so3::{mat3_mul_mat, mat3_transpose, rotation, v3},
    spatial::{Linkages, Rings},
    Entity, Geometry, Model, SolveError, SolveOutcome,
};
use alloc::{collections::BTreeMap, vec::Vec};
use core::f64::consts::PI;

pub(crate) const MAX_ROTATION: f64 = PI / 18.; // per accepted step, bodies and revolute joints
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

fn invalid(reason: &str) -> SolveError {
    SolveError::InvalidModel {
        reason: reason.into(),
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
    // Identify circuits in the converged, immutable seed. Near tolerance a
    // fresh line-intersection test on a moving pose can lose a whole guard.
    reference: Vec<Entity>,
    selected: Option<Vec<Entity>>,
    started: bool,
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
            reference: report.entities,
            selected: None,
            started: false,
            limits,
            angles,
            tolerance,
        })
    }

    pub fn snapshot(&self) -> IncrementalReport {
        self.assembly.snapshot()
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
            .drive_checked(id, start, None, Some(&seed), |report| {
                let next = phases(report, &Coordinates::new());
                let branches = rings.states(&report.entities, tol);
                if branches.iter().map(|b| b.side).ne(sides.iter().copied())
                    || self.limits.iter().any(|(&joint, limit)| {
                        match coordinate(report, &next, joint) {
                            Some(value) => (value - limit.clamp(value)).abs() > tol,
                            None => true,
                        }
                    })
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
        self.selected = Some(report.entities.clone());
        Ok(TrackedReport {
            report,
            requested: start,
            applied: start,
            reached: true,
            stopped: None,
            blocking_joint: None,
            steps: 0,
            retries: 0,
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
        self.advance(id, target, |_, _, _| {})
    }

    /// Opt-in trace includes every accepted pose; rejected trials never escape.
    pub fn drive_traced(&mut self, id: u32, target: f64) -> Result<TrackedPath, SolveError> {
        let mut frames = Vec::new();
        let result = self.advance(id, target, |applied, report, branches| {
            frames.push(TrackingFrame {
                branches: branches.to_vec(),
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
        mut accept: impl FnMut(f64, &IncrementalReport, &[BranchState]),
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
            branches: Vec::new(),
        };
        let rings = self.graph.rings(id, &self.reference, self.tolerance);
        let stop = if let Some(rings) = rings {
            result.branches = rings.states(&result.report.entities, self.tolerance);
            if !distance.is_finite() || count > MAX_STEPS as f64 {
                Some(TrackingStop::Budget)
            } else if let Err(reason) =
                rings.sweep(&result.report.entities, distance, self.tolerance)
            {
                Some(reason)
            } else {
                self.follow(&mut result, id, goal, count as u32, &rings, &mut accept)?
            }
        } else {
            Some(TrackingStop::Budget)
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
        rings: &Rings,
        accept: &mut impl FnMut(f64, &IncrementalReport, &[BranchState]),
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
                    trial,
                    Some(&self.angles),
                    prediction.as_ref(),
                    |report| {
                        verdict = Self::check(
                            &out.report,
                            report,
                            rings,
                            &self.angles,
                            &self.limits,
                            self.tolerance,
                        );
                        verdict.is_ok()
                    },
                )?;
                match verdict {
                    Ok((next, rotation)) => {
                        self.angles = next;
                        out.max_rotation = out.max_rotation.max(rotation);
                        out.steps += 1;
                        out.report = report;
                        out.applied = trial;
                        self.started = true;
                        out.branches = rings.states(&out.report.entities, self.tolerance);
                        accept(trial, &out.report, &out.branches);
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
        rings: &Rings,
        angles: &Coordinates,
        limits: &BTreeMap<u32, JointLimit>,
        tolerance: f64,
    ) -> Result<(Coordinates, f64), (TrackingStop, Option<u32>)> {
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
