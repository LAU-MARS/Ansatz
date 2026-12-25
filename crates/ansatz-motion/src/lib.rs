//! Rigid assembly motion. See [`contact`] for translating boxes and [`rotary`]
//! for rotating involute flanks, cams and pawls.
//! In assembly clips, release changes topology at a frame boundary and free
//! travel is prescribed.
#![no_std]
#![forbid(unsafe_code)]

extern crate alloc;

pub mod contact;
pub mod rotary;

use alloc::{collections::BTreeSet, format, string::String, vec, vec::Vec};
use ansatz_core::{
    incremental::{Coordinate, IncrementalReport},
    tracking::{JointLimit, MotionSession, TrackingInput, TrackingStop},
    ConstraintKind as Kind, Entity, Geometry, Model, SolveError,
};
use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct SequenceInput {
    /// Already assembled rigid bodies, in their installed poses.
    pub model: Model,
    #[serde(default)]
    pub limits: Vec<JointLimit>,
    pub steps: Vec<Step>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(tag = "action", rename_all = "snake_case", deny_unknown_fields)]
pub enum Step {
    /// Absolute target in model units or radians. All accepted substeps are retained.
    Drive {
        joint_id: u32,
        coordinate: Option<Coordinate>,
        target: f64,
        duration_ms: u32,
    },
    /// Suppress constraints at the current pose and rebuild the tracking session.
    Release { constraints: Vec<u32> },
    /// Constant-orientation world translation, only after detaching this body.
    Translate {
        id: u32,
        offset: [f64; 3],
        duration_ms: u32,
    },
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct BodyPose {
    pub id: u32,
    pub translation: [f64; 3],
    /// Absolute exponential rotation vector in radians.
    pub rotation: [f64; 3],
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct Frame {
    /// Normalized segment time. Use SLERP between adjacent orientations.
    pub t: f64,
    /// Absolute poses of bodies changed in this segment. Others hold position.
    pub poses: Vec<BodyPose>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct Segment {
    /// Zero-based index into the disassembly recipe.
    pub step: usize,
    pub duration_ms: u32,
    /// Empty for instantaneous release events.
    pub frames: Vec<Frame>,
    /// Present only for solver-tracked drives.
    pub max_residual: Option<f64>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct BlockedStep {
    pub step: usize,
    /// Active constraints preventing a free translation.
    pub constraints: Vec<u32>,
    pub stopped: Option<TrackingStop>,
    pub blocking_joint: Option<u32>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct SequenceReport {
    pub complete: bool,
    /// Only fully completed actions. Traverse in reverse for assembly.
    pub segments: Vec<Segment>,
    pub blocked: Option<BlockedStep>,
    pub final_poses: Vec<BodyPose>,
}

impl SequenceReport {
    /// Start at `final_poses` and play the completed prefix backwards. Frame
    /// times still increase from 0 to 1. Each step index refers to the
    /// original recipe, so a release becomes a reattachment cue for the host.
    pub fn assembly_segments(&self) -> impl Iterator<Item = Segment> + '_ {
        self.segments.iter().rev().map(|segment| {
            let mut reverse = segment.clone();
            reverse.frames.reverse();
            for frame in &mut reverse.frames {
                frame.t = 1. - frame.t;
            }
            reverse
        })
    }
}

// Bound retained frames independently of the tracker's per-drive retry budget.
const MAX_POSES: usize = 262_144;
const MAX_STEPS: usize = 4096;

fn invalid(reason: impl Into<String>) -> SolveError {
    SolveError::InvalidModel {
        reason: reason.into(),
    }
}

fn pose(e: &Entity) -> BodyPose {
    // MotionSession::compile rejects every non-rigid entity.
    let Geometry::Rigid3 { pose } = e.geometry else {
        unreachable!()
    };
    let p = pose.translation;
    BodyPose {
        id: e.id,
        translation: [p.x, p.y, p.z],
        rotation: pose.rotation.vector,
    }
}

// Releasing a constraint must never repair a pose by teleporting a body.
fn compile(
    active: &TrackingInput,
    previous: Option<&MotionSession>,
) -> Result<MotionSession, SolveError> {
    use ansatz_core::so3::rotation;
    let session = match previous {
        Some(old) => old.recompile_after_release(active.clone())?,
        None => MotionSession::compile(active.clone())?,
    };
    let tol = active.model.params.tolerance;
    for (a, b) in active
        .model
        .entities
        .iter()
        .zip(&session.snapshot().entities)
    {
        let (a, b) = (pose(a), pose(b));
        let (ra, rb) = (rotation(a.rotation), rotation(b.rotation));
        let same = a
            .translation
            .iter()
            .zip(b.translation.iter())
            .chain(ra.iter().flatten().zip(rb.iter().flatten()))
            .all(|(x, y)| (x - y).abs() <= tol);
        if !same || a.id != b.id {
            return Err(invalid(format!(
                "Body {} needs pose repair before playback.",
                a.id
            )));
        }
    }
    Ok(session)
}

// Conservative: only wholly unconstrained parts may be carried away. A guided
// slide on a remaining prismatic joint must go through Drive.
fn attached(kind: Kind, id: u32) -> bool {
    match kind {
        Kind::Fixed { a, .. } => a == id,
        Kind::Mate { a, b, .. }
        | Kind::Revolute { a, b, .. }
        | Kind::Helical { a, b, .. }
        | Kind::Cylindrical { a, b, .. }
        | Kind::Prismatic { a, b, .. }
        | Kind::Coaxial { a, b, .. }
        | Kind::Spherical { a, b, .. } => a == id || b == id,
        Kind::Distance { a, b, .. } | Kind::Angle { a, b, .. } => a == id || b == Some(id),
        Kind::Transmission { .. } => false, // its joints themselves hold the bodies
        _ => true,                          // fail closed if tracking adds another kind
    }
}

fn validate(input: &SequenceInput) -> Result<(), SolveError> {
    if input.steps.len() > MAX_STEPS || input.model.entities.is_empty() {
        return Err(invalid(
            "Expected a nonempty assembly and at most 4096 actions.",
        ));
    }
    let mut active: BTreeSet<_> = input.model.constraints.iter().map(|c| c.id).collect();
    for (i, s) in input.steps.iter().enumerate() {
        let ok = match s {
            Step::Release { constraints } => {
                !constraints.is_empty() && constraints.iter().all(|id| active.remove(id))
            }
            Step::Translate {
                id,
                offset,
                duration_ms,
            } => {
                *duration_ms > 0
                    && input.model.entity(*id).is_some()
                    && offset.iter().all(|v| v.is_finite())
            }
            Step::Drive {
                joint_id,
                target,
                duration_ms,
                ..
            } => *duration_ms > 0 && target.is_finite() && active.contains(joint_id),
        };
        if !ok {
            return Err(invalid(format!("Invalid action at step {i}. Check active IDs, finite values and positive durations.")));
        }
    }
    Ok(())
}

fn translate(body: &mut Entity, offset: [f64; 3]) -> Result<Vec<Frame>, SolveError> {
    let start = Frame {
        t: 0.,
        poses: vec![pose(body)],
    };
    let Geometry::Rigid3 { pose: p } = &mut body.geometry else {
        unreachable!()
    };
    p.translation.x += offset[0];
    p.translation.y += offset[1];
    p.translation.z += offset[2];
    let end = pose(body);
    if end.translation.iter().any(|v| !v.is_finite()) {
        return Err(invalid("Translation exceeds f64 range."));
    }
    Ok(vec![
        start,
        Frame {
            t: 1.,
            poses: vec![end],
        },
    ])
}

// Store the union of changed bodies, including those that return to their
// starting pose within one drive. Full diagnostic reports stay in core.
struct Trace {
    before: Vec<Entity>,
    peak: f64,
    changed: BTreeSet<usize>,
    samples: Vec<Vec<(usize, Entity)>>,
    budget: usize,
}

impl Trace {
    fn new(start: IncrementalReport, budget: usize) -> Self {
        Self {
            before: start.entities,
            peak: start.max_residual,
            changed: BTreeSet::new(),
            samples: Vec::new(),
            budget,
        }
    }

    fn record(&mut self, report: &IncrementalReport) {
        if self.budget == 0 {
            return;
        }
        self.peak = self.peak.max(report.max_residual);
        let mut updates = Vec::new();
        for (i, (a, b)) in self.before.iter().zip(&report.entities).enumerate() {
            if a != b {
                self.changed.insert(i);
                updates.push((i, *b));
            }
        }
        // Include the starting frame and count even stationary samples.
        if (self.samples.len() + 2).saturating_mul(self.changed.len().max(1)) > self.budget {
            self.budget = 0;
            return;
        }
        self.samples.push(updates);
    }

    fn commit(
        self,
        bodies: &mut [Entity],
        remaining: &mut usize,
    ) -> Result<Vec<Frame>, SolveError> {
        if self.budget == 0 {
            return Err(invalid("Sequence pose budget exceeded."));
        }
        let count = self.samples.len();
        if count == 0 {
            return Err(invalid("Missing accepted drive samples."));
        }
        *remaining -= (count + 1) * self.changed.len().max(1);
        let capture = |t, state: &[Entity]| Frame {
            t,
            poses: self.changed.iter().map(|&i| pose(&state[i])).collect(),
        };
        let mut frames = vec![capture(0., bodies)];
        for (k, updates) in self.samples.into_iter().enumerate() {
            // Detached parts can have moved independently of the session.
            // Touch only bodies that participated in this drive.
            for &i in &self.changed {
                bodies[i] = self.before[i];
            }
            for (i, body) in updates {
                bodies[i] = body;
            }
            frames.push(capture((k + 1) as f64 / count as f64, bodies));
        }
        Ok(frames)
    }
}

/// Evaluate disassembly in order. If a drive stops, discard its uncommitted
/// frames and end at the preceding step boundary. Assembly replays this same
/// evidence backwards, including the original winding and branch choices.
pub fn sequence(input: &SequenceInput) -> Result<SequenceReport, SolveError> {
    validate(input)?;
    let mut active = TrackingInput {
        model: input.model.clone(),
        welds: Vec::new(),
        limits: input.limits.clone(),
    };
    let mut session = compile(&active, None)?;
    let mut segments = Vec::new();
    let mut blocked = None;
    let mut remaining = MAX_POSES;
    for (step, action) in input.steps.iter().enumerate() {
        let mut segment = Segment {
            step,
            duration_ms: 0,
            frames: Vec::new(),
            max_residual: None,
        };
        match *action {
            Step::Release { ref constraints } => {
                active
                    .model
                    .constraints
                    .retain(|c| !constraints.contains(&c.id));
                active.limits.retain(|l| !constraints.contains(&l.joint_id));
                session = compile(&active, Some(&session))?;
            }
            Step::Translate {
                id,
                offset,
                duration_ms,
            } => {
                let constraints: Vec<_> = active
                    .model
                    .constraints
                    .iter()
                    .filter(|c| attached(c.kind, id))
                    .map(|c| c.id)
                    .collect();
                if !constraints.is_empty() {
                    blocked = Some(BlockedStep {
                        step,
                        constraints,
                        stopped: None,
                        blocking_joint: None,
                    });
                    break;
                }
                let body = active
                    .model
                    .entities
                    .iter_mut()
                    .find(|e| e.id == id)
                    .ok_or_else(|| invalid("Unknown translation body."))?;
                segment.frames = translate(body, offset)?;
                segment.duration_ms = duration_ms;
                remaining = remaining
                    .checked_sub(2)
                    .ok_or_else(|| invalid("Sequence pose budget exceeded."))?;
            }
            Step::Drive {
                joint_id,
                coordinate,
                target,
                duration_ms,
            } => {
                let mut trace = Trace::new(session.snapshot(), remaining);
                let report = session
                    .drive_observed(joint_id, coordinate, target, |_, r, _| trace.record(r))?;
                if !report.reached {
                    blocked = Some(BlockedStep {
                        step,
                        constraints: vec![],
                        stopped: report.stopped,
                        blocking_joint: report.blocking_joint,
                    });
                    break;
                }
                segment.duration_ms = duration_ms;
                segment.max_residual = Some(trace.peak);
                segment.frames = trace.commit(&mut active.model.entities, &mut remaining)?;
                // If the input already prescribed a scalar target, a later
                // release must not put that target back at its original value.
                if let Some(c) = active
                    .model
                    .constraints
                    .iter_mut()
                    .find(|c| c.id == joint_id)
                {
                    if let Kind::Revolute {
                        drive: Some(value), ..
                    }
                    | Kind::Prismatic {
                        drive: Some(value), ..
                    } = &mut c.kind
                    {
                        *value = target;
                    }
                }
            }
        }
        segments.push(segment);
    }
    Ok(SequenceReport {
        complete: blocked.is_none(),
        segments,
        blocked,
        final_poses: active.model.entities.iter().map(pose).collect(),
    })
}
