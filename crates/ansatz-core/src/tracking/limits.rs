//! A cylinder has independent channels. On a screw the two travel intervals
//! bound the same freedom and the tighter one applies, in its original units.
use super::*;
use crate::incremental::Boundary;
use crate::{assembly::coordinate::Drive, ConstraintKind};

pub(super) type Key = (u32, Option<Coordinate>);
pub(super) struct Travel {
    pub bound: JointLimit,
    slide: Option<Drive>,
}
pub(super) type Limits = BTreeMap<Key, Travel>;

impl Travel {
    pub fn value(
        &self,
        report: &IncrementalReport,
        angles: &Coordinates,
        named: &Coordinates,
    ) -> Option<f64> {
        let id = self.bound.joint_id;
        match self.bound.coordinate {
            None => coordinate(report, angles, id),
            Some(Coordinate::Rotation) => named.get(&id).copied(),
            Some(Coordinate::Slide) => {
                let d = self.slide?;
                let body = |id| {
                    report
                        .entities
                        .iter()
                        .find(|e| e.id == id)
                        .and_then(|e| match e.geometry {
                            Geometry::Rigid3 { pose } => Some(pose),
                            _ => None,
                        })
                };
                let value = d.state(body(d.a)?, body(d.b)?).ok()?.value;
                value.is_finite().then_some(value)
            }
            _ => None,
        }
    }
}

pub(super) fn collect(model: &Model, bounds: Vec<JointLimit>) -> Result<Limits, SolveError> {
    let mut limits = Limits::new();
    for bound in bounds {
        let key = (bound.joint_id, bound.coordinate);
        if bound.min.is_some_and(|v| !v.is_finite())
            || bound.max.is_some_and(|v| !v.is_finite())
            || matches!((bound.min,bound.max),(Some(a),Some(b)) if a>b)
            || limits.contains_key(&key)
        {
            return Err(invalid(
                "Expected unique joint limits, finite bounds and min <= max.",
            ));
        }
        let mut slide = None;
        if let Some(axis) = bound.coordinate {
            let joint = model
                .constraints
                .iter()
                .find(|c| {
                    c.id == key.0
                        && matches!(
                            c.kind,
                            ConstraintKind::Cylindrical { .. } | ConstraintKind::Helical { .. }
                        )
                })
                .ok_or_else(|| {
                    invalid("Named travel limits require a cylindrical or helical joint.")
                })?;
            let d = Drive::new(joint, axis, 0.)?;
            if axis == Coordinate::Slide {
                slide = Some(d);
            }
        }
        limits.insert(key, Travel { bound, slide });
    }
    Ok(limits)
}

/// Project the peer interval into the requested units. Keep the exact
/// requested value inside the interval, including for negative leads.
pub(super) fn target(
    limits: &Limits,
    (id, axis): Key,
    requested: f64,
    lead: Option<f64>,
) -> (f64, Option<Coordinate>) {
    use crate::assembly::{screw_angle, screw_slide};
    let goal = limits
        .get(&(id, axis))
        .map_or(requested, |l| l.bound.clamp(requested));
    let Some(lead) = lead else {
        return (goal, axis);
    };
    let (peer, convert): (_, fn(f64, f64) -> f64) = match axis {
        Some(Coordinate::Slide) => (Coordinate::Rotation, screw_slide),
        Some(Coordinate::Rotation) => (Coordinate::Slide, screw_angle),
        _ => return (goal, axis),
    };
    let Some(travel) = limits.get(&(id, Some(peer))) else {
        return (goal, axis);
    };
    let mut projected = travel.bound;
    projected.min = projected.min.map(|x| convert(x, lead));
    projected.max = projected.max.map(|x| convert(x, lead));
    if lead < 0. {
        core::mem::swap(&mut projected.min, &mut projected.max);
    }
    let clipped = projected.clamp(goal);
    if clipped == goal {
        (goal, axis)
    } else {
        (clipped, Some(peer))
    }
}

pub(super) fn violations(
    limits: &Limits,
    report: &IncrementalReport,
    angles: &Coordinates,
    named: &Coordinates,
    tol: f64,
) -> Result<Vec<Boundary>, SolveError> {
    let mut hits = Vec::new();
    for (&(id, axis), travel) in limits {
        let value = travel.value(report, angles, named).ok_or_else(|| {
            invalid(
                "Travel limits require a scalar joint or qualified cylindrical or helical joint.",
            )
        })?;
        let clamped = travel.bound.clamp(value);
        if (value - clamped).abs() > tol {
            hits.push((id, axis, clamped));
        }
    }
    Ok(hits)
}

/// Bounded active-set search. First try all violated faces, then individual
/// faces if the full set overconstrains the mechanism. A new violation can
/// add a face or replace a previously active one. Never export those drives.
pub(super) fn admit(
    input: &AssemblyInput,
    limits: &Limits,
    previous: &Coordinates,
    previous_named: &Coordinates,
) -> Result<CompiledAssembly, SolveError> {
    let mut assembly = CompiledAssembly::compile(input.clone())?;
    let tol = input.model.params.tolerance;
    let report = assembly.snapshot();
    if report.outcome != SolveOutcome::Converged {
        return Err(invalid("Tracking requires a converged initial assembly."));
    }
    let angles = phases(&report, previous);
    let named = named_phases(&report, previous_named);
    let hits = violations(limits, &report, &angles, &named, tol)?;
    if hits.is_empty() {
        return Ok(assembly);
    }
    if report.stats.iterations == 0 {
        return Err(invalid("Initial pose outside joint travel."));
    }
    let mut queue = alloc::collections::VecDeque::new();
    let mut seen = Vec::new();
    queue.push_back(hits.clone());
    for &h in hits.iter().take(8) {
        queue.push_back(alloc::vec![h]);
    }
    while let Some(mut active) = queue.pop_front() {
        if seen.len() >= 16 {
            break;
        }
        active.sort_by_key(|&(id, axis, _)| (id, axis));
        if seen.contains(&active) {
            continue;
        }
        if !seen.is_empty() {
            assembly = CompiledAssembly::compile(input.clone())?;
        }
        seen.push(active.clone());
        if !assembly.repair_initial(&active)? {
            continue;
        }
        let candidate = assembly.snapshot();
        let other = violations(
            limits,
            &candidate,
            &phases(&candidate, previous),
            &named_phases(&candidate, previous_named),
            tol,
        )?;
        if other.is_empty() {
            return Ok(assembly);
        }
        active.retain(|a| !other.iter().any(|b| (a.0, a.1) == (b.0, b.1)));
        active.extend_from_slice(&other);
        queue.push_front(active);
        queue.push_back(other);
    }
    Err(invalid(
        "Initial pose outside joint travel. No verified boundary repair found.",
    ))
}
