//! Frictionless, one-way contact between grounded linear slides.
//!
//! Each free slide rests until pushed. Between changes of the touching set,
//! joint rates are constant, so an entire drive can be split at exact box
//! impacts, departures and limits instead of sampling animation frames.

use super::{invalid, Geometry, IncrementalReport, Kind, SolveError, TrackingInput};
use alloc::{collections::BTreeSet, format, vec, vec::Vec};
use ansatz_collision::linear::{BoxShape, WorldBox};
use ansatz_core::so3::{mat3_mul_vec, rotation, v3};
use serde::{Deserialize, Serialize};

const MAX_BOXES: usize = 128;
const MAX_STEPS: u32 = 256;
const REST: [f64; 3] = [0.; 3];

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct ContactInput {
    pub assembly: TrackingInput,
    /// Prismatic joint ID. The other slides must be passive.
    pub driver: u32,
    /// One solid local box per moving body. Unboxed ground has no surface.
    pub boxes: Vec<BoxShape>,
    /// Unordered pairs of boxed entity IDs ignored for the entire session.
    #[serde(default)]
    pub exclude: Vec<[u32; 2]>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(rename_all = "snake_case")]
pub enum ContactStop {
    Blocked,
    JointLimit,
    Budget,
    NotConverged,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct Contact {
    pub pair: [u32; 2],
    /// World-space witness and unit normal from pair[0] towards pair[1].
    pub point: [f64; 3],
    pub normal: [f64; 3],
    pub gap: f64,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct Follower {
    pub joint_id: u32,
    pub before: f64,
    pub after: f64,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(rename_all = "snake_case")]
pub enum ContactChange {
    Engage,
    Release,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct ContactEvent {
    pub pair: [u32; 2],
    /// Driver coordinate at the transition.
    pub at: f64,
    pub kind: ContactChange,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct ContactReport {
    /// Core snapshot. DOF counts describe the bilateral assembly alone.
    pub report: IncrementalReport,
    pub requested: f64,
    pub applied: f64,
    pub reached: bool,
    pub stopped: Option<ContactStop>,
    pub blocking_joint: Option<u32>,
    pub blocking_pair: Option<[u32; 2]>,
    /// Includes resting contacts and excludes separated pairs.
    pub contacts: Vec<Contact>,
    pub followers: Vec<Follower>,
    /// Transitions along the accepted part of this request.
    pub events: Vec<ContactEvent>,
    pub steps: u32,
}

// One entry per box, in entity ID order. Ground has a zero direction.
struct Slide {
    entity_index: usize,
    joint: Option<u32>,
    axis: [f64; 3],
    min: f64,
    max: f64,
}

impl Slide {
    fn bound(&self, rate: f64) -> f64 {
        if rate > 0. {
            self.max
        } else {
            self.min
        }
    }
}

type Pair = [usize; 2];

struct State {
    report: IncrementalReport,
    positions: Vec<f64>,
    world: Vec<WorldBox>,
    touching: Vec<(Pair, Contact)>,
}

struct Mechanism {
    input: ContactInput,
    slides: Vec<Slide>,
    driver: usize,
    pairs: Vec<Pair>,
}

/// A blocked drive commits its safe prefix. An input or geometry error leaves
/// the previously accepted state intact, so clients can retry or reverse.
pub struct ContactSession {
    mechanism: Mechanism,
    current: State,
}

#[derive(Default)]
struct Progress {
    stopped: Option<ContactStop>,
    blocking_joint: Option<u32>,
    blocking_pair: Option<[u32; 2]>,
    events: Vec<ContactEvent>,
    steps: u32,
}

impl Mechanism {
    fn new(mut input: ContactInput) -> Result<Self, SolveError> {
        if input.boxes.is_empty()
            || input.boxes.len() > MAX_BOXES
            || !input.assembly.welds.is_empty()
        {
            return Err(invalid("Contact requires 1 to 128 boxes and no welds."));
        }
        input.boxes.sort_by_key(|b| b.entity);
        let ids: BTreeSet<_> = input.boxes.iter().map(|b| b.entity).collect();
        if ids.len() != input.boxes.len() {
            return Err(invalid("Only one contact box per entity is supported."));
        }
        let mut ignored = BTreeSet::new();
        for &[a, b] in &input.exclude {
            if a == b
                || !ids.contains(&a)
                || !ids.contains(&b)
                || !ignored.insert([a.min(b), a.max(b)])
            {
                return Err(invalid(
                    "Expected unique exclusions between distinct boxed entities.",
                ));
            }
        }
        let model = &input.assembly.model;
        let fixed: BTreeSet<_> = model
            .constraints
            .iter()
            .filter_map(|c| match c.kind {
                Kind::Fixed { a, sub: None } => Some(a),
                _ => None,
            })
            .collect();
        let mut slides = Vec::new();
        let mut pairs = Vec::new();
        for (i, shape) in input.boxes.iter().enumerate() {
            let entity_index = model
                .entities
                .iter()
                .position(|e| e.id == shape.entity)
                .ok_or_else(|| invalid(format!("Unknown contact body {}.", shape.entity)))?;
            slides.push(Slide {
                entity_index,
                joint: None,
                axis: REST,
                min: f64::NEG_INFINITY,
                max: f64::INFINITY,
            });
            for (j, other) in input.boxes[..i].iter().enumerate() {
                if !ignored.contains(&[other.entity, shape.entity]) {
                    pairs.push([j, i]);
                }
            }
        }
        let mut driver = None;
        for c in &model.constraints {
            let (a, b, axis) = match c.kind {
                Kind::Fixed { sub: None, .. } => continue,
                Kind::Prismatic { a, b, a_axis, drive, .. }
                    if drive.is_none() || c.id == input.driver => (a, b, a_axis),
                _ => return Err(invalid(
                    "Contact accepts fixed bodies and grounded prismatic joints with a single driver.",
                )),
            };
            let (mobile, sign) = match (fixed.contains(&a), fixed.contains(&b)) {
                (true, false) => (b, 1.),
                (false, true) => (a, -1.),
                _ => {
                    return Err(invalid(
                        "Each contact slide needs exactly one fixed endpoint.",
                    ))
                }
            };
            let i = input
                .boxes
                .binary_search_by_key(&mobile, |b| b.entity)
                .map_err(|_| invalid(format!("Slide body {mobile} needs a contact box.")))?;
            let slide = &mut slides[i];
            if slide.joint.replace(c.id).is_some() {
                return Err(invalid(
                    "Only one grounded slide per moving body is supported.",
                ));
            }
            // The coordinate is (B - A) projected on A's world axis even
            // when A is the moving endpoint. Its orientation is constant.
            let Some(Geometry::Rigid3 { pose }) = model.entity(a).map(|e| e.geometry) else {
                return Err(invalid("Expected a rigid3 body at the slide origin."));
            };
            let v = axis.direction;
            let u = mat3_mul_vec(&rotation(pose.rotation.vector), [v.x, v.y, v.z]);
            let length = v3::norm(u);
            if !length.is_finite() || length < f64::MIN_POSITIVE {
                return Err(invalid("Expected a finite nonzero slide direction."));
            }
            slide.axis = v3::scale(u, sign / length);
            if let Some(l) = input.assembly.limits.iter().find(|l| l.joint_id == c.id) {
                slide.min = l.min.unwrap_or(slide.min);
                slide.max = l.max.unwrap_or(slide.max);
            }
            if c.id == input.driver {
                driver = Some(i);
            }
        }
        if model.entities.iter().any(|e| {
            !fixed.contains(&e.id)
                && !slides
                    .iter()
                    .any(|s| s.joint.is_some() && model.entities[s.entity_index].id == e.id)
        }) {
            return Err(invalid("Each body must be fixed or on a grounded slide."));
        }
        let driver = driver.ok_or_else(|| invalid("Expected a prismatic driver joint ID."))?;
        Ok(Self {
            input,
            slides,
            driver,
            pairs,
        })
    }

    fn tolerance(&self) -> f64 {
        self.input.assembly.model.params.tolerance
    }

    fn ids(&self, [a, b]: Pair) -> [u32; 2] {
        [self.input.boxes[a].entity, self.input.boxes[b].entity]
    }

    fn check(&self, assembly: &TrackingInput) -> Result<State, SolveError> {
        // Reject any core repair that would bypass the swept path.
        let report = super::compile(assembly, None)?.snapshot();
        let mut world = Vec::new();
        let mut positions = Vec::new();
        for (shape, slide) in self.input.boxes.iter().zip(&self.slides) {
            world.push(WorldBox::new(shape, &report.entities[slide.entity_index])?);
            positions.push(match slide.joint {
                Some(id) => {
                    report
                        .joints
                        .iter()
                        .find(|j| j.constraint_id == id)
                        .ok_or_else(|| invalid("Missing solved prismatic coordinate."))?
                        .value
                }
                None => 0.,
            });
        }
        let mut touching = Vec::new();
        for &[a, b] in &self.pairs {
            if let Some(hit) = world[a].sweep(&world[b], REST, REST, self.tolerance())? {
                touching.push((
                    [a, b],
                    Contact {
                        pair: self.ids([a, b]),
                        point: hit.point,
                        normal: hit.normal,
                        gap: hit.gap,
                    },
                ));
            }
        }
        Ok(State {
            report,
            positions,
            world,
            touching,
        })
    }

    // For each active contact require n·(u_b q'_b - u_a q'_a) >= 0.
    // There is one prescribed rate. Starting at rest, a closing side forces
    // a lower bound on the other side's speed in the opening direction.
    // Relax these bounds along the graph. No contact can pull or reverse a
    // speed already required by another pusher. Rebuild from rest at each
    // event, including a reversal by the user.
    fn rates(
        &self,
        state: &State,
        sign: f64,
        progress: &mut Progress,
    ) -> Result<Vec<f64>, SolveError> {
        let mut rates = vec![0.; self.slides.len()];
        rates[self.driver] = sign;
        for _ in 0..=self.slides.len() {
            let mut changed = false;
            for &([a, b], ref contact) in &state.touching {
                if rates[a] == 0. && rates[b] == 0. {
                    continue;
                }
                let va = v3::scale(self.slides[a].axis, rates[a]);
                let vb = v3::scale(self.slides[b].axis, rates[b]);
                // At an edge another plane can permit tangential release.
                let normal = state.world[a]
                    .sweep_interval(&state.world[b], va, vb, self.tolerance())?
                    .ok_or_else(|| invalid("Inconsistent contact at the start of a sweep."))?
                    .normal;
                let ca = -v3::dot(normal, self.slides[a].axis);
                let cb = v3::dot(normal, self.slides[b].axis);
                let (da, db) = (ca * rates[a], cb * rates[b]);
                let eps = 64. * f64::EPSILON * (rates[a].abs() + rates[b].abs());
                if da + db >= -eps {
                    continue;
                }
                let (other, projection, required) = if da < -eps {
                    (b, cb, -da)
                } else {
                    (a, ca, -db)
                };
                let slide = &self.slides[other];
                if other == self.driver
                    || projection.abs() <= 64. * f64::EPSILON
                    || projection * rates[other] < -eps
                {
                    progress.stopped = Some(ContactStop::Blocked);
                    progress.blocking_pair = Some(contact.pair);
                    return Ok(rates);
                }
                let rate = required / projection;
                if (slide.bound(rate) - state.positions[other]) * rate.signum() <= self.tolerance()
                {
                    progress.stopped = Some(ContactStop::JointLimit);
                    progress.blocking_joint = slide.joint;
                    progress.blocking_pair = Some(contact.pair);
                    return Ok(rates);
                }
                rates[other] = rate;
                changed = true;
            }
            if !changed {
                return Ok(rates);
            }
        }
        // A non-stationary cycle is not a proof of infeasibility.
        progress.stopped = Some(ContactStop::NotConverged);
        Ok(rates)
    }

    fn travel(&self, state: &State, rates: &[f64], remaining: f64) -> Result<f64, SolveError> {
        let mut distance = remaining;
        for ((s, &q), &rate) in self.slides.iter().zip(&state.positions).zip(rates) {
            if rate != 0. {
                distance = distance.min((s.bound(rate) - q) / rate);
            }
        }
        let deltas: Vec<_> = self
            .slides
            .iter()
            .zip(rates)
            .map(|(s, &rate)| v3::scale(s.axis, rate * distance))
            .collect();
        let mut fraction = 1.0_f64;
        let mut safe_fraction = 1.0_f64;
        for &[a, b] in &self.pairs {
            if deltas[a] == deltas[b] {
                continue;
            }
            let (x, y) = (&state.world[a], &state.world[b]);
            if let Some(hit) = x.sweep_interval(y, deltas[a], deltas[b], self.tolerance())? {
                if hit.toi > 0. {
                    fraction = fraction.min(hit.toi);
                } else {
                    // An immediate departure is already reflected in rates.
                    if hit.exit > 0. {
                        fraction = fraction.min(hit.exit);
                    }
                    // A near-tangent rate within floating point noise can
                    // still sweep through a part on a very long drive.
                    let closing = v3::dot(hit.normal, v3::sub(deltas[a], deltas[b]));
                    if closing > 0. {
                        safe_fraction = safe_fraction.min((hit.gap + self.tolerance()) / closing);
                    }
                }
            }
        }
        if fraction > safe_fraction {
            return Ok(0.); // fail closed instead of stepping across the active plane
        }
        Ok(distance * fraction)
    }

    fn advance(&self, state: &State, rates: &[f64], distance: f64) -> Result<State, SolveError> {
        let mut next = self.input.assembly.clone();
        next.model.entities.clone_from(&state.report.entities);
        for (s, &rate) in self.slides.iter().zip(rates) {
            if rate == 0. {
                continue;
            }
            let Geometry::Rigid3 { pose } = &mut next.model.entities[s.entity_index].geometry
            else {
                return Err(invalid("Expected a rigid3 contact body."));
            };
            let delta = v3::scale(s.axis, rate * distance);
            pose.translation.x += delta[0];
            pose.translation.y += delta[1];
            pose.translation.z += delta[2];
        }
        // Only the prescribed joint gets a drive. Followers remain passive
        // in the core model, seeded at the contact solution for this interval.
        for c in &mut next.model.constraints {
            if let Kind::Prismatic { drive, .. } = &mut c.kind {
                if c.id == self.input.driver {
                    *drive = Some(state.positions[self.driver] + rates[self.driver] * distance);
                }
            }
        }
        let checked = self.check(&next)?;
        for (i, &rate) in rates.iter().enumerate() {
            let expected = state.positions[i] + rate * distance;
            if (checked.positions[i] - expected).abs() > self.tolerance() {
                return Err(invalid(
                    "Core coordinate disagrees with swept contact motion.",
                ));
            }
        }
        Ok(checked)
    }
}

impl ContactSession {
    pub fn compile(input: ContactInput) -> Result<Self, SolveError> {
        let mechanism = Mechanism::new(input)?;
        let current = mechanism.check(&mechanism.input.assembly)?;
        Ok(Self { mechanism, current })
    }

    pub fn snapshot(&self) -> ContactReport {
        self.result(
            self.current.positions[self.mechanism.driver],
            &self.current,
            Progress::default(),
        )
    }

    fn result(&self, requested: f64, after: &State, progress: Progress) -> ContactReport {
        let followers = self
            .mechanism
            .slides
            .iter()
            .enumerate()
            .filter_map(|(i, s)| {
                let joint_id = s.joint?;
                (i != self.mechanism.driver).then_some(Follower {
                    joint_id,
                    before: self.current.positions[i],
                    after: after.positions[i],
                })
            })
            .collect();
        ContactReport {
            report: after.report.clone(),
            requested,
            applied: after.positions[self.mechanism.driver],
            reached: progress.stopped.is_none(),
            stopped: progress.stopped,
            blocking_joint: progress.blocking_joint,
            blocking_pair: progress.blocking_pair,
            contacts: after.touching.iter().map(|(_, c)| c.clone()).collect(),
            followers,
            events: progress.events,
            steps: progress.steps,
        }
    }

    /// Drive to an absolute prismatic coordinate in model length units.
    pub fn drive(&mut self, target: f64) -> Result<ContactReport, SolveError> {
        if !target.is_finite() {
            return Err(invalid("Expected a finite contact drive target."));
        }
        let m = &self.mechanism;
        let driver = &m.slides[m.driver];
        let goal = target.clamp(driver.min, driver.max);
        let mut accepted = None;
        let mut progress = Progress::default();
        loop {
            let state = accepted.as_ref().unwrap_or(&self.current);
            let start = state.positions[m.driver];
            let remaining = goal - start;
            if remaining.abs() <= m.tolerance() {
                if goal != target {
                    progress.stopped = Some(ContactStop::JointLimit);
                    progress.blocking_joint = driver.joint;
                }
                break;
            }
            if progress.steps >= MAX_STEPS {
                progress.stopped = Some(ContactStop::Budget);
                break;
            }
            let rates = m.rates(state, remaining.signum(), &mut progress)?;
            if progress.stopped.is_some() {
                break;
            }
            let distance = m.travel(state, &rates, remaining.abs())?;
            if !distance.is_finite()
                || distance <= 0.
                || start + remaining.signum() * distance == start
            {
                progress.stopped = Some(ContactStop::NotConverged);
                break;
            }
            let next = m.advance(state, &rates, distance)?;
            let end = next.positions[m.driver];
            if (end - start) * remaining.signum() <= 0. {
                progress.stopped = Some(ContactStop::NotConverged);
                break;
            }
            for (from, to, kind, at) in [
                (state, &next, ContactChange::Release, start),
                (&next, state, ContactChange::Engage, end),
            ] {
                for (pair, c) in &from.touching {
                    if to.touching.binary_search_by_key(pair, |(p, _)| *p).is_err() {
                        progress.events.push(ContactEvent {
                            pair: c.pair,
                            at,
                            kind,
                        });
                    }
                }
            }
            progress.steps += 1;
            accepted = Some(next);
        }
        let output = self.result(target, accepted.as_ref().unwrap_or(&self.current), progress);
        if let Some(state) = accepted {
            self.current = state;
        }
        Ok(output)
    }
}
