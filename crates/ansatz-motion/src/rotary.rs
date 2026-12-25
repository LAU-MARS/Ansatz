//! Quasistatic rotary contacts on parallel fixed shafts.
//!
//! A shaft may carry the wheel of one stage, the pinion of the next, and
//! a terminal profile. Each external mesh is a play operator on the current
//! tooth branch. Its feasible angular interval moves monotonically along
//! a single input stroke. Composing these intervals preserves backlash
//! history without frame sampling or permanent transmission constraints.

use super::{invalid, Geometry, IncrementalReport, Kind, Model, SolveError, TrackingInput};
use alloc::{collections::BTreeSet, vec, vec::Vec};
use ansatz_collision::{
    involute::{Mesh, SpurGear},
    profile::{Cam, Ratchet, Sample},
};
use ansatz_core::{model::Axis3, Constraint, Entity, Pose3, Rotation3, Vec3};
use core::f64::consts::TAU;
use serde::{Deserialize, Serialize};

const MAX_STAGES: usize = 8;
const MAX_DROPS: i64 = 1024;
const EPS: f64 = 1e-9;
type Point = [f64; 2];
type Pair = [u32; 2];

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct RotaryInput {
    /// In power-flow order. The first shaft is the sole driver.
    pub shafts: Vec<Shaft>,
    /// Each stage connects adjacent shafts in the list.
    pub stages: Vec<GearStage>,
    /// Absolute initial input angle, in radians. Each mesh starts centered in its backlash.
    #[serde(default)]
    pub initial: f64,
    /// Optional terminal profile on the last shaft.
    pub load: Option<Load>,
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct Shaft {
    pub body: u32,
    pub center: Point,
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct GearStage {
    pub pinion: SpurGear,
    pub wheel: SpurGear,
    /// Axial center of both gears along world Z.
    pub z: f64,
    pub width: f64,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(rename_all = "snake_case")]
pub enum ReturnMode {
    /// Ideal seating bias, with no force or time integration.
    Preloaded,
    /// Unilateral lift only, no return when the profile recedes.
    Free,
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(tag = "type", rename_all = "snake_case", deny_unknown_fields)]
pub enum Load {
    Cam {
        cam: Cam,
        return_mode: ReturnMode,
        /// Travel from the lowest point. A stop here arrests the whole train.
        max_lift: Option<f64>,
        z: f64,
        width: f64,
    },
    Ratchet {
        ratchet: Ratchet,
        z: f64,
        width: f64,
    },
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(rename_all = "snake_case")]
pub enum PartKind {
    Gear,
    Cam,
    Roller,
    Ratchet,
    Pawl,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct Part {
    pub id: u32,
    pub body: u32,
    pub kind: PartKind,
    pub z: f64,
    pub width: f64,
    /// Counterclockwise in the local XY plane. For rendering only.
    pub outline: Vec<Point>,
    pub pitch_radius: Option<f64>,
    pub teeth: Option<u32>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct MeshInfo {
    pub pair: Pair,
    pub contact_ratio: f64,
    /// Normal clearance at the working pressure angle, in length units.
    pub backlash: f64,
    pub working_pressure_angle: f64,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct RotaryGeometry {
    pub parts: Vec<Part>,
    pub meshes: Vec<MeshInfo>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct RotaryPose {
    pub body: u32,
    pub center: Point,
    /// Unwrapped rotation about +Z, in radians.
    pub angle: f64,
    /// Travel from the bottom of a translating follower's stroke.
    pub lift: Option<f64>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(rename_all = "snake_case")]
pub enum Surface {
    Flank,
    Cam,
    Ramp,
    Lock,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct RotaryContact {
    /// Part IDs, in power-flow order.
    pub pair: Pair,
    pub point: [f64; 3],
    pub normal: Point,
    pub gap: f64,
    /// Zero-based physical tooth numbers for a gear pair.
    pub teeth: Option<Pair>,
    pub kind: Surface,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(rename_all = "snake_case")]
pub enum Change {
    Engage,
    Release,
    Drop,
    Lock,
    Limit,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct RotaryEvent {
    pub kind: Change,
    pub pair: Pair,
    /// Driver angle at the event, in radians.
    pub at: f64,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(rename_all = "snake_case")]
pub enum RotaryStop {
    Locked,
    JointLimit,
    Budget,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct RotaryReport {
    pub requested: f64,
    pub applied: f64,
    pub reached: bool,
    pub stopped: Option<RotaryStop>,
    pub blocking_pair: Option<Pair>,
    pub poses: Vec<RotaryPose>,
    pub contacts: Vec<RotaryContact>,
    pub events: Vec<RotaryEvent>,
    /// Core verification of the grounded joints. Contacts are unilateral.
    pub report: IncrementalReport,
}

fn pair(stage: usize) -> Pair {
    let first = stage as u32 * 2 + 1;
    [first, first + 1]
}

fn check_angle(q: f64) -> Result<(), SolveError> {
    if q.abs() <= 1e6 {
        Ok(())
    } else {
        Err(invalid(
            "Expected finite rotary coordinates within ±1e6 radians.",
        ))
    }
}

fn add_layer(layers: &mut Vec<Point>, z: f64, width: f64) -> Result<(), SolveError> {
    if !(z.abs() <= 1e6 && width > 0. && width <= 1e6) {
        return Err(invalid(
            "Expected finite axial positions and positive face widths.",
        ));
    }
    let layer = [z - width * 0.5, z + width * 0.5];
    if layers.iter().any(|&[a, b]| layer[0] < b && layer[1] > a) {
        return Err(invalid(
            "Separate the axial layers of consecutive meshes and the terminal profile.",
        ));
    }
    layers.push(layer);
    Ok(())
}

/// A single serial train. Angles are absolute, including whole turns.
/// A blocked request commits the contact boundary. Errors leave state intact.
pub struct RotarySession {
    train: Train,
    current: RotaryReport,
}

struct Train {
    input: RotaryInput,
    meshes: Vec<Mesh>,
    follower: u32,
}

impl Train {
    fn new(input: RotaryInput) -> Result<(Self, Vec<f64>), SolveError> {
        check_angle(input.initial)?;
        if input.stages.len() > MAX_STAGES
            || input.shafts.len() != input.stages.len() + 1
            || (input.stages.is_empty() && input.load.is_none())
        {
            return Err(invalid("Expected one more shaft than meshes, up to eight meshes, and at least one contact pair."));
        }
        let mut ids = BTreeSet::new();
        for s in &input.shafts {
            if s.body == 0 || !ids.insert(s.body) || !s.center.iter().all(|x| x.abs() <= 1e6) {
                return Err(invalid(
                    "Shaft IDs must be distinct and positive with finite centers within ±1e6.",
                ));
            }
        }
        let follower = ids
            .last()
            .unwrap()
            .checked_add(1)
            .ok_or_else(|| invalid("Reserve a body ID above the last shaft."))?;
        let mut angles = vec![input.initial];
        let mut meshes = Vec::new();
        let mut layers = Vec::new();
        for (i, g) in input.stages.iter().enumerate() {
            add_layer(&mut layers, g.z, g.width)?;
            let mesh = Mesh::new(
                g.pinion,
                g.wheel,
                input.shafts[i].center,
                input.shafts[i + 1].center,
                angles[i],
            )?;
            let [lo, hi] = mesh.bounds(angles[i])?;
            angles.push((lo + hi) * 0.5);
            meshes.push(mesh);
        }
        if let Some(load) = input.load {
            let angle = angles[meshes.len()];
            match load {
                Load::Cam {
                    cam,
                    return_mode: _,
                    max_lift,
                    z,
                    width,
                } => {
                    add_layer(&mut layers, z, width)?;
                    let initial = cam.sample(angle)?.height - cam.min_height()?;
                    if max_lift.is_some_and(|l| !l.is_finite() || l < 0. || initial > l + EPS) {
                        return Err(invalid(
                            "Initial cam lift must fit the finite nonnegative travel limit.",
                        ));
                    }
                }
                Load::Ratchet { ratchet, z, width } => {
                    add_layer(&mut layers, z, width)?;
                    ratchet.sample(angle)?;
                }
            }
        }
        Ok((
            Self {
                input,
                meshes,
                follower,
            },
            angles,
        ))
    }

    fn geometry(&self) -> Result<RotaryGeometry, SolveError> {
        let mut parts = Vec::new();
        let mut meshes = Vec::new();
        for (i, (stage, mesh)) in self.input.stages.iter().zip(&self.meshes).enumerate() {
            for (j, gear) in [stage.pinion, stage.wheel].into_iter().enumerate() {
                parts.push(Part {
                    id: pair(i)[j],
                    body: self.input.shafts[i + j].body,
                    kind: PartKind::Gear,
                    z: stage.z,
                    width: stage.width,
                    outline: gear.outline()?,
                    pitch_radius: Some(gear.module * f64::from(gear.teeth) * 0.5),
                    teeth: Some(gear.teeth),
                });
            }
            meshes.push(MeshInfo {
                pair: pair(i),
                contact_ratio: mesh.contact_ratio(),
                backlash: mesh.backlash(),
                working_pressure_angle: mesh.working_pressure_angle(),
            });
        }
        if let Some(load) = self.input.load {
            let i = self.meshes.len();
            let [a, b] = pair(i);
            let body = self.input.shafts[i].body;
            let (z, width, rotor, guide, outline, tip, teeth) = match load {
                Load::Cam { cam, z, width, .. } => {
                    let circle = (0..96)
                        .map(|j| {
                            let q = TAU * f64::from(j) / 96.;
                            [
                                cam.roller_radius * libm::cos(q),
                                cam.roller_radius * libm::sin(q),
                            ]
                        })
                        .collect();
                    (
                        z,
                        width,
                        PartKind::Cam,
                        PartKind::Roller,
                        cam.outline()?,
                        circle,
                        None,
                    )
                }
                Load::Ratchet { ratchet, z, width } => (
                    z,
                    width,
                    PartKind::Ratchet,
                    PartKind::Pawl,
                    ratchet.outline()?,
                    ratchet.pawl_outline()?,
                    Some(ratchet.teeth),
                ),
            };
            parts.push(Part {
                id: a,
                body,
                kind: rotor,
                z,
                width,
                outline,
                pitch_radius: None,
                teeth,
            });
            parts.push(Part {
                id: b,
                body: self.follower,
                kind: guide,
                z,
                width,
                outline: tip,
                pitch_radius: None,
                teeth: None,
            });
        }
        Ok(RotaryGeometry { parts, meshes })
    }

    // Project the last accepted follower angles onto the next admissible
    // flank intervals. Each stage is monotone during a single drive, even
    // when a downstream wheel is still taking up clearance.
    fn forward(&self, old: &[RotaryPose], target: f64) -> Result<Vec<f64>, SolveError> {
        check_angle(target)?;
        let mut angles = vec![target];
        for (i, mesh) in self.meshes.iter().enumerate() {
            let [lo, hi] = mesh.bounds(angles[i])?;
            // A downstream stop maps back through inverse flank intervals.
            // Round-tripping the inverse can miss the face by an ulp. During
            // take-up retain the stored contact branch instead of inventing
            // motion into that stop when the driver has already reversed.
            let prior = old[i + 1].angle;
            let mut q = prior.clamp(lo, hi);
            if mesh.backlash() > 0. && (q - prior).abs() <= 16. * f64::EPSILON * (1. + prior.abs())
            {
                q = prior;
            }
            check_angle(q)?;
            angles.push(q);
        }
        Ok(angles)
    }

    // Map a follower event back to the input, including all intervening
    // take-up. The endpoint is selected by the upstream direction of travel.
    fn upstream(
        &self,
        index: usize,
        mut q: f64,
        start: f64,
        target: f64,
    ) -> Result<f64, SolveError> {
        for i in (0..index).rev() {
            let increasing = (target > start) == (i % 2 == 0);
            q = self.meshes[i].input_bounds(q)?[usize::from(increasing)];
        }
        Ok(q.clamp(start.min(target), start.max(target)))
    }

    fn clip(
        &self,
        old: &[RotaryPose],
        next: &mut Vec<f64>,
    ) -> Result<Option<RotaryStop>, SolveError> {
        let i = self.meshes.len();
        let (from, to) = (old[i].angle, next[i]);
        if from == to {
            return Ok(None);
        }
        let (stop, q) = match self.input.load {
            Some(Load::Cam {
                cam,
                max_lift: Some(max),
                ..
            }) => {
                let low = cam.min_height()?;
                if max >= cam.max_height()? - low {
                    return Ok(None);
                }
                let Some(limit) = cam.first_limit(from, to, low + max)? else {
                    return Ok(None);
                };
                (RotaryStop::JointLimit, limit)
            }
            Some(Load::Ratchet { ratchet, .. }) => {
                let station = ratchet.station(from)?;
                let edge = (station as f64) * ratchet.pitch();
                if to < from && ratchet.station(to)? < station {
                    (RotaryStop::Locked, edge)
                } else if ratchet.station(to)? - station > MAX_DROPS {
                    (
                        RotaryStop::Budget,
                        ((station + MAX_DROPS) as f64) * ratchet.pitch(),
                    )
                } else {
                    return Ok(None);
                }
            }
            _ => return Ok(None),
        };
        let applied = self.upstream(i, q, old[0].angle, next[0])?;
        *next = self.forward(old, applied)?;
        if (next[i] - q).abs() > EPS {
            return Err(invalid(
                "Terminal stop cannot be resolved at this angular scale.",
            ));
        }
        // Store the exact boundary (especially the post-drop branch at
        // k * pitch), then recheck the upstream flank and joint geometry.
        next[i] = q;
        Ok(Some(stop))
    }

    fn mesh_events(
        &self,
        old: &[RotaryPose],
        next: &[f64],
    ) -> Result<Vec<RotaryEvent>, SolveError> {
        let mut events = Vec::new();
        let (start, end) = (old[0].angle, next[0]);
        for (i, mesh) in self.meshes.iter().enumerate() {
            let (a, b) = (old[i].angle, old[i + 1].angle);
            if a == next[i] {
                break;
            }
            let bounds = mesh.input_bounds(b)?;
            let direction = usize::from(next[i] > a);
            let takeup = bounds[direction];
            let near =
                |x: f64, y: f64| (x - y).abs() <= 64. * f64::EPSILON * (1. + x.abs() + y.abs());
            if near(takeup, a) {
                continue;
            }
            if near(bounds[1 - direction], a) {
                events.push(RotaryEvent {
                    kind: Change::Release,
                    pair: pair(i),
                    at: self.upstream(i, a, start, end)?,
                });
            }
            if next[i + 1] != b || near(takeup, next[i]) {
                events.push(RotaryEvent {
                    kind: Change::Engage,
                    pair: pair(i),
                    at: self.upstream(i, takeup, start, end)?,
                });
            }
        }
        Ok(events)
    }

    fn evaluate(
        &self,
        previous: Option<&RotaryReport>,
        angles: &[f64],
        requested: f64,
        stopped: Option<RotaryStop>,
    ) -> Result<RotaryReport, SolveError> {
        let applied = angles[0];
        let mut events = match previous {
            Some(old) => self.mesh_events(&old.poses, angles)?,
            None => vec![],
        };
        let mut poses: Vec<_> = self
            .input
            .shafts
            .iter()
            .zip(angles)
            .map(|(s, &angle)| RotaryPose {
                body: s.body,
                center: s.center,
                angle,
                lift: None,
            })
            .collect();
        let mut contacts = Vec::new();
        for (i, mesh) in self.meshes.iter().enumerate() {
            for hit in mesh.contacts(angles[i], angles[i + 1])? {
                contacts.push(RotaryContact {
                    pair: pair(i),
                    point: [hit.point[0], hit.point[1], self.input.stages[i].z],
                    normal: hit.normal,
                    gap: hit.gap,
                    teeth: Some([hit.tooth_a, hit.tooth_b]),
                    kind: Surface::Flank,
                });
            }
        }
        let n = self.meshes.len();
        let output = angles[n];
        let [x, y] = poses[n].center;
        let before = previous.map_or(output, |r| r.poses[n].angle);
        let start = previous.map_or(applied, |r| r.applied);
        let event = |kind, q| -> Result<RotaryEvent, SolveError> {
            Ok(RotaryEvent {
                kind,
                pair: pair(n),
                at: self.upstream(n, q, start, applied)?,
            })
        };
        let mut witness = |kind, s: Sample, z, gap| {
            contacts.push(RotaryContact {
                pair: pair(n),
                kind,
                point: [x + s.point[0], y + s.point[1], z],
                normal: s.normal,
                gap,
                teeth: None,
            });
        };
        if let Some(load) = self.input.load {
            let (offset, height, low) = match load {
                Load::Cam {
                    cam,
                    return_mode,
                    z,
                    ..
                } => {
                    let s = cam.sample(output)?;
                    let low = cam.min_height()?;
                    let mut height = s.height;
                    if return_mode == ReturnMode::Free {
                        if let Some(old) = previous {
                            let held = low + old.poses[n + 1].lift.unwrap_or_default();
                            let peak = cam.peak(before, output)?;
                            height = held.max(peak);
                            let touching = old.contacts.iter().any(|c| c.kind == Surface::Cam);
                            // A single reversal can first separate, turn
                            // through the low point, then lift the roller
                            // again from the other side of the lobe.
                            if height > held + EPS {
                                if let Some(q) = cam.first_limit(before, output, held)? {
                                    if touching && q != before {
                                        events.push(event(Change::Release, before)?);
                                    }
                                    if !touching || q != before {
                                        events.push(event(Change::Engage, q)?);
                                    }
                                }
                            } else if !touching && (height - s.height).abs() <= EPS {
                                events.push(event(Change::Engage, output)?);
                            }
                            if height > s.height + EPS && (touching || peak > held + EPS) {
                                let q = if peak > held + EPS {
                                    let phase = cam.peak_angle()?;
                                    let t = (before - phase) / TAU;
                                    phase
                                        + TAU
                                            * if output > before {
                                                libm::ceil(t)
                                            } else {
                                                libm::floor(t)
                                            }
                                } else {
                                    before
                                };
                                events.push(event(Change::Release, q)?);
                            }
                        }
                    }
                    if (height - s.height).abs() <= EPS {
                        let gap = libm::hypot(
                            cam.offset - cam.eccentricity * libm::sin(output),
                            height + cam.eccentricity * libm::cos(output),
                        ) - cam.radius
                            - cam.roller_radius;
                        witness(Surface::Cam, s, z, gap);
                    }
                    if stopped == Some(RotaryStop::JointLimit) {
                        events.push(event(Change::Limit, output)?);
                    }
                    (cam.offset, height, low)
                }
                Load::Ratchet { ratchet, z, .. } => {
                    let last = ratchet.station(output)?;
                    for tooth in ratchet.station(before)? + 1..=last {
                        events.push(event(Change::Drop, tooth as f64 * ratchet.pitch())?);
                    }
                    let s = ratchet.sample(output)?;
                    witness(Surface::Ramp, s, z, 0.);
                    if stopped == Some(RotaryStop::Locked) {
                        witness(Surface::Lock, ratchet.lock(output)?, z, 0.);
                        events.push(event(Change::Lock, output)?);
                    }
                    (0., s.height, ratchet.root_radius)
                }
            };
            poses.push(RotaryPose {
                body: self.follower,
                center: [x + offset, y + height],
                angle: 0.,
                lift: Some((height - low).max(0.)),
            });
        }
        let report = verify(&self.input, &poses)?;
        let blocking_pair = match stopped {
            Some(RotaryStop::JointLimit | RotaryStop::Locked) => Some(pair(n)),
            _ => None,
        };
        Ok(RotaryReport {
            requested,
            applied,
            reached: stopped.is_none(),
            stopped,
            blocking_pair,
            poses,
            contacts,
            events,
            report,
        })
    }
}

impl RotarySession {
    pub fn compile(input: RotaryInput) -> Result<Self, SolveError> {
        let (train, angles) = Train::new(input)?;
        let current = train.evaluate(None, &angles, angles[0], None)?;
        Ok(Self { train, current })
    }

    pub fn geometry(&self) -> Result<RotaryGeometry, SolveError> {
        self.train.geometry()
    }

    pub fn snapshot(&self) -> RotaryReport {
        let mut snapshot = self.current.clone();
        snapshot.events.clear();
        snapshot.reached = true;
        snapshot.requested = snapshot.applied;
        snapshot.stopped = None;
        snapshot.blocking_pair = None;
        snapshot
    }

    pub fn drive(&mut self, target: f64) -> Result<RotaryReport, SolveError> {
        let mut angles = self.train.forward(&self.current.poses, target)?;
        let stopped = self.train.clip(&self.current.poses, &mut angles)?;
        let result = self
            .train
            .evaluate(Some(&self.current), &angles, target, stopped)?;
        self.current = result.clone();
        Ok(result)
    }
}

// Encode the reduced contact solution as rigid3 joints. There is no
// transmission constraint or passive drive to prescribe output positions.
// Reject any pose correction by the bilateral solver.
fn verify(input: &RotaryInput, poses: &[RotaryPose]) -> Result<IncrementalReport, SolveError> {
    let v = |x, y, z| Vec3 { x, y, z };
    let origin = v(0., 0., 0.);
    let x = v(1., 0., 0.);
    let z = v(0., 0., 1.);
    let y = v(0., 1., 0.);
    let entity = |id, translation, angle| Entity {
        id,
        geometry: Geometry::Rigid3 {
            pose: Pose3 {
                translation,
                rotation: Rotation3 {
                    vector: [0., 0., angle],
                },
            },
        },
    };
    let mut model = Model::default();
    model.entities.push(entity(0, origin, 0.));
    model.constraints.push(Constraint {
        id: 0,
        kind: Kind::Fixed { a: 0, sub: None },
        label: None,
    });
    for (i, p) in poses.iter().enumerate() {
        let center = v(p.center[0], p.center[1], 0.);
        let q = libm::remainder(p.angle, TAU);
        model.entities.push(entity(p.body, center, q));
        let kind = match input.shafts.get(i) {
            None => {
                // The guide is fixed by the input geometry, independently of
                // the computed roller/pawl position.
                let [cx, cy] = input.shafts[i - 1].center;
                let (offset, low) = match input.load {
                    Some(Load::Cam { cam, .. }) => (cam.offset, cam.min_height()?),
                    Some(Load::Ratchet { ratchet, .. }) => (0., ratchet.root_radius),
                    None => return Err(invalid("Missing guide geometry.")),
                };
                Kind::Prismatic {
                    a: 0,
                    b: p.body,
                    a_axis: Axis3 {
                        origin: v(cx + offset, cy + low, 0.),
                        direction: y,
                    },
                    b_axis: Axis3 {
                        origin,
                        direction: y,
                    },
                    a_ref: None,
                    b_ref: None,
                    roll: None,
                    drive: None,
                }
            }
            Some(shaft) => Kind::Revolute {
                a: 0,
                b: p.body,
                a_axis: Axis3 {
                    origin: v(shaft.center[0], shaft.center[1], 0.),
                    direction: z,
                },
                b_axis: Axis3 {
                    origin,
                    direction: z,
                },
                offset: None,
                a_ref: Some(x),
                b_ref: Some(x),
                drive: (i == 0).then_some(q),
            },
        };
        model.constraints.push(Constraint {
            id: p.body,
            kind,
            label: None,
        });
    }
    let input = TrackingInput {
        model,
        limits: vec![],
        welds: vec![],
    };
    let report = super::compile(&input, None)?.snapshot();
    for p in poses {
        let joint = report
            .joints
            .iter()
            .find(|j| j.constraint_id == p.body)
            .ok_or_else(|| invalid("Missing verified rotary coordinate."))?;
        let error = match p.lift {
            Some(lift) => joint.value - lift,
            None => libm::remainder(joint.value - libm::remainder(p.angle, TAU), TAU),
        };
        if !error.is_finite() || error.abs() > EPS {
            return Err(invalid("Rotary contact and joint coordinates disagree."));
        }
    }
    Ok(report)
}
