//! Assembly-level two-sided triangle surfaces. BVHs stay in body coordinates.
//! A guard certifies short swept intervals, requesting fresh *solved* midpoints
//! whenever a separation cannot be proved (including a mid-interval crossing).
mod sweep;

use super::invalid;
use alloc::{
    collections::{BTreeMap, BTreeSet},
    format,
    vec::Vec,
};
use ansatz_core::{
    incremental::{Coordinate, IncrementalReport},
    tracking::{MotionSession, TrackedReport, TrackingInput, TrackingStop},
    SolveError, SolveOutcome,
};
use nalgebra::Point3;
use parry3d_f64::shape::TriMesh;
use serde::{Deserialize, Serialize};
use sweep::Sweep;

/// Indexed triangles in the local frame of one rigid body. Concatenate disconnected
/// shells of the same part before submitting them.
#[derive(Debug, Clone, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Mesh {
    pub entity: u32,
    pub positions: Vec<f64>,
    pub indices: Vec<u32>,
}

#[derive(Debug, Clone, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct MeshGuard {
    pub meshes: Vec<Mesh>,
    /// Intentional contacts. Welded pairs are already filtered.
    #[serde(default)]
    pub exclude: Vec<[u32; 2]>,
    /// Minimum surface separation in model units, including zero for touch.
    pub clearance: f64,
}

#[derive(Debug, Clone, Serialize)]
pub struct MeshContact {
    pub pair: [u32; 2],
    /// Zero-based faces in the two submitted index buffers.
    pub triangles: [u32; 2],
    /// Midpoint of the nearest witnesses at the last accepted pose.
    pub point: [f64; 3],
    /// World direction from the first witness to the second.
    pub normal: [f64; 3],
    pub gap: f64,
}

#[derive(Default, Debug, Clone, Serialize)]
pub struct MeshStats {
    pub pairs: usize,
    pub excluded: usize,
    /// Counts include all trials, including rejected intervals.
    pub candidates: u64,
    pub triangle_tests: u64,
}

#[derive(Debug, Serialize)]
pub struct MeshReport {
    pub motion: TrackedReport,
    pub contact: Option<MeshContact>,
    pub stats: MeshStats,
}

struct Body {
    id: u32,
    index: usize,
    group: usize,
    shape: TriMesh,
}

impl Mesh {
    fn build(self, index: usize, group: usize) -> Result<Body, SolveError> {
        let id = self.entity;
        let malformed = || {
            invalid(&format!(
                "Invalid vertex or triangle buffer for entity {id}."
            ))
        };
        // Leave headroom for squared cross products in triangle queries.
        if self.positions.is_empty()
            || self.positions.len() % 3 != 0
            || self.indices.is_empty()
            || self.indices.len() % 3 != 0
            || self
                .positions
                .iter()
                .any(|x| !x.is_finite() || x.abs() > 1e30)
        {
            return Err(malformed());
        }
        let vertices: Vec<_> = self
            .positions
            .chunks_exact(3)
            .map(Point3::from_slice)
            .collect();
        let mut triangles = Vec::with_capacity(self.indices.len() / 3);
        for f in self.indices.chunks_exact(3) {
            let [a, b, c] = [f[0], f[1], f[2]];
            if a.max(b).max(c) as usize >= vertices.len() {
                return Err(malformed());
            }
            let [p, q, r] = [a, b, c].map(|i| vertices[i as usize]);
            if (q - p).cross(&(r - p)).norm_squared() == 0. {
                return Err(invalid(&format!(
                    "Degenerate triangle {} for entity {id}.",
                    triangles.len()
                )));
            }
            triangles.push([a, b, c]);
        }
        let shape = TriMesh::new(vertices, triangles).map_err(|_| malformed())?;
        Ok(Body {
            id,
            index,
            group,
            shape,
        })
    }
}

struct Geometry {
    bodies: Vec<Body>,
    exclude: BTreeSet<[u32; 2]>,
    counts: MeshStats,
    clearance: f64,
}

impl Geometry {
    fn check(
        &self,
        from: &IncrementalReport,
        to: &IncrementalReport,
        max_angle: Option<f64>,
        stats: &mut MeshStats,
    ) -> Option<MeshContact> {
        let mut sweeps: Vec<_> = self
            .bodies
            .iter()
            .map(|body| {
                Sweep::new(
                    body,
                    &from.entities[body.index],
                    &to.entities[body.index],
                    max_angle.unwrap_or(0.),
                )
            })
            .collect();
        // Sweep and prune on the swept X extents. Avoid a quadratic pair
        // cache, including for large rigid subassemblies. ID breaks ties.
        sweeps.sort_unstable_by(|a, b| {
            a.bounds
                .mins
                .x
                .total_cmp(&b.bounds.mins.x)
                .then(a.body.id.cmp(&b.body.id))
        });
        for (i, left) in sweeps.iter().enumerate() {
            for right in &sweeps[i + 1..] {
                if right.bounds.mins.x > left.bounds.maxs.x + self.clearance {
                    break;
                }
                if (max_angle.is_some() && !left.changed && !right.changed)
                    || left.body.group == right.body.group
                {
                    continue;
                }
                let (a, b) = if left.body.id < right.body.id {
                    (left, right)
                } else {
                    (right, left)
                };
                if !self.exclude.contains(&[a.body.id, b.body.id]) {
                    if let Some(hit) = a.check(b, self.clearance, stats) {
                        return Some(hit);
                    }
                }
            }
        }
        None
    }
}

/// Owns the tracker so an unguarded edit cannot invalidate the safe starting pose.
/// Only entities with a supplied mesh participate. A pre-existing contact must be
/// resolved or explicitly excluded before the first drive.
pub struct MeshMotionSession {
    tracker: MotionSession,
    geometry: Geometry,
}

impl MeshMotionSession {
    pub fn compile(input: TrackingInput, mut guard: MeshGuard) -> Result<Self, SolveError> {
        if !guard.clearance.is_finite() || guard.clearance < 0. || guard.meshes.len() < 2 {
            return Err(invalid(
                "Expected at least two meshes and a finite non-negative clearance.",
            ));
        }
        let tracker = MotionSession::compile(input)?;
        let initial = tracker.snapshot();
        if initial.outcome != SolveOutcome::Converged {
            return Err(invalid("Expected a converged initial assembly."));
        }
        guard.meshes.sort_unstable_by_key(|m| m.entity);
        let entities: BTreeMap<_, _> = initial
            .entities
            .iter()
            .zip(tracker.weld_groups())
            .enumerate()
            .map(|(i, (e, g))| (e.id, (i, g)))
            .collect();
        let mut groups = BTreeMap::new();
        let mut sizes = BTreeMap::new();
        let mut counts = MeshStats::default();
        let mut bodies = Vec::new();
        for mesh in guard.meshes {
            let &(index, group) = entities
                .get(&mesh.entity)
                .ok_or_else(|| invalid("Unknown mesh entity."))?;
            let body = mesh.build(index, group)?;
            if groups.insert(body.id, body.group).is_some() {
                return Err(invalid("Duplicate mesh entity."));
            }
            let size = sizes.entry(body.group).or_insert(0usize);
            counts.excluded = counts
                .excluded
                .checked_add(*size)
                .ok_or_else(|| invalid("Too many welded mesh pairs."))?;
            counts.pairs = counts
                .pairs
                .checked_add(bodies.len() - *size)
                .ok_or_else(|| invalid("Too many mesh pairs."))?;
            *size += 1;
            bodies.push(body);
        }
        let mut exclude = BTreeSet::new();
        for [i, j] in guard.exclude {
            if i == j || !groups.contains_key(&i) || !groups.contains_key(&j) {
                return Err(invalid(
                    "Exclusion must reference two distinct mesh entities.",
                ));
            }
            if groups[&i] != groups[&j] && exclude.insert([i.min(j), i.max(j)]) {
                counts.pairs -= 1;
                counts.excluded += 1;
            }
        }
        let geometry = Geometry {
            bodies,
            exclude,
            counts,
            clearance: guard.clearance,
        };
        if let Some(hit) = geometry.check(&initial, &initial, None, &mut MeshStats::default()) {
            return Err(invalid(&format!(
                "Initial mesh contact between entities {} and {}. Check the assembly or declare an intentional exclusion.",
                hit.pair[0], hit.pair[1]
            )));
        }
        Ok(Self { tracker, geometry })
    }

    pub fn snapshot(&self) -> IncrementalReport {
        self.tracker.snapshot()
    }

    pub fn drive(
        &mut self,
        id: u32,
        channel: Option<Coordinate>,
        target: f64,
    ) -> Result<MeshReport, SolveError> {
        let mut stats = self.geometry.counts.clone();
        let mut contact = None;
        let motion = self
            .tracker
            .drive_guarded(id, channel, target, |from, to, max_angle| {
                contact = self.geometry.check(from, to, Some(max_angle), &mut stats);
                contact.is_none()
            })?;
        if motion.stopped != Some(TrackingStop::Collision) {
            contact = None;
        }
        Ok(MeshReport {
            motion,
            contact,
            stats,
        })
    }
}
