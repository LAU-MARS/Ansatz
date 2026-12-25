//! Continuous sweeps for rigid bodies. The solver keeps ownership of the
//! accepted pose, including welded parts and unwrapped joint coordinates.
#![no_std]
#![forbid(unsafe_code)]

extern crate alloc;
pub mod involute;
pub mod linear;
pub mod mesh;
pub mod profile;

use ansatz_core::{
    incremental::Coordinate,
    tracking::{MotionSession, TrackedReport, TrackingStop},
    SolveError,
};
use core::f64::consts::TAU;
use nalgebra::{Isometry3, Point3, Vector3};
use parry3d_f64::{
    query::{
        details::cast_shapes_support_map_support_map, PointQuery, ShapeCastOptions, ShapeCastStatus,
    },
    shape::{Cuboid, Cylinder},
};
use serde::{Deserialize, Serialize};

/// A coaxial cylindrical follower and an independent, stationary world box.
/// The base must be grounded and the screw must point along world +Y.
/// All distances are in the model's length unit.
#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ScrewGuard {
    /// Follower entity or a member welded to it.
    pub moving: u32,
    /// Host identifier for the external workpiece.
    pub obstacle: u32,
    pub center: [f64; 3],
    pub half_extents: [f64; 3],
    pub radius: f64,
    pub length: f64,
    /// World Y of the lower end of the cylinder at zero slide.
    pub front: f64,
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
pub struct Contact {
    pub moving: u32,
    pub obstacle: u32,
    /// Fraction of the travel after applying the joint limits.
    pub toi: f64,
    /// Witness on the stationary box in world coordinates.
    pub point: [f64; 3],
    /// Outward normal of the stationary box.
    pub normal: [f64; 3],
}

#[derive(Debug, Serialize)]
pub struct GuardedReport {
    pub motion: TrackedReport,
    pub contact: Option<Contact>,
}

fn invalid(reason: &str) -> SolveError {
    SolveError::InvalidModel {
        reason: reason.into(),
    }
}

impl ScrewGuard {
    /// Sweep the complete axial interval, even if both ends are clear.
    /// Rotation about the cylinder's own axis leaves its occupied set invariant.
    pub fn sweep(
        &self,
        axis_xz: [f64; 2],
        start: f64,
        end: f64,
    ) -> Result<Option<Contact>, SolveError> {
        let [x, z] = axis_xz;
        let dy = end - start;
        let bottom = self.front + start;
        let top = bottom + self.length;
        let [cx, cy, cz] = self.center;
        let [hx, hy, hz] = self.half_extents;
        if self.moving == self.obstacle
            || ![hx, hy, hz, self.radius, self.length]
                .iter()
                .all(|&v| v.is_finite() && v > 0.)
            || ![x - cx, z - cz, bottom - cy, top - cy, dy, cy - hy, cy + hy]
                .iter()
                .all(|v| v.is_finite())
            || !(self.front + end + self.length).is_finite()
            || top <= bottom
            || cy + hy <= cy - hy
        {
            return Err(invalid(
                "Expected distinct body IDs and finite, positive collision geometry.",
            ));
        }
        let pad = Cylinder::new(self.length * 0.5, self.radius);
        let stock = Cuboid::new(Vector3::from(self.half_extents));
        // The cross section does not change over the sweep. Check the actual
        // disk against the rectangle, including laterally offset corners.
        let axis = Point3::new(x - cx, 0., z - cz);
        let projected = stock.project_local_point(&axis, true).point;
        let offset = projected - axis;
        if !pad.contains_local_point(&Point3::from(offset)) {
            return Ok(None);
        }
        let lo = cy - hy;
        let hi = cy + hy;
        // Roundoff at a previously accepted touch must not lock the reverse
        // drive. A newly inserted obstacle in the interior is an input error.
        let eps = 64. * f64::EPSILON * (cy.abs() + hy + bottom.abs() + self.length).max(1.);
        if top > lo + eps && bottom < hi - eps {
            return Err(invalid(
                "Initial overlap: move the workpiece before driving.",
            ));
        }
        if dy == 0. || (dy > 0. && bottom >= hi - eps) || (dy < 0. && top <= lo + eps) {
            return Ok(None);
        }
        let (gap, face, normal) = if dy < 0. {
            (bottom - hi, hi, 1.)
        } else {
            (lo - top, lo, -1.)
        };
        // A flat patch has many equivalent witnesses. At zero separation GJK
        // may choose a different simplex on every retry. Keep the plane normal
        // and a reproducible witness, preferring the outer rim when covered.
        let rim = axis + Vector3::x() * self.radius;
        let p = if stock.contains_local_point(&rim) {
            rim
        } else {
            projected
        };
        let toi = if gap <= eps {
            0.
        } else if gap > dy.abs() {
            return Ok(None);
        } else {
            let relative = Isometry3::translation(x - cx, bottom - cy + pad.half_height, z - cz);
            let velocity = Vector3::new(0., dy, 0.);
            let hit = cast_shapes_support_map_support_map(
                &relative,
                &velocity,
                &stock,
                &pad,
                ShapeCastOptions::with_max_time_of_impact(1.),
            );
            match hit {
                Some(h)
                    if matches!(
                        h.status,
                        ShapeCastStatus::Converged | ShapeCastStatus::PenetratingOrWithinTargetDist
                    ) && (0.0..=1.0).contains(&h.time_of_impact) =>
                {
                    // Refine the planar witness when the cast rounds past the
                    // face. Never advance beyond the supporting plane.
                    h.time_of_impact.min(gap / dy.abs())
                }
                // GJK can miss a grazing or exact end hit. The two projected
                // footprints already overlap, so crossing this plane is exact.
                None => gap / dy.abs(),
                _ => return Err(invalid("Inconclusive continuous collision query.")),
            }
        };
        Ok(Some(Contact {
            moving: self.moving,
            obstacle: self.obstacle,
            toi,
            point: [cx + p.x, face, cz + p.z],
            normal: [0., normal, 0.],
        }))
    }
}

/// Clip the requested coordinate before starting the regular motion tracker.
/// Never commit a penetrating target and then try to rewind it.
pub fn drive_coordinate_guarded(
    session: &mut MotionSession,
    id: u32,
    channel: Coordinate,
    target: f64,
    guard: &ScrewGuard,
) -> Result<GuardedReport, SolveError> {
    let path = session.screw_travel(id, guard.moving, channel, target)?;
    let [dx, dy, dz] = path.direction;
    if dx.abs() > 1e-12 || dz.abs() > 1e-12 || dy <= 0. {
        return Err(invalid("The axial guard requires a world +Y screw."));
    }
    let hit = guard.sweep([path.origin[0], path.origin[2]], path.start, path.end)?;
    let goal = match hit {
        None => target,
        Some(c) if c.toi == 0. => session.coordinate_value(id, channel)?,
        Some(c) if c.toi == 1. => target,
        Some(c) => {
            let slide = path.start + c.toi * (path.end - path.start);
            if channel == Coordinate::Rotation {
                (slide / path.lead) * TAU
            } else {
                slide
            }
        }
    };
    let mut motion = session.drive_coordinate(id, channel, goal)?;
    motion.requested = target;
    let contact = hit.filter(|_| motion.reached);
    if contact.is_some() && goal != target {
        motion.reached = false;
        motion.stopped = Some(TrackingStop::Collision);
    }
    Ok(GuardedReport { motion, contact })
}
