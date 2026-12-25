//! Continuous box queries for constant-orientation, linear translations.
//! The fifteen separating axes stay fixed for the whole interval. Projecting
//! relative travel onto each one gives an entry and an exit time directly.

use super::invalid;
use alloc::format;
use ansatz_core::{so3::rotation, Entity, Geometry, SolveError};
use nalgebra::{Matrix3, Vector3};
use serde::{Deserialize, Serialize};

type V = Vector3<f64>;
const ROUND: f64 = 32. * f64::EPSILON;

/// A solid box aligned with the local coordinate axes of a rigid body.
/// Box, pose and translation components must be finite and at most 1e30
/// in absolute value.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct BoxShape {
    pub entity: u32,
    /// Offset from the body origin, in body coordinates.
    pub center: [f64; 3],
    /// Positive half lengths along local X, Y and Z.
    pub half_extents: [f64; 3],
}

/// Box at the beginning of a translation.
#[derive(Clone, Copy, Debug)]
pub struct WorldBox {
    entity: u32,
    center: V,
    axes: [V; 3],
    half: V,
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct Hit {
    /// Fraction of the two requested translations at first contact.
    pub toi: f64,
    /// Unit world direction from the first box towards the second.
    pub normal: [f64; 3],
    /// A world-space witness in the contact patch at impact.
    pub point: [f64; 3],
    /// Signed separation along the normal at the start of the sweep.
    pub gap: f64,
}

/// Contact interval without computing a witness. All times are fractions
/// of the supplied translations. An immediate departure has exit = 0.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SweepInterval {
    pub toi: f64,
    pub exit: f64,
    pub normal: [f64; 3],
    pub gap: f64,
}

// Match the numeric range of the triangle geometry in this crate.
fn bounded(v: &[f64; 3]) -> bool {
    v.iter().all(|x| x.abs() <= 1e30)
}

#[derive(Clone, Copy)]
struct Plane {
    normal: V,
    gap: f64,
    speed: f64,
}

struct Interval {
    plane: Plane,
    entry: f64,
    exit: f64,
    padding: f64,
}

impl WorldBox {
    pub fn new(shape: &BoxShape, body: &Entity) -> Result<Self, SolveError> {
        let Geometry::Rigid3 { pose } = body.geometry else {
            return Err(invalid("A collision box requires a rigid3 entity."));
        };
        let t = pose.translation;
        if body.id != shape.entity
            || !bounded(&[t.x, t.y, t.z])
            || !bounded(&pose.rotation.vector)
            || !bounded(&shape.center)
            || !bounded(&shape.half_extents)
            || shape.half_extents.iter().any(|&h| h <= 0.)
        {
            return Err(invalid(
                "Expected matching entity, bounded finite box geometry and positive half extents.",
            ));
        }
        let rows = rotation(pose.rotation.vector);
        let r = Matrix3::from_fn(|i, j| rows[i][j]);
        Ok(Self {
            entity: body.id,
            center: V::new(t.x, t.y, t.z) + r * V::from(shape.center),
            axes: core::array::from_fn(|i| r.column(i).into_owned()),
            half: shape.half_extents.into(),
        })
    }

    /// First impact, including an initial touch within positive `tolerance`
    /// even when separating. A grazing pass through an edge or along a face
    /// does not block travel. An exact first touch at the endpoint is reported.
    /// A pre-existing penetration beyond tolerance is an invalid model.
    pub fn sweep(
        &self,
        other: &Self,
        delta_a: [f64; 3],
        delta_b: [f64; 3],
        tolerance: f64,
    ) -> Result<Option<Hit>, SolveError> {
        let Some(interval) = self.interval(other, delta_a, delta_b, tolerance)? else {
            return Ok(None);
        };
        let toi = interval.entry;
        let a = self.center + V::from(delta_a) * toi;
        let relative = (V::from(delta_b) - V::from(delta_a)) * toi;
        let offset = other.center - self.center + relative;
        let plane = interval.plane;
        let margin = 2. * ROUND * offset.amax().max(relative.amax());
        let point = self.witness(other, offset, plane.normal, margin + interval.padding)?;
        Ok(Some(Hit {
            toi,
            gap: plane.gap,
            normal: plane.normal.into(),
            point: (a + point).into(),
        }))
    }

    /// Entry and departure clipped to the requested translation. Use this
    /// for repeated contact rate trials that do not need a world point.
    pub fn sweep_interval(
        &self,
        other: &Self,
        delta_a: [f64; 3],
        delta_b: [f64; 3],
        tolerance: f64,
    ) -> Result<Option<SweepInterval>, SolveError> {
        Ok(self
            .interval(other, delta_a, delta_b, tolerance)?
            .map(|i| SweepInterval {
                toi: i.entry,
                exit: i.exit.clamp(0., 1.),
                normal: i.plane.normal.into(),
                gap: i.plane.gap,
            }))
    }

    /// For an initial touch, return the fraction at which contact breaks
    /// before the end of the translations. Outward motion releases at zero.
    /// Returns `None` if initially clear or still touching at the endpoint.
    pub fn exit(
        &self,
        other: &Self,
        delta_a: [f64; 3],
        delta_b: [f64; 3],
        tolerance: f64,
    ) -> Result<Option<f64>, SolveError> {
        Ok(self
            .interval(other, delta_a, delta_b, tolerance)?
            .filter(|i| i.entry == 0. && i.exit < 1.)
            .map(|i| i.exit))
    }

    fn radius(&self, axis: V) -> f64 {
        let projections = self.axes.map(|u| u.dot(&axis).abs());
        self.half.dot(&V::from(projections))
    }

    fn interval(
        &self,
        other: &Self,
        delta_a: [f64; 3],
        delta_b: [f64; 3],
        tolerance: f64,
    ) -> Result<Option<Interval>, SolveError> {
        if self.entity == other.entity
            || !bounded(&delta_a)
            || !bounded(&delta_b)
            || !tolerance.is_finite()
            || tolerance <= 0.
        {
            return Err(invalid(
                "Expected distinct boxes, bounded finite translations and a positive finite tolerance.",
            ));
        }
        let offset = other.center - self.center;
        let travel = V::from(delta_b) - V::from(delta_a);
        let speed_eps = (ROUND * travel.amax()).min(tolerance);
        let mut touch: Option<Plane> = None;
        let mut entering = None;
        let mut entry = 0.;
        let mut exit = f64::INFINITY;
        let mut exit_normal = V::zeros();
        let mut grazing = false;
        let mut largest_gap = f64::NEG_INFINITY;
        let crosses = self
            .axes
            .iter()
            .flat_map(|a| other.axes.iter().map(move |b| a.cross(b)));
        for axis in self.axes.into_iter().chain(other.axes).chain(crosses) {
            let Some(mut normal) = axis.try_normalize(0.) else {
                continue; // parallel edges
            };
            let distance = offset.dot(&normal);
            if distance < 0. {
                normal = -normal;
            }
            let distance = distance.abs();
            let radius = self.radius(normal) + other.radius(normal);
            let gap = distance - radius;
            let mut speed = travel.dot(&normal);
            // Projected tangential motion can have roundoff in a rotated frame.
            if speed.abs() <= speed_eps {
                speed = 0.;
            }
            if gap > tolerance && speed >= 0. {
                return Ok(None); // this plane separates the entire sweep
            }
            let plane = Plane { normal, gap, speed };
            largest_gap = largest_gap.max(gap);
            if gap >= -tolerance && touch.as_ref().map_or(true, |t| speed > t.speed) {
                // At an edge, any tangent or separating plane permits release.
                touch = Some(plane);
            }

            // Intersect the time intervals |distance + speed*t| <= radius.
            let (end, outward) = if speed < 0. {
                let start = gap / -speed;
                if start > entry {
                    entry = start;
                    entering = Some(plane);
                }
                ((distance + radius) / -speed, -normal)
            } else if speed > 0. {
                (-gap / speed, normal)
            } else {
                let scale = radius + offset.abs().dot(&normal.abs());
                if gap.abs() <= (ROUND * scale).min(tolerance) {
                    grazing = true;
                } else if gap > 0. {
                    // A small positive gap still counts as an initial touch.
                    entry = f64::INFINITY;
                }
                continue;
            };
            if end < exit {
                exit = end;
                exit_normal = outward;
            }
        }
        // Independently projected edges can reach a common corner or the
        // endpoint a few ulps apart. Bound any time tie in length units too.
        let time_eps = ROUND.min(tolerance / travel.amax());
        if (exit - 1.).abs() <= time_eps {
            exit = 1.;
        }
        if largest_gap <= tolerance {
            let plane = touch.ok_or_else(|| {
                invalid(&format!(
                    "Initial box overlap between entities {} and {} exceeds tolerance.",
                    self.entity, other.entity
                ))
            })?;
            return Ok(Some(Interval {
                exit: if plane.speed > 0. { 0. } else { exit },
                plane,
                entry: 0.,
                padding: largest_gap.max(0.),
            }));
        }
        if (entry - 1.).abs() <= time_eps {
            entry = 1.;
        }
        let Some(plane) = entering else {
            return Ok(None);
        };
        // Opposite faces of a very thin box can also be crossed within
        // a few ulps. Only a tie between different axes is a corner graze.
        let corner =
            exit - entry <= time_eps * entry && plane.normal.dot(&exit_normal) > -1. + ROUND;
        if entry > 1. || exit < entry || (entry < 1. && (grazing || corner)) {
            return Ok(None);
        }
        Ok(Some(Interval {
            plane,
            entry,
            exit,
            padding: 0.,
        }))
    }

    // Clip each box's edges against the other. Their union includes the
    // vertices of every contact patch, including skew edge-edge contacts.
    // Averaging gives a stable point on a broad patch. Padding affects only
    // the witness and never advances the time of impact.
    fn witness(&self, other: &Self, offset: V, normal: V, margin: f64) -> Result<V, SolveError> {
        let mut sum = V::zeros();
        let mut count = 0;
        for (a, b, origin, target) in [
            (self, other, V::zeros(), offset),
            (other, self, offset, V::zeros()),
        ] {
            for i in 0..3 {
                let j = (i + 1) % 3;
                let k = (i + 2) % 3;
                let dir = a.axes[i];
                for u in [-a.half[j], a.half[j]] {
                    for v in [-a.half[k], a.half[k]] {
                        let center = origin + a.axes[j] * u + a.axes[k] * v;
                        if let Some(t) = b.clip(center - target, dir, a.half[i], margin) {
                            sum += center + dir * t;
                            count += 1;
                        }
                    }
                }
            }
        }
        if count == 0 {
            return Err(invalid("Unable to resolve a box contact witness."));
        }
        let p = sum / f64::from(count);
        let plane = (self.radius(normal) + offset.dot(&normal) - other.radius(normal)) * 0.5;
        Ok(p + normal * (plane - p.dot(&normal)))
    }

    fn clip(&self, offset: V, dir: V, half: f64, margin: f64) -> Option<f64> {
        let (mut lo, mut hi) = (-half, half);
        for (axis, extent) in self.axes.iter().zip(self.half.iter()) {
            let x = axis.dot(&offset);
            let v = axis.dot(&dir);
            let r = extent + margin;
            if v == 0. {
                if x.abs() > r {
                    return None;
                }
            } else {
                let a = (-r - x) / v;
                let b = (r - x) / v;
                lo = lo.max(a.min(b));
                hi = hi.min(a.max(b));
                if lo > hi {
                    return None;
                }
            }
        }
        Some((lo + hi) * 0.5)
    }
}
