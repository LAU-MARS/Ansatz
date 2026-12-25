//! Planar contact geometry for rotors and translating followers.
//!
//! The shaft is at the origin and positive angles rotate counterclockwise.
//! The follower travels parallel to +Y. These queries return the geometric
//! lower bound on its height. A motion policy decides whether to follow a
//! receding boundary, stay in place or stop at a travel limit.

use super::invalid;
use alloc::{vec, vec::Vec};
use ansatz_core::SolveError;
use core::f64::consts::{PI, TAU};
use serde::{Deserialize, Serialize};

/// Upper contact on the rotor. The follower reference is the roller center
/// on a cam and the bottom corner of the chisel on a ratchet.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Sample {
    pub height: f64,
    pub point: [f64; 2],
    /// Unit normal from rotor into follower.
    pub normal: [f64; 2],
}

/// An eccentric disk and a circular follower. At zero the disk center is
/// (0, -eccentricity) and the roller center is (offset, height).
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct Cam {
    pub radius: f64,
    pub eccentricity: f64,
    pub roller_radius: f64,
    pub offset: f64,
}

/// Straight tooth ramps separated by radial locking shoulders.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct Ratchet {
    pub teeth: u32,
    pub root_radius: f64,
    pub tip_radius: f64,
}

const MAX_CYCLES: f64 = 4_294_967_296.;

fn positive_length(x: f64) -> bool {
    (1e-30..=1e30).contains(&x)
}

fn angle_in_range(angle: f64, period: f64) -> Result<(), SolveError> {
    if angle.abs() <= MAX_CYCLES * period {
        Ok(())
    } else {
        Err(invalid(
            "Expected a finite angle within 2^32 profile periods.",
        ))
    }
}

// Upper intersection of the line x and the circle at the origin. Factoring
// the square difference retains precision for guides near the tangent.
fn ordinate(radius: f64, x: f64) -> f64 {
    libm::sqrt((radius - x) * (radius + x))
}

// First occurrence of a phase on a directed closed interval. A few ulps
// allow a boundary returned by this same API to be used as the next start.
fn first_phase(start: f64, target: f64, phase: f64) -> Option<f64> {
    let sign = (target - start).signum();
    let k = libm::round((start - phase) / TAU);
    let mut hit = phase + k * TAU;
    let near = |a: f64, b: f64| (a - b).abs() <= 8. * f64::EPSILON * a.abs().max(TAU);
    if near(start, hit) {
        return Some(start);
    }
    if sign * (hit - start) < 0. {
        hit = phase + (k + sign) * TAU;
    }
    if near(target, hit) {
        return Some(target);
    }
    (sign * (target - hit) > 0.).then_some(hit)
}

impl Cam {
    fn validate(&self) -> Result<(), SolveError> {
        let span = self.radius + self.roller_radius;
        if !positive_length(self.radius)
            || !positive_length(self.roller_radius)
            || !(0. ..self.radius).contains(&self.eccentricity)
            || !self.offset.is_finite()
            || self.offset.abs() + self.eccentricity >= span
            || self.offset.abs() >= span - self.eccentricity
        {
            return Err(invalid(
                "Expected positive disk and roller radii, the shaft inside the disk and a guide intersecting the inflated disk throughout a turn.",
            ));
        }
        Ok(())
    }

    /// Intersect the guide with the disk inflated by the roller radius.
    /// Project back to the disk surface to get the common contact point.
    pub fn sample(&self, angle: f64) -> Result<Sample, SolveError> {
        self.validate()?;
        angle_in_range(angle, TAU)?;
        let cx = self.eccentricity * libm::sin(angle);
        let cy = -self.eccentricity * libm::cos(angle);
        let span = self.radius + self.roller_radius;
        let dx = self.offset - cx;
        let dy = ordinate(span, dx);
        let normal = [dx / span, dy / span];
        Ok(Sample {
            height: cy + dy,
            point: [cx + self.radius * normal[0], cy + self.radius * normal[1]],
            normal,
        })
    }

    /// Counterclockwise perimeter of the eccentric disk in the shaft frame.
    /// Rendering samples do not enter the contact calculation.
    pub fn outline(&self) -> Result<Vec<[f64; 2]>, SolveError> {
        self.validate()?;
        Ok((0..192)
            .map(|i| {
                let a = TAU * f64::from(i) / 192.;
                [
                    self.radius * libm::cos(a),
                    self.radius * libm::sin(a) - self.eccentricity,
                ]
            })
            .collect())
    }

    /// At both extrema the shaft, disk center and roller center are collinear.
    pub fn min_height(&self) -> Result<f64, SolveError> {
        self.validate()?;
        Ok(ordinate(
            self.radius + self.roller_radius - self.eccentricity,
            self.offset,
        ))
    }

    pub fn max_height(&self) -> Result<f64, SolveError> {
        self.validate()?;
        Ok(ordinate(
            self.radius + self.roller_radius + self.eccentricity,
            self.offset,
        ))
    }

    /// One angle of maximum lift, in [0, 2π). All angles maximize a concentric disk.
    pub fn peak_angle(&self) -> Result<f64, SolveError> {
        self.validate()?;
        Ok(PI - libm::asin(self.offset / (self.radius + self.roller_radius + self.eccentricity)))
    }

    /// Largest required height over an unwrapped drive, including both ends.
    pub fn peak(&self, start: f64, target: f64) -> Result<f64, SolveError> {
        let a = self.sample(start)?;
        let b = self.sample(target)?;
        if first_phase(start, target, self.peak_angle()?).is_some() {
            self.max_height()
        } else {
            Ok(a.height.max(b.height))
        }
    }

    /// First angle at which further travel would push a roller above an
    /// absolute upper stop. Ending at the boundary or grazing a maximum is
    /// allowed. The search spans complete revolutions in either direction.
    pub fn first_limit(
        &self,
        start: f64,
        target: f64,
        limit: f64,
    ) -> Result<Option<f64>, SolveError> {
        if !limit.is_finite() {
            return Err(invalid("Expected a finite roller height limit."));
        }
        self.validate()?;
        angle_in_range(start, TAU)?;
        angle_in_range(target, TAU)?;
        if limit >= self.max_height()? {
            return Ok(None);
        }
        if limit <= self.min_height()? {
            if start == target && self.sample(start)?.height <= limit {
                return Ok(None);
            }
            return Ok(Some(start));
        }
        // At the stop P=(offset,limit), distance(P,disk center) = span.
        // The forbidden arc is centered on the direction from shaft to P.
        // The cosine rule gives both entry angles without time stepping.
        let span = self.radius + self.roller_radius;
        let e = self.eccentricity;
        let d = libm::hypot(self.offset, limit);
        let cosine = ((d - span) * (d + span) + e * e) / (2. * e * d);
        let half = libm::acos(cosine.clamp(-1., 1.));
        let center = PI - libm::atan2(self.offset, limit);
        // Compare in angle space. Re-evaluating a large unwrapped stop via
        // sin/cos can put the roller a few ulps above the limit on retreat.
        let nearest = center + libm::round((start - center) / TAU) * TAU;
        if (start - nearest).abs() + 8. * f64::EPSILON * start.abs().max(TAU) < half {
            return Ok(Some(start));
        }
        let entry = center - (target - start).signum() * half;
        Ok(first_phase(start, target, entry).filter(|&a| a != target))
    }
}

impl Ratchet {
    fn validate(&self) -> Result<(), SolveError> {
        if !(5..=512).contains(&self.teeth)
            || !positive_length(self.root_radius)
            || !positive_length(self.tip_radius)
            || self.tip_radius * libm::cos(self.pitch()) < self.root_radius
        {
            return Err(invalid(
                "Expected 5 to 512 teeth and positive radii with tip_radius * cos(pitch) >= root_radius for a rising straight ramp.",
            ));
        }
        Ok(())
    }

    /// Angle between adjacent locking shoulders of a valid wheel.
    pub fn pitch(&self) -> f64 {
        TAU / f64::from(self.teeth)
    }

    fn phase(&self, angle: f64) -> Result<(i64, f64), SolveError> {
        self.validate()?;
        let pitch = self.pitch();
        angle_in_range(angle, pitch)?;
        let q = angle / pitch;
        let nearest = libm::round(q);
        if (angle - nearest * pitch).abs() <= 4. * f64::EPSILON * angle.abs().max(pitch) {
            // A shoulder belongs to the new tooth after the pawl drops.
            return Ok((nearest as i64, 0.));
        }
        let index = libm::floor(q);
        Ok((index as i64, angle - index * pitch))
    }

    /// Signed tooth index since zero. For reverse motion the first blocking
    /// angle is the current station multiplied by the pitch.
    pub fn station(&self, angle: f64) -> Result<i64, SolveError> {
        Ok(self.phase(angle)?.0)
    }

    /// Intersect x=0 with the rotated chord between this root and the
    /// approaching tip. A positive rotation raises the chisel until the tip
    /// passes its left edge, at which point it seats on the following root.
    pub fn sample(&self, angle: f64) -> Result<Sample, SolveError> {
        let (_, t) = self.phase(angle)?;
        let p = self.pitch();
        let r = self.root_radius;
        let tip = self.tip_radius;
        let dx = tip * libm::sin(p - t) + r * libm::sin(t);
        let dy = tip * libm::cos(p - t) - r * libm::cos(t);
        let length = libm::hypot(dx, dy);
        let height = if t == 0. {
            r
        } else {
            r * tip * libm::sin(p) / dx
        };
        Ok(Sample {
            height,
            point: [0., height],
            normal: [-dy / length, dx / length],
        })
    }

    /// Witness on the common vertical faces of the pawl and the locked
    /// tooth. The shoulder normal is horizontal and cannot lift the pawl.
    pub fn lock(&self, angle: f64) -> Result<Sample, SolveError> {
        let (_, t) = self.phase(angle)?;
        if t != 0. {
            return Err(invalid(
                "A reverse lock requires a tooth shoulder at the pawl.",
            ));
        }
        Ok(Sample {
            height: self.root_radius,
            point: [0., (self.root_radius + self.tip_radius) * 0.5],
            normal: [1., 0.],
        })
    }

    /// Counterclockwise sawtooth wheel with a radial shoulder along +Y.
    pub fn outline(&self) -> Result<Vec<[f64; 2]>, SolveError> {
        self.validate()?;
        let mut points = Vec::with_capacity(2 * self.teeth as usize);
        for tooth in 0..self.teeth {
            let angle = f64::from(tooth) * self.pitch();
            let direction = [-libm::sin(angle), libm::cos(angle)];
            for radius in [self.root_radius, self.tip_radius] {
                points.push(direction.map(|d| radius * d));
            }
        }
        Ok(points)
    }

    /// Counterclockwise chisel relative to its bottom left corner. Its lower
    /// bevel is steeper than the largest chord slope, attained at the tip.
    /// The ramp therefore supports only the corner throughout forward motion.
    pub fn pawl_outline(&self) -> Result<Vec<[f64; 2]>, SolveError> {
        self.validate()?;
        let p = self.pitch();
        let width = 0.6 * self.root_radius * libm::sin(p);
        let rise = self.tip_radius - self.root_radius * libm::cos(p);
        let length = rise + 1.5 * width;
        Ok(vec![[0., 0.], [width, rise], [width, length], [0., length]])
    }
}
