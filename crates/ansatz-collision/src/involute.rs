//! Analytic involute flank contact for a pair of parallel external spur gears.
//! Angles are positive counterclockwise. All distances share the module's unit.

use super::invalid;
use alloc::vec::Vec;
use ansatz_core::SolveError;
use core::f64::consts::{PI, TAU};
use serde::{Deserialize, Serialize};

/// Standard full-depth radial teeth, zero profile shift and no helix.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct SpurGear {
    pub teeth: u32,
    pub module: f64,
    /// Reference transverse pressure angle in radians.
    pub pressure_angle: f64,
    /// Total reduction of one tooth's circular thickness at the reference pitch.
    pub thinning: f64,
}

/// World-space witness on the active line of action. IDs start at the tooth
/// centered on local +X and increase counterclockwise.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct FlankContact {
    pub point: [f64; 2],
    /// Unit common normal oriented from gear A towards gear B.
    pub normal: [f64; 2],
    /// Signed distance along this normal. A negative value means overlap.
    pub gap: f64,
    pub tooth_a: u32,
    pub tooth_b: u32,
}

// Standard rack addendum m, dedendum 1.25 m. Keep the analytic flank
// separate from tessellation so that resolution cannot change contact.
#[derive(Debug, Clone, Copy)]
struct Profile {
    teeth: i64,
    base: f64,
    root: f64,
    tip: f64,
    half_base: f64,
    min_roll: f64,
    max_roll: f64,
}

impl SpurGear {
    fn profile(&self) -> Result<Profile, SolveError> {
        let z = f64::from(self.teeth);
        let m = self.module;
        let alpha = self.pressure_angle;
        if !(8..=512).contains(&self.teeth)
            || !(1e-9..=1e12).contains(&m)
            || !(0. < alpha && alpha < PI * 0.5)
            || !(0.0..m * PI * 0.5).contains(&self.thinning)
        {
            return Err(invalid("Expected 8 to 512 teeth, module in [1e-9, 1e12], a pressure angle in (0, π/2) and nonnegative thinning below half the circular pitch."));
        }
        // The unshifted generating rack must not cut back the working flank.
        let sin = libm::sin(alpha);
        if z * sin * sin < 2. {
            return Err(invalid(
                "This unshifted tooth count and pressure angle require undercut.",
            ));
        }
        let pitch = 0.5 * z * m;
        let base = pitch * libm::cos(alpha);
        let root = pitch - 1.25 * m;
        let tip = pitch + m;
        let roll = |r: f64| libm::sqrt(((r - base) * (r + base)).max(0.));
        let profile = Profile {
            teeth: i64::from(self.teeth),
            base,
            root,
            tip,
            half_base: (PI * m * 0.5 - self.thinning) / (2. * pitch) + libm::tan(alpha) - alpha,
            min_roll: roll(root),
            max_roll: roll(tip),
        };
        if profile.half(profile.max_roll) <= 0. || profile.half(profile.min_roll) >= PI / z {
            return Err(invalid(
                "Expected distinct involute flanks with positive tip and root lands.",
            ));
        }
        Ok(profile)
    }

    /// Counterclockwise local XY outline with tooth zero centered on +X.
    /// The outline closes implicitly. Below the base circle, radial segments
    /// connect to the root circle without a manufacturing fillet.
    pub fn outline(&self) -> Result<Vec<[f64; 2]>, SolveError> {
        const FLANK: usize = 32;
        const LAND: usize = 8;
        let p = self.profile()?;
        let step = TAU / f64::from(self.teeth);
        let tip_angle = p.half(p.max_roll);
        let root_angle = p.half(p.min_roll);
        let mut points = Vec::new();
        let mut polar = |r: f64, a: f64| {
            points.push([r * libm::cos(a), r * libm::sin(a)]);
        };
        let roll = |i: usize| p.min_roll + (p.max_roll - p.min_roll) * (i as f64 / FLANK as f64);
        for tooth in 0..self.teeth {
            let axis = f64::from(tooth) * step;
            if p.root < p.base {
                polar(p.root, axis - root_angle);
            }
            for i in 0..FLANK {
                let l = roll(i);
                polar(libm::hypot(p.base, l), axis - p.half(l));
            }
            for i in 0..=LAND {
                polar(p.tip, axis + tip_angle * (2. * i as f64 / LAND as f64 - 1.));
            }
            for i in (0..FLANK).rev() {
                let l = roll(i);
                polar(libm::hypot(p.base, l), axis + p.half(l));
            }
            if p.root < p.base {
                polar(p.root, axis + root_angle);
            }
            for i in 1..LAND {
                polar(
                    p.root,
                    axis + root_angle + (step - 2. * root_angle) * i as f64 / LAND as f64,
                );
            }
        }
        Ok(points)
    }
}

impl Profile {
    // Angular half thickness at the end of an unwound base-circle string.
    fn half(&self, roll: f64) -> f64 {
        let u = roll / self.base;
        self.half_base - (u - libm::atan(u))
    }

    fn cycles(&self, angle: f64) -> f64 {
        angle * self.teeth as f64 / TAU
    }
}

/// Continuous meshing branch of two external spur gears in the XY plane.
/// This pair admits backlash. Moving within the interval exerts no drive.
#[derive(Debug, Clone)]
pub struct Mesh {
    a: Profile,
    b: Profile,
    initial: [f64; 2],
    branch: i64,
    azimuth: f64,
    pitch_point: [f64; 2],
    pressure: f64,
    pitch: f64,
    path: [f64; 2],
    half_tooth_a: f64,
    half_gap: f64,
}

fn check_angle(angle: f64) -> Result<(), SolveError> {
    if angle.abs() <= 1e6 {
        Ok(())
    } else {
        Err(invalid("Expected a finite gear angle within ±1e6 radians."))
    }
}

impl Mesh {
    /// Place B with its initial angle closest to zero, centered in the
    /// available space between the two active flank families.
    pub fn new(
        a: SpurGear,
        b: SpurGear,
        center_a: [f64; 2],
        center_b: [f64; 2],
        initial_a: f64,
    ) -> Result<Self, SolveError> {
        check_angle(initial_a)?;
        if a.module != b.module || a.pressure_angle != b.pressure_angle {
            return Err(invalid(
                "Mating gears must share module and reference pressure angle.",
            ));
        }
        let (a, b) = (a.profile()?, b.profile()?);
        let dx = center_b[0] - center_a[0];
        let dy = center_b[1] - center_a[1];
        let distance = libm::hypot(dx, dy);
        let sum = a.base + b.base;
        if !distance.is_finite()
            || distance <= sum
            || distance <= (a.tip + b.root).max(b.tip + a.root)
            || distance >= a.tip + b.tip
        {
            return Err(invalid("Gear centers must admit a common base tangent, overlapping tips and root clearance."));
        }
        // P is the working pitch point. Along the common normal an offset
        // t from P increases roll A by t and decreases roll B by t.
        let pressure = libm::acos(sum / distance);
        let tangent = libm::tan(pressure);
        let (la, lb) = (a.base * tangent, b.base * tangent);
        let path = [lb - b.max_roll, a.max_roll - la];
        if la + path[0] < a.min_roll || lb - path[1] < b.min_roll {
            return Err(invalid(
                "Tooth tips reach below the mating active involute.",
            ));
        }
        let pitch = TAU * a.base / a.teeth as f64;
        if path[1] - path[0] < pitch {
            return Err(invalid(
                "Contact ratio below one leaves an unsupported gap between tooth pairs.",
            ));
        }
        // At the working pitch circles, circular half thickness times
        // cos(pressure) is the corresponding normal distance.
        let wa = a.base * a.half(la);
        let wb = b.base * b.half(lb);
        let half_gap = 0.5 * pitch - wa - wb;
        if wa <= 0. || wb <= 0. || half_gap < -1e-12 * pitch {
            return Err(invalid(
                "Overlapping tooth thicknesses or invalid working pitch.",
            ));
        }
        let azimuth = libm::atan2(dy, dx);
        // The diametrically opposite reference is exactly half a revolution.
        // Keep it separate to avoid picking the opposite tooth at a tie
        // through roundoff in (π * teeth) / τ (e.g. 26 teeth).
        let cycles = a.cycles(initial_a - azimuth) + b.cycles(-azimuth) - 0.5 * b.teeth as f64;
        let branch = libm::floor(cycles) as i64;
        let initial_b = (branch as f64 + 0.5 - cycles) * TAU / b.teeth as f64;
        Ok(Self {
            a,
            b,
            initial: [initial_a, initial_b],
            branch,
            azimuth,
            pitch_point: [
                center_a[0] + dx * (a.base / sum),
                center_a[1] + dy * (a.base / sum),
            ],
            pressure,
            pitch,
            path,
            half_tooth_a: wa,
            half_gap: if half_gap.abs() <= 1e-12 * pitch {
                0.
            } else {
                half_gap
            },
        })
    }

    pub fn working_pressure_angle(&self) -> f64 {
        self.pressure
    }
    pub fn contact_ratio(&self) -> f64 {
        (self.path[1] - self.path[0]) / self.pitch
    }
    /// Total lost travel measured along the common normal, in model units.
    pub fn backlash(&self) -> f64 {
        2. * self.half_gap
    }

    // Between opposing flanks, the sum of the changes of the two
    // unwound base-circle lengths must lie in [-half_gap,+half_gap].
    fn interval(&self, angle: f64, i: usize) -> Result<[f64; 2], SolveError> {
        check_angle(angle)?;
        let other = 1 - i;
        let bases = [self.a.base, self.b.base];
        let distance = bases[i] * (angle - self.initial[i]);
        let center = self.initial[other] - distance / bases[other];
        let half = self.half_gap / bases[other];
        let result = [center - half, center + half];
        check_angle(result[0])?;
        check_angle(result[1])?;
        Ok(result)
    }

    /// Closed interval of permitted unwrapped B angles for the given A.
    pub fn bounds(&self, angle_a: f64) -> Result<[f64; 2], SolveError> {
        self.interval(angle_a, 0)
    }

    /// Closed interval of permitted unwrapped A angles for the given B.
    pub fn input_bounds(&self, angle_b: f64) -> Result<[f64; 2], SolveError> {
        self.interval(angle_b, 1)
    }

    /// All tooth pairs touching at the supplied unwrapped angles. Inside
    /// backlash there are no contacts. Reject angles outside this branch.
    pub fn contacts(&self, angle_a: f64, angle_b: f64) -> Result<Vec<FlankContact>, SolveError> {
        check_angle(angle_b)?;
        let [lo, hi] = self.bounds(angle_a)?;
        let mut contacts = Vec::new();
        // Keep a relative floor for large turn counts where an ulp of
        // either input represents appreciable distance at the base circle.
        let tol = 3e-9 * self.pitch
            + 8. * f64::EPSILON * (self.a.base * angle_a.abs() + self.b.base * angle_b.abs());
        let turns = self.a.cycles(angle_a - self.azimuth);
        let whole = libm::floor(turns) as i64;
        for (sign, gap) in [
            (1., (hi - angle_b) * self.b.base),
            (-1., (angle_b - lo) * self.b.base),
        ] {
            if gap < -tol {
                return Err(invalid(
                    "Tooth flanks overlap or the gear has skipped teeth.",
                ));
            }
            if gap > tol {
                continue;
            }
            let n = self.azimuth + sign * (0.5 * PI - self.pressure);
            let normal = [libm::cos(n), libm::sin(n)];
            // Each possible tooth adds one base pitch to t. Keep every
            // pair on the finite path, including both during load transfer.
            let t0 = sign * (turns - whole as f64) * self.pitch + self.half_tooth_a;
            let first = libm::ceil((self.path[0] - t0 - tol) / self.pitch) as i64;
            let last = libm::floor((self.path[1] - t0 + tol) / self.pitch) as i64;
            for j in first..=last {
                let t = t0 + j as f64 * self.pitch;
                let ia = sign as i64 * j - whole;
                let ib = -self.branch - i64::from(sign > 0.) - ia;
                contacts.push(FlankContact {
                    point: [
                        self.pitch_point[0] + normal[0] * t,
                        self.pitch_point[1] + normal[1] * t,
                    ],
                    normal,
                    gap,
                    tooth_a: ia.rem_euclid(self.a.teeth) as u32,
                    tooth_b: ib.rem_euclid(self.b.teeth) as u32,
                });
            }
        }
        Ok(contacts)
    }
}
