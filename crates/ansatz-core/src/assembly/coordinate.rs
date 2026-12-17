//! Scalar actuators for existing multi-DOF joints. A drive contributes one
//! row to the same Jacobian as its joint, including on a closed chain.
use super::*;
use crate::model::Pose3;

#[derive(Debug, Clone, Copy, Eq, PartialEq, Ord, PartialOrd)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[cfg_attr(
    feature = "serde",
    derive(serde::Serialize, serde::Deserialize),
    serde(rename_all = "snake_case")
)]
pub enum Coordinate {
    Rotation,
    Slide,
    U,
    V,
    Rx,
    Ry,
    Rz,
}

impl Coordinate {
    pub fn angular(self) -> bool {
        matches!(self, Self::Rotation | Self::Rx | Self::Ry | Self::Rz)
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[cfg_attr(
    feature = "serde",
    derive(serde::Serialize, serde::Deserialize),
    serde(deny_unknown_fields)
)]
pub struct CoordinateState {
    pub joint_id: u32,
    pub coordinate: Coordinate,
    /// Measured pose, lifted near the requested turn for angular drives.
    pub value: f64,
    pub target: f64,
}

type V = [f64; 3];
const ZERO: V = [0.; 3];

fn xyz(v: Vec3) -> V {
    [v.x, v.y, v.z]
}
fn view(p: Pose3) -> BodyView {
    let w = p.rotation.vector;
    (xyz(p.translation), w, rotation(w), IDENTITY)
}

#[derive(Debug, Clone, Copy)]
pub(crate) struct Drive {
    pub id: u32,
    pub a: u32,
    pub b: u32,
    pub coordinate: Coordinate,
    pub target: f64,
    axis: V,
    pa: V,
    pb: V,
    ra: V,
    rb: V,
}

impl Drive {
    pub fn new(c: &Constraint, coordinate: Coordinate, target: f64) -> Result<Self, SolveError> {
        use Coordinate::*;
        let (a, b, axis, pa, pb, ra, rb) = match (&c.kind, coordinate) {
            (
                ConstraintKind::Cylindrical {
                    a,
                    b,
                    a_axis,
                    b_axis,
                    a_ref,
                    b_ref,
                },
                Rotation | Slide,
            ) => {
                let m = joint_ctx(c.id, 0, 1, a_axis, b_axis, a_ref, b_ref)?;
                (*a, *b, m.d_a, m.p_a, m.p_b, m.ref_a, m.ref_b)
            }
            (
                ConstraintKind::Mate {
                    a,
                    b,
                    a_plane,
                    b_plane,
                },
                Rotation | U | V,
            ) => {
                let n = normalize_direction(xyz(a_plane.normal), c.id, "a_plane.normal")?;
                let other = normalize_direction(xyz(b_plane.normal), c.id, "b_plane.normal")?;
                let u = perp_ref(n);
                let axis = match coordinate {
                    U => u,
                    V => v3::cross(n, u),
                    _ => n,
                };
                (
                    *a,
                    *b,
                    axis,
                    xyz(a_plane.origin),
                    xyz(b_plane.origin),
                    u,
                    perp_ref(v3::scale(other, -1.)),
                )
            }
            (
                ConstraintKind::Spherical {
                    a,
                    b,
                    a_point,
                    b_point,
                },
                Rx | Ry | Rz,
            ) => {
                let axis = match coordinate {
                    Rx => IDENTITY[0],
                    Ry => IDENTITY[1],
                    _ => IDENTITY[2],
                };
                (*a, *b, axis, xyz(*a_point), xyz(*b_point), ZERO, ZERO)
            }
            _ => {
                return Err(SolveError::InvalidModel {
                    reason: format!("Joint {} does not support {coordinate:?}.", c.id),
                })
            }
        };
        Ok(Self {
            id: c.id,
            a,
            b,
            coordinate,
            target,
            axis,
            pa,
            pb,
            ra,
            rb,
        })
    }

    pub(super) fn residual(&self, value: f64) -> f64 {
        if self.coordinate.angular() {
            angle_pi(value - angle_pi(self.target))
        } else {
            value - self.target
        }
    }

    pub(super) fn measure(
        &self,
        a: &BodyView,
        b: &BodyView,
    ) -> Option<(f64, JointGrad, JointGrad)> {
        match self.coordinate {
            Coordinate::Rotation => {
                let (x, ga, gb) = measure_theta(a, b, self.axis, self.ra, self.rb);
                Some((x, (ZERO, ga), (ZERO, gb)))
            }
            Coordinate::Slide | Coordinate::U | Coordinate::V => {
                Some(measure_delta(a, b, self.pa, self.axis, self.pb))
            }
            _ => twist(a.1, b.1, self.axis),
        }
    }

    pub fn state(&self, a: Pose3, b: Pose3) -> Result<CoordinateState, SolveError> {
        let Some((raw, ..)) = self.measure(&view(a), &view(b)) else {
            return Err(SolveError::InvalidModel {
                reason: format!(
                    "Undefined swing-twist coordinate on joint {} at a perpendicular half-turn.",
                    self.id
                ),
            });
        };
        let value = if self.coordinate.angular() {
            lift_near(raw, self.target)
        } else {
            raw
        };
        Ok(CoordinateState {
            joint_id: self.id,
            coordinate: self.coordinate,
            value,
            target: self.target,
        })
    }

    /// Tree predictor. Rotate both choices of child about B's anchor so
    /// that planar translations stay constant in A's rotating basis.
    pub fn predict(&self, parent_id: u32, parent: Pose3, child: &mut Pose3) {
        let (a, b, sign) = if parent_id == self.a {
            (view(parent), view(*child), 1.)
        } else {
            (view(*child), view(parent), -1.)
        };
        let Some((value, ..)) = self.measure(&a, &b) else {
            return;
        };
        let delta = -sign * self.residual(value);
        if delta == 0. {
            return;
        }
        let step = v3::scale(mat3_mul_vec(&a.2, self.axis), delta);
        let t = xyz(child.translation);
        let [x, y, z] = if self.coordinate.angular() {
            let pivot = v3::add(b.0, mat3_mul_vec(&b.2, self.pb));
            child.rotation.vector = retract(step, child.rotation.vector);
            v3::add(pivot, mat3_mul_vec(&rotation(step), v3::sub(t, pivot)))
        } else {
            v3::add(t, step)
        };
        child.translation = Vec3 { x, y, z };
    }
}

/// Project the relative unit quaternion onto (scalar, axial) and take
/// twice its signed argument. Right-local increments act on q as
/// exp(-da/2) q exp(db/2). This avoids Euler gimbal lock at 90 degrees.
fn twist(a: V, b: V, n: V) -> Option<(f64, JointGrad, JointGrad)> {
    let r = retract(v3::scale(a, -1.), b);
    let angle = v3::norm(r);
    let w = libm::cos(angle / 2.);
    let v = if angle == 0. {
        ZERO
    } else {
        v3::scale(r, libm::sin(angle / 2.) / angle)
    };
    let x = v3::dot(v, n);
    let den = w * w + x * x;
    if den <= 1e-24 {
        return None;
    }
    let base = v3::add(v3::scale(n, w * w), v3::scale(v, x));
    let skew = v3::scale(v3::cross(n, v), w);
    let ga = v3::scale(v3::sub(skew, base), 1. / den);
    let gb = v3::scale(v3::add(base, skew), 1. / den);
    Some((angle_pi(2. * libm::atan2(x, w)), (ZERO, ga), (ZERO, gb)))
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn twist_rows_match_local_finite_differences() {
        let a = [0.43, -0.85, 0.94];
        let b = [-0.21, 1.72, 0.3];
        let h = 1e-6;
        for n in IDENTITY {
            let (_, (_, ga), (_, gb)) = twist(a, b, n).unwrap();
            for (i, e) in IDENTITY.into_iter().enumerate() {
                let plus = v3::scale(e, h);
                let minus = v3::scale(e, -h);
                let f = |a, b| twist(a, b, n).unwrap().0;
                let da = (f(retract(a, plus), b) - f(retract(a, minus), b)) / (2. * h);
                let db = (f(a, retract(b, plus)) - f(a, retract(b, minus))) / (2. * h);
                assert!((ga[i] - da).abs() < 1e-8 && (gb[i] - db).abs() < 1e-8);
            }
        }
    }
}
