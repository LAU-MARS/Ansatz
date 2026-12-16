//! Spherical four-bars. Follow oriented hinge lines A, E, F, B around the
//! loop. In the frame of link BA, the input turns E around A. The unknown
//! F is the intersection of two small circles centered on E and B.

use crate::{
    motion::Hinge,
    so3::{mat3_mul_vec, retract, rotation, v3},
    Entity,
};
use core::f64::consts::{PI, TAU};

type V = [f64; 3];

#[derive(Clone, Copy)]
pub(crate) struct SphericalFourBar {
    hinges: [Hinge; 4],
    center: V,
    ef: f64,
    bf: f64,
    radius: f64,
}

// All directions have unit length. Using the best separated pair avoids
// dividing by a tiny sine when two other hinges nearly coincide. Axial
// offsets on each hinge are arbitrary; every line must pass the final test.
fn intersection(lines: [(V, V); 4], tol: f64) -> Option<V> {
    let mut best = 0.;
    let mut center = None;
    for (i, &(p, a)) in lines.iter().enumerate() {
        let adjacent = v3::norm(v3::cross(a, lines[(i + 1) % 4].1));
        if !adjacent.is_finite() || adjacent <= tol.max(32. * f64::EPSILON) {
            return None;
        }
        for &(q, b) in &lines[i + 1..] {
            let n = v3::cross(a, b);
            let norm2 = v3::dot(n, n);
            if norm2 > best {
                best = norm2;
                let t = v3::dot(v3::cross(v3::sub(q, p), b), n) / norm2;
                center = Some(v3::add(p, v3::scale(a, t)));
            }
        }
    }
    let center = center?;
    lines
        .iter()
        .all(|&(p, n)| v3::norm(v3::cross(v3::sub(center, p), n)) <= tol)
        .then_some(center)
}

// World increment about axis n carrying the projection of u onto that of v.
fn turn(n: V, u: V, v: V) -> V {
    let s = v3::cross(n, u);
    let t = v3::cross(n, v);
    let angle = libm::atan2(v3::dot(n, v3::cross(s, t)), v3::dot(s, t));
    v3::scale(n, angle)
}

impl SphericalFourBar {
    pub(crate) fn detect(hinges: [Hinge; 4], entities: &[Entity], tol: f64) -> Option<Self> {
        let lines = hinges.map(|h| h.world(entities));
        let center = intersection(lines, tol)?;
        let [_, (_, e), (_, f), (_, b)] = lines;
        Some(Self {
            hinges,
            center,
            ef: v3::dot(e, f),
            bf: v3::dot(b, f),
            radius: v3::norm(v3::cross(e, f)) * v3::norm(v3::cross(b, f)),
        })
    }

    /// World center at detection, used for reassembly about a fixed base.
    pub(crate) fn center(&self) -> V {
        self.center
    }

    fn directions(&self, entities: &[Entity]) -> [V; 4] {
        self.hinges.map(|h| h.world(entities).1)
    }

    // The Gram determinant of E, B, F is
    //   ((E × B) · F)^2 = radius^2 - (E · B - ef * bf)^2.
    // Keep a cosine clearance on both sides of the tangency. At tangency
    // the two modes coincide, so a side cannot be assigned reliably.
    fn regular(&self, eb: f64, tol: f64) -> bool {
        self.radius - (eb - self.ef * self.bf).abs() > tol.max(32. * f64::EPSILON)
    }

    /// Oriented mode and absolute sine of the transmission angle at F.
    pub(crate) fn state(&self, entities: &[Entity], tol: f64) -> (i8, f64) {
        let [_, e, f, b] = self.directions(entities);
        let triple = v3::dot(v3::cross(e, b), f);
        if !self.regular(v3::dot(e, b), tol) || !triple.is_finite() || triple.abs() <= tol {
            return (0, 0.);
        }
        let side = if triple > 0. { 1 } else { -1 };
        (side, (triple.abs() / self.radius).min(1.))
    }

    /// E(delta) · B is a sinusoid. Check the endpoints and the first
    /// occurrence of each extremum in the direction of travel, even for
    /// sweeps spanning multiple turns or a very narrow infeasible interval.
    pub(crate) fn crosses_toggle(&self, entities: &[Entity], delta: f64, tol: f64) -> bool {
        let [a, e, _, b] = self.directions(entities);
        let travel = delta.abs();
        let offset = v3::dot(a, e) * v3::dot(a, b);
        let cos = v3::dot(v3::cross(a, e), v3::cross(a, b));
        let sin = delta.signum() * v3::dot(a, v3::cross(e, b));
        let amplitude = libm::hypot(cos, sin);
        let end = offset + cos * libm::cos(travel) + sin * libm::sin(travel);
        let phase = libm::atan2(sin, cos);
        let peak = if phase < 0. { phase + TAU } else { phase };
        !self.regular(v3::dot(e, b), tol)
            || !self.regular(end, tol)
            || (travel >= peak && !self.regular(offset + amplitude, tol))
            || (travel >= phase + PI && !self.regular(offset - amplitude, tol))
    }

    /// Return world rotation increments of EF and BF about the common
    /// center for one endpoint. A continuous drive must additionally call
    /// `crosses_toggle` before proceeding through the interval.
    pub(crate) fn solution(
        &self,
        entities: &[Entity],
        delta: f64,
        side: i8,
        tol: f64,
    ) -> Option<[V; 2]> {
        if !matches!(side, -1 | 1) || !delta.is_finite() {
            return None;
        }
        let [a, e, f, b] = self.directions(entities);
        let drive = v3::scale(a, libm::remainder(delta, TAU));
        let r = rotation(drive);
        let next_e = mat3_mul_vec(&r, e);
        let eb = v3::dot(next_e, b);
        if !self.regular(eb, tol) {
            return None;
        }
        // Orthonormal basis (next_e, tangent toward b, normal). The first
        // two components follow from the dot constraints. Only the normal
        // component changes sign when switching assembly modes.
        let cross = v3::cross(next_e, b);
        let length = v3::norm(cross);
        if length <= tol || !length.is_finite() {
            return None;
        }
        let normal = v3::scale(cross, 1. / length);
        let tangent = v3::cross(normal, next_e);
        let y = (self.bf - self.ef * eb) / length;
        let x = eb - self.ef * self.bf;
        let z = side as f64 * libm::sqrt((self.radius - x) * (self.radius + x)) / length;
        let next_f = v3::add(
            v3::scale(next_e, self.ef),
            v3::add(v3::scale(tangent, y), v3::scale(normal, z)),
        );
        // Carry the coupler along with the input, then swivel it about
        // its new E axis. Left multiplication gives a world increment.
        let swivel = turn(next_e, mat3_mul_vec(&r, f), next_f);
        Some([retract(swivel, drive), turn(b, f, next_f)])
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{model::Axis3, Geometry, Pose3, Rotation3, Vec3};

    const TOL: f64 = 1e-9;
    const X: V = [1., 0., 0.];
    const Y: V = [0., 1., 0.];
    const Z: V = [0., 0., 1.];

    fn vec3([x, y, z]: V) -> Vec3 {
        Vec3 { x, y, z }
    }

    fn body(id: u32, translation: V, vector: V) -> Entity {
        Entity {
            id,
            geometry: Geometry::Rigid3 {
                pose: Pose3 {
                    translation: vec3(translation),
                    rotation: Rotation3 { vector },
                },
            },
        }
    }

    fn hinges(dirs: [V; 4]) -> [Hinge; 4] {
        core::array::from_fn(|i| Hinge {
            body: [0, 1, 2, 0][i],
            axis: Axis3 {
                // Separate anchors along each line and use non-unit directions.
                origin: vec3(v3::scale(dirs[i], i as f64 - 1.5)),
                direction: vec3(v3::scale(dirs[i], i as f64 + 3.)),
            },
        })
    }

    fn poses(t: V, r: V) -> [Entity; 4] {
        core::array::from_fn(|i| body(i as u32 + 1, t, r))
    }

    fn close(a: V, b: V) {
        assert!(v3::norm(v3::sub(a, b)) < 1e-12, "{a:?} != {b:?}");
    }

    #[test]
    fn cardan_modes_preserve_each_hinge_and_follow_a_moving_base() {
        let entities = poses([0.; 3], [0.; 3]);
        let bend = PI / 6.;
        let axes = [X, Y, Z, [libm::cos(bend), libm::sin(bend), 0.]];
        let h = hinges(axes);
        let ring = SphericalFourBar::detect(h, &entities, TOL).unwrap();
        close(ring.center(), [0.; 3]);
        let (side, margin) = ring.state(&entities, TOL);
        assert_eq!(side, -1);
        assert!((margin - libm::cos(bend)).abs() < 1e-12);
        let t = [4.5, 1.3, -6.2];
        let r = [0.25, 0.6, 0.7];
        let moved = poses(t, r);
        close(
            SphericalFourBar::detect(h, &moved, TOL).unwrap().center(),
            t,
        );
        let [a, e, f, b] = ring.directions(&moved);
        for delta in [0., 0.37, -PI / 2., PI, 8. * TAU + 0.3] {
            assert!(!ring.crosses_toggle(&moved, delta, TOL));
            for mode in [-1, 1] {
                let [coupler, output] = ring.solution(&moved, delta, mode, TOL).unwrap();
                let input = v3::scale(a, delta);
                let next_e = mat3_mul_vec(&rotation(input), e);
                let next_f = mat3_mul_vec(&rotation(coupler), f);
                close(mat3_mul_vec(&rotation(coupler), e), next_e);
                close(mat3_mul_vec(&rotation(output), f), next_f);
                close(mat3_mul_vec(&rotation(output), b), b);
                let normal = v3::cross(next_e, b);
                close(next_f, v3::scale(normal, mode as f64 / v3::norm(normal)));
                let mut next = moved;
                for (i, inc) in [input, coupler, output].into_iter().enumerate() {
                    next[i + 1] = body(i as u32 + 2, t, retract(inc, r));
                }
                assert_eq!(ring.state(&next, TOL).0, mode);
                close(SphericalFourBar::detect(h, &next, TOL).unwrap().center(), t);
            }
        }
    }

    #[test]
    fn sweep_catches_a_narrow_gap_between_two_valid_endpoints() {
        let entities = poses([0.; 3], [0.; 3]);
        let s = libm::sqrt(0.75);
        // E · B = 0.25 + 0.75 sin(delta). At the peak E coincides with
        // B, but the two arc lengths to F differ by about 0.001 radian.
        let dirs = [Z, [s, 0., 0.5], [-0.001, 0., 1.], [0., s, 0.5]];
        for sign in [-1., 1.] {
            let mut adjusted = dirs;
            adjusted[0] = v3::scale(Z, sign);
            for b_sign in [-1., 1.] {
                // Flipping B exchanges the sinusoidal maximum and minimum.
                adjusted[3] = v3::scale(dirs[3], b_sign);
                let ring = SphericalFourBar::detect(hinges(adjusted), &entities, TOL).unwrap();
                let peak = sign * PI / 2.;
                assert!(!ring.crosses_toggle(&entities, peak * 0.99, TOL));
                assert!(ring.crosses_toggle(&entities, peak * 1.01, TOL));
                assert!(!ring.crosses_toggle(&entities, -sign * PI, TOL));
                assert!(ring.crosses_toggle(&entities, -sign * 7. * TAU, TOL));
                for mode in [-1, 1] {
                    assert!(ring.solution(&entities, peak, mode, TOL).is_none());
                    let delta = peak * 1.01;
                    let [coupler, output] = ring.solution(&entities, delta, mode, TOL).unwrap();
                    let [a, e, f, b] = ring.directions(&entities);
                    let next_e = mat3_mul_vec(&rotation(v3::scale(a, delta)), e);
                    let next_f = mat3_mul_vec(&rotation(output), f);
                    close(mat3_mul_vec(&rotation(coupler), e), next_e);
                    close(mat3_mul_vec(&rotation(coupler), f), next_f);
                    assert!(v3::dot(v3::cross(next_e, b), next_f) * mode as f64 > 0.);
                }
            }
        }
    }

    #[test]
    fn oblique_rocker_returns_on_both_branches() {
        let c = libm::sqrt(0.75);
        let h = hinges([
            [-1., 0., 0.],
            [-0.5, c, 0.],
            [0.65, 0.73, 0.2],
            [0.5, 0., c],
        ]);
        let t = [-13., 5., -2.];
        let initial = poses(t, [0.; 3]);
        let ring = SphericalFourBar::detect(h, &initial, TOL).unwrap();
        // The same endpoint is reachable going backward. Forward motion
        // encounters a first tangency between 34 and 35 degrees.
        assert!(!ring.crosses_toggle(&initial, -PI, TOL));
        assert!(ring.crosses_toggle(&initial, PI, TOL));
        assert!(!ring.crosses_toggle(&initial, 34. * PI / 180., TOL));
        assert!(ring.crosses_toggle(&initial, 35. * PI / 180., TOL));
        let [a, e, f, b] = ring.directions(&initial);
        for mode in [-1, 1] {
            let [coupler, rocker] = ring.solution(&initial, 0., mode, TOL).unwrap();
            let mut vectors = [[0.; 3], [0.; 3], coupler, rocker];
            let mut current = initial;
            let start_f = mat3_mul_vec(&rotation(rocker), f);
            for i in 0..=136 {
                if i > 0 {
                    let step = if i <= 68 { PI / 360. } else { -PI / 360. };
                    let [ef, bf] = ring.solution(&current, step, mode, TOL).unwrap();
                    for (v, increment) in vectors[1..].iter_mut().zip([v3::scale(a, step), ef, bf])
                    {
                        *v = retract(increment, *v);
                    }
                }
                current = core::array::from_fn(|j| body(j as u32 + 1, t, vectors[j]));
                let [_, moved_e, moved_f, _] = ring.directions(&current);
                assert_eq!(ring.state(&current, TOL).0, mode);
                close(moved_e, mat3_mul_vec(&rotation(vectors[2]), e));
                close(moved_f, mat3_mul_vec(&rotation(vectors[3]), f));
                close(b, mat3_mul_vec(&rotation(vectors[3]), b));
            }
            close(ring.directions(&current)[2], start_f);
        }
    }

    #[test]
    fn reject_skew_or_collapsed_loops_and_distinguish_a_toggle() {
        let entities = poses([0.; 3], [0.; 3]);
        let mut h = hinges([X, Y, Z, [1., 1., 0.]]);
        h[2].axis.origin.x += 0.001;
        assert!(SphericalFourBar::detect(h, &entities, TOL).is_none());
        assert!(SphericalFourBar::detect(hinges([X, X, Z, Y]), &entities, TOL).is_none());
        let toggle = hinges([Z, X, [1., 1., 0.], Y]);
        let ring = SphericalFourBar::detect(toggle, &entities, TOL).unwrap();
        assert_eq!(ring.state(&entities, TOL), (0, 0.));
        assert!(ring.crosses_toggle(&entities, 0.1, TOL));
        assert!(ring.solution(&entities, 0., 1, TOL).is_none());
    }
}
