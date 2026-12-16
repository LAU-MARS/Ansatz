//! Skew crank and rocker joined by a rigid rod with two ball joints (RSSR).
//! Intersect the output circle with a sphere about the moving input ball.
use crate::{
    motion::Hinge,
    so3::{mat3_mul_vec, retract, rotation, v3},
    tracking::MAX_ROTATION,
    Entity, Geometry, Pose3, Vec3,
};
use core::f64::consts::{PI, TAU};

pub(super) type V = [f64; 3];

fn xyz(p: Vec3) -> V {
    [p.x, p.y, p.z]
}

pub(super) fn pose(e: Entity) -> Pose3 {
    let Geometry::Rigid3 { pose } = e.geometry else {
        unreachable!()
    };
    pose
}

/// Rigid displacement carrying point p to q with world rotation w.
pub(super) fn carry(mut body: Pose3, p: V, q: V, w: V) -> Pose3 {
    let t = v3::sub(xyz(body.translation), p);
    let [x, y, z] = v3::add(q, mat3_mul_vec(&rotation(w), t));
    body.translation = Vec3 { x, y, z };
    body.rotation.vector = retract(w, body.rotation.vector);
    body
}

#[derive(Clone, Copy)]
pub(super) struct Ball {
    pub body: usize,
    pub point: Vec3,
}

impl Ball {
    fn world(self, entities: &[Entity]) -> V {
        let body = pose(entities[self.body]);
        v3::add(
            xyz(body.translation),
            mat3_mul_vec(&rotation(body.rotation.vector), xyz(self.point)),
        )
    }
}

#[derive(Clone, Copy)]
pub(super) struct Rssr {
    pub driver: Hinge,
    pub e: Ball,
    pub f: Ball,
    pub base: Hinge,
}

fn radial(k: V, u: V) -> V {
    v3::sub(u, v3::scale(k, v3::dot(k, u)))
}

// E(t) - E(0). Evaluate cos(t) - 1 as -2 sin²(t/2) for small steps.
fn displacement(u: V, v: V, t: f64) -> V {
    let half = libm::sin(0.5 * t);
    v3::add(v3::scale(u, -2. * half * half), v3::scale(v, libm::sin(t)))
}

fn swing(u: V, v: V) -> V {
    let n = v3::cross(u, v);
    let length = v3::norm(n);
    let dot = v3::dot(u, v);
    if length <= 32. * f64::EPSILON * v3::norm(u) * v3::norm(v) {
        if dot >= 0. {
            return [0.; 3];
        }
        // Opposite rod directions occur on distinct legal assemblies.
        // At initialization the transverse axis is arbitrary. Select it
        // deterministically from the least aligned coordinate direction.
        let mut axis = [0.; 3];
        let mut i = 0;
        for j in 1..3 {
            if u[j].abs() < u[i].abs() {
                i = j;
            }
        }
        axis[i] = 1.;
        let turn = v3::cross(u, axis);
        return v3::scale(turn, PI / v3::norm(turn));
    }
    v3::scale(n, libm::atan2(length, dot) / length)
}

impl Rssr {
    fn geometry(self, entities: &[Entity]) -> [V; 4] {
        let e = self.e.world(entities);
        let f = self.f.world(entities);
        let (b, k) = self.base.world(entities);
        let o = v3::add(b, v3::scale(k, v3::dot(k, v3::sub(f, b))));
        [e, f, o, k]
    }

    pub fn nondegenerate(self, entities: &[Entity], tol: f64) -> bool {
        let [e, f, o, _] = self.geometry(entities);
        let (a, n) = self.driver.world(entities);
        [v3::sub(f, e), v3::sub(f, o), radial(n, v3::sub(e, a))]
            .iter()
            .all(|&u| {
                let length = v3::norm(u);
                length > tol && length.is_finite()
            })
    }

    pub fn state(self, entities: &[Entity], tol: f64) -> (i8, f64) {
        let [e, f, o, k] = self.geometry(entities);
        let normal = v3::cross(k, v3::sub(e, o));
        let v = v3::sub(f, o);
        let value = v3::dot(normal, v) / (v3::norm(normal) * v3::norm(v));
        if !value.is_finite() || value.abs() <= tol {
            (0, 0.)
        } else {
            (if value > 0. { 1 } else { -1 }, value.abs().min(1.))
        }
    }

    /// With D = E - O, a circle of radius R about O and rod length L,
    /// C = |D|² + R² - L². Closure requires G = 4R²|k × D|² - C² > 0.
    /// D is a constant plus a circular harmonic, so |D|² and C are first
    /// harmonics. Check the entire sweep using a bound on |G''|. A small
    /// infeasible interval cannot hide between two sampled endpoints.
    pub fn sweep(self, entities: &[Entity], delta: f64, tol: f64) -> Option<bool> {
        let [e, f, o, k] = self.geometry(entities);
        let (a, n) = self.driver.world(entities);
        let arm = radial(n, v3::sub(e, a));
        let center = v3::sub(v3::sub(e, o), arm);
        let r = v3::norm(v3::sub(f, o));
        let l = v3::norm(v3::sub(f, e));
        let scale = r.max(l).max(v3::norm(arm)).max(v3::norm(center));
        if !scale.is_finite() || scale <= tol {
            return Some(false);
        }
        let d0 = v3::scale(v3::sub(e, o), 1. / scale);
        let center = v3::scale(center, 1. / scale);
        let u = v3::scale(arm, 1. / scale);
        let v = v3::scale(v3::cross(n, u), delta.signum());
        // Use G/(4R²) = |k × D|² - projection², with projection = C/(2R).
        // Closure at the current pose gives C(0)/2 = (F-O)·D(0), and
        // (C(t)-C(0))/2 = center·(E(t)-E(0)). This avoids subtracting
        // two squared rod-scale lengths to recover a crank-scale projection.
        let projection = v3::dot(d0, v3::scale(v3::sub(f, o), 1. / r));
        let r = r / scale;
        let a = v3::dot(center, u) / r;
        let b = v3::dot(center, v) / r;
        let amp = libm::hypot(a, b);
        let h = v3::dot(k, center);
        let p = v3::dot(k, u);
        let q = v3::dot(k, v);
        let axial = libm::hypot(p, q);
        // |D|² has amplitude 2R*amp. For z=k·D and for projection,
        // |(z²)''| <= 2(|z'|²+|z| |z''|).
        let curvature = 2.
            * (r * amp
                + axial * (h.abs() + 2. * axial)
                + amp * ((projection - a).abs() + 2. * amp));
        let clearance = |t: f64| {
            let change = displacement(u, v, t);
            let transverse = v3::cross(k, v3::add(d0, change));
            let rhs = projection + v3::dot(center, change) / r;
            v3::dot(transverse, transverse) - rhs * rhs
        };
        // Linear interpolation error <= curvature*(y-x)^2/8. Scale a
        // length uncertainty into a squared clearance at the largest
        // possible transverse radius on this arc.
        let span = delta.abs().min(TAU);
        let movement = span.min(2.) * v3::norm(u);
        let rho = v3::norm(v3::cross(k, d0)) + movement;
        let error = tol / scale + 256. * f64::EPSILON * (1. + movement / r);
        let eps = error * (2. * rho + error);
        let mut stack = alloc::vec![(0., span, clearance(0.), clearance(span))];
        let mut budget = 4096usize;
        while let Some((x, y, left, right)) = stack.pop() {
            budget = budget.checked_sub(1)?;
            if !left.is_finite() || !right.is_finite() || left.min(right) <= eps {
                return Some(false);
            }
            if left.min(right) > eps + curvature * (y - x) * (y - x) / 8. {
                continue;
            }
            let m = (x + y) * 0.5;
            if m == x || m == y {
                return None;
            }
            let mid = clearance(m);
            stack.push((m, y, mid, right));
            stack.push((x, m, left, mid));
        }
        Some(true)
    }

    /// Choose the requested root. One unconstrained spin remains about EF.
    /// Orient the rod by the shortest swing from its reference direction so
    /// a return to the same endpoints doesn't accumulate an artificial roll.
    pub fn solution(
        self,
        current: &[Entity],
        reference: &[Entity],
        bodies: [usize; 2],
        delta: f64,
        side: i8,
        tol: f64,
    ) -> Option<[Pose3; 2]> {
        let [e, f, o, k] = self.geometry(current);
        let (a, n) = self.driver.world(current);
        let arm = radial(n, v3::sub(e, a));
        let shift = displacement(arm, v3::cross(n, arm), delta);
        let next_e = v3::add(e, shift);
        let d = v3::sub(next_e, o);
        let plane = radial(k, d);
        let rho = v3::norm(plane);
        let old = v3::sub(f, o);
        let r = v3::norm(old);
        if rho <= tol || r <= tol {
            return None;
        }
        let d0 = v3::sub(e, o);
        // Use the same cancellation-free identity as the sweep.
        let x = (v3::dot(old, d0) + v3::dot(v3::sub(d0, arm), shift)) / rho;
        let y2 = (r - x) * (r + x);
        if y2 <= 0. || !y2.is_finite() {
            return None;
        }
        let dir = v3::scale(plane, 1. / rho);
        let radius = v3::add(
            v3::scale(dir, x),
            v3::scale(v3::cross(k, dir), side as f64 * libm::sqrt(y2)),
        );
        let next_f = v3::add(o, radius);
        let angle = libm::atan2(v3::dot(k, v3::cross(old, radius)), v3::dot(old, radius));
        let output = carry(pose(current[bodies[1]]), o, o, v3::scale(k, angle));
        let [e0, f0, _, _] = self.geometry(reference);
        let goal = v3::sub(next_f, next_e);
        let mut rod = carry(
            pose(reference[bodies[0]]),
            e0,
            next_e,
            swing(v3::sub(f0, e0), goal),
        );
        // The reference swing is ill-conditioned near its antipode. Avoid
        // injecting a large free spin during a small step there. Rotation
        // and phase bounds are still verified on the actual solved pose.
        let previous = pose(current[bodies[0]]);
        let change = retract(previous.rotation.vector.map(|x| -x), rod.rotation.vector);
        let origin = v3::sub(f0, e0);
        if delta != 0.
            && v3::dot(origin, goal) < -0.99 * v3::norm(origin) * v3::norm(goal)
            && v3::norm(change) > MAX_ROTATION
        {
            rod = carry(previous, e, next_e, swing(v3::sub(f, e), goal));
        }
        Some([rod, output])
    }
}
