//! Parallel revolute pivots with a parallel and an inclined cylindrical joint.
//! Project along the parallel cylinder k. The crank vector Q, ground vector D,
//! projected guide direction s and its normal n = k × s then satisfy
//! Q = D + x s + d n. Only x varies in this guide frame. The rod follows the
//! rocker rotation and translates along the *3D* guide, including its pitch.
use super::rssr::{carry, pose, V};
use crate::{
    incremental::Coordinate,
    motion::Hinge,
    so3::{mat3_mul_vec, rotation, v3},
    Entity, Pose3,
};
use core::f64::consts::TAU;

#[derive(Clone, Copy)]
enum Input {
    Crank,
    Rocker,
    Twist,
    Axial,
    Guide,
}

pub(super) struct Rccr {
    // Invariant order: crank pivot, parallel C, inclined C, rocker pivot.
    hinges: [Hinge; 4],
    input: Input,
}

struct Frame {
    o: V,
    h: V,
    k: V,
    u: V,
    s: V,
    n: V,
    q: V,
    ground: V,
    r: f64,
    g: f64,
    x: f64,
    d: f64,
    speed: f64,
}

impl Frame {
    fn valid_stroke(&self, x: f64, tol: f64) -> bool {
        let length = libm::hypot(x, self.d);
        (self.r - self.g).abs() + tol < length && length < self.r + self.g - tol
    }
}

fn turn(k: V, from: V, to: V) -> f64 {
    libm::atan2(v3::dot(k, v3::cross(from, to)), v3::dot(from, to))
}

fn rotate(k: V, t: f64, v: V) -> V {
    mat3_mul_vec(&rotation(v3::scale(k, t)), v)
}

// Does the directed interval [0,travel] visit phase modulo a turn?
fn visits(phase: f64, travel: f64) -> bool {
    let t = if travel < 0. { -phase } else { phase };
    (if t < 0. { t + TAU } else { t }) <= travel.abs()
}

// Bound both extrema, including for spans over one or more complete turns.
fn inside(offset: f64, a: f64, b: f64, radius: f64, t: f64) -> bool {
    let amplitude = libm::hypot(a, b);
    (offset + a).abs() < radius
        && (offset + a * libm::cos(t) + b * libm::sin(t)).abs() < radius
        && (!visits(libm::atan2(b, a), t) || offset + amplitude < radius)
        && (!visits(libm::atan2(-b, -a), t) || offset - amplitude > -radius)
}

impl Rccr {
    pub(super) fn detect(hinges: [Hinge; 4], entities: &[Entity], tol: f64) -> Option<Self> {
        let [a, b, c, d] = hinges.map(|h| h.world(entities).1);
        let parallel = |v| v3::norm(v3::cross(a, v)) <= 1e-10;
        if !parallel(d) {
            return None;
        }
        let mut hinges = hinges;
        let input = match (parallel(b), parallel(c)) {
            (true, false) => Input::Crank,
            (false, true) => {
                hinges.reverse();
                Input::Rocker
            }
            _ => return None,
        };
        let link = Self { hinges, input };
        let f = link.frame(entities);
        (f.speed > 1e-8 && f.r > tol && f.g > tol).then_some(link)
    }

    // The rod and rocker share the inclined axis. Each also preserves k, so
    // their relative rotation is fixed. A perpendicular guide has no k stroke.
    pub(super) fn drive_cylinder(&mut self, channel: Coordinate, entities: &[Entity]) -> bool {
        self.input = match (self.input, channel) {
            (Input::Crank, Coordinate::Rotation) => Input::Twist,
            (Input::Rocker, Coordinate::Slide) => Input::Guide,
            (Input::Crank, Coordinate::Slide) => {
                let f = self.frame(entities);
                if v3::dot(f.k, f.u).abs() <= 1e-12 {
                    return false;
                }
                Input::Axial
            }
            _ => return false,
        };
        true
    }

    fn frame(&self, entities: &[Entity]) -> Frame {
        let [(o, _), (p, k), (_, u), (h, _)] = self.hinges.map(|h| h.world(entities));
        let normal = v3::cross(k, u);
        let speed = v3::norm(normal);
        let n = v3::scale(normal, 1. / speed);
        let s = v3::cross(n, k);
        let transverse = |p| v3::cross(k, v3::cross(v3::sub(p, o), k));
        let q = transverse(p);
        let ground = transverse(h);
        let l = v3::sub(q, ground);
        Frame {
            o,
            h,
            k,
            u,
            s,
            n,
            q,
            ground,
            r: v3::norm(q),
            g: v3::norm(ground),
            x: v3::dot(s, l),
            d: v3::dot(n, l),
            speed,
        }
    }

    pub(super) fn state(&self, entities: &[Entity], tol: f64) -> (i8, f64) {
        let f = self.frame(entities);
        // Use the same clearance as the swept check. Near tangency the
        // roots separate as sqrt(clearance), so testing side alone could
        // label a numerically singular configuration as selectable.
        let (signed, length, regular) = match self.input {
            Input::Crank => {
                let l = libm::hypot(f.x, f.d);
                (f.x, l, l > f.d.abs() + tol)
            }
            Input::Rocker => (v3::dot(f.s, f.q), f.r, v3::dot(f.n, f.q).abs() < f.r - tol),
            Input::Twist => (
                v3::dot(f.s, f.ground),
                f.g,
                v3::dot(f.n, f.ground).abs() < f.g - tol,
            ),
            Input::Axial | Input::Guide => (
                v3::dot(f.k, v3::cross(f.ground, f.q)) / f.g,
                f.r,
                f.valid_stroke(f.x, tol),
            ),
        };
        if !regular || signed.abs() <= tol || !signed.is_finite() {
            return (0, 0.);
        }
        (
            if signed > 0. { 1 } else { -1 },
            (signed.abs() / length).min(1.),
        )
    }

    // Convert the signed joint travel to angle about k, relative twist, or
    // projected guide travel. R axes may point opposite to k.
    fn travel(&self, entities: &[Entity], f: &Frame, delta: f64) -> f64 {
        let factor = match self.input {
            Input::Crank => v3::dot(f.k, self.hinges[0].world(entities).1).signum(),
            Input::Rocker => v3::dot(f.k, self.hinges[3].world(entities).1).signum(),
            Input::Twist => 1.,
            Input::Guide => f.speed,
            Input::Axial => f.speed / v3::dot(f.k, f.u),
        };
        factor * delta
    }

    pub(super) fn sweep(&self, entities: &[Entity], delta: f64, tol: f64) -> bool {
        let f = self.frame(entities);
        let t = self.travel(entities, &f, delta);
        match self.input {
            Input::Crank => {
                // Closest approach is either an endpoint or radial alignment.
                let limit = f.d.abs() + tol;
                libm::hypot(f.x, f.d) > limit
                    && v3::norm(v3::sub(rotate(f.k, t, f.q), f.ground)) > limit
                    && (!visits(turn(f.k, f.q, f.ground), t) || (f.r - f.g).abs() > limit)
            }
            Input::Rocker => inside(
                f.d,
                v3::dot(f.n, f.ground),
                -v3::dot(f.s, f.ground),
                f.r - tol,
                t,
            ),
            Input::Twist => inside(-f.d, v3::dot(f.n, f.q), -v3::dot(f.s, f.q), f.g - tol, t),
            Input::Axial | Input::Guide => {
                // Strict triangle inequalities, including the minimum at x=0.
                let end = f.x + t;
                let valid = |x| f.valid_stroke(x, tol);
                valid(f.x) && valid(end) && (f.x * end > 0. || valid(0.))
            }
        }
    }

    pub(super) fn solution(
        &self,
        entities: &[Entity],
        indices: [usize; 3],
        delta: f64,
        side: i8,
        tol: f64,
    ) -> Option<[Pose3; 3]> {
        if side == 0 || !self.sweep(entities, delta, tol) {
            return None;
        }
        let f = self.frame(entities);
        let t = self.travel(entities, &f, delta);
        let root = |r: f64, y: f64| (side as f64) * libm::sqrt((r - y) * (r + y));
        // Invert v=x*s'+y*n' for the final guide direction.
        let guide_turn = |v: V, x: f64, y: f64| {
            let s = v3::sub(v3::scale(v, x), v3::scale(v3::cross(f.k, v), y));
            turn(f.k, f.s, s)
        };
        let (theta, phi) = match self.input {
            Input::Crank => {
                let l = v3::sub(rotate(f.k, t, f.q), f.ground);
                (t, guide_turn(l, root(v3::norm(l), f.d), f.d))
            }
            Input::Rocker => {
                let n = rotate(f.k, t, f.n);
                let s = rotate(f.k, t, f.s);
                let y = f.d + v3::dot(n, f.ground);
                let q = v3::add(v3::scale(s, root(f.r, y)), v3::scale(n, y));
                (turn(f.k, f.q, q), t)
            }
            Input::Twist => {
                let y = v3::dot(f.n, rotate(f.k, -t, f.q)) - f.d;
                let phi = guide_turn(f.ground, root(f.g, y), y);
                (phi - t, phi)
            }
            Input::Guide | Input::Axial => {
                let x = f.x + t;
                let l = libm::hypot(x, f.d);
                let z = (f.g + (f.r - l) * (f.r + l) / f.g) * 0.5;
                let axis = v3::scale(f.ground, 1. / f.g);
                let q = v3::add(
                    v3::scale(axis, z),
                    v3::scale(v3::cross(f.k, axis), root(f.r, z)),
                );
                (turn(f.k, f.q, q), guide_turn(v3::sub(q, f.ground), x, f.d))
            }
        };
        if !theta.is_finite() || !phi.is_finite() {
            return None;
        }
        let reverse = matches!(self.input, Input::Rocker | Input::Guide);
        let mut bodies = indices.map(|i| pose(entities[i]));
        if reverse {
            bodies.reverse();
        }
        let x = v3::dot(
            rotate(f.k, phi, f.s),
            v3::sub(rotate(f.k, theta, f.q), f.ground),
        );
        let shift = v3::scale(rotate(f.k, phi, f.u), (x - f.x) / f.speed);
        let spin = v3::scale(f.k, phi);
        bodies[0] = carry(bodies[0], f.o, f.o, v3::scale(f.k, theta));
        bodies[1] = carry(bodies[1], f.h, v3::add(f.h, shift), spin);
        bodies[2] = carry(bodies[2], f.h, f.h, spin);
        if reverse {
            bodies.reverse();
        }
        Some(bodies)
    }
}
