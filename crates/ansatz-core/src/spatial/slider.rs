//! Necessary reach bounds for a loop of three revolutes and one rail.
//! All formulae are relative to the current configuration. The link
//! opposite the slider may move, or be two separately fixed supports.
use super::*;
use core::f64::consts::TAU;

#[derive(Clone, Copy)]
struct Edge {
    other: Group,
    id: u32,
    hinge: Hinge,
    sign: f64,
}

#[derive(Default)]
pub(crate) struct Sliders {
    loops: BTreeMap<u32, Vec<Loop>>,
}

#[derive(Clone, Copy)]
struct Loop {
    ids: [u32; 4],
    pivots: [Hinge; 4],
    sign: f64,
}

impl Sliders {
    pub(super) fn new(graph: &Linkages, rails: &[(u32, Group, Group, Hinge)]) -> Self {
        let mut out = Self::default();
        if rails.is_empty() {
            return out;
        }
        let group = |i| {
            if graph.fixed.contains(&i) {
                usize::MAX
            } else {
                i
            }
        };
        let mut adj = BTreeMap::<Group, Vec<Edge>>::new();
        for (&id, &(a, b, h, _)) in &graph.drives {
            let (a, b) = (group(a), group(b));
            if a != b {
                adj.entry(a).or_default().push(Edge {
                    other: b,
                    id,
                    hinge: h,
                    sign: -1.,
                });
                adj.entry(b).or_default().push(Edge {
                    other: a,
                    id,
                    hinge: h,
                    sign: 1.,
                });
            }
        }
        // Optional guard. Abandon excessive enumeration without making
        // any inference about motion of an unexamined circuit.
        let mut budget = 16384_usize;
        for &(p, a, b, rail) in rails {
            let (a, b) = (group(a), group(b));
            if a == b {
                continue;
            }
            for (near, far, sign) in [(a, b, 1.), (b, a, -1.)] {
                for d in adj.get(&near).into_iter().flatten() {
                    if budget == 0 {
                        return out;
                    }
                    budget -= 1;
                    if d.other == far {
                        continue;
                    }
                    for h in adj.get(&far).into_iter().flatten() {
                        if budget == 0 {
                            return out;
                        }
                        budget -= 1;
                        if h.other == near || d.other == h.other {
                            continue;
                        }
                        for o in adj.get(&d.other).into_iter().flatten() {
                            if budget == 0 {
                                return out;
                            }
                            budget -= 1;
                            if o.other != h.other {
                                continue;
                            }
                            let ids = [o.id, d.id, p, h.id];
                            let pivots = [o.hinge, d.hinge, rail, h.hinge];
                            out.loops.entry(d.id).or_default().push(Loop {
                                ids,
                                pivots,
                                sign: d.sign,
                            });
                            out.loops
                                .entry(p)
                                .or_default()
                                .push(Loop { ids, pivots, sign });
                        }
                    }
                }
            }
        }
        out
    }

    pub(crate) fn obstruction(
        &self,
        id: u32,
        entities: &[Entity],
        delta: f64,
        tol: f64,
    ) -> Option<[u32; 4]> {
        if delta.abs() <= tol {
            return None;
        }
        for q in self.loops.get(&id)? {
            let [(o, v), (d, n), (_, u), (h, z)] = q.pivots.map(|p| p.world(entities));
            let tilt = v3::norm(v3::cross(v, n));
            if tilt > 1e-8 || v3::norm(v3::cross(n, z)) > 1e-8 || v3::dot(u, n).abs() > 1e-8 {
                continue;
            }
            let od = v3::sub(d, o);
            let dh = v3::sub(h, d);
            let oh = v3::sub(h, o);
            let radius = v3::norm(v3::cross(n, od));
            let length = v3::norm(v3::cross(v, oh));
            let extra = tilt * v3::dot(v, oh).abs();
            let margin = (tol * 64. + 1e-10) * (1. + v3::norm(oh) + v3::norm(od) + v3::norm(dh));
            if !margin.is_finite() || length <= margin || radius <= margin {
                continue;
            }
            let upper = length + extra;
            let travel = q.sign * delta;
            if id == q.ids[2] {
                // Sliding varies the projected length of DH along a line.
                // Its minimum can lie inside an otherwise legal stroke.
                let lower = (v3::dot(n, v).abs() * length - extra).max(0.);
                let a = v3::cross(n, dh);
                let b = v3::cross(n, u);
                let closest =
                    (-v3::dot(a, b) / v3::dot(b, b)).clamp(travel.min(0.), travel.max(0.));
                let min = (lower - radius).max(radius - upper).max(0.);
                for t in [closest, travel] {
                    let r = v3::norm(v3::add(a, v3::scale(b, t)));
                    if r > radius + upper + margin || r + margin < min {
                        return Some(q.ids);
                    }
                }
            } else {
                // Rotate w = n cross u with the input. Its dot product
                // with the unknown axial displacement vanishes identically.
                let cross = v3::cross(n, u);
                let w = v3::scale(cross, 1. / v3::norm(cross));
                let a = v3::dot(w, od);
                let b = v3::dot(v3::cross(n, w), od) * travel.signum();
                let e = v3::dot(w, dh);
                let angle = libm::atan2(b, a);
                let peak = if angle < 0. { angle + TAU } else { angle };
                let trough = angle + core::f64::consts::PI;
                for t in [travel.abs(), peak, trough] {
                    if t <= travel.abs()
                        && (a * libm::cos(t) + b * libm::sin(t) + e).abs() > upper + margin
                    {
                        return Some(q.ids);
                    }
                }
            }
        }
        None
    }
}
