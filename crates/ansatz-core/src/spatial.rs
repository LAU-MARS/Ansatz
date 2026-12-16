//! Four-edge circuits in the welded assembly graph. A choice of side is
//! relative to the ordered constraints, not to the camera or the world axes.
mod rssr;

use crate::{
    incremental::CompiledAssembly,
    motion::{FourBar, Hinge},
    so3::v3,
    spherical::SphericalFourBar,
    tracking::TrackingStop,
    ConstraintKind, Entity, Model, Pose3,
};
use alloc::{
    collections::{BTreeMap, BTreeSet},
    vec::Vec,
};
use rssr::{carry, pose, Ball, Rssr};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum BranchKind {
    #[cfg_attr(feature = "serde", serde(rename = "spherical_4r"))]
    Spherical4R,
    #[cfg_attr(feature = "serde", serde(rename = "rssr"))]
    Rssr,
}

#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[cfg_attr(
    feature = "serde",
    derive(serde::Serialize, serde::Deserialize),
    serde(deny_unknown_fields)
)]
pub struct BranchState {
    pub kind: BranchKind,
    /// Drive, input-to-coupler, coupler-to-output, output-to-base IDs.
    pub joints: [u32; 4],
    /// -1 or +1, zero at a singular configuration.
    pub side: i8,
    /// Absolute sine of the oriented branch angle, between zero and one.
    pub margin: f64,
}

#[derive(Clone, Copy)]
enum Pin {
    Axis(Hinge),
    Point(Ball),
}
type Group = usize;
type Graph = BTreeMap<Group, BTreeMap<Group, Vec<(u32, Pin)>>>;

#[derive(Default)]
pub(crate) struct Linkages {
    drives: BTreeMap<u32, (Group, Group, Hinge, Hinge)>,
    neighbors: Graph,
    fixed: BTreeSet<Group>,
    // Indices of the representatives in the raw, expanded entity array.
    representatives: BTreeMap<Group, usize>,
}

enum Shape {
    Spherical(SphericalFourBar),
    Rod(Rssr),
}
struct Circuit {
    ids: [u32; 4],
    groups: [Group; 4],
    shape: Shape,
    input: Hinge,
    sign: f64,
}

impl Circuit {
    fn state(&self, entities: &[Entity], tol: f64) -> BranchState {
        let (kind, (side, margin)) = match &self.shape {
            Shape::Spherical(s) => (BranchKind::Spherical4R, s.state(entities, tol)),
            Shape::Rod(r) => (BranchKind::Rssr, r.state(entities, tol)),
        };
        BranchState {
            kind,
            joints: self.ids,
            side,
            margin,
        }
    }
}

#[derive(Default)]
pub(crate) struct Rings {
    planar: Vec<FourBar>,
    spatial: Vec<Circuit>,
}

impl Linkages {
    pub fn new(model: &Model, assembly: &CompiledAssembly) -> Self {
        let mut graph = Self::default();
        let mut index = BTreeMap::new();
        for (i, e) in model.entities.iter().enumerate() {
            index.insert(e.id, i);
            graph
                .representatives
                .entry(assembly.group_of(e.id))
                .or_insert(i);
        }
        for c in &model.constraints {
            let (u, v, first, second) = match c.kind {
                ConstraintKind::Fixed { a, .. } => {
                    graph.fixed.insert(assembly.group_of(a));
                    continue;
                }
                ConstraintKind::Revolute {
                    a,
                    b,
                    a_axis,
                    b_axis,
                    ..
                } => {
                    let (u, v) = (assembly.group_of(a), assembly.group_of(b));
                    if u == v {
                        continue;
                    }
                    let first = Hinge {
                        body: index[&a],
                        axis: a_axis,
                    };
                    let second = Hinge {
                        body: index[&b],
                        axis: b_axis,
                    };
                    graph.drives.insert(c.id, (u, v, first, second));
                    (u, v, Pin::Axis(first), Pin::Axis(second))
                }
                ConstraintKind::Spherical {
                    a,
                    b,
                    a_point,
                    b_point,
                } => {
                    let (u, v) = (assembly.group_of(a), assembly.group_of(b));
                    if u == v {
                        continue;
                    }
                    (
                        u,
                        v,
                        Pin::Point(Ball {
                            body: index[&a],
                            point: a_point,
                        }),
                        Pin::Point(Ball {
                            body: index[&b],
                            point: b_point,
                        }),
                    )
                }
                _ => continue,
            };
            for (from, to, pin) in [(u, v, first), (v, u, second)] {
                graph
                    .neighbors
                    .entry(from)
                    .or_default()
                    .entry(to)
                    .or_default()
                    .push((c.id, pin));
            }
        }
        graph
    }

    /// Work in the instantaneous frame of the drive's first side. Prefer the
    /// fixed side when present, reversing the input angle if it is the b body.
    pub fn rings(&self, id: u32, entities: &[Entity], tol: f64) -> Option<Rings> {
        let mut rings = Rings::default();
        let Some(&(u, v, first, second)) = self.drives.get(&id) else {
            return Some(rings);
        };
        let (a, b, driver, sign) = if self.fixed.contains(&v) {
            (v, u, second, -1.)
        } else {
            (u, v, first, 1.)
        };
        let mut remaining = 16384_usize;
        for (&c, e) in &self.neighbors[&b] {
            if c == a {
                continue;
            }
            for (&d, base) in &self.neighbors[&a] {
                remaining = remaining.checked_sub(1)?;
                if d == b || d == c {
                    continue;
                }
                let Some(f) = self.neighbors[&c].get(&d) else {
                    continue;
                };
                for &(ie, input) in e {
                    for &(if_, follower) in f {
                        for &(ib, pivot) in base {
                            remaining = remaining.checked_sub(1)?;
                            // An RSSR has a unique direction around the loop
                            // from the R drive through S,S,R, even if both
                            // endpoints float and the drive was reversed.
                            if let (Pin::Axis(base), Pin::Point(f), Pin::Point(e)) =
                                (input, follower, pivot)
                            {
                                let opposite = if a == u { second } else { first };
                                let link = Rssr {
                                    driver: opposite,
                                    e,
                                    f,
                                    base,
                                };
                                if link.nondegenerate(entities, tol) {
                                    rings.spatial.push(Circuit {
                                        ids: [id, ib, if_, ie],
                                        groups: [b, a, d, c],
                                        shape: Shape::Rod(link),
                                        input: opposite,
                                        sign: -sign,
                                    });
                                }
                                continue;
                            }
                            let Pin::Axis(pivot) = pivot else { continue };
                            let shape = match (input, follower) {
                                (Pin::Axis(p), Pin::Axis(q)) => {
                                    let hinges = [driver, p, q, pivot];
                                    if let Some(link) = FourBar::planar(hinges, entities, sign) {
                                        if link.has_four_links(entities, tol) {
                                            rings.planar.push(link);
                                        }
                                        continue;
                                    }
                                    let Some(link) =
                                        SphericalFourBar::detect(hinges, entities, tol)
                                    else {
                                        continue;
                                    };
                                    Shape::Spherical(link)
                                }
                                (Pin::Point(e), Pin::Point(f)) => {
                                    let link = Rssr {
                                        driver,
                                        e,
                                        f,
                                        base: pivot,
                                    };
                                    if !link.nondegenerate(entities, tol) {
                                        continue;
                                    }
                                    Shape::Rod(link)
                                }
                                _ => continue,
                            };
                            rings.spatial.push(Circuit {
                                ids: [id, ie, if_, ib],
                                groups: [a, b, c, d],
                                shape,
                                input: driver,
                                sign,
                            });
                        }
                    }
                }
            }
        }
        rings.spatial.sort_by_key(|r| r.ids);
        Some(rings)
    }
}

impl Rings {
    pub fn states(&self, entities: &[Entity], tol: f64) -> Vec<BranchState> {
        self.spatial
            .iter()
            .map(|r| r.state(entities, tol))
            .collect()
    }

    pub fn sweep(&self, entities: &[Entity], delta: f64, tol: f64) -> Result<(), TrackingStop> {
        if delta == 0. {
            return Ok(());
        }
        if self
            .planar
            .iter()
            .any(|r| r.side(entities, tol) == 0 || r.crosses_toggle(entities, delta, tol))
        {
            return Err(TrackingStop::Singular);
        }
        for ring in &self.spatial {
            let travel = delta * ring.sign;
            let safe = match &ring.shape {
                Shape::Spherical(s) => !s.crosses_toggle(entities, travel, tol),
                Shape::Rod(r) => r.sweep(entities, travel, tol).ok_or(TrackingStop::Budget)?,
            };
            if !safe || ring.state(entities, tol).side == 0 {
                return Err(TrackingStop::Singular);
            }
        }
        Ok(())
    }

    pub fn check(&self, from: &[Entity], to: &[Entity], tol: f64) -> Result<(), TrackingStop> {
        let verify = |before, after| {
            if before == after {
                Ok(())
            } else if after == 0 {
                Err(TrackingStop::Singular)
            } else {
                Err(TrackingStop::BranchChange)
            }
        };
        for r in &self.planar {
            verify(r.side(from, tol), r.side(to, tol))?;
        }
        for r in &self.spatial {
            verify(r.state(from, tol).side, r.state(to, tol).side)?;
        }
        Ok(())
    }

    /// Exact seeds when the base is fixed and each output has its own rod.
    /// A shared input is supported; more general overlapping mechanisms keep
    /// the geometric guards but use numerical continuation for their poses.
    pub fn predict(
        &self,
        graph: &Linkages,
        entities: &[Entity],
        reference: &[Entity],
        delta: f64,
        sides: Option<&[i8]>,
        tol: f64,
    ) -> Option<BTreeMap<Group, Pose3>> {
        if self.spatial.is_empty() || (delta.abs() <= tol && sides.is_none()) {
            return None;
        }
        let mut prediction = BTreeMap::new();
        for (i, ring) in self.spatial.iter().enumerate() {
            let [a, b, c, d] = ring.groups;
            if !graph.fixed.contains(&a) || [b, c, d].iter().any(|x| graph.fixed.contains(x)) {
                return None;
            }
            let indices = [c, d].map(|g| graph.representatives[&g]);
            let travel = delta * ring.sign;
            let (pivot, n) = ring.input.world(entities);
            let body = pose(entities[graph.representatives[&b]]);
            prediction.insert(b, carry(body, pivot, pivot, v3::scale(n, travel)));
            let side = match sides {
                Some(s) => *s.get(i)?,
                None => ring.state(entities, tol).side,
            };
            if delta == 0. && ring.state(entities, tol).side == side {
                for g in [c, d] {
                    if prediction
                        .insert(g, pose(entities[graph.representatives[&g]]))
                        .is_some()
                    {
                        return None;
                    }
                }
                continue;
            }
            let [rod, output] = match &ring.shape {
                Shape::Spherical(s) => {
                    let center = s.center();
                    let [rod, output] = s.solution(entities, travel, side, tol)?;
                    [
                        carry(pose(entities[indices[0]]), center, center, rod),
                        carry(pose(entities[indices[1]]), center, center, output),
                    ]
                }
                Shape::Rod(r) => r.solution(entities, reference, indices, travel, side, tol)?,
            };
            if prediction.insert(c, rod).is_some() || prediction.insert(d, output).is_some() {
                return None;
            }
        }
        Some(prediction)
    }
}
