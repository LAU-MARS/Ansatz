//! Continuous straight-line extraction of closed triangle meshes.
//!
//! For each pair of surfaces, test whether B is ever ahead of A along a
//! common ray. The sweep can be finite or extend to infinity.
//! Open meshes, rotations and deformable bodies are outside this model.

use crate::{invalid, MAX_PARTS};
use alloc::{boxed::Box, vec::Vec};
use ansatz_core::SolveError;

type Point = [f64; 3];
type Triangle = [Point; 3];

/// Vertices in installed world coordinates; indices are zero-based.
pub struct Mesh {
    pub id: u32,
    pub vertices: Vec<[f64; 3]>,
    pub triangles: Vec<[u32; 3]>,
}

fn sub(a: Point, b: Point) -> Point {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
fn dot(a: Point, b: Point) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
fn cross(a: Point, b: Point) -> Point {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}
fn unit(v: Point) -> Point {
    let length = libm::sqrt(dot(v, v));
    v.map(|x| x / length)
}

#[derive(Clone, Copy)]
struct Bounds {
    lo: Point,
    hi: Point,
}

impl Bounds {
    fn of(t: &[Triangle]) -> Self {
        let mut lo = [f64::INFINITY; 3];
        let mut hi = [f64::NEG_INFINITY; 3];
        for p in t.iter().flatten() {
            for k in 0..3 {
                lo[k] = lo[k].min(p[k]);
                hi[k] = hi[k].max(p[k]);
            }
        }
        Self { lo, hi }
    }

    fn meets(&self, other: &Self, query: Query) -> bool {
        let eps = query.eps;
        // Retain possible contact at the start of a segment until the
        // triangle normals distinguish approach from departure.
        let axial = if query.distance.is_finite() {
            self.lo[2] <= other.hi[2] + eps && other.lo[2] < self.hi[2] + query.distance
        } else {
            self.lo[2] + eps < other.hi[2]
        };
        axial && (0..2).all(|k| self.lo[k].max(other.lo[k]) + eps < self.hi[k].min(other.hi[k]))
    }
}

// A direction-specific BVH. Median splits keep traversal depth bounded even
// when many faces of a fitted cylinder share one coordinate.
struct Node {
    bounds: Bounds,
    count: usize,
    children: Option<Box<[Node; 2]>>,
}

impl Node {
    fn build(tris: &mut [Triangle]) -> Self {
        let bounds = Bounds::of(tris);
        let count = tris.len();
        let children = if count <= 6 {
            None
        } else {
            let span = sub(bounds.hi, bounds.lo);
            let k = usize::from(span[1] > span[0]);
            let mid = count / 2;
            let sum = |t: &Triangle| t[0][k] + t[1][k] + t[2][k];
            tris.select_nth_unstable_by(mid, |a, b| sum(a).total_cmp(&sum(b)));
            let (left, right) = tris.split_at_mut(mid);
            Some(Box::new([Self::build(left), Self::build(right)]))
        };
        Self {
            bounds,
            count,
            children,
        }
    }

    fn hit(&self, a: &[Triangle], other: &Self, b: &[Triangle], query: Query) -> bool {
        if !self.bounds.meets(&other.bounds, query) {
            return false;
        }
        if self.count >= other.count {
            if let Some(pair) = &self.children {
                let (l, r) = a.split_at(pair[0].count);
                return pair[0].hit(l, other, b, query) || pair[1].hit(r, other, b, query);
            }
        }
        if let Some(pair) = &other.children {
            let (l, r) = b.split_at(pair[0].count);
            return self.hit(a, &pair[0], l, query) || self.hit(a, &pair[1], r, query);
        }
        a.iter().any(|x| b.iter().any(|y| ahead(x, y, query)))
    }
}

fn edges(t: &Triangle) -> [Point; 3] {
    [sub(t[1], t[0]), sub(t[2], t[1]), sub(t[0], t[2])]
}

fn interval(t: &Triangle, n: Point) -> (f64, f64) {
    let [a, b, c] = t.map(|p| dot(p, n));
    (a.min(b).min(c), a.max(b).max(c))
}

#[derive(Clone, Copy)]
struct Query {
    eps: f64,
    distance: f64,
    entries_only: bool,
}

// Separating-axis test for triangle A extruded along +Z against triangle B.
// First require overlapping interiors in the transverse plane. The maximum
// possible travel at contact is the upper end of (B - A) on the Z axis.
// Facets of this Minkowski difference come from face/vertex and edge/edge
// pairs. Coincident caps and shared edges do not block an outward slide.
fn ahead(a: &Triangle, b: &Triangle, query: Query) -> bool {
    let eps = query.eps;
    let ea = edges(a);
    let eb = edges(b);
    let na = cross(ea[0], ea[1]);
    let nb = cross(eb[0], eb[1]);
    if na[2] == 0. || nb[2] == 0. {
        return false;
    }
    // Along a transverse ray a negative normal enters a body and a
    // positive normal leaves it. Only A's trailing face crossing B's
    // leading face can reduce an existing overlap without either solid
    // gaining new interior material in the other's reference frame.
    if query.entries_only && na[2] < 0. && nb[2] > 0. {
        return false;
    }
    for e in ea.iter().chain(&eb) {
        let n = [-e[1], e[0], 0.];
        let (al, ah) = interval(a, n);
        let (bl, bh) = interval(b, n);
        let width = ah.min(bh) - al.max(bl);
        if width <= 0. || width * width <= eps * eps * dot(n, n) {
            return false;
        }
    }
    // On a short stroke, A's leading face can already touch B's trailing
    // face at t=0 and enter B without ever reaching another surface. Include
    // that contact (within tolerance) but keep the endpoint open.
    let approaching = query.distance.is_finite() && na[2] > 0. && nb[2] < 0.;
    let mut strictly_ahead = true;
    let mut starts_in_contact = false;
    let mut intersects = |n: Point| {
        if n[2] == 0. {
            return true;
        }
        let (al, ah) = interval(a, n);
        let (bl, bh) = interval(b, n);
        let (near, far, scale) = if n[2] > 0. {
            (bl - ah, bh - al, n[2])
        } else {
            (al - bh, ah - bl, -n[2])
        };
        // A touch from behind can have a zero upper bound too: e.g.
        // two departing boxes sharing a corner. Only extend the start
        // test when the *lower* contact bound also reaches zero.
        starts_in_contact |= near >= -eps * scale;
        let after_start = far > eps * scale;
        strictly_ahead &= after_start;
        (after_start || approaching && far >= -eps * scale) && near < query.distance * scale
    };
    intersects(na)
        && intersects(nb)
        && ea
            .iter()
            .all(|x| eb.iter().all(|y| intersects(cross(*x, *y))))
        && (strictly_ahead || starts_in_contact)
}

/// Return [moving, obstruction] IDs for translation along a unit vector.
/// Reversing the direction transposes the graph. The supplied nonnegative
/// contact tolerance is in model units, applied to each triangle pair
/// both axially and in projection. Features narrower than the tolerance
/// may be missed. It does not bound how far whole bodies can penetrate.
/// Input must describe watertight solids. The caller is responsible for
/// checking tessellation error and any interference in the initial poses.
pub fn blockers(meshes: &[Mesh], axis: Point, contact: f64) -> Result<Vec<[u32; 2]>, SolveError> {
    scan(
        meshes,
        axis,
        Query {
            eps: contact,
            distance: f64::INFINITY,
            entries_only: false,
        },
    )
}

/// Test a finite straight segment on closed, outward-oriented meshes.
/// The initial interiors must be disjoint. Starting in contact permits
/// departure and sliding but blocks entry. Endpoint-only contact is allowed.
/// Projection roundoff may conservatively block exact contact at an oblique endpoint.
/// Test each next segment on the transformed meshes.
pub fn segment_blockers(
    meshes: &[Mesh],
    offset: Point,
    contact: f64,
) -> Result<Vec<[u32; 2]>, SolveError> {
    let distance = libm::sqrt(dot(offset, offset));
    if !distance.is_finite() || distance <= contact {
        return Err(invalid("Expected a nonzero finite travel beyond tolerance"));
    }
    scan(
        meshes,
        unit(offset),
        Query {
            eps: contact,
            distance,
            entries_only: false,
        },
    )
}

/// Conservative test for releasing a pre-existing overlap. Requires closed,
/// consistently outward-oriented triangle meshes. A missing edge means
/// no new material enters the opposite solid in *either* body's reference
/// frame during this straight extraction (to mesh/contact precision).
/// This does NOT certify a clear start. Never use it to label an initially
/// interfering assembly collision-free. Check final separation separately.
pub fn entry_blockers(
    meshes: &[Mesh],
    axis: Point,
    contact: f64,
) -> Result<Vec<[u32; 2]>, SolveError> {
    scan(
        meshes,
        axis,
        Query {
            eps: contact,
            distance: f64::INFINITY,
            entries_only: true,
        },
    )
}

fn scan(meshes: &[Mesh], axis: Point, query: Query) -> Result<Vec<[u32; 2]>, SolveError> {
    let contact = query.eps;
    if meshes.is_empty()
        || meshes.len() > MAX_PARTS
        || !contact.is_finite()
        || contact < 0.
        || !dot(axis, axis).is_finite()
        || (dot(axis, axis) - 1.).abs() > 1e-10
    {
        return Err(invalid(
            "Expected meshes, a unit sweep axis and finite contact tolerance",
        ));
    }
    let n = unit(axis);
    let u = unit(cross(
        if n[0].abs() < 0.8 {
            [1., 0., 0.]
        } else {
            [0., 1., 0.]
        },
        n,
    ));
    let v = cross(n, u);
    // Avoid loss of transverse precision for models placed far from zero.
    let mut lo = [f64::INFINITY; 3];
    let mut hi = [f64::NEG_INFINITY; 3];
    for p in meshes.iter().flat_map(|m| &m.vertices) {
        for k in 0..3 {
            lo[k] = lo[k].min(p[k]);
            hi[k] = hi[k].max(p[k]);
        }
    }
    let origin = core::array::from_fn(|k| 0.5 * (lo[k] + hi[k]));
    let mut trees = Vec::with_capacity(meshes.len());
    for (k, m) in meshes.iter().enumerate() {
        // Restrict the numeric range so even products of squared areas
        // remain finite for malformed host data.
        if meshes[..k].iter().any(|p| p.id == m.id)
            || m.triangles.is_empty()
            || m.vertices
                .iter()
                .flatten()
                .any(|x| !x.is_finite() || x.abs() > 1e30)
            || m.triangles
                .iter()
                .flatten()
                .any(|&i| i as usize >= m.vertices.len())
        {
            return Err(invalid("Invalid mesh vertices, indices or duplicate ID"));
        }
        let points: Vec<_> = m
            .vertices
            .iter()
            .map(|&p| {
                let q = sub(p, origin);
                [dot(q, u), dot(q, v), dot(q, n)]
            })
            .collect();
        let mut tris: Vec<_> = m
            .triangles
            .iter()
            .map(|t| t.map(|i| points[i as usize]))
            .collect();
        let root = Node::build(&mut tris);
        trees.push((m.id, root, tris));
    }
    let mut result = Vec::new();
    for (i, root, a) in &trees {
        for (j, other, b) in &trees {
            if i != j && root.hit(a, other, b, query) {
                result.push([*i, *j]);
            }
        }
    }
    result.sort_unstable();
    Ok(result)
}
