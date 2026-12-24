//! Time-coherent separating planes. For a fixed axis, a strict gap in the
//! same direction at both ends also separates every linearly interpolated
//! vertex pair in between. Inflate the gap for curved rotational paths.
//! No separation certificate => subdivide with the assembly solver.
use super::{Body, MeshContact, MeshStats};
use ansatz_core::{so3::rotation, Entity, Geometry};
use nalgebra::{Isometry3, Matrix3, Point3, Vector3};
use parry3d_f64::{
    bounding_volume::{Aabb, BoundingVolume},
    query::{details::closest_points_segment_segment, ClosestPoints, PointQuery},
    shape::Triangle,
};

type V = Vector3<f64>;
type P = Point3<f64>;

struct Frame {
    r: Matrix3<f64>,
    abs: Matrix3<f64>,
    t: V,
}

impl Frame {
    fn new(entity: &Entity) -> Self {
        let Geometry::Rigid3 { pose } = entity.geometry else {
            unreachable!()
        };
        let m = rotation(pose.rotation.vector);
        let r = Matrix3::from_fn(|i, j| m[i][j]);
        let t = pose.translation;
        Self {
            r,
            abs: r.abs(),
            t: V::new(t.x, t.y, t.z),
        }
    }

    fn bounds(&self, aabb: &Aabb) -> Aabb {
        let center = self.r * aabb.center() + self.t;
        let half = self.abs * aabb.half_extents();
        Aabb::new(center - half, center + half)
    }

    fn triangle(&self, tri: &Triangle) -> Triangle {
        let map = |p: P| self.r * p + self.t;
        Triangle::new(map(tri.a), map(tri.b), map(tri.c))
    }
}

pub(super) struct Sweep<'a> {
    pub(super) body: &'a Body,
    start: Frame,
    end: Frame,
    pub(super) bounds: Aabb,
    padding: f64,
    pub(super) changed: bool,
}

impl<'a> Sweep<'a> {
    pub(super) fn new(body: &'a Body, from: &Entity, to: &Entity, max_angle: f64) -> Self {
        let start = Frame::new(from);
        let end = Frame::new(to);
        let local = body.shape.local_aabb();
        let radius = local.mins.coords.abs().sup(&local.maxs.coords.abs()).norm();
        // ||R1-R0||_F² = 8 sin²(theta/2). Tracking accepts at most 10°
        // per body. Linear interpolation error is bounded by max |x''|/8.
        // For SLERP + linear translation this is r * theta²/8. For a screw
        // about an offset axis also allow curvature of the origin's path:
        // its orbit radius is at most |delta t|/(2 sin(theta/2)).
        // Use the largest link angle for the origin, since a translating
        // parallelogram coupler follows the crank's arc without rotating.
        // This covers circular arcs up to that angle, not arbitrary curves.
        let s2 = (end.r - start.r).norm_squared() / 8.;
        let dt = (end.t - start.t).norm();
        let arc = 0.51 * s2 * radius + 0.13 * max_angle * dt;
        let scale = 1. + radius + start.t.norm() + end.t.norm();
        let padding = arc + 64. * f64::EPSILON * scale;
        let bounds = start
            .bounds(&local)
            .merged(&end.bounds(&local))
            .loosened(padding);
        Self {
            body,
            start,
            end,
            bounds,
            padding,
            changed: from != to,
        }
    }

    fn swept(&self, aabb: Aabb) -> Aabb {
        let initial = self.start.bounds(&aabb);
        if self.changed {
            initial.merged(&self.end.bounds(&aabb))
        } else {
            initial
        }
    }

    fn face(&self, index: u32) -> [Triangle; 2] {
        let t = self.body.shape.triangle(index);
        [self.start.triangle(&t), self.end.triangle(&t)]
    }

    pub(super) fn check(
        &self,
        other: &Self,
        clearance: f64,
        stats: &mut MeshStats,
    ) -> Option<MeshContact> {
        if !self.bounds.loosened(clearance).intersects(&other.bounds) {
            return None;
        }
        stats.candidates += 1;
        let margin = clearance + self.padding + other.padding;
        let (a, b) = (&self.body.shape, &other.body.shape);
        let faces = a.bvh().leaf_pairs(b.bvh(), |u, v| {
            self.swept(u.aabb())
                .loosened(margin)
                .intersects(&other.swept(v.aabb()))
        });
        for (i, j) in faces {
            stats.triangle_tests += 1;
            if let Some((p, q)) = possible_hit(self.face(i), other.face(j), margin) {
                let delta = q - p;
                let gap = delta.norm();
                let normal = delta.try_normalize(0.).unwrap_or_else(V::zeros);
                return Some(MeshContact {
                    pair: [self.body.id, other.body.id],
                    triangles: [i, j],
                    gap,
                    normal: normal.into(),
                    point: (p.coords + delta * 0.5).into(),
                });
            }
        }
        None
    }
}

fn interval(t: &Triangle, axis: V) -> (f64, f64) {
    let [a, b, c] = [t.a, t.b, t.c].map(|p| axis.dot(&p.coords));
    (a.min(b).min(c), a.max(b).max(c))
}

fn possible_hit(a: [Triangle; 2], b: [Triangle; 2], margin: f64) -> Option<(P, P)> {
    let separates = |axis: V| {
        let pad = margin * axis.norm();
        let (amin, amax) = interval(&a[0], axis);
        let (bmin, bmax) = interval(&b[0], axis);
        if amax + pad < bmin {
            interval(&a[1], axis).1 + pad < interval(&b[1], axis).0
        } else if bmax + pad < amin {
            interval(&b[1], axis).1 + pad < interval(&a[1], axis).0
        } else {
            false
        }
    };
    // Cheap common cases first. The closest-feature axis below also handles
    // coplanar triangles, skew edges and Euclidean clearance at sharp corners.
    if separates(a[0].scaled_normal())
        || separates(b[0].scaled_normal())
        || separates(V::x())
        || separates(V::y())
        || separates(V::z())
    {
        return None;
    }
    let (p, q) = witnesses(&a[0], &b[0]);
    // Even for an intersecting or numerically ill-conditioned pair, witnesses
    // alone cannot clear an interval: test *all* vertex projections.
    if separates(q - p) || separates(a[1].scaled_normal()) || separates(b[1].scaled_normal()) {
        return None;
    }
    // At a just-cleared corner the closest axis can vary sharply with
    // roundoff. Test the same axes when retracing the interval in reverse.
    let (r, s) = witnesses(&a[1], &b[1]);
    if separates(s - r) {
        return None;
    }
    for k in 0..2 {
        for e in a[k].edges_scaled_directions() {
            for f in b[k].edges_scaled_directions() {
                if separates(e.cross(&f)) {
                    return None;
                }
            }
        }
    }
    Some((p, q))
}

// For initially disjoint triangles a closest pair lies on two edges or
// between a vertex and a face. Enumerating the features keeps ties stable.
fn witnesses(a: &Triangle, b: &Triangle) -> (P, P) {
    let mut best = (a.a, b.a);
    let mut d2 = (a.a - b.a).norm_squared();
    let mut consider = |p: P, q: P| {
        let distance = (p - q).norm_squared();
        if distance < d2 {
            best = (p, q);
            d2 = distance;
        }
    };
    for p in a.vertices() {
        consider(*p, b.project_local_point(p, false).point);
    }
    for q in b.vertices() {
        consider(a.project_local_point(q, false).point, *q);
    }
    for u in a.edges() {
        for v in b.edges() {
            if let ClosestPoints::WithinMargin(p, q) =
                closest_points_segment_segment(&Isometry3::identity(), &u, &v, f64::MAX)
            {
                consider(p, q);
            }
        }
    }
    best
}
