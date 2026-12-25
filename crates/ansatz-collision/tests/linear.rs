use ansatz_collision::linear::{BoxShape, WorldBox};
use ansatz_core::{so3::rotation, Entity, Geometry, Pose3, Rotation3, SolveError, Vec3};
use nalgebra::Vector3;
use std::f64::consts::{FRAC_1_SQRT_2, FRAC_PI_4};

const ZERO: [f64; 3] = [0.; 3];
const TOL: f64 = 1e-9;

fn body(id: u32, [x, y, z]: [f64; 3], vector: [f64; 3]) -> Entity {
    Entity {
        id,
        geometry: Geometry::Rigid3 {
            pose: Pose3 {
                translation: Vec3 { x, y, z },
                rotation: Rotation3 { vector },
            },
        },
    }
}

fn shape(entity: u32) -> BoxShape {
    BoxShape {
        entity,
        center: ZERO,
        half_extents: [1.; 3],
    }
}

fn cube(id: u32, center: [f64; 3]) -> WorldBox {
    WorldBox::new(&shape(id), &body(id, center, ZERO)).unwrap()
}

fn close(a: [f64; 3], b: [f64; 3]) {
    assert!(
        (Vector3::from(a) - Vector3::from(b)).norm() < 1e-11,
        "{a:?} != {b:?}"
    );
}

#[test]
fn crossing_between_clear_endpoints_accounts_for_both_translations() {
    let a = cube(1, [-4., 0., 0.]);
    let b = cube(2, [3., 0., 0.]);
    let da = [9., 1., 0.];
    let db = [-6., 1., 0.];
    let hit = a.sweep(&b, da, db, TOL).unwrap().unwrap();
    assert_eq!(hit.toi.to_bits(), (1_f64 / 3.).to_bits());
    assert_eq!(hit.normal, [1., 0., 0.]);
    assert_eq!(hit.gap, 5.);
    close(hit.point, [0., 1. / 3., 0.]);
    let flipped = b.sweep(&a, db, da, TOL).unwrap().unwrap();
    assert_eq!(flipped.toi, hit.toi);
    assert_eq!(flipped.normal, [-1., 0., 0.]);
    close(flipped.point, hit.point);
    assert_eq!(a.exit(&b, da, db, TOL).unwrap(), None);
    assert!(a.sweep(&b, da, da, TOL).unwrap().is_none());
}

#[test]
fn fast_crossing_of_thin_plates_is_distinct_from_a_corner_graze() {
    let plate = |id, x| {
        let mut geometry = shape(id);
        geometry.half_extents[0] = 1e-12;
        WorldBox::new(&geometry, &body(id, [x, 0., 0.], ZERO)).unwrap()
    };
    let a = plate(1, -1000.);
    let b = plate(2, 1000.);
    let hit = a.sweep(&b, [4000., 0., 0.], ZERO, TOL).unwrap().unwrap();
    assert_eq!(hit.normal, [1., 0., 0.]);
    assert_eq!(hit.toi, (2000. - 2e-12) / 4000.);
}

#[test]
fn touching_includes_rest_and_reversal_and_sliding_off_a_face() {
    let a = cube(1, ZERO);
    for gap in [0., TOL * 0.5, -TOL * 0.5] {
        let b = cube(2, [2. + gap, 0., 0.]);
        for da in [ZERO, [1., 0., 0.], [-1., 0., 0.]] {
            let hit = a.sweep(&b, da, ZERO, TOL).unwrap().unwrap();
            assert_eq!(hit.toi, 0.);
            assert!((hit.gap - gap).abs() < 1e-15);
            close(hit.point, [1. + gap * 0.5, 0., 0.]);
        }
        assert_eq!(a.exit(&b, [-1., 0., 0.], ZERO, TOL).unwrap(), Some(0.));
        assert_eq!(a.exit(&b, ZERO, ZERO, TOL).unwrap(), None);
        assert_eq!(a.exit(&b, [0., 4., 0.], ZERO, TOL).unwrap(), Some(0.5));
        assert_eq!(a.exit(&b, [0., 2., 0.], ZERO, TOL).unwrap(), None);
    }
}

#[test]
fn corner_prefers_outgoing_or_tangent_axis() {
    let a = cube(1, ZERO);
    let b = cube(2, [2., 2., 0.]);
    for y in [0., -1.] {
        let hit = a.sweep(&b, [1., y, 0.], ZERO, TOL).unwrap().unwrap();
        assert_eq!(hit.toi, 0.);
        assert_eq!(hit.normal, [0., 1., 0.]);
        close(hit.point, [1., 1., 0.]);
    }
}

#[test]
fn tilted_slide_releases_at_the_edge_despite_roundoff() {
    let angles = [0.6, 0.2, -1.1];
    let r = rotation(angles);
    let normal = Vector3::new(r[0][0], r[1][0], r[2][0]);
    let tangent = Vector3::new(r[0][1], r[1][1], r[2][1]);
    let tilted = |id, center| WorldBox::new(&shape(id), &body(id, center, angles)).unwrap();
    let a = tilted(1, ZERO);
    for gap in [0., -TOL * 0.5, TOL * 0.5] {
        let b = tilted(2, (normal * (2. + gap)).into());
        let da = (tangent * 4.).into();
        let hit = a.sweep(&b, da, ZERO, TOL).unwrap().unwrap();
        assert_eq!(hit.toi, 0.);
        close(hit.normal, normal.into());
        assert!((a.exit(&b, da, ZERO, TOL).unwrap().unwrap() - 0.5).abs() < 1e-12);

        // At the corner the same drive closes on the main face but departs
        // along the edge. The latter normal must win immediately.
        let edge = tilted(1, (tangent * (2. + gap)).into());
        let away = (normal + tangent).into();
        let corner = edge.sweep(&b, away, ZERO, TOL).unwrap().unwrap();
        close(corner.normal, (-tangent).into());
        assert_eq!(edge.exit(&b, away, ZERO, TOL).unwrap(), Some(0.));
    }
}

#[test]
fn a_grazing_pass_cannot_push_a_box() {
    let a = cube(1, ZERO);
    let b = cube(2, [4., 2., 0.]);
    assert!(a.sweep(&b, [8., 0., 0.], ZERO, TOL).unwrap().is_none());
    // The gap on X closes at exactly the instant Y separates.
    let c = cube(3, [4., 0., 0.]);
    assert!(a.sweep(&c, [4., 4., 0.], ZERO, TOL).unwrap().is_none());
    assert!(a.sweep(&c, [4., 5., 0.], ZERO, TOL).unwrap().is_none());
    let end = a.sweep(&b, [2., 0., 0.], ZERO, TOL).unwrap().unwrap();
    assert_eq!(end.toi, 1.);
    close(end.point, [3., 1., 0.]);
}

#[test]
fn rotating_the_whole_pair_preserves_grazing_and_endpoint_decisions() {
    for i in 1..=16 {
        let angles = [f64::from(i) * 0.23, 0.43, -0.17];
        let r = rotation(angles);
        let x = Vector3::new(r[0][0], r[1][0], r[2][0]);
        let y = Vector3::new(r[0][1], r[1][1], r[2][1]);
        let tilted = |id, center| WorldBox::new(&shape(id), &body(id, center, angles)).unwrap();
        let a = tilted(1, ZERO);
        let b = tilted(2, (x * 4. + y * 2.).into());
        let c = tilted(3, (x * 4.).into());
        let d = tilted(4, (y * 2.).into());
        let diagonal = ((x + y) * 4.).into();
        let along = (x * 2.).into();
        assert!(a.sweep(&c, diagonal, ZERO, TOL).unwrap().is_none());
        let end = a.sweep(&b, along, ZERO, TOL).unwrap().unwrap();
        assert_eq!(end.toi, 1.);
        assert_eq!(a.exit(&d, along, ZERO, TOL).unwrap(), None);
    }
}

#[test]
fn rotated_offset_face_and_oblique_motion() {
    let n = Vector3::new(FRAC_1_SQRT_2, FRAC_1_SQRT_2, 0.);
    let plate = BoxShape {
        entity: 1,
        center: [1., 0., 0.],
        half_extents: [1., 5., 2.],
    };
    let a = WorldBox::new(&plate, &body(1, ZERO, [0., 0., FRAC_PI_4])).unwrap();
    let b = cube(2, (n * 6.).into());
    let hit = a.sweep(&b, ZERO, (-n * 4.).into(), TOL).unwrap().unwrap();
    let gap = 4. - 2. * FRAC_1_SQRT_2;
    assert!((hit.gap - gap).abs() < 1e-12);
    assert!((hit.toi - gap / 4.).abs() < 1e-12);
    close(hit.normal, n.into());
    close(hit.point, (n * 2.).into());
}

#[test]
fn skew_edge_pair_is_the_first_supporting_plane() {
    // Put the midpoints of two non-parallel edges in contact, then back B
    // up three units along the unique common normal.
    let angle = [0.59, 0.40, -0.83];
    let r = rotation(angle);
    let axis = |i: usize| Vector3::new(r[0][i], r[1][i], r[2][i]);
    let normal = Vector3::x().cross(&axis(1)).normalize();
    let witness = Vector3::new(0., normal.y.signum(), normal.z.signum());
    let support = |u: Vector3<f64>| u * normal.dot(&u).signum();
    let center = witness + support(axis(0)) + support(axis(2)) + normal * 3.;
    let a = cube(1, ZERO);
    let b = WorldBox::new(&shape(2), &body(2, center.into(), angle)).unwrap();
    let hit = a
        .sweep(&b, ZERO, (-normal * 6.).into(), TOL)
        .unwrap()
        .unwrap();
    assert!((hit.gap - 3.).abs() < 1e-12);
    assert!((hit.toi - 0.5).abs() < 1e-12);
    close(hit.normal, normal.into());
    close(hit.point, witness.into());
}

#[test]
fn rejects_invalid_geometry_motion_and_initial_overlap() {
    let rigid = body(1, ZERO, ZERO);
    let a = cube(1, ZERO);
    let b = cube(2, [1.9, 0., 0.]);
    let invalid = |result| assert!(matches!(result, Err(SolveError::InvalidModel { .. })));
    invalid(a.sweep(&b, ZERO, [10., 0., 0.], TOL));
    assert!(a.exit(&b, ZERO, ZERO, TOL).is_err());
    let c = cube(3, [4., 0., 0.]);
    invalid(a.sweep(&a, ZERO, ZERO, TOL));
    invalid(a.sweep(&c, [f64::NAN; 3], ZERO, TOL));
    invalid(a.sweep(&c, ZERO, [f64::MAX; 3], TOL));
    for x in [0., -1., f64::NAN, f64::INFINITY] {
        let mut bad = shape(1);
        bad.half_extents[0] = x;
        assert!(WorldBox::new(&bad, &rigid).is_err());
        invalid(a.sweep(&c, ZERO, ZERO, x));
    }
    assert!(WorldBox::new(&shape(2), &rigid).is_err());
    assert!(WorldBox::new(&shape(1), &body(1, ZERO, [f64::MAX; 3])).is_err());
    assert!(WorldBox::new(
        &shape(1),
        &Entity {
            id: 1,
            geometry: Geometry::Point2 { x: 0., y: 0. }
        }
    )
    .is_err());
    let mut json = serde_json::to_value(shape(1)).unwrap();
    json["radius"] = 1.into();
    assert!(serde_json::from_value::<BoxShape>(json).is_err());
}
