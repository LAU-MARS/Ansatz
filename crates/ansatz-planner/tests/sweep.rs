use ansatz_core::SolveError;
use ansatz_planner::sweep::{blockers, segment_blockers, Mesh};
use ansatz_planner::MAX_PARTS;

type Point = [f64; 3];
const X: Point = [1., 0., 0.];
const Y: Point = [0., 1., 0.];
const Z: Point = [0., 0., 1.];
const EPS: f64 = 1e-7;

fn cuboid(id: u32, lo: Point, hi: Point) -> Mesh {
    Mesh {
        id,
        vertices: (0..8)
            .map(|i| std::array::from_fn(|k| if i & (1 << k) == 0 { lo[k] } else { hi[k] }))
            .collect(),
        triangles: vec![
            [0, 2, 3],
            [0, 3, 1],
            [4, 5, 7],
            [4, 7, 6],
            [0, 1, 5],
            [0, 5, 4],
            [2, 6, 7],
            [2, 7, 3],
            [0, 4, 6],
            [0, 6, 2],
            [1, 3, 7],
            [1, 7, 5],
        ],
    }
}

fn cube(id: u32, lo: Point) -> Mesh {
    cuboid(id, lo, lo.map(|x| x + 1.))
}

fn tetrahedron(id: u32, vertices: [Point; 4]) -> Mesh {
    Mesh {
        id,
        vertices: vertices.into(),
        triangles: vec![[0, 2, 1], [0, 1, 3], [1, 2, 3], [2, 0, 3]],
    }
}

#[test]
fn touching_boxes_allow_sliding_and_separation_but_block_entry() {
    let meshes = [cube(91, [0.; 3]), cube(10, X)];
    for eps in [0., EPS] {
        assert_eq!(blockers(&meshes, X, eps).unwrap(), [[91, 10]]);
        assert_eq!(blockers(&meshes, [-1., 0., 0.], eps).unwrap(), [[10, 91]]);
        for axis in [Y, Z] {
            assert!(blockers(&meshes, axis, eps).unwrap().is_empty());
        }
    }
}

#[test]
fn contact_tolerance_applies_both_along_and_across_the_path() {
    let touching = [cube(1, [0.; 3]), cube(2, [1. - EPS / 2., 0., 0.])];
    assert_eq!(blockers(&touching, X, EPS).unwrap(), [[1, 2]]);
    assert!(blockers(&touching, Y, EPS).unwrap().is_empty());
    for axis in [X, Y] {
        assert_eq!(blockers(&touching, axis, 0.).unwrap(), [[1, 2], [2, 1]]);
    }
}

#[test]
fn moving_the_world_origin_does_not_turn_separation_into_interlocking() {
    let axis = [0.5773502691896258; 3];
    for o in [0., 268435456.] {
        let top = cuboid(0, [o - 32., o, o + 32.], [o, o + 32., o + 64.]);
        let bottom = cuboid(1, [o - 32., o, o], [o, o + 32., o + 32.]);
        assert_eq!(blockers(&[top, bottom], axis, EPS).unwrap(), [[1, 0]]);
    }
}

#[test]
fn thin_obstruction_between_clear_endpoints_even_on_a_narrow_strip() {
    let slider = cuboid(4, [0.; 3], [0.01, 1., 1.]);
    let foil = cuboid(1, [2.45123, 0.9999, 0.1], [2.45124, 2., 0.9]);
    // The slider is completely clear at x = 0, 1, 2, 3, ...
    assert_eq!(blockers(&[slider, foil], X, EPS).unwrap(), [[4, 1]]);
}

#[test]
fn overlapping_projected_bounds_still_require_overlapping_triangle_interiors() {
    // The projected triangle of the lower tetrahedron ends at x + y = 2.
    for t in [1.5, 1., 0.9] {
        let lower = tetrahedron(0, [[0.; 3], [2., 0., 0.], [0., 2., 0.], Z]);
        let upper = tetrahedron(1, [[t, t, 2.], [3., t, 2.], [t, 3., 2.], [t, t, 3.]]);
        let expected = if t < 1. { vec![[0, 1]] } else { vec![] };
        assert_eq!(blockers(&[lower, upper], Z, EPS).unwrap(), expected);
    }
}

#[test]
fn sloped_contact_requires_depth_order_at_the_same_projected_point() {
    // The z intervals overlap and the projections coincide. The shared face z = x
    // separates the solids throughout the upward sweep of the upper one.
    let [a, b, c] = [[0.; 3], [2., 0., 2.], [0., 2., 0.]];
    let upper = tetrahedron(6, [a, b, c, Z]);
    let lower = tetrahedron(8, [a, c, b, [0., 0., -1.]]);
    let pair = [upper, lower];
    assert_eq!(blockers(&pair, Z, EPS).unwrap(), [[8, 6]]);
    assert_eq!(
        segment_blockers(&pair, [0., 0., 0.1], EPS).unwrap(),
        [[8, 6]]
    );
}

// Analytic time intervals of two unit boxes with relative position delta.
// Each axis requires delta - 1 < velocity * t < delta + 1 at the same
// t between zero and duration.
fn enters(delta: Point, velocity: Point, duration: f64) -> bool {
    let (mut start, mut stop) = (0_f64, duration);
    for (d, v) in delta.into_iter().zip(velocity) {
        if v == 0. {
            if d.abs() >= 1. {
                return false;
            }
            continue;
        }
        let (a, b) = ((d - 1.) / v, (d + 1.) / v);
        start = start.max(a.min(b));
        stop = stop.min(a.max(b));
    }
    start + EPS < stop
}

#[test]
fn oblique_sweeps_match_box_intervals_and_reversing_transposes_the_graph() {
    let neg = |p: Point| p.map(|x| -x);
    for axis in [X, [0.6, -0.8, 0.], [2. / 3., 1. / 3., -2. / 3.]] {
        for x in -2..=2 {
            for y in -2..=2 {
                for z in -2..=2 {
                    let d = [x, y, z].map(f64::from);
                    let pair = [cube(7, [0.; 3]), cube(2, d)];
                    let mut expected = vec![];
                    if enters(neg(d), axis, f64::INFINITY) {
                        expected.push([2, 7]);
                    }
                    if enters(d, axis, f64::INFINITY) {
                        expected.push([7, 2]);
                    }
                    let edges = blockers(&pair, axis, EPS).unwrap();
                    assert_eq!(edges, expected, "delta {d:?}, axis {axis:?}");
                    let mut transposed: Vec<_> = edges.iter().map(|&[a, b]| [b, a]).collect();
                    transposed.sort_unstable();
                    assert_eq!(blockers(&pair, neg(axis), EPS).unwrap(), transposed);
                }
            }
        }
    }
}

#[test]
fn invalid_inputs_fail_before_indexing_or_projecting() {
    let invalid = |meshes: &[Mesh], axis, eps| {
        assert!(matches!(
            blockers(meshes, axis, eps),
            Err(SolveError::InvalidModel { .. })
        ))
    };
    let mut meshes = [cube(1, [0.; 3])];
    for axis in [[0.; 3], [1., 0., 1.], [f64::NAN, 0., 0.]] {
        invalid(&meshes, axis, EPS);
    }
    for eps in [-1., f64::INFINITY, f64::NAN] {
        invalid(&meshes, X, eps);
    }
    invalid(&[], X, EPS);
    invalid(&[cube(1, [0.; 3]), cube(1, X)], X, EPS);
    let too_many: Vec<_> = (0..=MAX_PARTS).map(|id| cube(id as u32, X)).collect();
    invalid(&too_many, X, EPS);
    for x in [f64::INFINITY, f64::NAN, 1e31] {
        meshes[0].vertices[0][0] = x;
        invalid(&meshes, X, EPS);
    }
    meshes[0].vertices[0][0] = 0.;
    meshes[0].triangles[0][0] = 8;
    invalid(&meshes, X, EPS);
    meshes[0].triangles.clear();
    invalid(&meshes, X, EPS);
}

#[test]
fn finite_segments_stop_before_an_obstacle_and_rebase_at_the_corner() {
    let a = cube(1, [0.; 3]);
    let b = cube(2, [2., 0., 0.]);
    let c = cube(3, [1., 2., 0.]);
    let mut meshes = [a, b, c];
    let blocked = |ms: &[Mesh], dir| {
        segment_blockers(ms, dir, EPS)
            .unwrap()
            .into_iter()
            .filter(|e| e[0] == 1)
            .collect::<Vec<_>>()
    };
    assert!(blocked(&meshes, X).is_empty());
    assert_eq!(blocked(&meshes, [1.01, 0., 0.]), [[1, 2]]);
    assert!(blocked(&meshes, [0., 2., 0.]).is_empty());
    for p in &mut meshes[0].vertices {
        p[0] += 1.;
    }
    // The first leg ended touching B. Continuing into B must now block.
    assert_eq!(blocked(&meshes, [0.25, 0., 0.]), [[1, 2]]);
    assert_eq!(blocked(&meshes, [0., 2., 0.]), [[1, 3]]);
    assert!(segment_blockers(&meshes, [0.; 3], EPS).is_err());
    assert!(segment_blockers(&meshes, [0., f64::NAN, 1.], EPS).is_err());
}

#[test]
fn short_segments_distinguish_initial_entry_from_sliding_and_departure() {
    for eps in [0., EPS] {
        for gap in [0., eps / 2.] {
            let pair = [cube(1, [0.; 3]), cube(2, [1. + gap, 0., 0.])];
            for d in [0.25, 0.99, 1., 1.01] {
                assert_eq!(segment_blockers(&pair, [d, 0., 0.], eps).unwrap(), [[1, 2]]);
                assert_eq!(
                    segment_blockers(&pair, [-d, 0., 0.], eps).unwrap(),
                    [[2, 1]]
                );
                assert!(segment_blockers(&pair, [0., d, 0.], eps)
                    .unwrap()
                    .is_empty());
            }
        }
    }
}

#[test]
fn oblique_segments_match_analytic_box_intervals() {
    for offset in [[0.25, 0.125, 0.], [1.25, -0.5, 0.75], [2.4, 0.8, -1.2]] {
        for x in -2..=2 {
            for y in -2..=2 {
                for z in -2..=2 {
                    let d = [x, y, z].map(f64::from);
                    if d == [0.; 3] {
                        continue; // Initial interpenetration is outside the segment contract.
                    }
                    let pair = [cube(1, [0.; 3]), cube(2, d)];
                    let mut expected = vec![];
                    if enters(d, offset, 1.) {
                        expected.push([1, 2]);
                    }
                    if enters(d.map(|v| -v), offset, 1.) {
                        expected.push([2, 1]);
                    }
                    assert_eq!(
                        segment_blockers(&pair, offset, EPS).unwrap(),
                        expected,
                        "delta {d:?}, offset {offset:?}"
                    );
                }
            }
        }
    }
}

#[test]
fn release_allows_only_the_retreat_of_an_existing_overlap() {
    use ansatz_planner::sweep::entry_blockers;
    let meshes = [cube(1, [0.; 3]), cube(2, [0.9, 0., 0.])];
    assert_eq!(blockers(&meshes, X, EPS).unwrap(), [[1, 2], [2, 1]]);
    assert_eq!(entry_blockers(&meshes, X, EPS).unwrap(), [[1, 2]]);
    assert_eq!(
        entry_blockers(&meshes, [-1., 0., 0.], EPS).unwrap(),
        [[2, 1]]
    );
    // Sliding an overlapping plate sideways would expose new material on
    // its way out even though total overlap volume never increases.
    let slider = [cube(1, [0.; 3]), cuboid(2, [0.9, -2., 0.], [2., 3., 1.])];
    assert_eq!(entry_blockers(&slider, Y, EPS).unwrap(), [[1, 2], [2, 1]]);
    let extra = [
        cube(1, [0.; 3]),
        cube(2, [0.9, 0., 0.]),
        cube(3, [3., 0., 0.]),
    ];
    assert!(entry_blockers(&extra, X, EPS).unwrap().contains(&[2, 3]));
}
