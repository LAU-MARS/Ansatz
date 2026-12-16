//! Spatial tracking without any downloaded assembly data.
use ansatz_core::tracking::{BranchKind, MotionSession, TrackedReport, TrackingStop};
use serde_json::{json, Value};
use std::f64::consts::{PI, TAU};

type V = [f64; 3];
const O: V = [0.; 3];
const X: V = [1., 0., 0.];
const Y: V = [0., 1., 0.];
const Z: V = [0., 0., 1.];

fn point([x, y, z]: V) -> Value {
    json!({"x":x,"y":y,"z":z})
}

fn pin(id: u32, a: u32, b: u32, p: V, n: V) -> Value {
    let line = json!({"origin":point(p),"direction":point(n)});
    json!({"id":id,"kind":{"type":"revolute","a":a,"b":b,"a_axis":line,"b_axis":line}})
}

fn ball(id: u32, a: u32, b: u32, p: V) -> Value {
    json!({"id":id,"kind":{"type":"spherical","a":a,"b":b,"a_point":point(p),"b_point":point(p)}})
}

fn rig(n: u32, mut joints: Vec<Value>) -> Value {
    let bodies: Vec<_> = (1..=n)
        .map(|id| {
            json!({"id":id,"geometry":{"type":"rigid3","pose":{
                "translation":point(O),"rotation":{"vector":O}
            }}})
        })
        .collect();
    joints.push(json!({"id":90,"kind":{"type":"fixed","a":1}}));
    json!({"model":{"entities":bodies,"constraints":joints}})
}

fn session(model: Value) -> MotionSession {
    MotionSession::compile(serde_json::from_value(model).unwrap()).unwrap()
}

fn angle(r: &TrackedReport, id: u32) -> f64 {
    r.phases
        .iter()
        .find(|p| p.constraint_id == id)
        .unwrap()
        .value
}

fn cardan() -> Value {
    rig(
        4,
        vec![
            pin(1, 1, 2, O, X),
            pin(2, 2, 3, O, Y),
            pin(3, 3, 4, O, Z),
            pin(4, 1, 4, O, [3f64.sqrt() / 2., 0.5, 0.]),
        ],
    )
}

#[test]
fn cardan_two_roots_follow_the_unwrapped_output_law() {
    for side in [-1, 1] {
        let mut s = session(cardan());
        let first = s.select_branches(1, &[side]).unwrap();
        let zero = angle(&first, 4);
        assert_eq!(first.report.dof_remaining, 0);
        assert_eq!(first.steps, 0);
        assert!((zero.abs() - if side == 1 { PI } else { 0. }).abs() < 1e-9);
        for t in [0.4, TAU, -TAU, 0.] {
            let path = s.drive_traced(1, t).unwrap();
            assert!(path.result.reached);
            let expected = if t == 0.4 {
                t.sin().atan2(t.cos() * 3f64.sqrt() / 2.)
            } else {
                t
            };
            assert!((angle(&path.result, 4) - zero - expected).abs() < 1e-8);
            for frame in path.frames {
                let branch = frame.branches[0];
                assert_eq!(branch.kind, BranchKind::Spherical4R);
                assert_eq!(branch.side, side);
                assert!((0.86..=1.).contains(&branch.margin));
            }
            let again = s.drive(1, t).unwrap();
            assert_eq!(again.report.entities, path.result.report.entities);
            assert_eq!(again.report.stats.reused_components, 1);
        }
    }
}

#[test]
fn branch_selection_is_checked_transactionally_before_motion() {
    let mut model = cardan();
    model["limits"] = json!([{"joint_id":4,"min":-0.2,"max":0.2}]);
    let mut s = session(model);
    let before = s.snapshot();
    for invalid in [&[][..], &[1, 1], &[0], &[2], &[1]] {
        assert!(s.select_branches(1, invalid).is_err());
        assert_eq!(s.snapshot(), before);
    }
    s.select_branches(1, &[-1]).unwrap();
    let limited = s.drive(1, 0.4).unwrap();
    assert_eq!(limited.stopped, Some(TrackingStop::JointLimit));
    assert_eq!(limited.blocking_joint, Some(4));
    assert!((angle(&limited, 4) - 0.2).abs() < 1e-8);
    assert!(s.select_branches(1, &[1]).is_err());
    assert_eq!(s.snapshot(), limited.report);
    assert!(s.drive(1, 0.).unwrap().reached);
}

#[test]
fn shared_input_orders_loops_by_joint_id_and_preserves_two_free_spins() {
    let h = 48f64.sqrt();
    let model = rig(
        6,
        vec![
            pin(1, 1, 2, O, Z),
            ball(5, 2, 5, [4., -3., -3.5]),
            ball(6, 5, 6, [-20., 0.8 * h, -3.5 - 0.6 * h]),
            pin(7, 1, 6, [-24., 0., -3.5], [0., 0.6, 0.8]),
            ball(2, 2, 3, [0., 5., 3.5]),
            ball(3, 3, 4, [24., 6.4, 8.3]),
            pin(4, 1, 4, [24., 0., 3.5], [0., -0.6, 0.8]),
        ],
    );
    for signs in [[1, 1], [1, -1], [-1, 1], [-1, -1]] {
        let mut s = session(model.clone());
        let initial = s.select_branches(1, &signs).unwrap();
        assert_eq!(initial.report.dof_remaining, 2);
        for t in [-0.4, 0.4, 0.] {
            let path = s.drive_traced(1, t).unwrap();
            assert!(path.result.reached);
            for frame in path.frames {
                assert_eq!(frame.branches.len(), 2);
                for (i, side) in signs.iter().enumerate() {
                    let b = frame.branches[i];
                    assert_eq!(b.kind, BranchKind::Rssr);
                    assert_eq!(b.joints, [[1, 2, 3, 4], [1, 5, 6, 7]][i]);
                    assert_eq!(b.side, *side);
                }
            }
            if t == 0. {
                for id in [4, 7] {
                    assert!((angle(&initial, id) - angle(&path.result, id)).abs() < 1e-8);
                }
            }
        }
    }
}

#[test]
fn antipodal_rod_assembly_is_regular() {
    let mut s = session(rig(
        4,
        vec![
            pin(1, 1, 2, [0., 0., -2.], X),
            ball(2, 2, 3, O),
            ball(3, 3, 4, Y),
            pin(4, 1, 4, X, Z),
        ],
    ));
    let opposite = s.select_branches(1, &[1]).unwrap();
    assert!((angle(&opposite, 4).abs() - PI / 2.).abs() < 1e-9);
    assert!(s.drive(1, 0.01).unwrap().reached);
}

#[test]
fn slender_cranks_preserve_the_projection_and_still_detect_a_gap() {
    for length in [100., 500., 1000., 10000., 100000.] {
        let mut thin = session(rig(
            4,
            vec![
                pin(1, 1, 2, [0., -0.1, -length], X),
                ball(2, 2, 3, [0., 0., -length]),
                ball(3, 3, 4, [0.1, 0.1, 0.]),
                pin(4, 1, 4, [0.1, 0., 0.], Z),
            ],
        ));
        let moved = thin.drive(1, 0.001 / length).unwrap();
        assert!(moved.reached, "{:?}", moved.stopped);
        assert!(moved.branches[0].margin > 0.99);
        assert!((angle(&moved, 4).sin() + 0.01).abs() < 1e-8);
        let gap = thin.drive(1, 0.2 / length).unwrap();
        assert_eq!(gap.stopped, Some(TrackingStop::Singular));
        assert_eq!(gap.steps, 0);
    }
}

fn reversed_rod() -> Value {
    let h = 39f64.sqrt();
    rig(
        4,
        vec![
            pin(1, 2, 1, [-12., 0., 0.], Z),
            ball(2, 2, 3, [-12., 5., 0.]),
            ball(3, 3, 4, [7., 0.8 * h, 0.6 * h]),
            pin(4, 1, 4, [12., 0., 0.], [0., -0.6, 0.8]),
        ],
    )
}

#[test]
fn reversed_drive_cannot_jump_a_gap_and_can_still_back_out() {
    let mut s = session(reversed_rod());
    let initial = s.select_branches(1, &[1]).unwrap();
    let failed = s.drive_traced(1, -PI).unwrap();
    assert_eq!(failed.result.stopped, Some(TrackingStop::Singular));
    assert!(failed.frames.is_empty());
    assert_eq!(initial.report, s.snapshot());
    assert!(s.drive(1, PI).unwrap().reached);
    assert!(s.drive(1, 0.).unwrap().reached);
}

#[test]
fn floating_rod_still_has_a_guard_when_drive_endpoints_are_reversed() {
    let mut model = reversed_rod();
    model["model"]["constraints"].as_array_mut().unwrap().pop();
    let mut s = session(model);
    assert!(s.select_branches(1, &[1]).is_err());
    let stopped = s.drive(1, -PI).unwrap();
    assert_eq!(stopped.stopped, Some(TrackingStop::Singular));
    assert_eq!(stopped.branches[0].joints, [1, 2, 3, 4]);
    assert_eq!(stopped.steps, 0);
}

#[test]
fn distant_axis_origins_do_not_erase_a_spherical_guard_during_motion() {
    // The same rocker lines can be specified far from their common center.
    // Re-intersecting the moved lines at each step lost the guard at 0.41.
    let hinge = |id, a, b, n: V| pin(id, a, b, n.map(|x| 2e6 * x), n);
    let mut s = session(rig(
        4,
        vec![
            hinge(1, 1, 2, [-1., 0., 0.]),
            hinge(2, 2, 3, [-0.5000000000000001, 0.8660254037844387, 0.]),
            hinge(
                3,
                3,
                4,
                [0.6515001776012856, 0.7316848148445207, 0.2004615931080879],
            ),
            hinge(4, 1, 4, [0.5000000000000001, 0., 0.8660254037844387]),
        ],
    ));
    s.select_branches(1, &[1]).unwrap();
    for n in 1..60 {
        let step = s.drive(1, f64::from(n) / 100.).unwrap();
        assert!(step.reached, "{n}: {:?}", step.stopped);
        assert_eq!(step.branches[0].side, 1);
    }
    let before = s.snapshot();
    let stopped = s.drive(1, 0.6).unwrap();
    assert_eq!(stopped.stopped, Some(TrackingStop::Singular));
    assert_eq!(before, s.snapshot());
}

#[test]
fn rssr_rejects_a_narrow_gap_away_from_both_endpoints_and_midpoint() {
    // From spatial_cases.narrow_gap: at 2.137° the rod falls 5 nm short,
    // but at 0°, 2.5° and 5° the output circle still has two solutions.
    let mut input = rig(
        4,
        vec![
            pin(1, 1, 2, [-12., 0., 0.], Z),
            ball(2, 2, 3, [-16.9965226096757, 0.1864451956998227, 0.]),
            ball(
                3,
                3,
                4,
                [
                    4.001204388648464,
                    -0.11104958985506205,
                    -0.08328719239129653,
                ],
            ),
            pin(4, 1, 4, [12., 0., 0.], [0., -0.6, 0.8]),
        ],
    );
    input["model"]["params"] = json!({"tolerance":1e-11});
    for side in [-1, 1] {
        let mut s = session(input.clone());
        let before = s.select_branches(1, &[side]).unwrap();
        let blocked = s.drive_traced(1, 5_f64.to_radians()).unwrap();
        assert!(blocked.frames.is_empty());
        assert_eq!(blocked.result.stopped, Some(TrackingStop::Singular));
        assert_eq!(before.report, s.snapshot());
        assert!(s.drive(1, 2_f64.to_radians()).unwrap().reached);
    }
}
