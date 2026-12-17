//! A slotted rocker with a cylindrical follower. No CAD downloads required.
use ansatz_core::{
    incremental::Coordinate::{Rotation, Slide},
    tracking::{BranchKind, MotionSession, TrackedReport, TrackingStop},
};
use serde_json::{json, Value};
use std::f64::consts::{PI, TAU};

type V = [f64; 3];
const O: V = [0.; 3];
const X: V = [1., 0., 0.];
const Z: V = [0., 0., 1.];
const H: V = [-4., 0., 0.];
fn point([x, y, z]: V) -> Value {
    json!({"x":x,"y":y,"z":z})
}

fn rig(p: V, u: V) -> Value {
    let joint = |id: u32, kind: &str, a: u32, b: u32, p: V, n: V| {
        let axis = json!({"origin":point(p),"direction":point(n)});
        json!({"id":id,"kind":{"type":kind,"a":a,"b":b,"a_axis":axis,"b_axis":axis}})
    };
    let bodies: Vec<_> = (1..=4)
        .map(|id| {
            json!({"id":id,"geometry":{"type":"rigid3","pose":{
                "translation":point(O),"rotation":{"vector":O}
            }}})
        })
        .collect();
    json!({"model":{"entities":bodies,"constraints":[
        joint(11,"revolute",1,2,O,Z),
        joint(12,"cylindrical",2,3,p,Z),
        joint(13,"cylindrical",4,3,H,u),
        joint(14,"revolute",1,4,H,Z),
        {"id":90,"kind":{"type":"fixed","a":1}}
    ]}})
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

fn blocked(s: &mut MotionSession, id: u32, t: f64) {
    let before = s.snapshot();
    let path = s.drive_traced(id, t).unwrap();
    assert_eq!(path.result.stopped, Some(TrackingStop::Singular));
    assert_eq!(path.result.steps, 0);
    assert!(path.frames.is_empty());
    assert_eq!(s.snapshot(), before);
}

#[test]
fn crank_can_turn_both_ways_and_follow_either_assembly() {
    for side in [-1, 1] {
        let mut s = session(rig([2., 0., 0.], X));
        let start = s.select_branches(11, &[side]).unwrap();
        assert_eq!(start.branches[0].joints, [11, 12, 13, 14]);
        for target in [TAU, -TAU, 0.] {
            let path = s.drive_traced(11, target).unwrap();
            assert!(path.result.reached, "{:?}", path.result.stopped);
            for frame in path.frames {
                let b = frame.branches[0];
                assert_eq!(b.kind, BranchKind::Rccr);
                assert_eq!(b.side, side);
                assert!((b.margin - 1.).abs() < 1e-9);
                let phi = frame
                    .report
                    .joints
                    .iter()
                    .find(|j| j.constraint_id == 14)
                    .unwrap()
                    .value;
                let expected = frame.applied.sin().atan2(2. + frame.applied.cos());
                assert!(((phi - expected).cos() - f64::from(side)).abs() < 1e-9);
            }
            assert!((angle(&path.result, 14) - angle(&start, 14)).abs() < 1e-8);
        }
    }
}

#[test]
fn rocker_cannot_cross_the_thirty_degree_toggle_even_with_legal_endpoints() {
    for side in [-1, 1] {
        let mut s = session(rig([2., 0., 0.], X));
        let first = s.select_branches(14, &[side]).unwrap();
        assert_eq!(first.branches[0].joints, [14, 13, 12, 11]);
        assert!((angle(&first, 11).cos() - f64::from(side)).abs() < 1e-9);
        for t in [PI / 6., -PI / 6., PI, -TAU, 2. * TAU] {
            blocked(&mut s, 14, t);
        }
        for t in [0.5, -0.5, 0.] {
            let r = s.drive(14, t).unwrap();
            assert!(r.reached, "{:?}", r.stopped);
            let theta = angle(&r, 11);
            assert!(((theta - t).sin() - 2. * t.sin()).abs() < 1e-8);
            assert_eq!(r.branches[0].side, side);
            blocked(&mut s, 14, PI);
        }
    }
}

#[test]
fn both_cylinder_channels_distinguish_locked_motion_from_a_toggle() {
    let model = rig([0., 2., 0.], [4., 2., 0.]);
    for (id, axis) in [(12, Slide), (13, Rotation)] {
        let mut s = session(model.clone());
        let initial = s.snapshot();
        let current = s.coordinate_value(id, axis).unwrap();
        let path = s.drive_coordinate_traced(id, axis, current + 0.1).unwrap();
        assert_eq!(path.result.stopped, Some(TrackingStop::LockedCoordinate));
        assert!(path.frames.is_empty());
        assert_eq!(s.snapshot(), initial);
        assert!(s.drive_coordinate(id, axis, current).unwrap().reached);
    }
    let mut s = session(model.clone());
    for target in [TAU, 0.] {
        let r = s.drive_coordinate(12, Rotation, target).unwrap();
        assert!(r.reached, "{:?}", r.stopped);
        assert_eq!(r.branches[0].joints, [12, 13, 14, 11]);
        assert_eq!(r.branches[0].side, -1);
        assert!((angle(&r, 14) - angle(&r, 11) - target).abs() < 1e-8);
    }
    let mut s = session(model);
    for target in [1., -1., 0.] {
        let r = s.drive_coordinate(13, Slide, target).unwrap();
        assert!(r.reached, "{:?}", r.stopped);
        assert_eq!(r.branches[0].joints, [13, 12, 11, 14]);
        assert_eq!(r.branches[0].side, -1);
        let length = f64::sqrt(20.) + target;
        assert!((length * length - 20. + 16. * angle(&r, 11).sin()).abs() < 1e-8);
        let before = s.snapshot();
        // -9 is on the other side of the center, back in the legal annulus.
        for blocked in [-9., 2., 6. - f64::sqrt(20.)] {
            let path = s.drive_coordinate_traced(13, Slide, blocked).unwrap();
            assert_eq!(path.result.stopped, Some(TrackingStop::Singular));
            assert!(path.frames.is_empty());
            assert_eq!(s.snapshot(), before);
        }
    }
}

#[test]
fn inclined_guide_couples_both_strokes_even_with_reversed_joint_order() {
    let mut model = rig([0., 2., 0.], [4., 2., 1.]);
    for c in &mut model["model"]["constraints"].as_array_mut().unwrap()[..4] {
        let k = &mut c["kind"];
        let first = k["a"].clone();
        k["a"] = k["b"].clone();
        k["b"] = first;
    }
    let mut s = session(model.clone());
    let t = 0.15;
    let r = s.drive_coordinate(12, Slide, t).unwrap();
    assert!(r.reached, "{:?}", r.stopped);
    assert!((s.coordinate_value(13, Slide).unwrap() - t * 21f64.sqrt()).abs() < 1e-9);
    // Each drive persists, so test the inverse stroke in a fresh session.
    let mut s = session(model);
    let r = s.drive_coordinate(13, Slide, -0.3).unwrap();
    assert!(r.reached, "{:?}", r.stopped);
    assert!((s.coordinate_value(12, Slide).unwrap() + 0.3 / 21f64.sqrt()).abs() < 1e-9);
    blocked(&mut s, 14, PI);
}

#[test]
fn offset_guide_has_a_directional_crank_gap_and_a_twist_gap() {
    let model = rig([0., 3., 0.], X);
    let mut s = session(model.clone());
    // The two half turns end at the same point. Only one stays outside
    // the exclusion disk of radius 3 centered at the rocker pivot.
    blocked(&mut s, 11, PI);
    assert!(s.drive(11, -PI).unwrap().reached);
    assert!(s.drive(11, 0.).unwrap().reached);
    let mut s = session(model);
    for t in [TAU, -TAU] {
        let prior = s.snapshot();
        let path = s.drive_coordinate_traced(12, Rotation, t).unwrap();
        assert!(path.frames.is_empty());
        assert_eq!(path.result.stopped, Some(TrackingStop::Singular));
        assert_eq!(prior, s.snapshot());
    }
    assert!(s.drive_coordinate(12, Rotation, 1.).unwrap().reached);
}

#[test]
fn narrow_crank_gap_between_steps_is_not_skipped() {
    // Minimum approach is exactly 1 at pi-asin(d/3), between the
    // five-degree samples. At both endpoints and midpoint it exceeds d.
    let d = 1. + 1e-7;
    let mut s = session(rig([f64::sqrt(9. - d * d), d, 0.], X));
    blocked(&mut s, 11, PI);
    assert!(s.drive(11, -PI).unwrap().reached);
}

#[test]
fn recognize_the_ring_across_welds_and_reversed_floating_inputs() {
    let mut model = rig([2., 0., 0.], X);
    let mut extra = model["model"]["entities"][2].clone();
    extra["id"] = json!(5);
    model["model"]["entities"]
        .as_array_mut()
        .unwrap()
        .push(extra);
    model["model"]["constraints"][2]["kind"]["b"] = json!(5);
    model["welds"] = json!([[3, 5]]);
    let mut s = session(model.clone());
    assert!(s.select_branches(14, &[-1]).unwrap().reached);
    assert!(s.drive(14, -0.2).unwrap().reached);
    blocked(&mut s, 14, PI);
    let joints = model["model"]["constraints"].as_array_mut().unwrap();
    joints.pop();
    joints[3]["kind"]["a"] = json!(4);
    joints[3]["kind"]["b"] = json!(1);
    let mut floating = session(model);
    assert!(floating.select_branches(14, &[1]).is_err());
    blocked(&mut floating, 14, -PI);
}

#[test]
fn parallel_guide_or_nonparallel_pivots_do_not_imply_a_locked_coordinate() {
    let parallel = rig([2., 0., 0.], Z);
    let mut skew = rig([2., 0., 0.], X);
    for axis in ["a_axis", "b_axis"] {
        skew["model"]["constraints"][3]["kind"][axis]["direction"] = point(X);
    }
    for model in [parallel, skew] {
        let mut s = session(model);
        assert!(s.select_branches(14, &[1]).is_err());
        let r = s.drive_coordinate(12, Slide, 0.1).unwrap();
        assert!(r.branches.is_empty());
        assert_ne!(r.stopped, Some(TrackingStop::LockedCoordinate));
    }
}

#[test]
#[ignore = "requires the local Fusion 360 benchmark"]
fn fusion_61004_welded_crank_and_rocker() {
    let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../../local-data/fusion360/bench/61004_4d478625/mapping.json");
    let mapping: Value = serde_json::from_slice(&std::fs::read(path).unwrap()).unwrap();
    let model = json!({"model":mapping["rawModel"],"welds":mapping["welds"]});
    // A passive cylinder also accumulates turns. Switching to the same
    // phase as an active coordinate must not wind it up a second time.
    let mut s = session(model.clone());
    assert!(s.drive(1, TAU).unwrap().reached);
    assert!((s.coordinate_value(5, Rotation).unwrap() - TAU).abs() < 1e-8);
    let held = s.drive_coordinate(5, Rotation, TAU).unwrap();
    assert!(held.reached);
    assert!(held.steps <= 1 && held.max_rotation < 1e-8);
    for side in [-1, 1] {
        let mut s = session(model.clone());
        s.select_branches(1, &[side]).unwrap();
        for target in [TAU, -TAU, 0.] {
            let r = s.drive(1, target).unwrap();
            assert!(r.reached, "{:?}", r.stopped);
            assert_eq!(r.branches[0].side, side);
        }
        let mut s = session(model.clone());
        s.select_branches(6, &[side]).unwrap();
        for t in [-1.88_f64, 27.09, 180., -360.] {
            blocked(&mut s, 6, t.to_radians());
        }
        for t in [-1.86_f64, 27.07, 0.] {
            let r = s.drive(6, t.to_radians()).unwrap();
            assert!(r.reached, "{:?}", r.stopped);
            assert_eq!(r.branches[0].side, side);
        }
    }
    for (id, axis, delta) in [(5, Rotation, TAU), (8, Slide, 1.)] {
        let mut s = session(model.clone());
        let start = s.coordinate_value(id, axis).unwrap();
        for t in [start + delta, start - delta, start] {
            let r = s.drive_coordinate(id, axis, t).unwrap();
            assert!(r.reached, "{:?}", r.stopped);
            assert_eq!(r.branches[0].kind, BranchKind::Rccr);
        }
    }
}
