use ansatz_core::{
    incremental::Coordinate,
    tracking::{JointLimit, TrackingStop},
    ConstraintKind, Geometry, SolveError,
};
use ansatz_motion::{sequence, SequenceInput, Step};
use serde_json::json;
use std::f64::consts::TAU;

fn model(kind: &str, steps: Vec<Step>) -> SequenceInput {
    let point = json!({"x":0,"y":0,"z":0});
    let axis = json!({"origin":point,"direction":{"x":0,"y":0,"z":1}});
    let body = json!({"type":"rigid3","pose":{"translation":point,"rotation":{"vector":[0,0,0]}}});
    let mut joint = json!({"type":kind,"a":5,"b":2,"a_axis":axis,"b_axis":axis});
    if kind == "helical" {
        joint["lead"] = json!(0.7);
    }
    SequenceInput {
        model: serde_json::from_value(json!({
            "entities":[{"id":5,"geometry":body},{"id":2,"geometry":body},{"id":7,"geometry":body}],
            "constraints":[{"id":21,"kind":{"type":"fixed","a":5}},{"id":42,"kind":joint},
                           {"id":71,"kind":{"type":"fixed","a":7}}]
        }))
        .unwrap(),
        limits: vec![],
        steps,
    }
}
fn drive(target: f64, coordinate: Option<Coordinate>) -> Step {
    Step::Drive {
        joint_id: 42,
        coordinate,
        target,
        duration_ms: 500,
    }
}
fn release(id: u32) -> Step {
    Step::Release {
        constraints: vec![id],
    }
}
fn carry(id: u32) -> Step {
    Step::Translate {
        id,
        offset: [0., 0., 3.],
        duration_ms: 200,
    }
}

#[test]
fn screw_disengagement_and_reverse_replay() {
    let request = model(
        "helical",
        vec![drive(1.75, Some(Coordinate::Slide)), release(42), carry(2)],
    );
    let report = sequence(&request).unwrap();
    assert!(report.complete);
    assert_eq!(report, sequence(&request).unwrap());
    let segments = &report.segments;
    assert_eq!(segments.len(), 3);
    assert!(segments[1].frames.is_empty());
    assert!(segments[0].max_residual.unwrap() < 1e-9);
    assert!(segments[2].max_residual.is_none());
    assert_eq!(
        segments[0].frames.last().unwrap().poses,
        segments[2].frames[0].poses
    );
    let mut pose = report.final_poses[1].clone();
    assert!((pose.translation[2] - 4.75).abs() < 1e-9);
    let mut turn = 0.0;
    assert_eq!(
        report
            .assembly_segments()
            .map(|s| s.step)
            .collect::<Vec<_>>(),
        vec![2, 1, 0]
    );
    for segment in report.assembly_segments().filter(|s| !s.frames.is_empty()) {
        assert_eq!(segment.frames[0].poses[0], pose);
        assert_eq!(segment.frames.last().unwrap().t, 1.);
        assert_eq!(segment.frames[0].t, 0.);
        assert!(segment.frames.windows(2).all(|pair| pair[0].t < pair[1].t));
        for frame in &segment.frames {
            assert_eq!(frame.poses.len(), 1);
            let next = &frame.poses[0];
            assert_eq!(next.id, 2);
            let delta = next.rotation[2] - pose.rotation[2];
            let angle = delta.sin().atan2(delta.cos());
            assert!(angle.abs() <= TAU / 36. + 1e-9);
            if segment.step == 0 {
                assert!(
                    (pose.translation[2] - next.translation[2] + angle * 0.7 / TAU).abs() < 1e-9
                );
            }
            turn += angle;
            pose = next.clone();
        }
    }
    assert!((turn + TAU * 2.5).abs() < 1e-9);
    assert_eq!(pose.rotation, [0.; 3]);
    assert_eq!(pose.translation, [0.; 3]);
}

#[test]
fn limit_does_not_commit_partial_motion() {
    let mut req = model(
        "prismatic",
        vec![drive(1., None), drive(9., None), release(42), carry(2)],
    );
    req.limits.push(JointLimit {
        joint_id: 42,
        coordinate: None,
        min: None,
        max: Some(3.),
    });
    let r = sequence(&req).unwrap();
    let stop = r.blocked.unwrap();
    assert!(!r.complete);
    assert_eq!(stop.step, 1);
    assert_eq!(stop.stopped, Some(TrackingStop::JointLimit));
    assert_eq!(stop.blocking_joint, Some(42));
    assert_eq!(r.segments.len(), 1);
    assert_eq!(r.final_poses[1].translation, [0., 0., 1.]);
}

#[test]
fn active_constraints_block_free_travel_including_ground() {
    for (id, expected) in [(5, vec![21, 42]), (2, vec![42]), (7, vec![71])] {
        let r = sequence(&model("helical", vec![carry(id)])).unwrap();
        assert!(!r.complete);
        assert_eq!(r.blocked.unwrap().constraints, expected);
        assert_eq!(r.segments.len(), 0);
        assert!(r.final_poses.iter().all(|p| p.translation == [0.; 3]));
    }
}

#[test]
fn unrelated_release_preserves_turns_and_limits() {
    for (kind, coord) in [
        ("revolute", None),
        ("cylindrical", Some(Coordinate::Rotation)),
    ] {
        let mut req = model(
            kind,
            vec![
                drive(2. * TAU - 0.2, coord),
                release(71),
                carry(7),
                drive(2. * TAU, coord),
            ],
        );
        req.limits.push(JointLimit {
            joint_id: 42,
            coordinate: coord,
            min: Some(0.),
            max: Some(2. * TAU),
        });
        let r = sequence(&req).unwrap();
        assert!(r.complete);
        assert!(r.segments[0].frames.len() > 140);
        assert!(r.segments[3].frames.len() <= 5);
        assert_eq!(r.final_poses[2].translation, [0., 0., 3.]);
        assert_eq!(
            r.segments[0].frames.last().unwrap().poses,
            r.segments[3].frames[0].poses
        );
    }
}

#[test]
fn release_preserves_an_edited_explicit_drive() {
    let mut req = model(
        "prismatic",
        vec![drive(2., None), release(71), drive(3., None)],
    );
    if let ConstraintKind::Prismatic { drive, .. } = &mut req.model.constraints[1].kind {
        *drive = Some(0.);
    }
    let r = sequence(&req).unwrap();
    assert!(r.complete);
    assert_eq!(r.segments[2].frames[0].poses[0].translation[2], 2.);
}

#[test]
fn invalid_topology_and_non_finite_or_overflowing_motion() {
    for steps in [
        vec![release(50)],
        vec![release(42), release(42)],
        vec![release(42), drive(1., None)],
        vec![Step::Release {
            constraints: vec![],
        }],
        vec![drive(f64::NAN, None)],
        vec![carry(111)],
        vec![Step::Translate {
            id: 2,
            offset: [0.; 3],
            duration_ms: 0,
        }],
        vec![
            release(42),
            Step::Translate {
                id: 2,
                offset: [f64::MAX; 3],
                duration_ms: 10,
            },
            Step::Translate {
                id: 2,
                offset: [f64::MAX; 3],
                duration_ms: 10,
            },
        ],
    ] {
        assert!(matches!(
            sequence(&model("prismatic", steps)),
            Err(SolveError::InvalidModel { .. })
        ));
    }
    let mut req = model("prismatic", vec![release(42)]);
    if let Geometry::Rigid3 { pose } = &mut req.model.entities[1].geometry {
        pose.translation.x = 5.;
    }
    assert!(
        sequence(&req).is_err(),
        "initial solve cannot silently move a body"
    );
}
