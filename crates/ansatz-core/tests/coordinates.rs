//! Scalar drives must not freeze the remaining dimensions of a joint.
use ansatz_core::{
    incremental::{AssemblyInput, CompiledAssembly, Coordinate::*},
    tracking::{MotionSession, TrackingInput, TrackingStop},
    Geometry, SolveOutcome,
};
use serde_json::{json, Value};
use std::f64::consts::{PI, TAU};

fn rig(kind: &str, fixed: u32) -> Value {
    let origin = json!({"x":1.,"y":-2.,"z":3.});
    let n = json!({"x":0.,"y":0.,"z":2.});
    let axis = json!({"origin":origin,"direction":n});
    let joint = match kind {
        "cylindrical" => json!({"type":kind,"a":1,"b":2,"a_axis":axis,"b_axis":axis}),
        "mate" => json!({"type":kind,"a":1,"b":2,
            "a_plane":{"origin":origin,"normal":n},
            "b_plane":{"origin":origin,"normal":{"x":0.,"y":0.,"z":-3.}}}),
        "spherical" => json!({"type":kind,"a":1,"b":2,"a_point":origin,"b_point":origin}),
        _ => unreachable!(),
    };
    let entities: Vec<_> = (1..=2)
        .map(|id| {
            json!({"id":id,"geometry":{"type":"rigid3",
        "pose":{"translation":{"x":0.,"y":0.,"z":0.},"rotation":{"vector":[0.,0.,0.]}}}})
        })
        .collect();
    json!({"model":{"entities":entities,"constraints":[{"id":1,"kind":joint},
        {"id":7,"kind":{"type":"fixed","a":fixed}}]}})
}

fn tracked(value: Value) -> MotionSession {
    MotionSession::compile(serde_json::from_value::<TrackingInput>(value).unwrap()).unwrap()
}

#[test]
fn cylinder_tracks_turns_and_retains_slide_in_both_orientations() {
    for fixed in [1, 2] {
        let mut s = tracked(rig("cylindrical", fixed));
        assert_eq!(s.snapshot().dof_remaining, 2);
        assert_eq!(s.coordinate_value(1, Slide).unwrap(), 0.);
        let path = s.drive_coordinate_traced(1, Rotation, TAU + 0.2).unwrap();
        assert!(path.result.reached);
        assert_eq!(path.result.report.dof_remaining, 1);
        assert!(path.frames.len() >= 72);
        for f in path.frames {
            assert!((f.report.coordinates[0].value - f.applied).abs() < 1e-9);
        }
        let end = s.drive_coordinate(1, Slide, -3.).unwrap();
        assert!(end.reached);
        assert_eq!(end.report.dof_remaining, 0);
        let Geometry::Rigid3 { pose } = end.report.entities[2 - fixed as usize].geometry else {
            panic!()
        };
        let sign = if fixed == 1 { 1. } else { -1. };
        assert!((pose.translation.z + sign * 3.).abs() < 1e-9);
        assert!((pose.rotation.vector[2] - sign * 0.2).abs() < 1e-9);
        assert!((s.coordinate_value(1, Rotation).unwrap() - TAU - 0.2).abs() < 1e-9);
        let next = s.drive_coordinate(1, Rotation, TAU + 0.21).unwrap();
        assert_eq!(next.steps, 1);
        assert_eq!(next.report.coordinates.len(), 2);
        let before = s.snapshot();
        assert!(s.drive_coordinate(1, U, 1.).is_err());
        assert!(s.drive_coordinate(1, Slide, f64::NAN).is_err());
        assert!(s.drive(1, 0.).is_err());
        assert_eq!(
            s.drive_coordinate(1, Slide, f64::MAX).unwrap().stopped,
            Some(TrackingStop::Budget)
        );
        assert_eq!(s.snapshot(), before);
    }
}

#[test]
fn mate_translation_basis_and_rotation_are_independent() {
    for fixed in [1, 2] {
        let mut s = CompiledAssembly::compile(
            serde_json::from_value::<AssemblyInput>(rig("mate", fixed)).unwrap(),
        )
        .unwrap();
        for (n, (axis, value)) in [(U, 2.), (V, 3.), (Rotation, PI / 2.), (U, -1.)]
            .into_iter()
            .enumerate()
        {
            let r = s.drive_coordinate(1, axis, value).unwrap();
            assert_eq!(r.outcome, SolveOutcome::Converged);
            assert_eq!(r.dof_remaining, 2u32.saturating_sub(n as u32));
            assert!(r
                .coordinates
                .iter()
                .all(|c| (c.target - c.value).abs() < 1e-9));
            if n == 1 {
                let sign = if fixed == 1 { 1. } else { -1. };
                let Geometry::Rigid3 { pose } = r.entities[2 - fixed as usize].geometry else {
                    panic!()
                };
                assert!((pose.translation.x + sign * 3.).abs() < 1e-9);
                assert!((pose.translation.y - sign * 2.).abs() < 1e-9);
            }
        }
        let repeat = s.drive_coordinate(1, U, -1.).unwrap();
        assert_eq!(repeat.stats.solved_components, 0);
        assert_eq!(repeat.stats.reused_components, 1);
    }
}

#[test]
fn ball_twists_compose_without_introducing_a_virtual_body() {
    for fixed in [1, 2] {
        let mut s = tracked(rig("spherical", fixed));
        for (i, (axis, target)) in [(Rx, 0.3), (Ry, -0.5), (Rz, 0.8)].into_iter().enumerate() {
            let r = s.drive_coordinate(1, axis, target).unwrap();
            assert!(r.reached);
            assert_eq!(r.report.entities.len(), 2);
            assert_eq!(r.report.dof_remaining, 2 - i as u32);
            assert!(r
                .report
                .coordinates
                .iter()
                .all(|c| (c.target - c.value).abs() < 1e-8));
        }
        for axis in [Rz, Ry, Rx] {
            assert!(s.drive_coordinate(1, axis, 0.).unwrap().reached);
        }
        let Geometry::Rigid3 { pose } = s.snapshot().entities[2 - fixed as usize].geometry else {
            panic!()
        };
        assert!(pose.rotation.vector.iter().all(|v| v.abs() < 1e-8));
    }
}

#[test]
fn coupled_ball_cannot_step_over_a_half_turn_between_samples() {
    for sign in [-1., 1.] {
        let mut s = tracked(rig("spherical", 1));
        assert!(s.drive_coordinate(1, Rx, 0.3).unwrap().reached);
        let before = s.snapshot();
        for angle in [PI, PI + 0.04, TAU] {
            let r = s.drive_coordinate_traced(1, Ry, sign * angle).unwrap();
            assert_eq!(r.result.stopped, Some(TrackingStop::Singular));
            assert!(r.frames.is_empty());
            assert_eq!(s.snapshot(), before);
        }
        assert!(
            s.drive_coordinate(1, Ry, sign * (PI - 0.1))
                .unwrap()
                .reached
        );
    }
}

#[test]
fn incremental_twists_reject_incompatible_half_turn() {
    let mut s =
        CompiledAssembly::compile(serde_json::from_value(rig("spherical", 1)).unwrap()).unwrap();
    s.drive_coordinate(1, Rx, 0.3).unwrap();
    s.drive_coordinate(1, Ry, 0.4).unwrap();
    let before = s.snapshot();
    assert!(s.drive_coordinate(1, Rz, PI).is_err());
    assert_eq!(s.snapshot(), before);
}

#[test]
fn undefined_twist_is_rejected_without_mutating_session() {
    let mut s = tracked(rig("spherical", 1));
    assert!(s.drive_coordinate(1, Rx, PI).unwrap().reached);
    let previous = s.snapshot();
    assert!(s.drive_coordinate(1, Ry, 0.).is_err());
    assert_eq!(s.snapshot(), previous);
    assert!(s.drive_coordinate(1, Rx, 0.).unwrap().reached);
}

#[test]
fn dependent_drive_does_not_commit_a_failed_trial() {
    let mut input = rig("cylindrical", 1);
    let extra = json!({"id":2,"kind":{"type":"mate","a":1,"b":2,
        "a_plane":{"origin":{"x":0.,"y":0.,"z":0.},"normal":{"x":0.,"y":0.,"z":1.}},
        "b_plane":{"origin":{"x":0.,"y":0.,"z":0.},"normal":{"x":0.,"y":0.,"z":-1.}}}});
    input["model"]["constraints"]
        .as_array_mut()
        .unwrap()
        .push(extra);
    let mut s = CompiledAssembly::compile(serde_json::from_value(input).unwrap()).unwrap();
    let before = s.snapshot();
    assert_ne!(
        s.drive_coordinate(1, Slide, 1.).unwrap().outcome,
        SolveOutcome::Converged
    );
    assert_eq!(s.snapshot(), before);
    assert_eq!(
        s.drive_coordinate(1, Rotation, 0.3).unwrap().outcome,
        SolveOutcome::Converged
    );
}
