//! Closed-loop and transmission regressions independent of the Gallery files.

use ansatz_core::tracking::{MotionSession, TrackedReport, TrackingInput, TrackingStop};
use ansatz_core::SolveOutcome;
use serde_json::{json, Value};
use std::f64::consts::{PI, TAU};

fn hinge(id: u32, a: u32, b: u32, x: f64, y: f64) -> Value {
    let axis = json!({"origin":{"x":x,"y":y,"z":0.},"direction":{"x":0.,"y":0.,"z":1.}});
    json!({"id":id,"kind":{"type":"revolute","a":a,"b":b,"a_axis":axis,"b_axis":axis}})
}

fn rig(count: u32, mut constraints: Vec<Value>) -> Value {
    let entities: Vec<_> = (1..=count)
        .map(|id| {
            json!({"id":id,"geometry":{"type":"rigid3","pose":{
                "translation":{"x":0.,"y":0.,"z":0.},"rotation":{"vector":[0.,0.,0.]}
            }}})
        })
        .collect();
    constraints.push(json!({"id":90,"kind":{"type":"fixed","a":1}}));
    json!({"model":{"entities":entities,"constraints":constraints}})
}

fn session(value: Value) -> MotionSession {
    MotionSession::compile(serde_json::from_value(value).unwrap()).unwrap()
}

fn phase(report: &TrackedReport, id: u32) -> f64 {
    report
        .phases
        .iter()
        .find(|p| p.constraint_id == id)
        .unwrap()
        .value
}

fn cylinder(id: u32) -> Value {
    let mut c = hinge(id, 1, 2, 0., 0.);
    c["kind"]["type"] = json!("cylindrical");
    c
}

#[test]
fn cylindrical_travel_is_independent_continuous_and_transactional() {
    use ansatz_core::incremental::Coordinate::{Rotation, Slide};
    let mut input = rig(2, vec![cylinder(1)]);
    input["limits"] = json!([{"joint_id":1,"coordinate":"slide","min":-0.1,"max":0.4},
                            {"joint_id":1,"coordinate":"rotation","min":0.,"max":TAU+0.2}]);
    let mut s = session(input);
    let r = s.drive_coordinate(1, Slide, 1.).unwrap();
    assert_eq!(
        (r.stopped, r.blocking_coordinate),
        (Some(TrackingStop::JointLimit), Some(Slide))
    );
    assert_eq!(r.applied, 0.4);
    let r = s.drive_coordinate(1, Rotation, TAU + 1.).unwrap();
    assert_eq!(r.blocking_coordinate, Some(Rotation));
    assert_eq!(r.applied, TAU + 0.2);
    assert!((s.coordinate_value(1, Slide).unwrap() - 0.4).abs() < 1e-9);
    assert!(s.drive_coordinate(1, Slide, -0.1).unwrap().reached);
    assert!((s.coordinate_value(1, Rotation).unwrap() - TAU - 0.2).abs() < 1e-9);
    assert!(s.drive_coordinate(1, Rotation, 0.).unwrap().reached);
}

#[test]
fn cylindrical_passive_stop_identifies_channel_and_can_reverse() {
    use ansatz_core::incremental::Coordinate::Rotation;
    let mut input = rig(2, vec![cylinder(1), hinge(2, 1, 2, 0., 0.)]);
    input["limits"] = json!([{"joint_id":1,"coordinate":"rotation","max":0.04}]);
    let mut s = session(input);
    let r = s.drive(2, 0.06).unwrap();
    assert_eq!(
        (r.blocking_joint, r.blocking_coordinate),
        (Some(1), Some(Rotation))
    );
    assert!((r.applied - 0.04).abs() < 2e-9);
    assert_eq!(s.snapshot(), r.report);
    assert!(s.drive(2, 0.).unwrap().reached);
}

#[test]
fn repair_releases_temporary_targets_and_counts_independent_locks() {
    use ansatz_core::incremental::Coordinate::{Rotation, Slide};
    let mut input = rig(2, vec![cylinder(1)]);
    input["model"]["entities"][1]["geometry"]["pose"]["translation"] =
        json!({"x":0.2,"y":0.,"z":-0.1});
    input["limits"] = json!([{"joint_id":1,"coordinate":"slide","min":0.},
                            {"joint_id":1,"coordinate":"rotation","min":0.,"max":0.}]);
    let mut s = session(input);
    let r = s.snapshot();
    assert_eq!((r.dof_remaining, r.dof_with_locks), (2, Some(1)));
    assert!(r.coordinates.is_empty());
    assert!(s.coordinate_value(1, Slide).unwrap().abs() < 1e-9);
    assert!(s.drive_coordinate(1, Slide, 0.25).unwrap().reached);
    assert_eq!(s.snapshot().dof_with_locks, Some(0));
    let p = s.drive_coordinate_traced(1, Rotation, 0.1).unwrap();
    assert_eq!(p.result.blocking_coordinate, Some(Rotation));
    assert_eq!(p.result.report, s.snapshot());
    assert_eq!(p.result.report, p.frames.last().unwrap().report);

    let mut duplicate = rig(2, vec![hinge(1, 1, 2, 0., 0.), hinge(2, 1, 2, 0., 0.)]);
    duplicate["limits"] =
        json!([{"joint_id":1,"min":0.,"max":0.},{"joint_id":2,"min":0.,"max":0.}]);
    let r = session(duplicate).snapshot();
    assert_eq!((r.dof_remaining, r.dof_with_locks), (1, Some(0)));
}

#[test]
fn do_not_repair_valid_but_outside_starts_in_an_unrelated_component() {
    let mut input = rig(3, vec![hinge(1, 1, 2, 0., 0.), hinge(2, 1, 3, 0., 0.)]);
    input["model"]["entities"][2]["geometry"]["pose"]["translation"]["x"] = json!(0.4);
    input["limits"] = json!([{"joint_id":1,"min":0.2}]);
    assert!(MotionSession::compile(serde_json::from_value(input).unwrap()).is_err());
    for limits in [
        json!([{"joint_id":1}]),
        json!([{"joint_id":1,"coordinate":"rx"}]),
        json!([{"joint_id":1,"coordinate":"slide"},{"joint_id":1,"coordinate":"slide"}]),
    ] {
        let mut input = rig(2, vec![cylinder(1)]);
        input["limits"] = limits;
        assert!(MotionSession::compile(serde_json::from_value(input).unwrap()).is_err());
    }
}

fn transmission(ratio: f64) -> Value {
    rig(
        4,
        vec![
            hinge(6, 1, 2, 0., 0.),
            hinge(3, 1, 3, 1., 0.),
            hinge(4, 1, 4, -1., 0.),
            json!({"id":101,"kind":{"type":"transmission","joint_a":6,"joint_b":3,"ratio":ratio}}),
        ],
    )
}

#[test]
fn reversal_rechecks_every_pose_and_retains_the_actual_drive() {
    let mut s = session(transmission(-5.));
    let initial = s.snapshot();
    let a = s.drive(6, 0.12).unwrap();
    assert!(a.reached && a.steps > 2 && a.reversal_seeds == 0);
    // A rejected request cannot poison the path. Stop partway along an
    // earlier substep, then return to the first pose.
    assert_eq!(s.drive(6, 1e6).unwrap().stopped, Some(TrackingStop::Budget));
    let mid = s.drive(6, 0.047).unwrap();
    assert!(mid.reached && mid.reversal_seeds > 0);
    let back = s.drive_traced(6, 0.).unwrap();
    assert!(back.result.reached && back.result.reversal_seeds > 0);
    for f in back.frames {
        assert_eq!(f.report.outcome, SolveOutcome::Converged);
        assert_eq!(f.report.dof_remaining, initial.dof_remaining - 1);
        assert!(f.report.max_residual < 1e-8);
    }
    assert_eq!(s.snapshot().entities, initial.entities);
    assert_eq!(s.snapshot(), back.result.report);
}

#[test]
fn switching_cylinder_axes_discards_old_seeds_and_keeps_targets() {
    use ansatz_core::incremental::Coordinate::{Rotation, Slide};
    let mut s = session(rig(2, vec![cylinder(1), cylinder(2)]));
    assert!(s.drive_coordinate(1, Slide, 0.5).unwrap().reached);
    assert!(s.drive_coordinate(1, Rotation, 0.12).unwrap().reached);
    let back = s.drive_coordinate(1, Slide, 0.).unwrap();
    assert!(back.reached && back.reversal_seeds == 0);
    assert_eq!(back.report.dof_remaining, 0);
    assert!((s.coordinate_value(1, Rotation).unwrap() - 0.12).abs() < 1e-8);
}

#[test]
fn half_speed_transmission_crosses_turns_and_preserves_cached_components() {
    let mut s = session(transmission(-0.5));
    for target in [PI - 0.01, PI + 0.01, 2. * TAU, -TAU, 0.] {
        let r = s.drive(6, target).unwrap();
        assert!(r.reached, "{:?} at {}", r.stopped, r.applied);
        assert!((phase(&r, 6) - target).abs() < 1e-8);
        assert!((phase(&r, 3) + target * 0.5).abs() < 1e-8);
        assert_eq!(r.report.stats.reused_components, 1);
        assert_eq!(r.report.dof_remaining, 1);
        assert_eq!(r.report, s.snapshot());
    }
}

#[test]
fn trace_subdivides_amplified_motion_and_returns_only_legal_poses() {
    let mut s = session(transmission(-5.));
    let path = s.drive_traced(6, 0.08).unwrap();
    assert!(path.result.reached && path.result.retries > 0);
    assert!(path.result.max_rotation <= PI / 18.);
    assert!(path.frames.len() > 1);
    assert_eq!(path.frames.len(), path.result.steps as usize);
    let mut prev = 0.;
    for frame in &path.frames {
        let passive = frame
            .report
            .joints
            .iter()
            .find(|j| j.constraint_id == 3)
            .unwrap()
            .value;
        assert!((passive + 5. * frame.applied).abs() < 1e-8);
        assert!((prev - passive).abs() <= PI / 18.);
        assert_eq!(frame.report.outcome, SolveOutcome::Converged);
        prev = passive;
    }
    assert_eq!(s.snapshot(), path.frames.last().unwrap().report);
}

#[test]
fn passive_boundary_is_refined_and_rejected_trial_cannot_poison_reverse() {
    let mut input = transmission(-2.);
    input["limits"] = json!([{"joint_id":3,"min":-0.23,"max":0.}]);
    let mut s = session(input);
    let initial = s.snapshot();
    let blocked = s.drive(6, -0.05).unwrap();
    assert_eq!(blocked.blocking_joint, Some(3));
    assert_eq!(blocked.steps, 0);
    assert_eq!(s.snapshot(), initial);
    let hit = s.drive_traced(6, 0.25).unwrap();
    assert_eq!(hit.result.stopped, Some(TrackingStop::JointLimit));
    assert_eq!(hit.result.blocking_joint, Some(3));
    assert!(!hit.result.reached);
    assert!((hit.result.applied - 0.115).abs() < 1e-8);
    for frame in hit.frames {
        let p = frame
            .report
            .joints
            .iter()
            .find(|j| j.constraint_id == 3)
            .unwrap();
        assert!(p.value >= -0.23 - 1e-9 && p.value <= 1e-9);
    }
    assert_eq!(hit.result.report, s.snapshot());
    let reverse = s.drive(6, 0.).unwrap();
    assert!(reverse.reached);
    assert!(phase(&reverse, 3).abs() < 1e-8);
    let mut single = transmission(-2.);
    single["limits"] = json!([{"joint_id":3,"min":0.}]);
    let mut s = session(single);
    assert_eq!(s.drive(6, 0.03).unwrap().blocking_joint, Some(3));
    assert!(s.drive(6, -0.03).unwrap().reached);
}

#[test]
fn continuous_limits_handle_wrap_and_active_clamping() {
    let mut input = rig(2, vec![hinge(1, 1, 2, 0., 0.)]);
    input["limits"] = json!([{"joint_id":1,"max":TAU+0.2}]);
    let mut s = session(input);
    let r = s.drive(1, TAU + 0.3).unwrap();
    assert_eq!(r.stopped, Some(TrackingStop::JointLimit));
    assert_eq!(r.blocking_joint, Some(1));
    assert!(!r.reached);
    assert_eq!(r.applied, TAU + 0.2);
    assert!((phase(&r, 1) - r.applied).abs() < 1e-9);
    assert!(s.drive(1, 0.).unwrap().reached);
    let mut rail = hinge(1, 1, 2, 0., 0.);
    rail["kind"]["type"] = json!("prismatic");
    let mut input = rig(2, vec![rail]);
    input["limits"] = json!([{"joint_id":1,"min":-1.2}]);
    let r = session(input).drive(1, -2.).unwrap();
    assert_eq!(r.applied, -1.2);
    assert!(!r.reached && r.phases.is_empty());
    assert!((r.report.joints[0].value + 1.2).abs() < 1e-9);
}

#[test]
fn slider_crank_guards_the_entire_stroke_with_one_or_two_supports() {
    // The crank measures three, the distance between the support pivots
    // is one, and the rail is aligned with the crank at the reference pose.
    for other in [1, 5] {
        let mut p = hinge(7, 3, 4, 8., 2.);
        p["kind"]["type"] = json!("prismatic");
        let x = json!({"x":1.,"y":0.,"z":0.});
        p["kind"]["a_axis"]["direction"] = x.clone();
        p["kind"]["b_axis"]["direction"] = x;
        let mut constraints = vec![
            hinge(2, 1, 2, 0., 0.),
            hinge(5, 2, 3, 3., 0.),
            p,
            hinge(3, other, 4, 1., 0.),
        ];
        if other == 5 {
            constraints.push(json!({"id":91,"kind":{"type":"fixed","a":5}}));
        }
        let mut s = session(rig(other.max(4), constraints));
        let before = s.snapshot();
        // Endpoints alone do not reveal the unreachable interior.
        for (joint, target) in [(5, PI), (5, -TAU), (7, 4.), (7, -2.1)] {
            let path = s.drive_traced(joint, target).unwrap();
            assert_eq!(path.result.stopped, Some(TrackingStop::Singular));
            assert!(path.frames.is_empty());
            assert_eq!(path.result.retries, 0);
            let ids = path.result.slider_circuit.unwrap();
            assert!(ids == [2, 5, 7, 3] || ids == [2, 3, 7, 5]);
            assert_eq!(before, s.snapshot());
        }
        assert!(s.drive(5, 0.02).unwrap().reached);
        assert!(s.drive(5, 0.).unwrap().reached);
    }
}

#[test]
fn welded_four_bar_protects_a_moving_input_across_an_infeasible_interval() {
    // Anchor the coupler, not the driven pair. Body 5 is a welded extension
    // of the input arm. A second parallel plate creates a collapsed ring.
    for reverse in [false, true] {
        let mut input = rig(
            6,
            vec![
                if reverse {
                    hinge(1, 2, 3, 0., 0.)
                } else {
                    hinge(1, 3, 2, 0., 0.)
                },
                hinge(2, 3, 4, 10., 0.),
                hinge(3, 4, 1, 11., -0.09),
                hinge(4, 1, 5, 1., -0.1),
                hinge(5, 4, 6, 11., -0.09),
                hinge(6, 6, 5, 1., -0.1),
            ],
        );
        input["welds"] = json!([[2, 5]]);
        let mut s = session(input);
        let initial = s.snapshot();
        let target = if reverse { -0.5 } else { 0.5 };
        let hit = s.drive(1, target).unwrap();
        assert_eq!(hit.stopped, Some(TrackingStop::Singular));
        assert_eq!(hit.steps, 0);
        assert_eq!(initial, s.snapshot());
        assert!(s.drive(1, -0.03 * target.signum()).unwrap().reached);
        assert!(s.drive(1, 0.).unwrap().reached);
    }
}

#[test]
fn stacked_plate_with_coincident_pivots_is_not_a_toggle() {
    let mut stacked = session(rig(
        5,
        vec![
            hinge(1, 1, 2, 0., 0.),
            hinge(2, 1, 3, 10., 0.),
            hinge(3, 3, 4, 11., -0.09),
            hinge(4, 4, 2, 1., -0.1),
            hinge(5, 3, 5, 11., -0.09),
            hinge(6, 5, 2, 1., -0.1),
        ],
    ));
    assert!(stacked.drive(3, -0.001).unwrap().reached);
}

#[test]
fn failed_slide_suggests_a_local_rotation_only_if_free() {
    use ansatz_core::incremental::Coordinate::{Rotation, Slide};
    let mut input = rig(
        3,
        vec![cylinder(1), hinge(2, 1, 2, 0., 0.), hinge(3, 1, 3, 0., 0.)],
    );
    for locked in [false, true] {
        if locked {
            input["limits"] = json!([{"joint_id":2,"min":0.,"max":0.}]);
        }
        let mut s = session(input.clone());
        let initial = s.snapshot();
        let r = s.drive_coordinate(1, Slide, 0.1).unwrap();
        assert!(!r.reached && r.steps == 0);
        assert_eq!(r.stopped, Some(TrackingStop::LockedCoordinate));
        assert_eq!(r.axial_lock_path, vec![2]);
        let d = r.drive_probe.unwrap();
        assert!(d.instantaneous_only);
        assert_eq!(d.dof_without_drive, u32::from(!locked));
        assert_eq!(d.rank_with_drive, d.rank_without_drive);
        assert_eq!(d.alternative_joint, (!locked).then_some(1));
        assert_eq!(d.alternative_coordinate, (!locked).then_some(Rotation));
        assert_eq!(d.rank_with_alternative, (!locked).then_some(6));
        assert_eq!(s.snapshot(), initial);
    }
}

#[test]
fn impossible_numerical_step_does_not_commit_an_artificial_tiny_drive() {
    let mut v = transmission(-2.);
    v["model"]["params"] = json!({"max_iterations":0});
    let mut s = session(v);
    let initial = s.snapshot();
    let r = s.drive(6, 0.05).unwrap();
    assert_eq!(r.stopped, Some(TrackingStop::NotConverged));
    assert_eq!(r.steps, 0);
    assert_eq!(initial, s.snapshot());
}

#[test]
fn invalid_limits_and_unbounded_requests_leave_a_valid_snapshot() {
    for limits in [
        json!([{"joint_id":1,"min":1.}]),
        json!([{"joint_id":90,"max":1.}]),
        json!([{"joint_id":1,"min":2.,"max":1.}]),
        json!([{"joint_id":1,"max":0.},{"joint_id":1,"min":-1.}]),
    ] {
        let mut input = rig(2, vec![hinge(1, 1, 2, 0., 0.)]);
        input["limits"] = limits;
        assert!(MotionSession::compile(serde_json::from_value(input).unwrap()).is_err());
    }
    let mut s = session(transmission(-1.));
    let initial = s.snapshot();
    assert!(s.drive(90, 0.).is_err());
    assert!(s.drive(6, f64::INFINITY).is_err());
    let r = s.drive(6, f64::MAX).unwrap();
    assert_eq!(r.stopped, Some(TrackingStop::Budget));
    assert_eq!(r.steps, 0);
    assert_eq!(s.snapshot(), initial);
}

#[test]
#[ignore = "requires the local Fusion 360 lab, see scripts/fusion360/README.md"]
fn fusion_tracking_regressions() {
    let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../../local-data/fusion360/lab/inputs");
    for (name, driver, reason) in [
        ("lever", 9, Some(TrackingStop::Singular)),
        ("lever", 10, Some(TrackingStop::Singular)),
        ("bar", 2, Some(TrackingStop::Singular)),
        ("pedal", 8, None),
        ("pedal", 1, Some(TrackingStop::JointLimit)),
        ("pedal", 3, Some(TrackingStop::JointLimit)),
        ("pedal", 4, Some(TrackingStop::JointLimit)),
        ("pedal", 6, Some(TrackingStop::JointLimit)),
        ("pedal", 10, Some(TrackingStop::JointLimit)),
    ] {
        let input: TrackingInput =
            serde_json::from_slice(&std::fs::read(root.join(format!("loop-{name}.json"))).unwrap())
                .unwrap();
        if name == "bar" {
            let mut s = MotionSession::compile(input.clone()).unwrap();
            for v in [0.2, -0.2, 0.] {
                let r = s.drive(1, v).unwrap();
                assert!(r.reached);
                if v == 0. {
                    assert!(r.phases.iter().all(|j| j.value.abs() < 1e-6));
                }
            }
        }
        let mut s = MotionSession::compile(input).unwrap();
        for deg in [0_f64, 2.5, 5., 2.5, 0.] {
            let before = s.snapshot();
            let r = s.drive(driver, deg.to_radians()).unwrap();
            let blocked = reason.is_some() && deg >= if name == "bar" { 5. } else { 2.5 };
            assert_eq!(r.reached, !blocked, "{name} {driver} {deg}");
            if blocked {
                assert_eq!(r.stopped, reason);
                assert_eq!(r.report, before);
                if name == "pedal" {
                    assert_eq!(r.blocking_joint, Some(24));
                }
                assert!(s.drive(driver, 0.).unwrap().reached);
                assert!(s.drive(driver, (-5_f64).to_radians()).unwrap().reached);
                assert!(s.drive(driver, 0.).unwrap().reached);
                break;
            }
            if driver == 8 && deg != 0. {
                assert!(r.steps > 1);
            }
        }
    }
}
