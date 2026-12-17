//! Check screw travel using body origins and rotations independently of diagnostics.
use ansatz_core::{
    incremental::{CompiledAssembly, Coordinate::*},
    solve,
    tracking::{MotionSession, TrackingInput, TrackingStop},
    ConstraintKind, Entity, Geometry, Pose3, SolveError, SolveOutcome,
};
use serde_json::{json, Value};
use std::f64::consts::{FRAC_PI_2, PI, TAU};

fn point(x: f64, y: f64, z: f64) -> Value {
    json!({"x":x,"y":y,"z":z})
}

fn body(id: u32, translation: Value) -> Value {
    json!({"id":id,"geometry":{"type":"rigid3","pose":{
        "translation":translation,"rotation":{"vector":[0.,0.,0.]}
    }}})
}

fn rig(lead: f64, fixed: u32) -> Value {
    let origin = point(0., 0., 0.);
    let axis = json!({"origin":origin,"direction":point(0.,0.,3.)});
    json!({"model":{
        "entities":[body(1,origin.clone()),body(2,origin)],
        "constraints":[
            {"id":10,"kind":{"type":"helical","a":1,"b":2,
                "a_axis":axis,"b_axis":axis,"lead":lead}},
            {"id":11,"kind":{"type":"fixed","a":fixed}}
        ]
    }})
}

fn input(v: Value) -> TrackingInput {
    serde_json::from_value(v).unwrap()
}

fn session(v: Value) -> MotionSession {
    MotionSession::compile(input(v)).unwrap()
}

fn pose(entities: &[Entity], id: u32) -> Pose3 {
    let Geometry::Rigid3 { pose } = entities.iter().find(|e| e.id == id).unwrap().geometry else {
        panic!("expected rigid body");
    };
    pose
}

fn near(actual: f64, expected: f64) {
    assert!(
        (actual - expected).abs() < 1e-7,
        "got {actual}, expected {expected}"
    );
}

fn check_z(p: Pose3, angle: f64, slide: f64) {
    let [x, y, z] = p.rotation.vector;
    near(x, 0.);
    near(y, 0.);
    near(z.sin(), angle.sin());
    near(z.cos(), angle.cos());
    near(p.translation.z, slide);
}

#[test]
fn static_screw_uses_reference_directions_and_axial_distance_for_turn_count() {
    let mut v = rig(2., 1);
    let joint = &mut v["model"]["constraints"][0]["kind"];
    joint["a_ref"] = point(1., 0., 0.);
    joint["b_ref"] = point(0., 1., 0.);
    // Reference offset is +90 degrees, plus three complete turns.
    v["model"]["entities"][1]["geometry"]["pose"]["translation"]["z"] = json!(6.5);
    let mut model = input(v).model;
    let exact = solve(&model).unwrap();
    assert_eq!(exact.outcome, SolveOutcome::Converged);
    assert_eq!(exact.diagnostics.dof_remaining, 1);
    assert_eq!(exact.diagnostics.iterations, 0);
    let joint = &exact.diagnostics.joints[0];
    assert_eq!(joint.joint_kind, "helical");
    near(joint.value, 3.25 * TAU);

    // Coaxial but off-thread. With both ends pinned this must be a conflict.
    let Geometry::Rigid3 { pose: p } = &mut model.entities[1].geometry else {
        unreachable!()
    };
    p.translation.z += 0.2;
    let mut lock = model.constraints[1].clone();
    lock.id = 12;
    lock.kind = ConstraintKind::Fixed { a: 2, sub: None };
    model.constraints.push(lock);
    assert_eq!(solve(&model).unwrap().outcome, SolveOutcome::Inconsistent);
    model.constraints.pop();

    let repaired = solve(&model).unwrap();
    assert_eq!(repaired.outcome, SolveOutcome::Converged);
    assert!(repaired.diagnostics.iterations > 0);
    let p = pose(&repaired.entities, 2);
    let theta = repaired.diagnostics.joints[0].value;
    check_z(p, theta - FRAC_PI_2, theta / PI);
    assert!(theta > 3. * TAU && theta < 4. * TAU);
    model.entities = repaired.entities;
    assert_eq!(solve(&model).unwrap().entities, model.entities);
}

#[test]
fn reject_invalid_leads_channels_and_nonfinite_targets_without_mutation() {
    for bad in [0., -0., f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        let mut spec = input(rig(1., 1));
        let ConstraintKind::Helical { lead, .. } = &mut spec.model.constraints[0].kind else {
            unreachable!()
        };
        *lead = bad;
        assert!(matches!(
            solve(&spec.model),
            Err(SolveError::InvalidModel { .. })
        ));
        assert!(MotionSession::compile(spec).is_err());
    }
    let mut s = session(rig(1., 1));
    s.drive_coordinate(10, Slide, 0.1).unwrap();
    let previous = s.snapshot();
    assert!(s.drive(10, 1.).is_err());
    assert!(s.drive_coordinate(10, U, 1.).is_err());
    assert!(s.drive_coordinate(10, Rotation, f64::NAN).is_err());
    assert!(s.drive_coordinate(10, Slide, f64::INFINITY).is_err());
    assert_eq!(
        s.drive_coordinate(10, Rotation, f64::MAX).unwrap().stopped,
        Some(TrackingStop::Budget)
    );
    assert_eq!(
        s.drive_coordinate(10, Slide, f64::MAX).unwrap().stopped,
        Some(TrackingStop::Budget)
    );
    assert_eq!(s.snapshot(), previous);
}

#[test]
fn incremental_inputs_replace_each_other_and_rotate_about_the_offset_axis() {
    for (fixed, sign) in [(1, 1.), (2, -1.)] {
        for lead in [0.25, -0.25] {
            let mut v = rig(lead, fixed);
            for end in ["a_axis", "b_axis"] {
                v["model"]["constraints"][0]["kind"][end]["origin"] = point(2., 0., 0.);
            }
            let mut s = CompiledAssembly::compile(serde_json::from_value(v).unwrap()).unwrap();
            assert_eq!(s.snapshot().dof_remaining, 1);
            for (axis, turns) in [(Rotation, 2.), (Slide, -3.25), (Rotation, 1.5), (Slide, 0.)] {
                let target = if axis == Rotation {
                    turns * TAU
                } else {
                    turns * lead
                };
                let r = s.drive_coordinate(10, axis, target).unwrap();
                assert_eq!(r.outcome, SolveOutcome::Converged);
                assert_eq!(r.dof_remaining, 0);
                assert_eq!(r.coordinates.len(), 1);
                assert_eq!(r.coordinates[0].coordinate, axis);
                near(r.coordinates[0].value, target);
                near(s.coordinate_value(10, Rotation).unwrap(), turns * TAU);
                near(s.coordinate_value(10, Slide).unwrap(), turns * lead);
                let p = pose(&r.entities, 3 - fixed);
                let angle = sign * turns * TAU;
                check_z(p, angle, sign * turns * lead);
                near(p.translation.x, 2. * (1. - angle.cos()));
                near(p.translation.y, -2. * angle.sin());
            }
        }
    }
}

#[test]
fn negative_lead_projects_each_limit_into_the_other_drive_units() {
    let mut model = rig(-2., 1);
    model["limits"] = json!([
        {"joint_id":10,"coordinate":"slide","max":2.5},
        {"joint_id":10,"coordinate":"rotation","max":1.5*TAU}
    ]);
    let mut s = session(model);
    for (axis, target, blocker, turns) in [
        (Rotation, -3. * TAU, Slide, -1.25),
        (Slide, -4., Rotation, 1.5),
    ] {
        let r = s.drive_coordinate(10, axis, target).unwrap();
        assert!(!r.reached);
        assert_eq!(r.stopped, Some(TrackingStop::JointLimit));
        assert_eq!(r.blocking_joint, Some(10));
        assert_eq!(r.blocking_coordinate, Some(blocker));
        near(
            r.applied,
            if axis == Rotation {
                turns * TAU
            } else {
                -2. * turns
            },
        );
        check_z(pose(&r.report.entities, 2), turns * TAU, -2. * turns);
        near(s.coordinate_value(10, Rotation).unwrap(), turns * TAU);
        near(s.coordinate_value(10, Slide).unwrap(), -2. * turns);
    }
    assert!(s.drive_coordinate(10, Rotation, 0.).unwrap().reached);
}

#[test]
fn locked_slide_uses_the_same_degree_of_freedom_as_rotation() {
    let mut v = rig(0.15, 1);
    v["limits"] = json!([
        {"joint_id":10,"coordinate":"slide","min":0.,"max":0.},
        {"joint_id":10,"coordinate":"rotation","min":0.,"max":0.}
    ]);
    let snapshot = session(v.clone()).snapshot();
    assert_eq!(snapshot.dof_remaining, 1);
    assert_eq!(snapshot.dof_with_locks, Some(0));

    v["limits"].as_array_mut().unwrap().pop();
    let mut s = session(v);
    let r = s.drive_coordinate(10, Rotation, TAU).unwrap();
    assert_eq!(r.stopped, Some(TrackingStop::JointLimit));
    assert_eq!(r.blocking_coordinate, Some(Slide));
    near(r.applied, 0.);
    check_z(pose(&r.report.entities, 2), 0., 0.);
}

#[test]
fn nonzero_start_recovers_turns_before_testing_limits() {
    let mut v = rig(2., 1);
    let initial = &mut v["model"]["entities"][1]["geometry"]["pose"];
    initial["translation"]["z"] = json!(4.5);
    initial["rotation"]["vector"][2] = json!(FRAC_PI_2);
    v["limits"] = json!([{"joint_id":10,"coordinate":"rotation","max":TAU}]);
    assert!(MotionSession::compile(input(v.clone())).is_err());
    v["limits"][0]["max"] = json!(3. * TAU);
    let mut s = session(v);
    near(s.coordinate_value(10, Rotation).unwrap(), 2.25 * TAU);
    let r = s.drive_coordinate(10, Slide, 4.51).unwrap();
    assert!(r.reached);
    assert_eq!(r.steps, 1);
    check_z(pose(&r.report.entities, 2), 2.255 * TAU, 4.51);
}

#[test]
fn clamp_advances_the_pin_and_pad_through_the_full_stroke_and_reverses() {
    // Synthetic counterpart of Gallery 82401. Model units are cm.
    let mut v = rig(0.15, 1);
    let joint = &mut v["model"]["constraints"][0]["kind"];
    joint["a_axis"] = json!({"origin":point(0.,3.,3.8),"direction":point(0.,1.,0.)});
    joint["b_axis"] = json!({"origin":point(0.,1.,0.),"direction":point(0.,1.,0.)});
    v["model"]["entities"] = json!([
        body(1, point(0., 0., 0.)),
        body(2, point(0., 2., 3.8)),
        body(3, point(2., 0., 3.8)),
        body(4, point(0., 4., 3.8))
    ]);
    v["welds"] = json!([[2, 3], [2, 4]]);
    v["limits"] = json!([{"joint_id":10,"coordinate":"slide","min":0.,"max":5.18}]);
    let mut s = session(v);
    assert_eq!(s.snapshot().dof_remaining, 1);
    let path = s.drive_coordinate_traced(10, Slide, 6.).unwrap();
    assert_eq!(path.result.stopped, Some(TrackingStop::JointLimit));
    near(path.result.applied, 5.18);
    let mut previous = 0.;
    for frame in path.frames {
        let theta = TAU * frame.applied / 0.15;
        assert!(theta > previous && theta - previous <= PI / 18. + 1e-8);
        previous = theta;
        near(frame.report.joints[0].value, theta);
        assert_eq!(frame.report.dof_remaining, 0);
        let pin = pose(&frame.report.entities, 3);
        near(pin.translation.x, 2. * theta.cos());
        near(pin.translation.y, frame.applied);
        near(pin.translation.z, 3.8 - 2. * theta.sin());
        let pad = pose(&frame.report.entities, 4);
        near(pad.translation.y, 4. + frame.applied);
        near(pad.translation.z, 3.8);
    }
    near(previous, TAU * 5.18 / 0.15);
    let back = s.drive_coordinate(10, Rotation, 0.).unwrap();
    assert!(back.reached);
    near(s.coordinate_value(10, Slide).unwrap(), 0.);
    let pin = pose(&back.report.entities, 3);
    near(pin.translation.x, 2.);
    near(pin.translation.y, 0.);
    near(pin.translation.z, 3.8);
}

fn screw_with_carriage() -> Value {
    // Frame -> screw -> free-spinning bearing -> linear guide -> frame.
    let mut v = rig(1., 1);
    v["model"]["entities"]
        .as_array_mut()
        .unwrap()
        .push(body(3, point(0., 0., 0.)));
    let axis = json!({"origin":point(0.,0.,0.),"direction":point(0.,0.,1.)});
    let joints = v["model"]["constraints"].as_array_mut().unwrap();
    joints
        .push(json!({"id":12,"kind":{"type":"revolute","a":2,"b":3,"a_axis":axis,"b_axis":axis}}));
    joints
        .push(json!({"id":13,"kind":{"type":"prismatic","a":1,"b":3,"a_axis":axis,"b_axis":axis}}));
    v
}

#[test]
fn driving_a_closed_screw_by_a_whole_turn_advances_the_carriage() {
    // Both endpoints look identical to a purely periodic angle constraint.
    let mut s =
        CompiledAssembly::compile(serde_json::from_value(screw_with_carriage()).unwrap()).unwrap();
    let result = s.drive_coordinate(10, Rotation, TAU).unwrap();
    assert_eq!(result.outcome, SolveOutcome::Converged);
    assert_eq!(result.dof_remaining, 0);
    check_z(pose(&result.entities, 2), TAU, 1.);
    check_z(pose(&result.entities, 3), 0., 1.);
    near(s.coordinate_value(10, Slide).unwrap(), 1.);
    near(s.coordinate_value(10, Rotation).unwrap(), TAU);
    // Holding this slider value and switching units must be transactional.
    assert_eq!(s.drive(13, 1.).unwrap().outcome, SolveOutcome::Converged);
    let before = s.snapshot();
    assert_ne!(
        s.drive_coordinate(10, Slide, 0.).unwrap().outcome,
        SolveOutcome::Converged
    );
    assert_eq!(s.snapshot(), before);
}

#[test]
fn scalar_motion_also_retries_a_whole_turn_of_a_passive_screw() {
    use ansatz_core::motion::{advance, MotionRequest};

    let result = advance(&MotionRequest {
        model: input(screw_with_carriage()).model,
        joint_id: 13,
        target: 1.,
        min: None,
        max: None,
        max_step: Some(1.),
        phases: vec![],
    })
    .unwrap();
    assert!(result.reached, "{:?}", result.stopped);
    assert!(result.steps >= 4 && result.retries > 0);
    check_z(pose(&result.report.entities, 2), TAU, 1.);
}

#[test]
fn slider_in_a_closed_mechanism_cannot_skip_a_passive_screw_turn() {
    let mut s = session(screw_with_carriage());
    assert_eq!(s.snapshot().dof_remaining, 1);
    let mut previous = 0.;
    for (target, direction) in [(1., 1.), (0., -1.)] {
        let path = s.drive_traced(13, target).unwrap();
        assert!(path.result.reached, "{:?}", path.result.stopped);
        near(path.result.applied, target);
        for f in path.frames {
            let angle = TAU * f.applied;
            let step = direction * (angle - previous);
            assert!(step > 0. && step <= PI / 18. + 1e-8);
            previous = angle;
            check_z(pose(&f.report.entities, 2), angle, f.applied);
            check_z(pose(&f.report.entities, 3), 0., f.applied);
        }
        near(previous, TAU * target);
        near(s.coordinate_value(10, Rotation).unwrap(), TAU * target);
    }
}
