use ansatz_core::incremental::{AssemblyInput, CompiledAssembly};
use ansatz_core::{solve, ConstraintKind as Kind, Geometry, SolveOutcome};
use serde_json::{json, Value};
use std::f64::consts::FRAC_PI_2;

fn body(id: u32, x: f64) -> Value {
    json!({"id":id,"geometry":{"type":"rigid3","pose":{"translation":{"x":x,"y":0,"z":0},"rotation":{"vector":[0,0,0]}}}})
}
fn joint(id: u32, a: u32, b: u32, ax: f64, bx: f64) -> Value {
    let axis = |x| json!({"origin":{"x":x,"y":0,"z":0},"direction":{"x":0,"y":0,"z":2}});
    json!({"id":id,"kind":{"type":"revolute","a":a,"b":b,"a_axis":axis(ax),"b_axis":axis(bx)}})
}
fn ground(id: u32) -> Value {
    json!({"id":900+id,"kind":{"type":"fixed","a":id}})
}
fn assembly(entities: Vec<Value>, constraints: Vec<Value>, welds: &[[u32; 2]]) -> AssemblyInput {
    serde_json::from_value(
        json!({"model":{"entities":entities,"constraints":constraints},"welds":welds}),
    )
    .unwrap()
}
fn position(e: ansatz_core::Entity) -> [f64; 3] {
    let Geometry::Rigid3 { pose } = e.geometry else {
        panic!()
    };
    let p = pose.translation;
    [p.x, p.y, p.z]
}
fn check(v: [f64; 3], w: [f64; 3]) {
    for (x, y) in v.into_iter().zip(w) {
        assert!((x - y).abs() < 1e-9, "{v:?} vs {w:?}")
    }
}

#[test]
fn welded_tree_tracks_descendants_and_preserves_other_components() {
    // Revolute on the non-representative weld member. Slider points from child to parent.
    let mut slider = joint(20, 4, 3, 0., 1.);
    slider["kind"]["type"] = json!("prismatic");
    let model = assembly(
        vec![
            body(1, 0.),
            body(2, 2.),
            body(3, 3.),
            body(4, 4.),
            body(5, 5.),
        ],
        vec![
            ground(1),
            joint(10, 1, 3, 1., -2.),
            slider,
            joint(30, 1, 5, 0., -5.),
        ],
        &[[2, 3], [3, 2]],
    );
    let mut cache = CompiledAssembly::compile(model.clone()).unwrap();
    let initial = cache.snapshot();
    assert_eq!(initial.outcome, SolveOutcome::Converged);
    assert_eq!(initial.stats.rigid_groups, 4);
    assert_eq!(initial.stats.tree_components, 2);
    assert_eq!(initial.entities, model.model.entities);
    assert_eq!(initial.dof_remaining, 3);
    let shifted = cache.drive(20, 2.).unwrap();
    assert_eq!(shifted.stats.affected_entities, [4]);
    assert_eq!(shifted.stats.propagated_joints, 1);
    assert_eq!(shifted.stats.iterations, 0);
    check(position(shifted.entities[3]), [4., 0., -2.]);
    let r = cache.drive(10, FRAC_PI_2).unwrap();
    assert_eq!(r.outcome, SolveOutcome::Converged);
    assert_eq!(r.dof_remaining, 1);
    assert_eq!(r.stats.solved_components, 1);
    assert_eq!(r.stats.reused_components, 1);
    assert_eq!(r.stats.affected_components, [0]);
    assert_eq!(r.stats.affected_entities, [2, 3, 4]);
    assert_eq!(r.stats.propagated_joints, 2);
    assert_eq!(r.stats.iterations, 0);
    check(position(r.entities[1]), [1., 1., 0.]);
    check(position(r.entities[2]), [1., 2., 0.]);
    check(position(r.entities[3]), [1., 3., -2.]);
    assert_eq!(r.entities[4], initial.entities[4]);
    let repeat = cache.drive(10, FRAC_PI_2).unwrap();
    assert_eq!(repeat.entities, r.entities);
    assert_eq!(repeat.stats.reused_components, 2);
    assert!(repeat.stats.affected_entities.is_empty());
    let other = cache.drive(30, 0.3).unwrap();
    assert_eq!(other.stats.affected_components, [1]);
    assert_eq!(other.entities[..4], repeat.entities[..4]);
    assert_eq!(other.dof_remaining, 0);
    let back = cache.drive(10, 0.).unwrap();
    check(position(back.entities[3]), [4., 0., -2.]);
}

#[test]
fn invalid_models_do_not_bypass_checks_during_partitioning() {
    let base = assembly(
        vec![body(1, 0.), body(2, 0.)],
        vec![ground(1), joint(1, 1, 2, 0., 0.)],
        &[],
    );
    let mut invalid = base.clone();
    invalid.welds = vec![[1, 2]];
    if let Geometry::Rigid3 { pose } = &mut invalid.model.entities[0].geometry {
        pose.rotation.vector[2] = 0.5;
    }
    assert!(CompiledAssembly::compile(invalid).is_err());
    let mut invalid = base.clone();
    invalid.model.constraints[1].id = invalid.model.constraints[0].id;
    assert!(CompiledAssembly::compile(invalid).is_err());
    let mut invalid = base.clone();
    invalid.model.constraints[1].kind = Kind::Transmission {
        joint_a: 1,
        joint_b: 2,
        ratio: -1.,
    };
    assert!(CompiledAssembly::compile(invalid).is_err());
    let mut invalid = base.clone();
    invalid.model.constraints[0].kind = Kind::Fixed { a: 39, sub: None };
    assert!(CompiledAssembly::compile(invalid).is_err());
    let mut invalid = base;
    invalid.model.entities[1].geometry = Geometry::Point2 { x: 0., y: 0. };
    assert!(CompiledAssembly::compile(invalid).is_err());
}

#[test]
fn a_fixed_transmission_source_stays_available_to_the_driven_component() {
    let mut model = assembly(
        vec![body(1, 0.), body(2, 0.), body(3, 0.)],
        vec![
            ground(1),
            ground(2),
            joint(1, 1, 2, 0., 0.),
            joint(2, 1, 3, 0., 0.),
            json!({"id":3,"kind":{"type":"transmission","joint_a":1,"joint_b":2,"ratio":-1.}}),
        ],
        &[],
    );
    if let Geometry::Rigid3 { pose } = &mut model.model.entities[1].geometry {
        pose.rotation.vector[2] = 0.25;
    }
    let mut compiled = CompiledAssembly::compile(model).unwrap();
    let result = compiled.snapshot();
    assert_eq!(result.outcome, SolveOutcome::Converged);
    assert_eq!(result.dof_remaining, 0);
    assert_eq!(result.joints.len(), 2);
    assert!((result.joints[1].value + 0.25).abs() < 1e-9);
    assert!(compiled.drive(1, 0.).is_err());
}

#[test]
fn floating_tree_and_unconstrained_groups_keep_their_rigid_dof() {
    let model = assembly(
        vec![body(4, 0.), body(6, 1.), body(5, 0.), body(9, 0.)],
        vec![joint(10, 4, 6, 0., -1.)],
        &[[5, 9]],
    );
    let mut cache = CompiledAssembly::compile(model).unwrap();
    assert_eq!(cache.snapshot().dof_remaining, 13);
    let r = cache.drive(10, FRAC_PI_2).unwrap();
    assert_eq!(r.dof_remaining, 12);
    assert_eq!(r.stats.affected_entities, [4]);
    let Geometry::Rigid3 { pose } = r.entities[0].geometry else {
        panic!()
    };
    assert!((pose.rotation.vector[2] + FRAC_PI_2).abs() < 1e-9);
}

#[test]
fn transmission_prevents_false_decomposition_across_ground() {
    let model = assembly(
        vec![body(1, 0.), body(2, 0.), body(3, 0.), body(4, 1.)],
        vec![
            ground(1),
            joint(2, 1, 2, 0., 0.),
            joint(3, 1, 3, 0., 0.),
            json!({"id":1,"kind":{"type":"transmission","joint_a":2,"joint_b":3,"ratio":-1.}}),
            joint(4, 3, 4, 0., -1.),
        ],
        &[],
    );
    let mut cache = CompiledAssembly::compile(model).unwrap();
    let r = cache.drive(2, FRAC_PI_2).unwrap();
    assert_eq!(r.outcome, SolveOutcome::Converged);
    assert_eq!(r.stats.components, 1);
    assert_eq!(r.stats.tree_components, 0);
    assert_eq!(r.stats.propagated_joints, 1);
    assert!((r.joints[1].value + FRAC_PI_2).abs() < 1e-9);
    check(position(r.entities[3]), [0., -1., 0.]);
    let leaf = cache.drive(4, 0.2).unwrap();
    assert_eq!(leaf.stats.iterations, 0);
    assert_eq!(leaf.stats.affected_entities, [4]);
    assert_eq!(leaf.entities[..3], r.entities[..3]);
}

#[test]
fn failed_edit_rolls_back_and_unknown_targets_are_rejected() {
    let mut locked = joint(2, 1, 2, 0., 0.);
    locked["kind"]["drive"] = json!(0.);
    let mut model = assembly(
        vec![body(1, 0.), body(2, 0.)],
        vec![ground(1), joint(1, 1, 2, 0., 0.), locked],
        &[],
    );
    model.model.params.max_iterations = 0;
    let mut cache = CompiledAssembly::compile(model).unwrap();
    let initial = cache.snapshot();
    let attempt = cache.drive(1, 1.).unwrap();
    assert_eq!(attempt.outcome, SolveOutcome::NotConverged);
    assert!(attempt.max_residual > 0.);
    assert!(cache.drive(1, f64::NAN).is_err());
    assert!(cache.drive(12345, 0.).is_err());
    assert_eq!(cache.snapshot(), initial);
    assert_eq!(cache.drive(1, 0.).unwrap().outcome, SolveOutcome::Converged);
}

#[test]
fn intra_weld_joint_is_verified_even_if_the_group_is_free() {
    let mut model = assembly(
        vec![body(1, 0.), body(2, 1.)],
        vec![joint(1, 1, 2, 0., -1.)],
        &[[1, 2]],
    );
    let mut cache = CompiledAssembly::compile(model.clone()).unwrap();
    assert_eq!(cache.snapshot().dof_remaining, 6);
    assert_eq!(cache.snapshot().joints.len(), 1);
    assert!(cache.drive(1, 1.).is_err());
    if let Kind::Revolute { drive, .. } = &mut model.model.constraints[0].kind {
        *drive = Some(1.);
    }
    assert_eq!(
        CompiledAssembly::compile(model.clone())
            .unwrap()
            .snapshot()
            .outcome,
        SolveOutcome::Inconsistent
    );
    model.welds.push([1, 22]);
    assert!(CompiledAssembly::compile(model).is_err());
}

#[test]
fn fixed_weld_member_and_implicit_distance_anchors() {
    let model = assembly(
        vec![body(1, 0.), body(2, 3.), body(3, 5.)],
        vec![
            ground(2),
            json!({"id":1,"kind":{"type":"distance","a":2,"b":3,"value":2.}}),
        ],
        &[[2, 1]],
    );
    let r = CompiledAssembly::compile(model.clone()).unwrap().snapshot();
    assert_eq!(r.outcome, SolveOutcome::Converged);
    assert_eq!(r.entities, model.model.entities);
    assert_eq!(r.dof_remaining, 5);
    assert_eq!(r.stats.affected_entities, [3]);
}

#[test]
fn paired_arms_retrace_with_a_free_elbow_and_allow_a_second_drive() {
    // Two parallel arms share a base pin and carry the same free elbow.
    // Pin 11 is dependent on 10. Pin 12 or 13 complements it.
    let offset = 0.23;
    let mut elbow = body(4, 2.);
    elbow["geometry"]["pose"]["rotation"]["vector"][2] = json!(offset);
    let model = assembly(
        vec![body(1, 0.), body(2, 1.), body(3, 1.), elbow],
        vec![
            ground(1),
            joint(10, 1, 2, 0., -1.),
            joint(11, 1, 3, 0., -1.),
            joint(12, 2, 4, 1., 0.),
            joint(13, 3, 4, 1., 0.),
        ],
        &[],
    );
    let mut cache = CompiledAssembly::compile(model.clone()).unwrap();
    let initial = cache.snapshot();
    assert_eq!(initial.dof_remaining, 2);
    assert_eq!(initial.stats.tree_components, 0);
    // Different outbound and inbound samples. The elbow starts away from zero.
    for theta in [0.08, 0.19, 0.26, 0.15, 0.04, -0.07, -0.13, -0.09, 0.] {
        let r = cache.drive(10, theta).unwrap();
        assert_eq!(r.outcome, SolveOutcome::Converged);
        assert_eq!(r.dof_remaining, 1);
        assert!(r.max_residual <= 1e-9);
        assert!((r.joints[1].value - theta).abs() < 1e-8);
        assert!((r.joints[2].value - offset).abs() < 1e-8);
        let [x, y, _] = position(r.entities[3]);
        assert!((x - 2. * theta.cos()).abs() < 1e-8);
        assert!((y - 2. * theta.sin()).abs() < 1e-8);
    }
    let second = cache.drive(12, -0.15).unwrap();
    assert_eq!(second.outcome, SolveOutcome::Converged);
    assert_eq!(second.dof_remaining, 0);
    let moved = cache.drive(10, 0.17).unwrap();
    assert_eq!(moved.outcome, SolveOutcome::Converged);
    assert_eq!(moved.dof_remaining, 0);
    assert!((moved.joints[0].value - 0.17).abs() < 1e-9);
    assert!((moved.joints[2].value + 0.15).abs() < 1e-9);

    let mut predriven = model;
    if let Kind::Revolute { drive, .. } = &mut predriven.model.constraints[1].kind {
        *drive = Some(0.);
    }
    let mut cache = CompiledAssembly::compile(predriven).unwrap();
    let next = cache.drive(10, 0.09).unwrap();
    assert_eq!(next.outcome, SolveOutcome::Converged);
    assert_eq!(next.dof_remaining, 1);
    assert!((next.joints[2].value - offset).abs() < 1e-8);
}

#[test]
fn two_passive_axes_survive_reordering_and_a_later_user_drive() {
    use ansatz_core::incremental::Coordinate;
    // Each path has the same pin and a cylindrical elbow. After setting
    // the crank both slide and roll remain independent. The first nine
    // candidate pins cannot constrain either one.
    let cylinders = |id, a| {
        let mut c = joint(id, a, 4, 1., 0.);
        c["kind"]["type"] = json!("cylindrical");
        c
    };
    let mut elbow = body(4, 2.);
    elbow["geometry"]["pose"]["rotation"]["vector"][2] = json!(0.23);
    elbow["geometry"]["pose"]["translation"]["z"] = json!(-0.7);
    let mut constraints = vec![ground(1), joint(10, 1, 2, 0., -1.)];
    constraints.extend((11..=19).map(|i| joint(i, 1, 3, 0., -1.)));
    constraints.extend([cylinders(20, 2), cylinders(21, 3)]);
    for reversed in [false, true] {
        if reversed {
            constraints.reverse();
        }
        let input = assembly(
            vec![body(1, 0.), body(2, 1.), body(3, 1.), elbow.clone()],
            constraints.clone(),
            &[],
        );
        let mut cache = CompiledAssembly::compile(input).unwrap();
        assert_eq!(cache.snapshot().dof_remaining, 3);
        for theta in [0.1, 0.16, 0.04, 0., -0.08, 0.] {
            let r = cache.drive(10, theta).unwrap();
            assert_eq!(r.outcome, SolveOutcome::Converged);
            assert_eq!(r.dof_remaining, 2);
            assert!(r.coordinates.is_empty());
            assert!((cache.coordinate_value(20, Coordinate::Slide).unwrap() + 0.7).abs() < 1e-8);
            assert!(
                (cache.coordinate_value(21, Coordinate::Rotation).unwrap() - 0.23).abs() < 1e-8
            );
        }
        let r = cache.drive_coordinate(20, Coordinate::Slide, 0.5).unwrap();
        assert_eq!((r.dof_remaining, r.coordinates.len()), (1, 1));
        let r = cache.drive(10, 0.17).unwrap();
        assert_eq!(r.outcome, SolveOutcome::Converged);
        assert!((position(r.entities[3])[2] - 0.5).abs() < 1e-8);
        assert!((cache.coordinate_value(21, Coordinate::Rotation).unwrap() - 0.23).abs() < 1e-8);
        assert_eq!(
            cache
                .drive_coordinate(21, Coordinate::Rotation, -0.1)
                .unwrap()
                .dof_remaining,
            0
        );
    }
}

/// Optional integration check. Generate the local benchmark mappings first.
#[test]
#[ignore = "requires local Fusion 360 Gallery benchmark inputs"]
fn gallery_incremental() {
    use ansatz_core::so3::{retract, v3};
    let rotation = |e: ansatz_core::Entity| match e.geometry {
        Geometry::Rigid3 { pose } => pose.rotation.vector,
        _ => unreachable!(),
    };
    let angle = |a, b| v3::norm(retract(rotation(a).map(|v| -v), rotation(b)));
    for (id, drives) in [
        ("55627_971fde61", &[19, 21, 109, 123, 9][..]),
        ("56366_f2495266", &[23, 18, 21, 25][..]),
        ("60738_365811c2", &[1][..]),
    ] {
        let path = format!(
            "{}/../../local-data/fusion360/bench/{id}/mapping.json",
            env!("CARGO_MANIFEST_DIR")
        );
        let d: serde_json::Value = serde_json::from_slice(&std::fs::read(path).unwrap()).unwrap();
        let input: AssemblyInput =
            serde_json::from_value(json!({"model":d["rawModel"],"welds":d["welds"]})).unwrap();
        let state = CompiledAssembly::compile(input.clone()).unwrap().snapshot();
        eprintln!(
            "{id}, groups {}, components {}, trees {}, initial {:?}, DOF {}",
            state.stats.rigid_groups,
            state.stats.components,
            state.stats.tree_components,
            state.outcome,
            state.dof_remaining
        );
        assert_eq!(state.outcome, SolveOutcome::Converged);
        for &joint in drives {
            let mut compiled = CompiledAssembly::compile(input.clone()).unwrap();
            let mut previous = state.clone();
            for degrees in [0_f64, 2.5, 5., 2.5, 0.] {
                let frame = compiled.drive(joint, degrees.to_radians()).unwrap();
                assert_eq!(frame.outcome, SolveOutcome::Converged);
                assert_eq!(frame.dof_remaining + 1, state.dof_remaining);
                for (&a, &b) in previous.entities.iter().zip(&frame.entities) {
                    assert!(angle(a, b) <= 30_f64.to_radians(), "{id}/{joint} jumped");
                }
                previous = frame;
            }
            for (&a, &b) in state.entities.iter().zip(&previous.entities) {
                let dp = v3::norm(v3::sub(position(a), position(b)));
                let dr = angle(a, b);
                assert!(
                    dp < 1e-5 && dr < 1e-5,
                    "{id}/{joint}, body {} drift {dp:e} cm, {dr:e} rad",
                    a.id
                );
            }
            let mut compiled = CompiledAssembly::compile(input.clone()).unwrap();
            for target in [0.2, -0.2, 0.] {
                let t = std::time::Instant::now();
                let report = compiled.drive(joint, target).unwrap();
                eprintln!(
                    "{id} joint {joint} at {target}, {:?}, {:?}, DOF {}, max residual {:.2e}, affected {:?}, {} bodies, {} propagated, {} LM",
                    t.elapsed(),
                    report.outcome,
                    report.dof_remaining,
                    report.max_residual,
                    report.stats.affected_components,
                    report.stats.affected_entities.len(),
                    report.stats.propagated_joints,
                    report.stats.iterations
                );
                assert_eq!(report.outcome, SolveOutcome::Converged);
                assert_eq!(report.dof_remaining + 1, state.dof_remaining);
                assert_eq!(report.stats.solved_components, 1);
                assert!(report.stats.reused_components + 1 == report.stats.components);
                if id == "55627_971fde61" {
                    assert_eq!(report.stats.rigid_groups, 66);
                    assert_eq!(report.stats.components, 17);
                    if matches!(joint, 109 | 123) {
                        assert_eq!(report.stats.propagated_joints, 1);
                        assert_eq!(report.stats.affected_entities.len(), 1);
                    }
                }
                let mut model = input.model.clone();
                model.entities = report.entities;
                let kind = &mut model
                    .constraints
                    .iter_mut()
                    .find(|c| c.id == joint)
                    .unwrap()
                    .kind;
                match kind {
                    Kind::Revolute { drive, .. } | Kind::Prismatic { drive, .. } => {
                        *drive = Some(target)
                    }
                    _ => panic!(),
                }
                // All original joints must hold on the expanded bodies, without
                // the solver moving anything during this verification.
                for e in &model.entities {
                    model.constraints.push(ansatz_core::Constraint {
                        id: 500_000 + e.id,
                        kind: Kind::Fixed { a: e.id, sub: None },
                        label: None,
                    });
                }
                let check = solve(&model).unwrap();
                assert_eq!(check.outcome, SolveOutcome::Converged);
            }
        }
    }
}
