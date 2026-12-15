//! 运动连续性、行程和跨圈传动。常规测试无须下载 Fusion 数据。

use ansatz_core::motion::{advance, JointPhase, Limit, MotionReport, MotionRequest, StopReason};
use ansatz_core::{solve, Model, SolveOutcome};
use serde_json::{json, Value};
use std::f64::consts::{FRAC_PI_2, PI, TAU};

fn body(id: u32) -> Value {
    json!({"id": id, "geometry": {"type":"rigid3","pose":{
        "translation":{"x":0.,"y":0.,"z":0.},"rotation":{"vector":[0.,0.,0.]}
    }}})
}

fn hinge(id: u32, a: u32, b: u32, x: f64, y: f64) -> Value {
    let axis = json!({"origin":{"x":x,"y":y,"z":0.},"direction":{"x":0.,"y":0.,"z":1.}});
    json!({"id": id, "kind":{"type":"revolute","a":a,"b":b,"a_axis":axis,"b_axis":axis}})
}

fn request(joint_id: u32, count: u32, constraints: Vec<Value>) -> MotionRequest {
    let bodies: Vec<_> = (1..=count).map(body).collect();
    let mut constraints = constraints;
    constraints.push(json!({"id":90,"kind":{"type":"fixed","a":1}}));
    serde_json::from_value(json!({
        "model":{"entities":bodies,"constraints":constraints},
        "joint_id":joint_id,"target":0.0,"max_step":PI/8.
    }))
    .unwrap()
}

fn move_to(m: &mut MotionRequest, target: f64) -> MotionReport {
    m.target = target;
    let result = advance(m).unwrap();
    assert!(
        result.reached,
        "stopped {:?} at {} after {} steps, {} retries",
        result.stopped, result.applied, result.steps, result.retries
    );
    assert_eq!(result.report.outcome, SolveOutcome::Converged);
    assert_eq!(result.report.diagnostics.dof_remaining, 0);
    m.model.entities.clone_from(&result.report.entities);
    m.phases.clone_from(&result.phases);
    result
}

fn phase(r: &MotionReport, id: u32) -> f64 {
    r.phases
        .iter()
        .find(|p| p.constraint_id == id)
        .unwrap()
        .value
}

#[test]
fn clamp_driven_revolute_and_prismatic() {
    let mut hinge = hinge(1, 1, 2, 0., 0.);
    hinge["kind"]["drive"] = json!(1.);
    let mut door = request(1, 2, vec![hinge.clone()]);
    door.min = Some(0.);
    door.max = Some(FRAC_PI_2);
    let open = move_to(&mut door, 110_f64.to_radians());
    assert_eq!(open.applied, FRAC_PI_2);
    assert_eq!(open.limit, Some(Limit::Max));
    assert!((phase(&open, 1) - FRAC_PI_2).abs() < 1e-9);
    let repeated = move_to(&mut door, FRAC_PI_2);
    assert_eq!(repeated.limit, None);
    assert_eq!(repeated.report.entities, open.report.entities);
    assert_eq!(move_to(&mut door, -1.).limit, Some(Limit::Min));

    hinge["kind"]["type"] = json!("prismatic");
    let mut slider = request(1, 2, vec![hinge]);
    slider.min = Some(-1.5);
    slider.max = Some(1.);
    for (target, limit, bound) in [(-10., Limit::Min, -1.5), (5., Limit::Max, 1.)] {
        let r = move_to(&mut slider, target);
        assert_eq!(r.limit, Some(limit));
        assert!(r.phases.is_empty());
        assert!((r.report.diagnostics.joints[0].value - bound).abs() < 1e-9);
    }
}

fn gears() -> MotionRequest {
    request(
        6,
        4,
        vec![
            hinge(6, 1, 2, 0., 0.),
            hinge(3, 1, 3, 0., 0.),
            hinge(4, 1, 4, 0., 0.),
            json!({"id":101,"kind":{"type":"transmission","joint_a":6,"joint_b":3,"ratio":-0.5}}),
            json!({"id":102,"kind":{"type":"transmission","joint_a":3,"joint_b":4,"ratio":-1.0}}),
        ],
    )
}

#[test]
fn transmission_phase_is_explicit_and_reversible() {
    let mut m = gears();
    for angle in [179_f64, 181., 540., 720., -365., -720., 0.] {
        let target = angle.to_radians();
        let r = move_to(&mut m, target);
        assert!((phase(&r, 6) - target).abs() < 1e-9);
        assert!((phase(&r, 3) + 0.5 * target).abs() < 2e-9);
        assert!((phase(&r, 4) - 0.5 * target).abs() < 3e-9);
        assert_eq!(r.report.diagnostics.residuals.len(), 5);
        let copy = move_to(&mut m, target);
        assert_eq!(copy.report.entities, r.report.entities);
        assert_eq!(copy.phases, r.phases);
        m = serde_json::from_slice(&serde_json::to_vec(&m).unwrap()).unwrap();
    }
}

#[test]
fn large_ratio_retries_before_crossing_the_phase_window() {
    let mut m = gears();
    m.joint_id = 3;
    m.max_step = Some(FRAC_PI_2);
    // Reverse driving the 1:2 stage demands 180° on its input shaft.
    let r = move_to(&mut m, FRAC_PI_2);
    assert!(r.retries > 0);
    assert!((phase(&r, 6) + PI).abs() < 3e-9);
}

#[test]
fn forbidden_start_and_failed_steps_preserve_the_input() {
    let mut m = request(1, 2, vec![hinge(1, 1, 2, 0., 0.)]);
    m.target = 0.8;
    m.min = Some(0.2);
    let outside = advance(&m).unwrap();
    assert_eq!(outside.stopped, Some(StopReason::InitialPose));
    assert_eq!(outside.report.entities, m.model.entities);
    m.min = Some(0.);
    m.model.params.max_iterations = 0;
    let failed = advance(&m).unwrap();
    assert_eq!(failed.stopped, Some(StopReason::NotConverged));
    assert_eq!(failed.report.entities, m.model.entities);
    assert!(!failed.reached);
    assert_eq!(failed.steps, 0);
    assert!(failed.retries <= 13);
}

#[test]
fn invalid_inputs_and_budget_cannot_advance() {
    let mut m = gears();
    m.max_step = Some(0.);
    assert!(advance(&m).is_err());
    m.max_step = None;
    m.min = Some(1.);
    m.max = Some(0.);
    assert!(advance(&m).is_err());
    m = gears();
    m.target = f64::INFINITY;
    assert!(advance(&m).is_err());
    m.target = f64::MAX;
    let r = advance(&m).unwrap();
    assert_eq!(r.steps, 0);
    assert_eq!(r.stopped, Some(StopReason::Budget));
    assert!(!r.reached);
    m.target = 0.;
    m.joint_id = 101;
    assert!(advance(&m).is_err());
    m.joint_id = 6;
    m.phases.push(JointPhase {
        constraint_id: 3,
        value: 0.,
    });
    assert!(advance(&m).is_err());
    m.phases = r.phases;
    m.phases[0].value += 0.1;
    assert!(advance(&m).is_err());
}

#[test]
fn planar_linkage_rejects_branch_switch_and_singular_seed() {
    let mut linkage = request(
        1,
        4,
        vec![
            hinge(1, 1, 2, 0., 0.),
            hinge(2, 1, 3, 10., 0.),
            hinge(3, 3, 4, 11., -0.11),
            hinge(4, 4, 2, 1., -0.1),
        ],
    );
    assert_eq!(solve(&linkage.model).unwrap().diagnostics.dof_remaining, 1);
    linkage.max_step = Some(FRAC_PI_2);
    let r = move_to(&mut linkage, FRAC_PI_2);
    assert_eq!(r.branch, Some(-1));
    assert!(phase(&r, 2) < -1.0);
    assert!(r.retries > 0);
    let singular = request(
        1,
        4,
        vec![
            hinge(1, 1, 2, 0., 0.),
            hinge(2, 1, 3, 10., 0.),
            hinge(3, 3, 4, 11., 0.),
            hinge(4, 4, 2, 1., 0.),
        ],
    );
    let r = advance(&singular).unwrap();
    assert_eq!(r.stopped, Some(StopReason::Singular));
    assert!(!r.reached);
}

#[test]
fn planar_motion_cannot_skip_an_unreachable_interval() {
    // A slightly short rocker leaves both endpoints reachable, but the
    // linkage cannot close while the input arm points at the other base pin.
    for reverse in [false, true] {
        let mut linkage = request(
            1,
            4,
            vec![
                if reverse {
                    hinge(1, 2, 1, 0., 0.)
                } else {
                    hinge(1, 1, 2, 0., 0.)
                },
                hinge(2, 1, 3, 10., 0.),
                hinge(3, 3, 4, 11., -0.09),
                hinge(4, 4, 2, 1., -0.1),
            ],
        );
        linkage.target = if reverse { -0.5 } else { 0.5 };
        linkage.max_step = Some(1.);
        let r = advance(&linkage).unwrap();
        assert_eq!(r.stopped, Some(StopReason::Singular));
        assert_eq!(r.report.entities, linkage.model.entities);
        let opposite = -linkage.target;
        move_to(&mut linkage, opposite);
    }
}

#[test]
#[ignore = "requires local Fusion 360 research samples (see scripts/fusion360)"]
fn fusion_assembly_motion() {
    let model = |name: &str| -> Model {
        let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../local-data/fusion360/lab/inputs");
        serde_json::from_slice(&std::fs::read(root.join(name)).unwrap()).unwrap()
    };
    let mut m = MotionRequest {
        model: model("bar.json"),
        joint_id: 1,
        target: 0.,
        min: None,
        max: None,
        max_step: None,
        phases: vec![],
    };
    for max_step in [None, Some(FRAC_PI_2), Some(PI / 18.)] {
        let mut case = m.clone();
        case.max_step = max_step;
        let r = move_to(&mut case, FRAC_PI_2);
        println!(
            "fourbar {:?}, {} accepted, {} retries, {:.8} deg",
            max_step,
            r.steps,
            r.retries,
            phase(&r, 2).to_degrees()
        );
        assert_eq!(r.branch, Some(-1));
        assert!((phase(&r, 2).to_degrees() + 97.448337).abs() < 1e-5);
        let back = move_to(&mut case, 0.);
        assert!(phase(&back, 2).abs() < 1e-6);
    }
    // Near 183.6° the real mechanism has a narrow gap between reachable intervals.
    m.target = 185_f64.to_radians();
    m.max_step = Some(FRAC_PI_2);
    let gap = advance(&m).unwrap();
    assert_eq!(gap.stopped, Some(StopReason::Singular));
    assert_eq!(gap.steps, 0);
    m.model = model("gears.json");
    // 非整数速比是人为构造的压力测试，真实模型的两级速比均为 −1。
    let transmission = m
        .model
        .constraints
        .iter_mut()
        .find(|c| c.id == 101)
        .unwrap();
    let ansatz_core::ConstraintKind::Transmission { ratio, .. } = &mut transmission.kind else {
        panic!("expected transmission 101");
    };
    *ratio = -0.5;
    m.joint_id = 6;
    m.max_step = Some(PI / 9.);
    for target in [179_f64.to_radians(), 181_f64.to_radians(), TAU * 2., 0.] {
        let r = move_to(&mut m, target);
        println!(
            "gears {:.4} -> {:.4} -> {:.4}",
            target.to_degrees(),
            phase(&r, 3).to_degrees(),
            phase(&r, 4).to_degrees()
        );
        assert!((phase(&r, 3) + 0.5 * target).abs() < 2e-9);
        assert!((phase(&r, 4) - 0.5 * target).abs() < 3e-9);
    }
    m.model = model("door.json");
    m.joint_id = 2;
    m.phases.clear();
    m.min = Some(0.);
    m.max = Some(FRAC_PI_2);
    let r = move_to(&mut m, 110_f64.to_radians());
    assert_eq!(r.limit, Some(Limit::Max));
    assert!((phase(&r, 2) - FRAC_PI_2).abs() < 1e-9);
}
