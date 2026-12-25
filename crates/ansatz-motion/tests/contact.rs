use ansatz_core::{tracking::JointLimit, ConstraintKind as Kind, Geometry, SolveOutcome, Vec3};
use ansatz_motion::contact::{ContactChange, ContactInput, ContactSession, ContactStop};

fn push() -> ContactInput {
    serde_json::from_str(include_str!("../../../scripts/contact_lab/push.json")).unwrap()
}

fn chain() -> ContactInput {
    serde_json::from_str(include_str!("../../../scripts/contact_lab/chain.json")).unwrap()
}

fn close(a: f64, b: f64) {
    assert!((a - b).abs() < 1e-9, "{a} != {b}");
}

fn limit(joint_id: u32, max: f64) -> JointLimit {
    JointLimit {
        joint_id,
        coordinate: None,
        min: None,
        max: Some(max),
    }
}

#[test]
fn engage_push_jam_release_and_repeat() {
    let mut s = ContactSession::compile(push()).unwrap();
    let free = s.drive(1.).unwrap();
    assert!(free.contacts.is_empty() && free.reached);
    close(free.followers[0].after, 4.);
    let touch = s.drive(2.).unwrap();
    assert!(touch.reached);
    assert_eq!(touch.events[0].kind, ContactChange::Engage);
    assert_eq!(touch.contacts[0].pair, [2, 3]);
    assert_eq!(touch.contacts[0].normal, [1., 0., 0.]);
    close(touch.contacts[0].point[0], 3.);
    let pushed = s.drive(5.).unwrap();
    assert!(pushed.events.is_empty());
    assert_eq!(pushed.report.dof_remaining, 1);
    close(pushed.followers[0].after, 7.);
    let stop = s.drive(10.).unwrap();
    assert_eq!(stop.report.outcome, SolveOutcome::Converged);
    assert_eq!(stop.stopped, Some(ContactStop::Blocked));
    assert_eq!(stop.blocking_pair, Some([3, 4]));
    assert_eq!(stop.contacts.len(), 2);
    close(stop.applied, 7.);
    close(stop.followers[0].after, 9.);
    let retry = s.drive(10.).unwrap();
    assert_eq!(retry.steps, 0);
    assert!(retry.events.is_empty());
    assert_eq!(retry.report.entities, stop.report.entities);
    assert!(s.drive(7.).unwrap().reached);
    let retreat = s.drive(0.).unwrap();
    assert_eq!(retreat.events.len(), 1);
    assert_eq!(retreat.events[0].kind, ContactChange::Release);
    assert_eq!(retreat.events[0].pair, [2, 3]);
    close(retreat.events[0].at, 7.);
    close(retreat.followers[0].after, 9.);
    assert_eq!(retreat.contacts[0].pair, [3, 4]);
    assert_eq!(s.drive(12.).unwrap().report.entities, stop.report.entities);
}

#[test]
fn one_large_step_matches_split_chain_even_with_reordered_boxes() {
    let mut scene = chain();
    let mut split = ContactSession::compile(scene.clone()).unwrap();
    scene.boxes.reverse();
    scene.assembly.model.constraints.reverse();
    let mut single = ContactSession::compile(scene).unwrap();
    let impact = single.drive(1e6).unwrap();
    close(impact.applied, 5.);
    assert_eq!(impact.blocking_pair, Some([4, 5]));
    let engagements: Vec<_> = impact.events.iter().map(|e| (e.pair, e.at)).collect();
    assert_eq!(engagements, vec![([2, 3], 2.), ([3, 5], 3.), ([4, 5], 5.)]);
    assert_eq!(impact.steps, 3);
    for i in 1..=21 {
        let r = split.drive(i as f64 / 4.).unwrap();
        assert_eq!(r.reached, i <= 20);
        for c in r.contacts {
            close(c.gap, 0.);
        }
    }
    let end = split.snapshot();
    assert_eq!(end.report.entities, impact.report.entities);
    assert_eq!(end.contacts, impact.contacts);
    let retreat = split.drive(-10.).unwrap();
    close(retreat.followers[0].after, 7.);
    close(retreat.followers[1].after, 9.);
}

#[test]
fn simultaneous_push_of_two_independent_slides() {
    let mut scene = chain();
    let Geometry::Rigid3 { pose } = &mut scene.assembly.model.entities[4].geometry else {
        unreachable!()
    };
    pose.translation.x = 4.;
    scene.boxes[0].half_extents[1] = 2.;
    scene.boxes[1].center[1] = -1.2;
    scene.boxes[3].center[1] = 1.2;
    let mut s = ContactSession::compile(scene).unwrap();
    let r = s.drive(6.).unwrap();
    assert!(r.reached);
    assert_eq!(r.events.len(), 2);
    for e in r.events {
        close(e.at, 2.);
    }
    for f in r.followers {
        close(f.after, 8.);
    }
}

#[test]
fn active_and_passive_limits_stop_only_outgoing_travel() {
    for (joint, maximum, stop) in [(10, 3., 3.), (11, 6., 4.), (11, 4., 2.)] {
        let mut scene = push();
        scene.assembly.limits.push(limit(joint, maximum));
        let mut s = ContactSession::compile(scene).unwrap();
        let r = s.drive(10.).unwrap();
        assert_eq!(r.stopped, Some(ContactStop::JointLimit));
        assert_eq!(r.blocking_joint, Some(joint));
        close(r.applied, stop);
        close(r.followers[0].after, stop + 2.);
        let back = s.drive(0.).unwrap();
        assert!(back.reached);
        close(back.followers[0].after, stop + 2.);
    }
}

#[test]
fn reversed_joint_endpoints_and_negative_drive() {
    let mut scene = push();
    for c in &mut scene.assembly.model.constraints {
        if let Kind::Prismatic { a, b, .. } = &mut c.kind {
            core::mem::swap(a, b);
        }
    }
    let mut s = ContactSession::compile(scene).unwrap();
    let r = s.drive(-20.).unwrap();
    assert_eq!(r.stopped, Some(ContactStop::Blocked));
    close(r.applied, -7.);
    close(r.followers[0].after, -9.);
    close(s.drive(0.).unwrap().followers[0].after, -9.);
}

#[test]
fn horizontal_ramp_lifts_a_vertical_follower_until_blocked() {
    let scene: ContactInput =
        serde_json::from_str(include_str!("../../../scripts/contact_lab/wedge.json")).unwrap();
    for split in [false, true] {
        let mut s = ContactSession::compile(scene.clone()).unwrap();
        if split {
            for i in 1..=50 {
                let x = f64::from(i) / 10.;
                let step = s.drive(x).unwrap();
                assert!(step.reached);
                close(step.followers[0].after, (x - 2.).max(0.));
            }
        }
        let r = s.drive(1e6).unwrap();
        assert_eq!(r.stopped, Some(ContactStop::Blocked));
        assert_eq!(r.blocking_pair, Some([3, 4]));
        close(r.applied, 5.);
        close(r.followers[0].after, 3.);
        let ramp = &r.contacts[0];
        close(ramp.normal[0], core::f64::consts::FRAC_1_SQRT_2);
        close(ramp.normal[2], core::f64::consts::FRAC_1_SQRT_2);
        close(ramp.point[0], 5.);
        close(ramp.point[2], 2.);
        let back = s.drive(0.).unwrap();
        close(back.followers[0].after, 3.);
        assert_eq!(back.contacts.len(), 1);
        assert_eq!(back.contacts[0].pair, [3, 4]);
    }
}

#[test]
fn changing_the_ramp_angle_changes_the_mechanical_advantage() {
    // Keep initial engagement at X=2. For face normal (c,0,s), the lower
    // corner follows h=(X-2)c/s until the top face reaches the stop.
    for angle in [0.35_f64, 0.52, 0.91, 1.08, 1.2] {
        let rotation = ansatz_core::so3::rotation([0., -angle, 0.]);
        let (s, c) = (rotation[2][0], rotation[0][0]);
        let mut scene: ContactInput =
            serde_json::from_str(include_str!("../../../scripts/contact_lab/wedge.json")).unwrap();
        let Geometry::Rigid3 { pose } = &mut scene.assembly.model.entities[1].geometry else {
            unreachable!()
        };
        pose.rotation.vector[1] = -angle;
        let Kind::Prismatic { b_axis, .. } = &mut scene.assembly.model.constraints[2].kind else {
            unreachable!()
        };
        b_axis.direction = Vec3 { x: c, y: 0., z: -s };
        scene.boxes[0].half_extents = [3. * c - s, 1., 10.];
        let mut session = ContactSession::compile(scene).unwrap();
        let halfway = session.drive(2. + 1.5 * s / c).unwrap();
        close(halfway.events[0].at, 2.);
        close(halfway.followers[0].after, 1.5);
        let stop = session.drive(30.).unwrap();
        assert_eq!(stop.blocking_pair, Some([3, 4]));
        close(stop.applied, 2. + 3. * s / c);
        close(stop.followers[0].after, 3.);
    }
}

#[test]
fn geometry_error_after_first_impact_rolls_back_the_entire_request() {
    let mut scene = push();
    let Kind::Prismatic { a_axis, b_axis, .. } = &mut scene.assembly.model.constraints[3].kind
    else {
        unreachable!()
    };
    a_axis.origin.x = 4.;
    a_axis.direction = Vec3 {
        x: 0.6,
        y: 0.8,
        z: 0.,
    };
    b_axis.direction = a_axis.direction;
    let mut session = ContactSession::compile(scene).unwrap();
    let before = session.snapshot();
    // The driver is within the geometric range, but after X=2 the trial
    // follower translation along Y would exceed 1e30.
    assert!(session.drive(9e29).is_err());
    assert_eq!(session.snapshot(), before);
    let retry = session.drive(2.6).unwrap();
    close(retry.events[0].at, 2.);
    close(retry.followers[0].after, 1.);
}

#[test]
fn oblique_follower_slides_off_an_edge_mid_drive() {
    // At q=2 the pusher meets the follower. To maintain zero normal
    // velocity the follower runs at 5/3 times driver speed until y=2.
    let mut scene = push();
    let Kind::Prismatic { a_axis, b_axis, .. } = &mut scene.assembly.model.constraints[3].kind
    else {
        unreachable!()
    };
    a_axis.origin.x = 4.;
    a_axis.direction = Vec3 {
        x: 0.6,
        y: 0.8,
        z: 0.,
    };
    b_axis.direction = a_axis.direction;
    let mut s = ContactSession::compile(scene.clone()).unwrap();
    let r = s.drive(2.6).unwrap();
    close(r.followers[0].after, 1.);
    for mut session in [s, ContactSession::compile(scene).unwrap()] {
        let r = session.drive(8.).unwrap();
        assert!(r.reached);
        close(r.followers[0].after, 2.5);
        let Geometry::Rigid3 { pose } = r.report.entities[2].geometry else {
            unreachable!()
        };
        close(pose.translation.x, 5.5);
        close(pose.translation.y, 2.);
        assert!(r.contacts.is_empty());
        assert_eq!(r.events.last().unwrap().kind, ContactChange::Release);
        close(r.events.last().unwrap().at, 7.5);
    }
}

#[test]
fn transverse_slide_cannot_open_a_normal_gap() {
    let mut scene = push();
    let Kind::Prismatic { a_axis, b_axis, .. } = &mut scene.assembly.model.constraints[3].kind
    else {
        unreachable!()
    };
    a_axis.origin.x = 4.;
    a_axis.direction = Vec3 {
        x: 0.,
        y: 1.,
        z: 0.,
    };
    b_axis.direction = a_axis.direction;
    let mut s = ContactSession::compile(scene).unwrap();
    let r = s.drive(10.).unwrap();
    assert_eq!(r.stopped, Some(ContactStop::Blocked));
    close(r.applied, 2.);
    close(r.followers[0].after, 0.);
}

#[test]
fn excluded_pairs_are_explicit_and_symmetric() {
    let mut scene = push();
    scene.exclude = vec![[3, 2]];
    let mut s = ContactSession::compile(scene.clone()).unwrap();
    let r = s.drive(20.).unwrap();
    assert_eq!(r.blocking_pair, Some([2, 4]));
    close(r.applied, 9.);
    close(r.followers[0].after, 4.);
    scene.exclude.push([2, 3]);
    assert!(ContactSession::compile(scene).is_err());
}

#[test]
fn bad_input_fails_closed_and_drive_errors_are_atomic() {
    for alter in [
        (|i: &mut ContactInput| i.boxes[0].center[0] = 3.) as fn(&mut ContactInput),
        |i| i.boxes[0].half_extents[0] = -1.,
        |i| i.boxes[0].entity = 1,
        |i| i.boxes[0].entity = 3,
        |i| i.driver = 1,
        |i| i.exclude.push([2, 99]),
        |i| i.assembly.welds.push([2, 3]),
        |i| i.assembly.model.constraints[3].kind = Kind::Fixed { a: 1, sub: None },
        |i| {
            if let Kind::Prismatic { drive, .. } = &mut i.assembly.model.constraints[3].kind {
                *drive = Some(4.)
            }
        },
    ] {
        let mut scene = push();
        alter(&mut scene);
        assert!(ContactSession::compile(scene).is_err());
    }
    let mut s = ContactSession::compile(push()).unwrap();
    s.drive(4.).unwrap();
    let before = s.snapshot();
    for target in [f64::NAN, f64::INFINITY, f64::MAX] {
        assert!(s.drive(target).is_err());
        assert_eq!(s.snapshot(), before);
    }
}
