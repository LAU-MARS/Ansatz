use ansatz_core::SolveOutcome;
use ansatz_motion::rotary::{
    Change, Load, ReturnMode, RotaryInput, RotarySession, RotaryStop, Surface,
};
use core::f64::consts::{PI, TAU};

const CAM: &str = include_str!("../../../scripts/rotary_lab/cam.json");
const GEARS: &str = include_str!("../../../scripts/rotary_lab/gears.json");
const RATCHET: &str = include_str!("../../../scripts/rotary_lab/ratchet.json");
const REDUCER: &str = include_str!("../../../scripts/rotary_lab/reducer.json");

fn scene(data: &str) -> RotaryInput {
    serde_json::from_str(data).unwrap()
}
fn compile(data: &str) -> RotarySession {
    RotarySession::compile(scene(data)).unwrap()
}
fn close(a: f64, b: f64) {
    assert!((a - b).abs() < 1e-8, "{a} != {b}");
}

#[test]
fn eccentric_roller_is_tangent_through_offset_full_turns() {
    let mut input = scene(CAM);
    let Some(Load::Cam { ref mut cam, .. }) = input.load else {
        unreachable!()
    };
    cam.offset = 2.25;
    input.shafts[0].center = [-5., 7.];
    let mut session = RotarySession::compile(input).unwrap();
    for step in -48..=48 {
        let q = f64::from(step) * PI / 12.;
        let r = session.drive(q).unwrap();
        assert!(r.reached);
        assert_eq!(r.report.outcome, SolveOutcome::Converged);
        assert_eq!(r.report.dof_remaining, 1);
        assert_eq!(r.contacts.len(), 1);
        let hit = &r.contacts[0];
        let center = [-5. + 5. * libm::sin(q), 7. - 5. * libm::cos(q)];
        let tip = r.poses[1].center;
        close(tip[0], -2.75);
        close(libm::hypot(center[0] - tip[0], center[1] - tip[1]), 17.);
        for j in 0..2 {
            close(center[j] + 14. * hit.normal[j], hit.point[j]);
            close(tip[j] - 3. * hit.normal[j], hit.point[j]);
        }
    }
}

#[test]
fn free_roller_retains_peak_across_skipped_turns_and_reengages() {
    let mut input = scene(CAM);
    let Some(Load::Cam {
        ref mut return_mode,
        ..
    }) = input.load
    else {
        unreachable!()
    };
    *return_mode = ReturnMode::Free;
    let mut one = RotarySession::compile(input.clone()).unwrap();
    let mut split = RotarySession::compile(input.clone()).unwrap();
    let mut reversal = RotarySession::compile(input).unwrap();
    reversal.drive(1.).unwrap();
    let reversed = reversal.drive(-2.).unwrap();
    assert_eq!(reversed.events.len(), 2);
    assert_eq!(reversed.events[0].kind, Change::Release);
    close(reversed.events[0].at, 1.);
    assert_eq!(reversed.events[1].kind, Change::Engage);
    close(reversed.events[1].at, -1.);
    let a = one.drive(TAU * 3.).unwrap();
    assert!(a.contacts.is_empty());
    close(a.poses[1].lift.unwrap(), 10.);
    assert_eq!(a.events.len(), 1);
    assert_eq!(a.events[0].kind, Change::Release);
    close(a.events[0].at, PI);
    let rise = split.drive(1.2).unwrap();
    let back = split.drive(0.).unwrap();
    close(back.poses[1].center[1], rise.poses[1].center[1]);
    assert!(back.contacts.is_empty());
    let retry = split.drive(2.).unwrap();
    assert_eq!(retry.events[0].kind, Change::Engage);
    close(retry.events[0].at, 1.2);
    for q in 1..=72 {
        split.drive(f64::from(q) * TAU / 24.).unwrap();
    }
    close(split.snapshot().poses[1].center[1], a.poses[1].center[1]);
    close(one.drive(PI).unwrap().contacts[0].gap, 0.);
}

#[test]
fn a_clear_endpoint_cannot_hide_a_cam_limit_in_either_direction() {
    for sign in [-1., 1.] {
        let mut input = scene(CAM);
        let Some(Load::Cam {
            ref mut max_lift, ..
        }) = input.load
        else {
            unreachable!()
        };
        *max_lift = Some(6.);
        let mut s = RotarySession::compile(input).unwrap();
        let r = s.drive(sign * TAU * 100.).unwrap();
        assert_eq!(r.stopped, Some(RotaryStop::JointLimit));
        close(r.poses[1].lift.unwrap(), 6.);
        assert!(r.applied * sign > 0. && r.applied.abs() < PI);
        close(
            r.applied,
            sign * libm::acos((17. * 17. - 18. * 18. - 5. * 5.) / (2. * 18. * 5.)),
        );
        let repeat = s.drive(sign * TAU * 100.).unwrap();
        close(repeat.applied, r.applied);
        assert_eq!(repeat.stopped, r.stopped);
        assert!(s.drive(0.).unwrap().reached);
    }
}

#[test]
fn teeth_take_up_lost_motion_before_changing_driven_direction() {
    let mut s = compile(GEARS);
    let start = s.snapshot();
    assert!(start.contacts.is_empty());
    let half = 0.07 / 15.;
    let coast = s.drive(half * 0.9).unwrap();
    assert!(coast.contacts.is_empty());
    close(coast.poses[1].angle, start.poses[1].angle);
    let forward = s.drive(1.).unwrap();
    close(forward.events[0].at, half);
    assert_eq!(forward.events[0].kind, Change::Engage);
    close(
        forward.poses[1].angle - start.poses[1].angle,
        -0.5 * (1. - half),
    );
    assert!(forward.contacts.iter().all(|c| c.kind == Surface::Flank));
    let held = s.drive(1. - half).unwrap();
    close(held.poses[1].angle, forward.poses[1].angle);
    assert!(held.contacts.is_empty());
    assert_eq!(held.events[0].kind, Change::Release);
    let reverse = s.drive(-TAU * 4.).unwrap();
    close(reverse.events[0].at, 1. - 2. * half);
    close(
        reverse.poses[1].angle - start.poses[1].angle,
        (TAU * 4. - half) * 0.5,
    );
    assert!(!reverse.contacts.is_empty());
    assert!(reverse.contacts[0].normal[1] * forward.contacts[0].normal[1] < 0.);
}

#[test]
fn actual_flanks_exchange_tooth_ids_and_single_double_contact() {
    let mut s = compile(GEARS);
    let mut seen = std::collections::BTreeSet::new();
    let mut counts = std::collections::BTreeSet::new();
    for j in 1..=240 {
        let r = s.drive(f64::from(j) * TAU / 120.).unwrap();
        assert!(r.reached);
        counts.insert(r.contacts.len());
        for c in &r.contacts {
            let [a, b] = c.teeth.unwrap();
            seen.insert((a, b));
            assert!(a < 20 && b < 40);
            close(c.gap, 0.);
            let [x, y, _] = c.point;
            let [u, v] = c.normal;
            close(libm::hypot(u, v), 1.);
            // Common normal tangent to both base circles, crossing pitch point (15,0).
            close((x - 15.) * v - y * u, 0.);
            close((x * v - y * u).abs(), 15. * libm::cos(PI / 9.));
            close(((x - 45.) * v - y * u).abs(), 30. * libm::cos(PI / 9.));
            assert!(libm::hypot(x, y) <= 16.5 + 1e-9);
            assert!(libm::hypot(x - 45., y) <= 31.5 + 1e-9);
        }
    }
    assert_eq!(seen.len(), 40);
    assert_eq!(counts.into_iter().collect::<Vec<_>>(), vec![1, 2]);
}

#[test]
fn ratchet_advances_drops_and_stops_at_the_last_actual_shoulder() {
    let mut s = compile(RATCHET);
    let p = TAU / 12.;
    let a = s.drive(p - 1e-7).unwrap();
    assert!(a.poses[1].lift.unwrap() > 3.999);
    let r = s.drive(25. * p + 0.2).unwrap();
    assert_eq!(r.events.len(), 25);
    for (i, event) in r.events.iter().enumerate() {
        assert_eq!(event.kind, Change::Drop);
        close(event.at, (i + 1) as f64 * p);
    }
    let stop = s.drive(-200.).unwrap();
    assert_eq!(stop.stopped, Some(RotaryStop::Locked));
    close(stop.applied, 25. * p);
    close(stop.poses[1].lift.unwrap(), 0.);
    assert_eq!(stop.contacts[1].kind, Surface::Lock);
    assert_eq!(stop.contacts[1].normal, [1., 0.]);
    assert_eq!(s.drive(-1.).unwrap().applied, stop.applied);
    assert!(s.drive(26. * p).unwrap().reached);
    close(s.drive(25. * p).unwrap().applied, 26. * p);
}

#[test]
fn bounded_drop_log_and_invalid_drives_leave_consistent_state() {
    let mut s = compile(RATCHET);
    let r = s.drive(TAU * 1000.).unwrap();
    assert_eq!(r.stopped, Some(RotaryStop::Budget));
    assert_eq!(r.events.len(), 1024);
    close(r.applied, 1024. * TAU / 12.);
    let before = s.snapshot();
    for bad in [f64::NAN, f64::INFINITY, -1e20] {
        assert!(s.drive(bad).is_err());
        assert_eq!(s.snapshot(), before);
    }
    assert!(s.drive(r.applied + 0.2).unwrap().reached);
}

#[test]
fn two_meshes_share_a_shaft_and_propagate_cam_limit_upstream() {
    let mut input = scene(REDUCER);
    let Some(Load::Cam {
        ref mut max_lift, ..
    }) = input.load
    else {
        unreachable!()
    };
    *max_lift = Some(6.);
    let mut s = RotarySession::compile(input.clone()).unwrap();
    let geom = s.geometry().unwrap();
    assert_eq!(geom.parts.len(), 6);
    assert_eq!(geom.parts[1].body, geom.parts[2].body);
    assert_eq!(geom.parts[3].body, geom.parts[4].body);
    let r = s.drive(12. * TAU).unwrap();
    assert_eq!(r.stopped, Some(RotaryStop::JointLimit));
    assert_eq!(r.blocking_pair, Some([5, 6]));
    close(r.poses[3].lift.unwrap(), 6.);
    assert!(r.applied < 6. * TAU);
    let first = 0.07 / 10.;
    let second = first + 2. * 0.07 / 9.;
    close(r.events[0].at, first);
    close(r.events[1].at, second);
    assert_eq!(r.events[2].kind, Change::Limit);
    let mut split = RotarySession::compile(input).unwrap();
    for i in 1..=500 {
        let step = split.drive(f64::from(i) * 0.1).unwrap();
        if !step.reached {
            break;
        }
    }
    let end = split.snapshot();
    close(end.applied, r.applied);
    for (a, b) in end.poses.iter().zip(&r.poses) {
        close(a.angle, b.angle);
    }
    assert_eq!(s.drive(15. * TAU).unwrap().stopped, r.stopped);
    let reverse = s.drive(r.applied - 0.001).unwrap();
    assert!(reverse.reached);
    close(reverse.poses[3].lift.unwrap(), 6.);
    assert!(s.drive(0.).unwrap().reached);
}

#[test]
fn reducer_keeps_unwrapped_turns_and_can_drive_a_downstream_ratchet() {
    let mut reducer = compile(REDUCER);
    let initial = reducer.drive(0.5).unwrap();
    let end = reducer.drive(0.5 + 12. * TAU).unwrap();
    close(end.poses[1].angle - initial.poses[1].angle, -6. * TAU);
    close(end.poses[2].angle - initial.poses[2].angle, 2. * TAU);
    close(end.poses[3].center[1], initial.poses[3].center[1]);
    let mut other = scene(REDUCER);
    other.load = scene(RATCHET).load;
    let Some(Load::Ratchet { ref mut z, .. }) = other.load else {
        unreachable!()
    };
    *z = 18.;
    let mut s = RotarySession::compile(other).unwrap();
    let advanced = s.drive(12. * TAU).unwrap();
    let stop = s.drive(-10.).unwrap();
    assert_eq!(stop.stopped, Some(RotaryStop::Locked));
    assert!(stop.applied < advanced.applied && stop.applied > advanced.applied - TAU);
    close(stop.poses[3].lift.unwrap(), 0.);
    assert!(s.drive(advanced.applied).unwrap().reached);
}

#[test]
fn reject_unsupported_and_ambiguous_geometry() {
    for f in [
        (|x: &mut RotaryInput| x.stages[0].wheel.module = 1.1) as fn(&mut RotaryInput),
        |x| x.shafts[1].center = [0., 0.],
        |x| x.shafts[1].body = x.shafts[0].body,
        |x| x.stages[1].z = x.stages[0].z,
        |x| x.stages[1].width = -1.,
        |x| x.stages[1].pinion.teeth = 0,
        |x| x.stages.clear(),
        |x| x.initial = f64::NAN,
        |x| x.shafts[0].body = 0,
    ] {
        let mut bad = scene(REDUCER);
        f(&mut bad);
        assert!(RotarySession::compile(bad).is_err());
    }
}
