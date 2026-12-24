use ansatz_collision::{drive_coordinate_guarded as drive, ScrewGuard};
use ansatz_core::{
    incremental::Coordinate::{Rotation, Rx, Slide},
    tracking::{MotionSession, TrackingStop},
    Geometry,
};
use serde_json::json;
use std::f64::consts::TAU;

fn guard() -> ScrewGuard {
    ScrewGuard {
        moving: 4,
        obstacle: 5,
        center: [0., 0., 0.],
        half_extents: [1., 0.5, 1.],
        radius: 0.75,
        length: 0.25,
        front: 0.,
    }
}

fn session(lead: f64, max: f64) -> MotionSession {
    let origin = json!({"x":0., "y":0., "z":0.});
    let axis = json!({"origin":origin, "direction":{"x":0., "y":2., "z":0.}});
    let body = |id| {
        json!({"id":id,"geometry":{"type":"rigid3","pose":{
            "translation":origin, "rotation":{"vector":[0.,0.,0.]}
        }}})
    };
    let data = json!({"model":{
        "entities":[body(1),body(2),body(4)],
        "constraints":[
            {"id":1,"kind":{"type":"fixed","a":1}},
            {"id":2,"kind":{"type":"helical","a":1,"b":2,
               "a_axis":axis,"b_axis":axis,"lead":lead}}
        ]},
        "welds":[[2,4]],
        "limits":[{"joint_id":2,"coordinate":"slide","min":-2.,"max":max}]
    });
    MotionSession::compile(serde_json::from_value(data).unwrap()).unwrap()
}

fn near(a: f64, b: f64) {
    assert!((a - b).abs() < 1e-10, "{a} != {b}");
}

#[test]
fn sweeps_both_directions_through_thin_stock_even_when_endpoints_clear() {
    let mut g = guard();
    g.half_extents[1] = 0.0001;
    for (from, to, slide, normal) in [(10., -10., 0.0001, 1.), (-10., 10., -0.2501, -1.)] {
        let hit = g.sweep([0., 0.], from, to).unwrap().unwrap();
        near(from + hit.toi * (to - from), slide);
        near(hit.point[1], normal * 0.0001);
        assert_eq!(hit.normal, [0., normal, 0.]);
        assert_eq!((hit.moving, hit.obstacle), (4, 5));
    }
}

#[test]
fn use_circular_footprint_and_accept_separating_motion() {
    let g = guard();
    assert!(g.sweep([1.6, 1.6], 2., -2.).unwrap().is_none()); // AABBs overlap
    assert!(g.sweep([1.5, 1.5], 2., -2.).unwrap().is_some());
    assert!(g.sweep([0., 0.], 0.5, 1.).unwrap().is_none());
    assert!(g.sweep([0., 0.], 0.5, 0.5).unwrap().is_none());
    assert!(g.sweep([0., 0.], 0.6, 0.51).unwrap().is_none());
    let hit = g.sweep([0., 0.], 0.5, -1.).unwrap().unwrap();
    assert_eq!(hit.toi, 0.);
    assert_eq!(hit.normal, [0., 1., 0.]);
}

#[test]
fn guarded_drive_preserves_winding_welds_and_reversibility() {
    for lead in [0.25, -0.25] {
        let mut session = session(lead, 2.);
        session.drive_coordinate(2, Slide, 1.5).unwrap();
        let g = guard();
        for axis in [Rotation, Slide, Rotation] {
            let target = if axis == Slide {
                -1.5
            } else {
                -1.5 / lead * TAU
            };
            let report = drive(&mut session, 2, axis, target, &g).unwrap();
            assert_eq!(report.motion.stopped, Some(TrackingStop::Collision));
            assert!(!report.motion.reached);
            assert_eq!(report.motion.requested, target);
            let contact = report.contact.unwrap();
            near(contact.toi, 1. / 3.);
            if axis == Rotation && lead > 0. {
                // Keep the native and WASM smoke test on the same f64 values.
                assert_eq!(contact.toi.to_bits(), (1_f64 / 3.).to_bits());
                assert_eq!(report.motion.applied.to_bits(), (2. * TAU).to_bits());
                assert_eq!(contact.point, [0.75, 0.5, 0.]);
            }
            near(
                session.coordinate_value(2, Rotation).unwrap(),
                0.5 / lead * TAU,
            );
            near(session.coordinate_value(2, Slide).unwrap(), 0.5);
            for entity in &report.motion.report.entities[1..] {
                let Geometry::Rigid3 { pose } = entity.geometry else {
                    panic!()
                };
                near(pose.translation.y, 0.5);
            }
            let retry = drive(&mut session, 2, Slide, -1., &g).unwrap();
            assert_eq!(retry.contact.unwrap().toi, 0.);
            assert_eq!(retry.motion.stopped, Some(TrackingStop::Collision));
            let release = drive(&mut session, 2, Rotation, 1.5 / lead * TAU, &g).unwrap();
            assert!(release.motion.reached && release.contact.is_none());
        }
    }
}

#[test]
fn nearer_joint_limit_wins_and_contact_at_requested_endpoint_is_reached() {
    let mut session = session(0.25, 1.);
    let mut g = guard();
    g.center[1] = 2.;
    let r = drive(&mut session, 2, Rotation, 10. * TAU, &g).unwrap();
    assert_eq!(r.motion.stopped, Some(TrackingStop::JointLimit));
    assert!(r.contact.is_none());
    near(r.motion.applied, 4. * TAU);
    let r = drive(&mut session, 2, Slide, 0.5, &guard()).unwrap();
    assert!(r.motion.reached);
    near(r.contact.unwrap().toi, 1.);
}

#[test]
fn bad_input_and_initial_overlap_do_not_advance_the_session() {
    let mut session = session(0.25, 2.);
    let before = session.snapshot();
    assert!(drive(&mut session, 2, Slide, 1., &guard()).is_err());
    assert_eq!(before, session.snapshot());
    session.drive_coordinate(2, Slide, 1.5).unwrap();
    let before = session.snapshot();
    for g in [
        ScrewGuard {
            radius: 0.,
            ..guard()
        },
        ScrewGuard {
            length: f64::NAN,
            ..guard()
        },
        ScrewGuard {
            moving: 1,
            ..guard()
        },
        ScrewGuard {
            moving: 99,
            ..guard()
        },
        ScrewGuard {
            obstacle: 4,
            ..guard()
        },
        ScrewGuard {
            center: [0., f64::INFINITY, 0.],
            ..guard()
        },
    ] {
        assert!(drive(&mut session, 2, Slide, 0., &g).is_err());
    }
    assert!(drive(&mut session, 2, Rx, 0., &guard()).is_err());
    assert!(drive(&mut session, 2, Slide, f64::NAN, &guard()).is_err());
    assert_eq!(before, session.snapshot());
}
