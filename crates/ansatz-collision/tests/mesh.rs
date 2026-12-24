//! Analytic mesh sweeps independent of the Fusion data and renderer.
use ansatz_collision::mesh::{Mesh, MeshGuard, MeshMotionSession};
use ansatz_core::{
    incremental::Coordinate,
    tracking::{JointLimit, TrackingInput, TrackingStop},
    Geometry,
};
use serde_json::{json, Value};

fn joint(body: u32, kind: &str) -> Value {
    let axis = json!({"origin":{"x":0.,"y":0.,"z":0.},"direction":{"x":0.,"y":0.,"z":1.}});
    json!({"id":body, "kind":{"type":kind, "a":1, "b":body, "a_axis":axis, "b_axis":axis}})
}

fn rig(n: u32, mut constraints: Vec<Value>, welds: &[[u32; 2]]) -> TrackingInput {
    let bodies: Vec<_> = (1..=n)
        .map(|id| {
            json!({"id":id,"geometry":{
                "type":"rigid3","pose":{"translation":{"x":0.,"y":0.,"z":0.},
                "rotation":{"vector":[0.,0.,0.]}}
            }})
        })
        .collect();
    constraints.push(json!({"id":1,"kind":{"type":"fixed","a":1}}));
    serde_json::from_value(json!({
        "model":{"entities":bodies,"constraints":constraints}, "welds":welds
    }))
    .unwrap()
}

fn slider() -> TrackingInput {
    rig(2, vec![joint(2, "prismatic")], &[])
}

fn sheet(entity: u32, z: f64) -> Mesh {
    Mesh {
        entity,
        positions: vec![-1., -1., z, 1., -1., z, 1., 1., z, -1., 1., z],
        indices: vec![0, 1, 2, 0, 2, 3],
    }
}

fn guard(meshes: Vec<Mesh>) -> MeshGuard {
    MeshGuard {
        meshes,
        exclude: vec![],
        clearance: 0.,
    }
}

#[test]
fn zero_thickness_crossing_stops_before_contact_and_can_back_out() {
    // Both endpoints of this single nominal solver step are clear. The
    // crossing is deliberately away from the midpoint and any simple grid.
    let wall = 0.41327;
    for sign in [-1., 1.] {
        let mut s =
            MeshMotionSession::compile(slider(), guard(vec![sheet(1, sign * wall), sheet(2, 0.)]))
                .unwrap();
        let hit = s.drive(2, None, sign).unwrap();
        assert_eq!(hit.motion.stopped, Some(TrackingStop::Collision));
        assert!(!hit.motion.reached);
        assert_eq!(hit.motion.requested, sign);
        assert_eq!(s.snapshot(), hit.motion.report);
        assert!(hit.stats.candidates > 0 && hit.stats.triangle_tests > 0);
        let Geometry::Rigid3 { pose } = hit.motion.report.entities[1].geometry else {
            panic!()
        };
        let gap = wall - sign * pose.translation.z;
        assert!((0.0..1e-7).contains(&gap), "{gap}");
        assert!((hit.motion.applied - pose.translation.z).abs() < 1e-7);
        let contact = hit.contact.unwrap();
        assert_eq!(contact.pair, [1, 2]);
        assert!(contact.triangles.iter().all(|&i| i < 2));
        assert!((contact.gap - gap).abs() < 1e-9);
        assert!((contact.point[2] - sign * wall).abs() < 1e-7);
        assert!(contact.normal[2] * sign < -0.999);
        let retry = s.drive(2, None, sign).unwrap();
        assert_eq!(retry.motion.stopped, Some(TrackingStop::Collision));
        assert!((retry.motion.applied - hit.motion.applied).abs() < 1e-7);
        let back = s.drive(2, None, 0.).unwrap();
        assert!(back.motion.reached && back.contact.is_none());
        assert_eq!(back.motion.applied, 0.);
    }
}

#[test]
fn earliest_obstacle_wins_over_pair_iteration_order_and_respects_clearance() {
    // [1, 2] is visited first, but [2, 3] blocks the drive earlier.
    let input = rig(3, vec![joint(2, "prismatic")], &[[1, 3]]);
    let mut g = guard(vec![sheet(3, 0.27), sheet(2, 0.), sheet(1, 0.73)]);
    g.clearance = 0.01;
    for (pair, expected) in [([2, 3], 0.26), ([1, 2], 0.72)] {
        let mut s = MeshMotionSession::compile(input.clone(), g.clone()).unwrap();
        let hit = s.drive(2, None, 1.).unwrap();
        assert_eq!(hit.motion.stopped, Some(TrackingStop::Collision));
        assert!((hit.motion.applied - expected).abs() < 1e-7);
        let contact = hit.contact.unwrap();
        assert_eq!(contact.pair, pair);
        assert!((contact.gap - g.clearance).abs() < 1e-7);
        assert_eq!(hit.stats.excluded, 1 + g.exclude.len());
        assert_eq!(hit.stats.pairs, 2 - g.exclude.len());
        g.exclude.push([3, 2]);
    }
}

#[test]
fn welded_overlapping_sheets_move_together_without_self_contact() {
    let input = rig(3, vec![joint(2, "prismatic")], &[[2, 3]]);
    let g = guard(vec![sheet(2, 0.), sheet(3, 0.), sheet(1, -0.5)]);
    let mut s = MeshMotionSession::compile(input, g).unwrap();
    let r = s.drive(2, None, 1.).unwrap();
    assert_eq!((r.stats.pairs, r.stats.excluded), (2, 1));
    assert!(r.motion.reached && r.contact.is_none());
}

// Small coplanar triangles whose centers follow a radius-10 circle.
fn tab(entity: u32, angle: f64) -> Mesh {
    tab_at(entity, 10. * angle.cos(), 10. * angle.sin())
}

fn tab_at(entity: u32, x: f64, y: f64) -> Mesh {
    let w = 0.001;
    Mesh {
        entity,
        positions: vec![x - w, y - w, 0., x + w, y - w, 0., x, y + w, 0.],
        indices: vec![0, 1, 2],
    }
}

#[test]
fn parallelogram_coupler_sweeps_an_arc_without_rotating() {
    // The coupler (3) stays horizontal. Its origin has y = 0 at both
    // ends of the full drive, but rises by 10*(1-cos(0.04)) at midstroke.
    // Only the base and coupler have meshes, not the rotating cranks.
    let hinge = |id: u32, a: u32, b: u32, x: f64, y: f64| {
        let axis = json!({"origin":{"x":x,"y":y,"z":0.},"direction":{"x":0.,"y":0.,"z":1.}});
        json!({"id":id,"kind":{"type":"revolute","a":a,"b":b,"a_axis":axis,"b_axis":axis}})
    };
    let (x, y) = (10. * 0.04_f64.sin(), 10. * 0.04_f64.cos());
    let input = rig(
        4,
        vec![
            hinge(2, 1, 2, 0., 0.),
            hinge(3, 2, 3, x, y),
            hinge(4, 3, 4, x + 5., y),
            hinge(5, 1, 4, 5., 0.),
        ],
        &[],
    );
    let g = guard(vec![tab_at(1, -x, 10. - y), tab_at(3, 0., 0.)]);
    for target in [0.04, 0.08] {
        let mut s = MeshMotionSession::compile(input.clone(), g.clone()).unwrap();
        let hit = s.drive(2, None, target).unwrap();
        assert_eq!(
            hit.motion.stopped,
            Some(TrackingStop::Collision),
            "target={target} applied={} stats={:?}",
            hit.motion.applied,
            hit.stats
        );
        assert!((0.03979..0.03981).contains(&hit.motion.applied));
        assert_eq!(hit.contact.unwrap().pair, [1, 3]);
    }
}

#[test]
fn eccentric_arc_hits_outside_the_union_of_endpoint_bounds() {
    // At angles ±0.04 the moving tip has x < 9.994. Its chord misses
    // the stationary tab entirely, but the actual arc crosses x = 10.
    let input = rig(2, vec![joint(2, "revolute")], &[]);
    let g = guard(vec![tab(1, 0.), tab(2, -0.04)]);
    let mut s = MeshMotionSession::compile(input, g).unwrap();
    let hit = s.drive(2, None, 0.08).unwrap();
    assert_eq!(hit.motion.stopped, Some(TrackingStop::Collision));
    assert!((0.0397..0.04).contains(&hit.motion.applied));
    assert_eq!(hit.contact.unwrap().pair, [1, 2]);
    assert!(s.drive(2, None, 0.).unwrap().motion.reached);
}

#[test]
fn moving_pair_collides_only_for_counter_rotation() {
    for ratio in [1., -1.] {
        let link = json!({"id":4,"kind":{
            "type":"transmission","joint_a":2,"joint_b":3,"ratio":ratio
        }});
        let input = rig(
            3,
            vec![joint(2, "revolute"), joint(3, "revolute"), link],
            &[],
        );
        let g = guard(vec![tab(2, -0.04), tab(3, 0.04)]);
        let mut s = MeshMotionSession::compile(input, g).unwrap();
        let r = s.drive(2, None, 0.08).unwrap();
        if ratio > 0. {
            assert!(r.motion.reached && r.contact.is_none());
        } else {
            assert_eq!(r.motion.stopped, Some(TrackingStop::Collision));
            assert!((0.0398..0.04).contains(&r.motion.applied));
            assert_eq!(r.contact.unwrap().pair, [2, 3]);
        }
    }
}

#[test]
fn initial_touch_requires_explicit_exclusion() {
    let mut g = guard(vec![sheet(1, 0.), sheet(2, 0.)]);
    assert!(MeshMotionSession::compile(slider(), g.clone()).is_err());
    g.exclude.push([2, 1]);
    let mut s = MeshMotionSession::compile(slider(), g).unwrap();
    let r = s.drive(2, None, 1.).unwrap();
    assert!(r.motion.reached && r.contact.is_none());
    assert_eq!((r.stats.pairs, r.stats.excluded), (0, 1));
}

#[test]
fn rejects_malformed_meshes_duplicate_entities_and_unknown_exclusions() {
    let valid = guard(vec![sheet(1, 0.5), sheet(2, 0.)]);
    let reject = |mutate: fn(&mut MeshGuard)| {
        let mut g = valid.clone();
        mutate(&mut g);
        assert!(MeshMotionSession::compile(slider(), g).is_err());
    };
    reject(|g| g.meshes[0].indices[1] = u32::MAX);
    reject(|g| g.meshes[0].indices = vec![0, 1]);
    reject(|g| g.meshes[0].indices = vec![0, 1, 1]);
    reject(|g| g.meshes[0].positions[7] = -1.);
    reject(|g| g.meshes[0].positions[0] = f64::NAN);
    reject(|g| g.meshes[1].entity = 1);
    reject(|g| g.meshes[1].entity = 99);
    reject(|g| g.exclude.push([1, 99]));
    reject(|g| g.exclude.push([1, 1]));
    reject(|g| g.clearance = -1.);
}

#[test]
fn helical_mesh_respects_named_travel_limits_and_unwrapped_turns() {
    let mut screw = joint(2, "helical");
    screw["kind"]["lead"] = json!(0.25);
    let mut input = rig(2, vec![screw], &[]);
    let mut g = guard(vec![sheet(1, 0.61), sheet(2, 0.)]);
    g.clearance = 0.01;
    input.limits.push(JointLimit {
        joint_id: 2,
        coordinate: Some(Coordinate::Slide),
        min: None,
        max: Some(0.5),
    });
    let mut limited = MeshMotionSession::compile(input.clone(), g.clone()).unwrap();
    let target = 3. * std::f64::consts::TAU;
    let limit = limited
        .drive(2, Some(Coordinate::Rotation), target)
        .unwrap();
    assert_eq!(limit.motion.stopped, Some(TrackingStop::JointLimit));
    assert!(limit.contact.is_none());
    input.limits[0].max = Some(1.);
    let mut session = MeshMotionSession::compile(input, g).unwrap();
    let hit = session
        .drive(2, Some(Coordinate::Rotation), target)
        .unwrap();
    assert_eq!(hit.motion.stopped, Some(TrackingStop::Collision));
    assert!((hit.motion.applied - 2.4 * std::f64::consts::TAU).abs() < 1e-7);
    assert_eq!(hit.contact.unwrap().pair, [1, 2]);
    let back = session.drive(2, Some(Coordinate::Slide), 0.).unwrap();
    assert!(back.motion.reached && back.contact.is_none());
}

#[test]
fn overlapping_boxes_do_not_imply_surface_contact() {
    // The triangles' AABBs overlap at the crossing. Their coplanar
    // projections have a diagonal gap.
    let plate = |entity, offset: f64| Mesh {
        entity,
        positions: vec![
            offset,
            offset,
            0.,
            offset + 1.,
            offset,
            0.,
            offset,
            offset + 1.,
            0.,
        ],
        indices: vec![0, 1, 2],
    };
    let g = guard(vec![plate(1, 0.), plate(2, 0.55)]);
    let mut session = MeshMotionSession::compile(slider(), g).unwrap();
    assert!(session.drive(2, None, 0.5).unwrap().motion.reached);
    assert!(session.drive(2, None, -0.5).unwrap().motion.reached);
    // The edge pierces the interior of the other face, with no coincident vertices.
    let mut piercing = plate(2, 0.);
    piercing.positions = vec![0.2, 0.2, -1., 0.2, 0.2, 1., 0.4, 0.4, 1.];
    assert!(MeshMotionSession::compile(slider(), guard(vec![plate(1, 0.), piercing])).is_err());
}
