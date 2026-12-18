use ansatz_core::SolveError;
use ansatz_planner::{plan, Direction, Part, PlanInput, PlanReport, Source, MAX_PARTS};
use serde_json::json;

fn input(parts: serde_json::Value) -> PlanInput {
    PlanInput {
        parts: serde_json::from_value(parts).unwrap(),
        clearance: 0.5,
    }
}

fn invalid(request: &PlanInput) {
    assert!(matches!(
        plan(request),
        Err(SolveError::InvalidModel { .. })
    ));
}

#[test]
fn intermediate_collision_even_when_both_ends_are_clear() {
    let mut request = input(json!([
        {"id":80,"min":[-5,0,0],"max":[-4,1,1],"fixed":true},
        {"id":10,"min":[0,0,0],"max":[1,1,1],
         "directions":[{"axis":[-1,0,0]}, {"axis":[1,0,0]}]},
        {"id":2,"min":[4,0,0],"max":[5,1,1],"fixed":true}
    ]));
    let report = plan(&request).unwrap();
    assert!(!report.complete);
    assert!(report.steps.is_empty());
    assert_eq!(report.blocked.len(), 1);
    let dirs = &report.blocked[0].directions;
    assert_eq!(dirs[0].axis, [1, 0, 0]);
    assert_eq!(dirs[0].blockers, [2]);
    assert_eq!(dirs[1].axis, [-1, 0, 0]);
    assert_eq!(dirs[1].blockers, [80]);
    assert_eq!(dirs[1].source, Source::SweptAabb);

    // 移除障碍物后，第二步仍须退出原始装配的整体范围。
    request.parts[0].fixed = false;
    let report = plan(&request).unwrap();
    assert!(report.complete);
    assert_eq!(report.steps[0].id, 80);
    assert_eq!(report.steps[1].offset, [-6.5, 0.0, 0.0]);
}

#[test]
fn face_contact_allows_sliding_or_moving_away_but_not_entry() {
    let mut request = input(json!([
        {"id":1,"min":[0,0,0],"max":[1,1,1],"fixed":true},
        {"id":2,"min":[0,0,1],"max":[1,1,2],"directions":[{"axis":[0,0,-1]}]}
    ]));
    assert_eq!(
        plan(&request).unwrap().blocked[0].directions[0].blockers,
        [1]
    );
    for axis in [[0, 0, 1], [0, 1, 0], [0, -1, 0], [1, 0, 0], [-1, 0, 0]] {
        request.parts[1].directions[0].axis = axis;
        let step = plan(&request).unwrap().steps[0];
        assert_eq!(step.axis, axis);
        assert_eq!(step.distance, 1.5);
    }
    request.parts[1].min[2] = 0.999;
    request.parts[1].directions.clear();
    let blocked = &plan(&request).unwrap().blocked[0];
    assert_eq!(blocked.directions.len(), 6);
    assert!(blocked.directions.iter().all(|d| d.blockers == [1]));
}

#[test]
fn all_rays_match_explicit_swept_volume_on_a_grid_of_touching_cubes() {
    let mut request = input(json!([{"id":0,"min":[0,0,0],"max":[1,1,1]}]));
    for x in -2..=2 {
        for y in -2..=2 {
            for z in -2..=2 {
                if [x, y, z] == [0, 0, 0] {
                    continue;
                }
                let min = [x as f64, y as f64, z as f64];
                request.parts.push(Part {
                    id: request.parts.len() as u32,
                    min,
                    max: min.map(|x| x + 1.0),
                    fixed: true,
                    after: vec![],
                    directions: vec![],
                });
            }
        }
    }
    let report = plan(&request).unwrap();
    let rays = &report.blocked[0].directions;
    assert_eq!(rays.len(), 6);
    for ray in rays {
        // 并集盒从起点延伸到装配外 0.5。与任一静止盒的交叠体积为正才阻挡。
        let lo = ray.axis.map(|v| if v < 0 { -3.5 } else { 0.0 });
        let hi = ray.axis.map(|v| if v > 0 { 4.5 } else { 1.0 });
        let expected: Vec<_> = request.parts[1..]
            .iter()
            .filter(|p| {
                let volume: f64 = (0..3)
                    .map(|i| (p.max[i].min(hi[i]) - p.min[i].max(lo[i])).max(0.0))
                    .product();
                volume > 0.0
            })
            .map(|p| p.id)
            .collect();
        assert_eq!(expected.len(), 2);
        assert_eq!(ray.blockers, expected);
    }
}

#[test]
fn host_evidence_is_direction_specific_and_empty_is_meaningful() {
    let mut request = input(json!([
        {"id":0,"min":[0,0,0],"max":[10,10,5],"fixed":true},
        {"id":1,"min":[4,4,-1],"max":[6,6,6],
         "directions":[{"axis":[0,0,1]}, {"axis":[0,0,-1],"blockers":[],"distance":9}]}
    ]));
    let report = plan(&request).unwrap();
    assert!(report.complete);
    assert_eq!(report.steps[0].offset, [0.0, 0.0, -9.0]);
    assert_eq!(report.steps[0].source, Source::Host);
    let value = serde_json::to_value(&report).unwrap();
    assert_eq!(value["steps"][0]["source"], "host");
    assert_eq!(serde_json::from_value::<PlanReport>(value).unwrap(), report);

    request.parts[1].directions[1].blockers = Some(vec![0]);
    let report = plan(&request).unwrap();
    let dirs = &report.blocked[0].directions;
    assert_eq!(dirs[0].source, Source::SweptAabb);
    assert_eq!(dirs[1].source, Source::Host);
    assert_eq!(dirs[0].blockers, [0]);
    assert_eq!(dirs[1].blockers, [0]);
    assert_eq!(
        serde_json::to_value(&dirs[0]).unwrap()["source"],
        "swept_aabb"
    );
}

#[test]
fn shortest_first_then_id_and_canonical_axis_are_order_independent() {
    let mut request = input(json!([
        {"id":8,"min":[3,0,0],"max":[4,1,1]},
        {"id":3,"min":[0,0,0],"max":[1,1,1],
         "directions":[{"axis":[0,-1,0]},{"axis":[0,1,0]}]},
        {"id":1,"min":[6,0,0],"max":[9,3,3]}
    ]));
    let report = plan(&request).unwrap();
    let ids: Vec<_> = report.steps.iter().map(|s| s.id).collect();
    assert_eq!(ids, [3, 8, 1]);
    assert_eq!(report.steps[0].axis, [0, -1, 0]);
    assert_eq!(report.steps[1].axis, [0, -1, 0]);
    assert_eq!(report.steps[2].axis, [1, 0, 0]);
    request.parts[1].directions.reverse();
    request.parts.reverse();
    assert_eq!(plan(&request).unwrap(), report);
    // 全部同长时先取 +X。
    request.parts.truncate(1);
    assert_eq!(plan(&request).unwrap().steps[0].axis, [1, 0, 0]);
}

#[test]
fn cyclic_precedence_preserves_partial_plan_and_only_remaining_blockers() {
    let request = input(json!([
        {"id":3,"min":[0,0,0],"max":[1,1,1],"after":[4,1,2],
         "directions":[{"axis":[0,1,0],"blockers":[4,1,2]}]},
        {"id":2,"min":[2,0,0],"max":[3,1,1],"after":[3]},
        {"id":1,"min":[4,0,0],"max":[5,1,1]},
        {"id":4,"min":[6,0,0],"max":[7,1,1],"fixed":true}
    ]));
    let report = plan(&request).unwrap();
    assert!(!report.complete);
    assert_eq!(report.steps.len(), 1);
    assert_eq!(report.steps[0].id, 1);
    assert_eq!(report.blocked.len(), 2);
    assert_eq!(report.blocked[0].id, 2);
    assert_eq!(report.blocked[0].after, [3]);
    assert!(report.blocked[0].directions[0].blockers == [4]);
    assert!(report.blocked[0].directions[2].blockers.is_empty());
    assert_eq!(report.blocked[1].after, [2, 4]);
    assert_eq!(report.blocked[1].directions[0].blockers, [2, 4]);
}

#[test]
fn explicit_dependencies_and_host_blockers_unlock_in_sequence() {
    let request = input(json!([
        {"id":1,"min":[0,0,0],"max":[1,1,1],"after":[2]},
        {"id":2,"min":[0,2,0],"max":[1,3,1],
         "directions":[{"axis":[1,0,0],"blockers":[3]}]},
        {"id":3,"min":[0,4,0],"max":[2,6,2]}
    ]));
    let report = plan(&request).unwrap();
    assert!(report.complete);
    assert_eq!(
        report.steps.iter().map(|s| s.id).collect::<Vec<_>>(),
        [3, 2, 1]
    );
    assert_eq!(report.steps[1].source, Source::Host);
}

#[test]
fn rejects_malformed_geometry_paths_references_and_unknown_fields() {
    let mut request = input(json!([
        {"id":7,"min":[0,0,0],"max":[1,1,1],"directions":[{"axis":[0,1,0]}]},
        {"id":1,"min":[4,2,0],"max":[5,3,1],"fixed":true}
    ]));
    for value in [f64::NAN, f64::INFINITY, -1.0] {
        request.clearance = value;
        invalid(&request);
    }
    request.clearance = 0.5;
    let original = request.parts[0].clone();
    for value in [f64::NAN, f64::INFINITY, 1.0, 2.0] {
        request.parts[0].min[0] = value;
        invalid(&request);
    }
    request.parts[0] = original.clone();
    for axis in [[0, 0, 0], [2, 0, 0], [1, 1, 0], [0, -128, 0]] {
        request.parts[0].directions[0].axis = axis;
        invalid(&request);
    }
    request.parts[0] = original.clone();
    for value in [0.0, -1.0, f64::NAN, f64::INFINITY, 3.49] {
        request.parts[0].directions[0].distance = Some(value);
        invalid(&request);
    }
    request.parts[0] = original.clone();
    for ids in [vec![7], vec![1, 1], vec![999]] {
        request.parts[0].directions[0].blockers = Some(ids);
        invalid(&request);
    }
    request.parts[0] = original.clone();
    request.parts[0].after = vec![999];
    invalid(&request);
    request.parts[0] = original.clone();
    request.parts[0]
        .directions
        .push(original.directions[0].clone());
    invalid(&request);
    request.parts[0] = original;
    request.parts[0].id = 1;
    invalid(&request);
    assert!(serde_json::from_value::<Direction>(json!({"axis":[1,0,0],"blocker":[]})).is_err());
}

#[test]
fn exit_rounds_outward_and_rejects_overflow() {
    let mut request = input(json!([
        {"id":1,"min":[1e16,0,0],"max":[10000000000000002.0,1,1],
         "directions":[{"axis":[1,0,0]}]}
    ]));
    let step = plan(&request).unwrap().steps[0];
    assert_eq!(step.offset[0].to_bits(), 4.0f64.to_bits());
    request.parts[0].directions[0].distance = Some(3.9);
    invalid(&request);
    request.parts[0].directions[0].distance = None;
    request.parts[0].max[0] = f64::MAX;
    invalid(&request);
}

#[test]
fn bounded_scene_supports_sparse_ids_across_all_mask_words() {
    let mut request = input(json!([]));
    invalid(&request);
    for i in 0..MAX_PARTS {
        request.parts.push(Part {
            id: u32::MAX - i as u32,
            min: [0.0, 0.0, 0.0],
            max: [1.0, 1.0, 1.0],
            fixed: i > 0,
            after: vec![],
            directions: vec![],
        });
    }
    let report = plan(&request).unwrap();
    let ids = &report.blocked[0].directions[0].blockers;
    assert_eq!(ids.len(), MAX_PARTS - 1);
    assert!(ids.windows(2).all(|w| w[0] < w[1]));
    request.parts[0].fixed = true;
    let report = plan(&request).unwrap();
    assert!(report.complete && report.steps.is_empty());
    request.parts.push(Part {
        id: 0,
        ..request.parts[0].clone()
    });
    invalid(&request);
}
