use ansatz_core::SolveError;
use ansatz_planner::groups::{plan_groups, BlockerGraph, GroupInput, GroupReport, MAX_DIRECTIONS};
use ansatz_planner::{Part, MAX_PARTS};
use serde_json::json;

fn cube(id: u32) -> Part {
    Part {
        id,
        min: [0.; 3],
        max: [1.; 3],
        fixed: false,
        after: vec![],
        directions: vec![],
    }
}

fn scene(count: u32) -> GroupInput {
    GroupInput {
        parts: (0..count).map(cube).collect(),
        directions: vec![BlockerGraph {
            axis: [1., 0., 0.],
            edges: vec![],
        }],
        clearance: 0.25,
        max_group_size: MAX_PARTS,
    }
}

#[test]
fn oblique_group_keeps_relative_pose_and_clears_scene() {
    let mut input: GroupInput = serde_json::from_value(json!({
        "parts": [
            {"id":91,"min":[1,2,3],"max":[4,3,6]},
            {"id":1,"min":[-4,-3,0],"max":[-1,0,2]},
            {"id":22,"min":[-8,2,0],"max":[-6,3,2],"fixed":true}
        ],
        "directions":[{"axis":[-0.6,0.8,0],"edges":[[91,1],[1,91]]}],
        "clearance": 0.2
    }))
    .unwrap();
    assert_eq!(input.max_group_size, MAX_PARTS);
    let plan = plan_groups(&input).unwrap();
    assert!(plan.complete);
    assert_eq!(plan.steps.len(), 1);
    let step = &plan.steps[0];
    assert_eq!(step.ids, [1, 91]);
    assert_eq!(step.offset, step.axis.map(|x| x * step.distance));
    let boundary = -0.6 * -8. + 0.8 * 3.;
    for p in &input.parts[..2] {
        let tail = -0.6 * (p.max[0] + step.offset[0]) + 0.8 * (p.min[1] + step.offset[1]);
        assert!(tail - boundary >= input.clearance);
    }
    let encoded = serde_json::to_string(&plan).unwrap();
    assert_eq!(serde_json::from_str::<GroupReport>(&encoded).unwrap(), plan);
    input.parts.reverse();
    input.directions[0].edges.reverse();
    assert_eq!(plan_groups(&input).unwrap(), plan);
    input.max_group_size = 1;
    assert_eq!(plan_groups(&input).unwrap().blocked, [1, 91]);
}

#[test]
fn remove_smallest_group_then_recompute_cycles_and_fixed_reachability() {
    let mut input = scene(6);
    input.parts[5].fixed = true;
    input.directions[0].edges = vec![[0, 1], [1, 2], [2, 0], [3, 4], [4, 5]];
    input.directions.push(BlockerGraph {
        axis: [0., 1., 0.],
        edges: vec![[0, 5], [1, 2], [2, 1], [3, 4], [4, 5], [5, 4]],
    });
    let plan = plan_groups(&input).unwrap();
    assert!(!plan.complete);
    assert_eq!(plan.blocked, [3, 4]);
    assert_eq!(plan.steps.len(), 2);
    assert_eq!(plan.steps[0].ids, [1, 2]);
    assert_eq!(plan.steps[0].direction, 1);
    assert_eq!(plan.steps[1].ids, [0]);
    assert_eq!(plan.steps[1].direction, 0);
}

#[test]
fn size_beats_distance_then_sorted_ids_then_direction() {
    let mut input = scene(5);
    input.parts[0].min[0] = -6.;
    input.parts[4].min[0] = -10.;
    input.directions[0].edges = vec![[0, 3], [3, 0], [1, 2], [2, 1]];
    let mut other = input.directions[0].clone();
    other.axis = [0., 0., 1.];
    input.directions.push(other);
    let plan = plan_groups(&input).unwrap();
    assert_eq!(plan.steps[0].ids, [4]);
    assert_eq!(plan.steps[0].direction, 1);
    assert_eq!(plan.steps[1].ids, [0, 3]);
    assert_eq!(plan.steps[1].direction, 1);
    assert_eq!(plan.steps[2].ids, [1, 2]);
    assert_eq!(plan.steps[2].direction, 0);
    input.directions.pop();
    let plan = plan_groups(&input).unwrap();
    assert_eq!(plan.steps[0].ids, [4]);
    assert_eq!(plan.steps[1].ids, [1, 2]);
    assert_eq!(plan.steps[2].ids, [0, 3]);
    assert_eq!(plan.steps[2].distance, 7.25);
}

#[test]
fn full_width_sparse_ids_in_a_single_cycle() {
    let mut input = scene(MAX_PARTS as u32);
    input.parts[0].id = u32::MAX;
    for (a, b) in input.parts.iter().zip(input.parts.iter().cycle().skip(1)) {
        input.directions[0].edges.push([a.id, b.id]);
    }
    let plan = plan_groups(&input).unwrap();
    assert!(plan.complete);
    assert_eq!(plan.steps.len(), 1);
    assert_eq!(plan.steps[0].ids.len(), MAX_PARTS);
    assert_eq!(plan.steps[0].ids.last(), Some(&u32::MAX));
}

#[test]
fn all_four_part_graphs_match_brute_force_closures() {
    let mut input = scene(4);
    input.parts[3].fixed = true;
    let pairs: Vec<_> = (0..4)
        .flat_map(|i| (0..4).map(move |j| [i, j]))
        .filter(|[i, j]| i != j)
        .collect();
    for bits in 0..1usize << pairs.len() {
        input.directions[0].edges = pairs
            .iter()
            .enumerate()
            .filter_map(|(k, &pair)| (bits & (1 << k) != 0).then_some(pair))
            .collect();
        let result = plan_groups(&input).unwrap();
        let mut active = vec![0, 1, 2, 3];
        let mut steps = result.steps.iter();
        loop {
            let mut choices = Vec::new();
            for &seed in &active {
                let mut group = vec![seed];
                let mut pos = 0;
                while pos < group.len() {
                    for &[i, j] in &input.directions[0].edges {
                        if i == group[pos] && active.contains(&j) && !group.contains(&j) {
                            group.push(j);
                        }
                    }
                    pos += 1;
                }
                if !group.contains(&3) {
                    group.sort_unstable();
                    choices.push((group.len(), group));
                }
            }
            let Some((_, best)) = choices.into_iter().min() else {
                break;
            };
            assert_eq!(steps.next().unwrap().ids, best);
            active.retain(|id| !best.contains(id));
        }
        assert_eq!(steps.next(), None);
        active.retain(|&id| id != 3);
        assert_eq!(result.blocked, active);
        assert_eq!(result.complete, active.is_empty());
    }
}

#[test]
fn invalid_graph_and_unrepresentable_exit_are_rejected() {
    let invalid = |input: &GroupInput| {
        assert!(matches!(
            plan_groups(input),
            Err(SolveError::InvalidModel { .. })
        ))
    };
    let mut input = scene(2);
    for edges in [vec![[0, 0]], vec![[0, 1], [0, 1]], vec![[1, 2]]] {
        input.directions[0].edges = edges;
        invalid(&input);
    }
    input.directions[0].edges.clear();
    for axis in [[0.; 3], [f64::NAN, 0., 0.], [0., 1., 1.]] {
        input.directions[0].axis = axis;
        invalid(&input);
    }
    input.directions[0].axis = [1., 0., 0.];
    input.parts[0].after.push(1);
    invalid(&input);
    input.parts[0].after.clear();
    input.max_group_size = 0;
    invalid(&input);
    input.max_group_size = 1;
    input.parts[0].max[0] = f64::MAX;
    invalid(&input);
    input.parts[0].max[0] = 1.;
    input.directions = vec![input.directions[0].clone(); MAX_DIRECTIONS + 1];
    invalid(&input);
    input.directions.clear();
    invalid(&input);
}
