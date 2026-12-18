//! 沿宿主指定的方向整体移出子装配。每步只作一次共同平移，组内相对位姿不变。
//! 宿主负责几何检查和工艺约束。规划器只使用阻挡图，不从零件包围盒推测可拆性。
//! 组移出场景后不再约束后续步骤，也不会自动分解成单件。

use crate::{invalid, scene, Mask, Part, MAX_PARTS};
use alloc::{format, vec, vec::Vec};
use ansatz_core::SolveError;
use serde::{Deserialize, Serialize};

pub const MAX_DIRECTIONS: usize = 128;

/// 此方向沿正向直线平移到装配体外的完整阻挡关系。
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct BlockerGraph {
    /// 世界坐标单位向量。反向须另提交一张图。
    pub axis: [f64; 3],
    /// [i, j] 表示沿此方向拆 i 时会被 j 阻挡。缺边表示宿主判定整段无阻。
    /// 若两件必须保持相对静止，所有方向均需同时提交 [i, j] 与 [j, i]。
    pub edges: Vec<[u32; 2]>,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct GroupInput {
    /// 仅使用 id、min、max、fixed。非空的 after、directions 会被拒绝。
    pub parts: Vec<Part>,
    pub directions: Vec<BlockerGraph>,
    /// 组尾端超出原装配整体包围盒的最小轴向投影距离。
    pub clearance: f64,
    /// 单步允许移动的最大件数。默认为 MAX_PARTS，设为 1 只允许单件移出。
    #[serde(default = "default_limit")]
    pub max_group_size: usize,
}

fn default_limit() -> usize {
    MAX_PARTS
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct GroupStep {
    /// 同时移动的零件，按 ID 升序。对每件应用同一个 offset。
    pub ids: Vec<u32>,
    /// directions 中的零基序号。
    pub direction: usize,
    pub axis: [f64; 3],
    pub distance: f64,
    pub offset: [f64; 3],
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct GroupReport {
    /// 所有非固定件都已移出。成组移出不代表已逐件拆开。
    pub complete: bool,
    pub steps: Vec<GroupStep>,
    /// 剩余非固定件，按 ID 升序。
    pub blocked: Vec<u32>,
}

fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn travel(p: &Part, axis: [f64; 3], target: f64) -> Result<f64, SolveError> {
    let tail = core::array::from_fn(|k| if axis[k] < 0. { p.max[k] } else { p.min[k] });
    let mut distance = (target - dot(tail, axis)) / dot(axis, axis);
    // 以实际返回的世界坐标偏移量复算尾部。斜向投影与反投影也可能向内舍入。
    for _ in 0..4 {
        let end = core::array::from_fn(|k| tail[k] + axis[k] * distance);
        let reached = dot(end, axis);
        if !distance.is_finite() || distance <= 0. || !reached.is_finite() {
            break;
        }
        if reached >= target {
            return Ok(distance);
        }
        distance = libm::nextafter(distance + (target - reached), f64::INFINITY);
    }
    Err(invalid(format!("零件 {} 的退出行程无法表示", p.id)))
}

struct Graph {
    out: Vec<Mask>,
    incoming: Vec<Mask>,
    travel: Vec<f64>,
}

impl Graph {
    fn compile(
        parts: &[&Part],
        bounds: [f64; 6],
        g: &BlockerGraph,
        clearance: f64,
    ) -> Result<Self, SolveError> {
        let axis = g.axis;
        let norm2 = dot(axis, axis);
        if !norm2.is_finite() || libm::fabs(norm2 - 1.) > 1e-10 {
            return Err(invalid("阻挡图的 axis 必须为单位向量"));
        }
        let front = core::array::from_fn(|k| {
            if axis[k] < 0. {
                -bounds[2 * k + 1]
            } else {
                bounds[2 * k]
            }
        });
        let boundary = dot(front, axis);
        let mut target = boundary + clearance;
        if target - boundary < clearance {
            target = libm::nextafter(target, f64::INFINITY);
        }
        if !target.is_finite() {
            return Err(invalid("沿给定方向的终点超出有限数值范围"));
        }
        let travel = parts
            .iter()
            .map(|p| {
                if p.fixed {
                    Ok(0.)
                } else {
                    travel(p, axis, target)
                }
            })
            .collect::<Result<_, _>>()?;
        let mut out = vec![Mask::default(); parts.len()];
        let mut incoming = vec![Mask::default(); parts.len()];
        let index = |id| {
            parts
                .binary_search_by_key(&id, |p| p.id)
                .map_err(|_| invalid(format!("阻挡图引用未知零件 {id}")))
        };
        for &[from, to] in &g.edges {
            let (i, j) = (index(from)?, index(to)?);
            if i == j || out[i].contains(j) {
                return Err(invalid(format!("自环或重复的阻挡边 {from} → {to}")));
            }
            out[i].insert(j);
            incoming[j].insert(i);
        }
        Ok(Self {
            out,
            incoming,
            travel,
        })
    }

    // 任一可移出的非空闭包都包含一整个无出边的强连通分量。该分量本身
    // 即为成员中任一种子的最小闭包。Kosaraju 两趟搜索只枚举这些候选，
    // 避免从每个种子单独做传递闭包。每轮每方向 O(n * 位集字数)。
    fn sinks(&self, active: Mask, mut visit: impl FnMut(&mut [usize])) {
        let mut unseen = active;
        let mut stack = Vec::new();
        let mut order = Vec::new();
        for root in 0..self.out.len() {
            if !unseen.contains(root) {
                continue;
            }
            unseen.remove(root);
            stack.push(root);
            while let Some(&i) = stack.last() {
                if let Some(j) = self.out[i].first_in(&unseen) {
                    unseen.remove(j);
                    stack.push(j);
                } else {
                    stack.pop();
                    order.push(i);
                }
            }
        }

        let mut unseen = active;
        let mut component = Vec::new();
        for &root in order.iter().rev() {
            if !unseen.contains(root) {
                continue;
            }
            component.clear();
            let mut outside = active;
            unseen.remove(root);
            stack.push(root);
            while let Some(i) = stack.pop() {
                component.push(i);
                outside.remove(i);
                while let Some(j) = self.incoming[i].first_in(&unseen) {
                    unseen.remove(j);
                    stack.push(j);
                }
            }
            if component.iter().all(|&i| !self.out[i].intersects(&outside)) {
                visit(&mut component);
            }
        }
    }
}

impl Mask {
    fn first_in(&self, other: &Self) -> Option<usize> {
        self.0
            .iter()
            .zip(other.0.iter())
            .enumerate()
            .find_map(|(k, (a, b))| {
                let word = a & b;
                (word != 0).then(|| 64 * k + word.trailing_zeros() as usize)
            })
    }
}

fn next_step(
    graphs: &[Graph],
    parts: &[&Part],
    active: Mask,
    max_group_size: usize,
) -> Option<(Vec<usize>, usize, f64)> {
    // 单件是最常见的候选。只要有一件无阻就不必分解各方向的强连通分量。
    let mut single = None;
    for (i, p) in parts.iter().enumerate() {
        if p.fixed || !active.contains(i) {
            continue;
        }
        for (direction, graph) in graphs.iter().enumerate() {
            let key = (graph.travel[i], i, direction);
            if single.is_some_and(|best| best <= key) {
                continue;
            }
            if !graph.out[i].intersects(&active) {
                single = Some(key);
            }
        }
    }
    if let Some((distance, i, direction)) = single {
        return Some((vec![i], direction, distance));
    }
    if max_group_size == 1 {
        return None;
    }
    let mut best: Option<(usize, f64, Vec<usize>, usize)> = None;
    for (direction, graph) in graphs.iter().enumerate() {
        graph.sinks(active, |members| {
            if members.len() > max_group_size || members.iter().any(|&i| parts[i].fixed) {
                return;
            }
            let distance = members.iter().map(|&i| graph.travel[i]).fold(0., f64::max);
            members.sort_unstable();
            let candidate = (members.len(), distance, &*members, direction);
            if let Some((len, d, ids, k)) = &best {
                if candidate >= (*len, *d, ids.as_slice(), *k) {
                    return;
                }
            }
            best = Some((members.len(), distance, members.to_vec(), direction));
        });
    }
    best.map(|(_, distance, group, direction)| (group, direction, distance))
}

/// 优先移出单件。按组内件数、行程、组内升序 ID 列表、输入方向序号依次择小。
/// 只从当前场景删除零件，因此任意一步都不会使后续阻挡增加。
pub fn plan_groups(input: &GroupInput) -> Result<GroupReport, SolveError> {
    let (parts, bounds) = scene(&input.parts, input.clearance)?;
    if !(1..=MAX_DIRECTIONS).contains(&input.directions.len())
        || !(1..=MAX_PARTS).contains(&input.max_group_size)
    {
        return Err(invalid("需要 1 至 128 个方向且每组限额为 1 至 512 件"));
    }
    let mut active = Mask::default();
    for (i, p) in parts.iter().enumerate() {
        if !p.after.is_empty() || !p.directions.is_empty() {
            return Err(invalid(
                "分组规划只接受共同方向阻挡图，零件 after 与 directions 须为空",
            ));
        }
        active.insert(i);
    }
    let graphs = input
        .directions
        .iter()
        .map(|g| Graph::compile(&parts, bounds, g, input.clearance))
        .collect::<Result<Vec<_>, _>>()?;
    let mut steps = Vec::new();
    while let Some((group, direction, distance)) =
        next_step(&graphs, &parts, active, input.max_group_size)
    {
        let axis = input.directions[direction].axis;
        let offset = axis.map(|x| x * distance);
        let mut ids = Vec::new();
        for i in group {
            let p = parts[i];
            if (0..3)
                .any(|k| !(p.min[k] + offset[k]).is_finite() || !(p.max[k] + offset[k]).is_finite())
            {
                return Err(invalid(format!("零件 {} 平移后超出有限数值范围", p.id)));
            }
            active.remove(i);
            ids.push(p.id);
        }
        steps.push(GroupStep {
            ids,
            direction,
            axis,
            distance,
            offset,
        });
    }
    let blocked: Vec<_> = parts
        .iter()
        .enumerate()
        .filter(|(i, p)| active.contains(*i) && !p.fixed)
        .map(|(_, p)| p.id)
        .collect();
    Ok(GroupReport {
        complete: blocked.is_empty(),
        steps,
        blocked,
    })
}
