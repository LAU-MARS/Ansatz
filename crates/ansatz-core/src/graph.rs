//! 约束图连通分解、2-core 叶剥离（冗余加速）、刚体团识别与通用度量冲突证明。
//!
//! 当前 3D 增量装配使用连通分解。其余分析工具独立于单次求解路径。
//! 1. **连通分量分解（Connected Components）**：将固定体（`Fixed`）视为大地基准，
//!    按自由实体与约束块的二部图划分独立子问题，使互不耦合的子装配/草图块各自独立
//!    执行 LM 迭代与 SVD 秩分析，复杂度从 $O((\sum n_c)^3)$ 降至 $O(\sum n_c^3)$。
//! 2. **2-Core 叶节点剥离（Leaf Peeling）**：区分拓扑悬臂与需要数值秩证明的冗余候选。
//! 3. **刚体团**：增量装配根据显式刚接边合并，尚不从一般几何关系推断刚性。
//! 4. **通用度量图与球面角距离图冲突证明（Metric & Geodesic Conflict Prover）**：
//!    基于欧氏三角不等式与 $S^2$ 测地角三角不等式，在多体锚点距离图和方向夹角图上
//!    通过最短路（上界和）搜索严格违反下界的最小冲突环。

use alloc::collections::{BTreeMap, VecDeque};
use alloc::vec;
use alloc::vec::Vec;

/// 约束块在图中的抽象描述。
#[derive(Debug, Clone)]
pub struct GraphBlock {
    /// 块在求解器 `blocks` 数组中的下标。
    pub block_idx: usize,
    /// 块涉及的实体槽位下标（可含固定实体与自由实体）。
    pub entities: Vec<usize>,
    /// 残差行数。
    pub rows: usize,
}

/// 自由实体与约束块构成的一个独立连通子问题。
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ConnectedComponent {
    /// 连通分量内的自由实体槽位（升序）。
    pub entities: Vec<usize>,
    /// 连通分量内涉及这些自由实体的约束块下标（升序）。
    pub blocks: Vec<usize>,
    /// 拓扑 2-core 候选块（静态剥离悬挂叶实体后的块下标，升序）。
    pub topological_core_blocks: Vec<usize>,
}

/// 约束图的完整分解结果。
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct GraphDecomposition {
    /// 仅涉及固定实体的约束块下标（0 自由变量，直接按初始位形 O(1) 检验）。
    pub ground_blocks: Vec<usize>,
    /// 互不耦合的自由实体-约束连通分量（按最小自由实体槽位排序）。
    pub components: Vec<ConnectedComponent>,
    /// 未被任何约束引用的自由实体槽位（升序）。
    pub isolated_free_entities: Vec<usize>,
}

/// 对实体-约束二部图执行连通分量分解与拓扑叶剥离。
///
/// - `num_entities`：模型中的实体总数。
/// - `is_free`：长度为 `num_entities`，`true` 表示自由实体，`false` 表示固定实体（大地）。
/// - `blocks`：所有约束块描述。
pub fn decompose_graph(
    num_entities: usize,
    is_free: &[bool],
    blocks: &[GraphBlock],
) -> GraphDecomposition {
    let mut ground_blocks = Vec::new();
    let mut active_blocks: Vec<(usize, Vec<usize>)> = Vec::new();
    let mut touched_free = vec![false; num_entities];

    for b in blocks {
        if b.rows == 0 {
            continue;
        }
        let mut free_ents: Vec<usize> = b
            .entities
            .iter()
            .copied()
            .filter(|&e| e < num_entities && is_free[e])
            .collect();
        free_ents.sort_unstable();
        free_ents.dedup();
        if free_ents.is_empty() {
            if !b.entities.is_empty() {
                ground_blocks.push(b.block_idx);
            }
        } else {
            for &e in &free_ents {
                touched_free[e] = true;
            }
            active_blocks.push((b.block_idx, free_ents));
        }
    }

    let isolated_free_entities: Vec<usize> = (0..num_entities)
        .filter(|&e| is_free[e] && !touched_free[e])
        .collect();

    // 自由实体上的并查集（仅在 touched_free 实体上合并）
    let mut parent: Vec<usize> = (0..num_entities).collect();
    fn find(parent: &mut [usize], mut x: usize) -> usize {
        while parent[x] != x {
            let p = parent[x];
            parent[x] = parent[p];
            x = p;
        }
        x
    }
    fn union(parent: &mut [usize], a: usize, b: usize) {
        let ra = find(parent, a);
        let rb = find(parent, b);
        if ra != rb {
            let (keep, drop) = (ra.min(rb), ra.max(rb));
            parent[drop] = keep;
        }
    }

    for (_, ents) in &active_blocks {
        if let Some(&first) = ents.first() {
            for &other in &ents[1..] {
                union(&mut parent, first, other);
            }
        }
    }

    // 只遍历一次自由实体和活跃块。BTreeMap 固定各分量的输出顺序。
    let mut by_root = BTreeMap::new();
    for (i, touched) in touched_free.into_iter().enumerate() {
        if touched {
            let r = find(&mut parent, i);
            by_root
                .entry(r)
                .or_insert_with(|| ConnectedComponent {
                    entities: Vec::new(),
                    blocks: Vec::new(),
                    topological_core_blocks: Vec::new(),
                })
                .entities
                .push(i);
        }
    }
    let core = topological_two_core(num_entities, &active_blocks);
    for ((id, entities), kept) in active_blocks.into_iter().zip(core) {
        let r = find(&mut parent, entities[0]);
        let component = by_root
            .get_mut(&r)
            .expect("a touched entity has a component");
        component.blocks.push(id);
        if kept {
            component.topological_core_blocks.push(id);
        }
    }
    let components = by_root
        .into_values()
        .map(|mut c| {
            c.blocks.sort_unstable();
            c.topological_core_blocks.sort_unstable();
            c
        })
        .collect();

    GraphDecomposition {
        ground_blocks,
        components,
        isolated_free_entities,
    }
}

/// 用关联表剥离拓扑叶。每个实体最多一次降到度 1，每个约束块最多删除一次。
/// 保留标志与输入块的位置对齐，不要求外部 block_idx 连续。
fn topological_two_core(count: usize, active: &[(usize, Vec<usize>)]) -> Vec<bool> {
    let mut edges = vec![Vec::new(); count];
    for (i, (_, ids)) in active.iter().enumerate() {
        for &id in ids {
            edges[id].push(i);
        }
    }
    let mut degree: Vec<_> = edges.iter().map(Vec::len).collect();
    let mut leaves: VecDeque<_> = (0..count).filter(|&e| degree[e] == 1).collect();
    let mut alive = vec![true; active.len()];
    while let Some(e) = leaves.pop_front() {
        if let Some(&k) = edges[e].iter().find(|&&k| alive[k]) {
            alive[k] = false;
            for &id in &active[k].1 {
                degree[id] -= 1;
                if degree[id] == 1 {
                    leaves.push_back(id);
                }
            }
        }
    }
    alive
}

/// 基于雅可比局部子块的精确非冗余叶剥离（Iterative Full-Rank Leaf Peeling）：
///
/// 设在当前活跃块集合中，自由实体 `e` 仅被单个块 `k` 触及。
/// 将雅可比矩阵按 `(e 的列, 其余列)` 与 `(块 k 的行, 其余块的行)` 分块：
/// ```text
/// J = [ J_{k, e}   J_{k, rest} ]
///     [    0       J_{other}   ]
/// ```
/// - **定理 1（叶块必不可删）**：只要 $\text{rank}(J_{k, e}) > 0$，去掉块 $k$ 后矩阵秩至少下降
///   $\text{rank}(J_{k, e})$，故块 $k$ **绝不可能是冗余块**（无需对 $J \setminus B_k$ 做大矩阵 SVD）。
/// - **定理 2（叶块可继续向内剥离）**：若块 $k$ 在实体 $e$ 上的局部秩等于块 $k$ 在全列上的秩
///   （$\text{rank}(J_{k, e}) = \text{rank}(J_k) > 0$），则块 $k$ 的任何行线性组合若消去 $e$ 的列，
///   必同时消去其余所有列（$v^T J_{k, e} = 0 \implies v^T J_k = 0$）。因此块 $k$ 对其余列空间
///   不提供任何非零行，可将 $(e, k)$ 从图中彻底剥离，继续向内剥离下一层度为 1 的实体！
///
/// 返回 `must_keep[k] == true` 表示块 `k` 已由图+局部小矩阵定理证明必不冗余（不可删）。
pub fn prove_non_redundant_by_leaf_peeling(
    num_blocks: usize,
    block_entities: &[Vec<usize>],
    excluded: &[bool],
    block_has_rows: &[bool],
    mut local_ranks: impl FnMut(usize, usize) -> Option<(usize, usize)>,
) -> Vec<bool> {
    let mut proven_non_redundant = vec![false; num_blocks];
    let mut active_in_graph: Vec<bool> = (0..num_blocks)
        .map(|k| block_has_rows[k] && !excluded[k])
        .collect();

    // 收集所有出现过的实体下标
    let mut all_entities: Vec<usize> = block_entities
        .iter()
        .flat_map(|ents| ents.iter().copied())
        .collect();
    all_entities.sort_unstable();
    all_entities.dedup();

    loop {
        let mut peeled_in_round = false;
        for &e in &all_entities {
            let mut incident = None;
            let mut multiple = false;
            for k in 0..num_blocks {
                if active_in_graph[k] && block_entities[k].contains(&e) {
                    if incident.is_some() {
                        multiple = true;
                        break;
                    }
                    incident = Some(k);
                }
            }
            if multiple {
                continue;
            }
            let Some(k) = incident else {
                continue;
            };
            if let Some((rank_on_e, rank_full_k)) = local_ranks(k, e) {
                if rank_on_e > 0 {
                    proven_non_redundant[k] = true;
                }
                if rank_on_e > 0 && rank_on_e == rank_full_k {
                    active_in_graph[k] = false;
                    peeled_in_round = true;
                }
            }
        }
        if !peeled_in_round {
            break;
        }
    }

    proven_non_redundant
}

/// 刚体团（Rigid Cluster）：团内实体之间的相对位姿已被满足的约束完全锁定（相对自由度为 0）。
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct RigidCluster {
    /// 团内实体槽位（升序）。
    pub entities: Vec<usize>,
    /// 锁定该刚体团的约束块下标（升序）。
    pub locking_blocks: Vec<usize>,
    /// 该团是否与固定大地（Fixed）固连。
    pub is_grounded: bool,
}

/// 度量图（距离或球面测地角）中的一条带容差区间的边。
#[derive(Debug, Clone)]
pub struct MetricEdge {
    /// 起点顶点编号 `0..num_vertices`。
    pub u: usize,
    /// 终点顶点编号 `0..num_vertices`。
    pub v: usize,
    /// 允许的最小度量值（已扣除容差，例如 `(target - tol).max(0.0)`）。
    pub min_val: f64,
    /// 允许的最大度量值（已加上容差，例如 `target + tol`）。
    pub max_val: f64,
    /// 若该边来自模型约束块，记录块下标；若来自同一刚体内部局部几何不变量，则为 `None`。
    pub block_idx: Option<usize>,
}

/// 在满足三角不等式的度量图（欧氏点距图或 $S^2$ 方向夹角图）中证明过约束矛盾：
///
/// 对任意边 $e = (u, v)$，若图中存在一条不经过 $e$ 的路径 $\pi: u = x_0 \to x_1 \to \dots \to x_p = v$，
/// 使得路径上各边的上界之和严格小于 $e$ 的下界：
/// $$\sum_{i=1}^p \text{max\_val}(e_i) < \text{min\_val}(e)$$
/// 则由度量空间的三角不等式，$e$ 与路径 $\pi$ 构成的环**在几何上不可能同时满足**！
///
/// 返回所有被证明矛盾的约束块下标集合（每个冲突组升序去重）。
pub fn prove_metric_cycle_conflicts(num_vertices: usize, edges: &[MetricEdge]) -> Vec<Vec<usize>> {
    if num_vertices == 0 || edges.is_empty() {
        return Vec::new();
    }

    let mut conflicts: Vec<Vec<usize>> = Vec::new();

    for (exclude_idx, target_edge) in edges.iter().enumerate() {
        if target_edge.min_val <= 0.0 {
            continue;
        }
        // 自环检查：同一点要求正距离/正夹角
        if target_edge.u == target_edge.v {
            if let Some(b) = target_edge.block_idx {
                conflicts.push(vec![b]);
            }
            continue;
        }

        // Dijkstra 最短路：求从 target_edge.u 到 target_edge.v 不使用 exclude_idx 的最小 max_val 路径和
        let mut dist = vec![f64::INFINITY; num_vertices];
        let mut visited = vec![false; num_vertices];
        let mut prev: Vec<Option<(usize, Option<usize>)>> = vec![None; num_vertices];
        dist[target_edge.u] = 0.0;

        for _ in 0..num_vertices {
            let mut best_u = None;
            let mut best_d = f64::INFINITY;
            for (v, &d) in dist.iter().enumerate() {
                if !visited[v] && d < best_d {
                    best_d = d;
                    best_u = Some(v);
                }
            }
            let Some(u) = best_u else {
                break;
            };
            if u == target_edge.v || best_d >= target_edge.min_val {
                break;
            }
            visited[u] = true;

            for (eidx, edge) in edges.iter().enumerate() {
                if eidx == exclude_idx || !edge.max_val.is_finite() || edge.max_val < 0.0 {
                    continue;
                }
                let next = if edge.u == u {
                    Some(edge.v)
                } else if edge.v == u {
                    Some(edge.u)
                } else {
                    None
                };
                if let Some(to) = next {
                    let nd = best_d + edge.max_val;
                    if nd < dist[to] {
                        dist[to] = nd;
                        prev[to] = Some((u, edge.block_idx));
                    }
                }
            }
        }

        // 严格违反三角不等式（预留浮点舍入安全边际）
        let sum_max = dist[target_edge.v];
        let scale = target_edge.min_val.max(1.0);
        if sum_max.is_finite() && sum_max + 16.0 * f64::EPSILON * scale < target_edge.min_val {
            let mut group = Vec::new();
            if let Some(b) = target_edge.block_idx {
                group.push(b);
            }
            let mut cur = target_edge.v;
            while cur != target_edge.u {
                let Some((p, blk)) = prev[cur] else {
                    break;
                };
                if let Some(b) = blk {
                    group.push(b);
                }
                cur = p;
            }
            group.sort_unstable();
            group.dedup();
            if !group.is_empty() && !conflicts.contains(&group) {
                conflicts.push(group);
            }
        }
    }

    conflicts
}

/// 合并有公共成员的冲突证明组，输出按最小成员排序的连通分量。
pub fn merge_overlapping_groups(groups: Vec<Vec<usize>>) -> Vec<Vec<usize>> {
    if groups.is_empty() {
        return Vec::new();
    }
    let len = groups.len();
    let mut label: Vec<usize> = (0..len).collect();
    for a in 0..len {
        for b in (a + 1)..len {
            if label[a] != label[b] && groups[a].iter().any(|v| groups[b].contains(v)) {
                let (keep, drop) = (label[a].min(label[b]), label[a].max(label[b]));
                for l in label.iter_mut() {
                    if *l == drop {
                        *l = keep;
                    }
                }
            }
        }
    }
    (0..len)
        .filter(|&i| label[i] == i)
        .map(|root| {
            let mut ids: Vec<usize> = (0..len)
                .filter(|&i| label[i] == root)
                .flat_map(|i| groups[i].iter().copied())
                .collect();
            ids.sort_unstable();
            ids.dedup();
            ids
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn connected_components_treat_fixed_ground_as_separator() {
        // 实体 0 是固定基座；自由实体 1、2 连在基座上，自由实体 3、4 另成一枝，实体 5 孤立。
        let is_free = [false, true, true, true, true, true];
        let blocks = vec![
            GraphBlock {
                block_idx: 0,
                entities: vec![0, 1],
                rows: 4,
            },
            GraphBlock {
                block_idx: 1,
                entities: vec![1, 2],
                rows: 4,
            },
            GraphBlock {
                block_idx: 2,
                entities: vec![0, 3],
                rows: 3,
            },
            GraphBlock {
                block_idx: 3,
                entities: vec![3, 4],
                rows: 1,
            },
        ];
        let dec = decompose_graph(6, &is_free, &blocks);
        assert!(dec.ground_blocks.is_empty());
        assert_eq!(dec.isolated_free_entities, vec![5]);
        assert_eq!(dec.components.len(), 2);
        assert_eq!(dec.components[0].entities, vec![1, 2]);
        assert_eq!(dec.components[0].blocks, vec![0, 1]);
        // 开链树结构：拓扑 2-core 为空！
        assert!(dec.components[0].topological_core_blocks.is_empty());
        assert_eq!(dec.components[1].entities, vec![3, 4]);
        assert_eq!(dec.components[1].blocks, vec![2, 3]);
        assert!(dec.components[1].topological_core_blocks.is_empty());
    }

    #[test]
    fn peeling_preserves_cycles_sparse_ids_and_independent_components() {
        let edge = |block_idx, u, v| GraphBlock {
            block_idx,
            entities: vec![u, v],
            rows: 1,
        };
        let graph = decompose_graph(
            8,
            &[true; 8],
            &[
                edge(41, 0, 1),
                edge(18, 1, 2),
                edge(12, 2, 0),
                edge(11, 2, 3),
                edge(95, 3, 4),
                edge(27, 5, 6),
            ],
        );
        assert_eq!(graph.components.len(), 2);
        assert_eq!(graph.components[0].topological_core_blocks, [12, 18, 41]);
        assert!(graph.components[1].topological_core_blocks.is_empty());
        assert_eq!(graph.isolated_free_entities, [7]);
    }

    #[test]
    fn metric_cycle_prover_detects_triangle_inequality_violation() {
        // 三点 0, 1, 2：d(0,1)=1, d(1,2)=1, d(0,2)=5
        let tol = 1e-9;
        let edges = vec![
            MetricEdge {
                u: 0,
                v: 1,
                min_val: 1.0 - tol,
                max_val: 1.0 + tol,
                block_idx: Some(10),
            },
            MetricEdge {
                u: 1,
                v: 2,
                min_val: 1.0 - tol,
                max_val: 1.0 + tol,
                block_idx: Some(20),
            },
            MetricEdge {
                u: 0,
                v: 2,
                min_val: 5.0 - tol,
                max_val: 5.0 + tol,
                block_idx: Some(30),
            },
        ];
        let conflicts = prove_metric_cycle_conflicts(3, &edges);
        assert_eq!(conflicts, vec![vec![10, 20, 30]]);
    }
}
