//! 沿世界坐标轴逐件直线拆卸。每一步结束后零件从场景移除，逆序沿原路装入。
//! 只判断原装配位置与当前拆出路径的冲突，不为拆出的零件寻找停车位。
//! 默认检测包围盒的连续扫掠。宿主可为指定方向提供完整的几何阻挡集。
//! [`groups`] 另提供基于宿主方向阻挡图的同步平移规划。

#![no_std]
#![forbid(unsafe_code)]

extern crate alloc;
pub mod sweep;

pub mod groups;

use alloc::{format, string::String, vec::Vec};
use ansatz_core::SolveError;
use serde::{Deserialize, Serialize};

/// 限制预计算和最坏情况下诊断输出的大小。每个零件最多有六条路径。
pub const MAX_PARTS: usize = 512;
const AXES: [[i8; 3]; 6] = [
    [1, 0, 0],
    [-1, 0, 0],
    [0, 1, 0],
    [0, -1, 0],
    [0, 0, 1],
    [0, 0, -1],
];

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct PlanInput {
    pub parts: Vec<Part>,
    /// 拆出后与初始装配整体包围盒的最小轴向间距，非负，单位同坐标。
    /// 不膨胀沿途零件，允许贴面滑动。
    pub clearance: f64,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct Part {
    pub id: u32,
    /// 装配姿态下世界坐标系的轴对齐包围盒，三轴均须有正厚度。
    pub min: [f64; 3],
    pub max: [f64; 3],
    /// 固定件始终留在场景中，不生成拆卸步骤。
    #[serde(default)]
    pub fixed: bool,
    /// 这些零件必须先拆。循环依赖会保留在阻塞报告中。
    #[serde(default)]
    pub after: Vec<u32>,
    /// 允许的拆出方向。空列表使用全部六个方向的包围盒检查。
    #[serde(default)]
    pub directions: Vec<Direction>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct Direction {
    /// 世界坐标轴的单位向量，恰有一个分量为 +1 或 -1。
    pub axis: [i8; 3],
    /// 缺省或 null 时使用包围盒检查。显式列表完全替代该方向的检查，
    /// 宿主必须列出原始场景中整段路径的所有阻挡件，[] 表示宿主判定畅通。
    pub blockers: Option<Vec<u32>>,
    /// 可指定更长的行程，必须让整个零件退出初始装配包围盒并留足间距。
    pub distance: Option<f64>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(rename_all = "snake_case")]
pub enum Source {
    SweptAabb,
    Host,
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct PlanStep {
    pub id: u32,
    pub axis: [i8; 3],
    pub distance: f64,
    /// 从装配位置开始的世界坐标平移量。
    pub offset: [f64; 3],
    pub source: Source,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct BlockedDirection {
    pub axis: [i8; 3],
    pub source: Source,
    /// 当前仍在场景中的阻挡件。只有先后关系未满足时可为空。
    pub blockers: Vec<u32>,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct BlockedPart {
    pub id: u32,
    pub after: Vec<u32>,
    pub directions: Vec<BlockedDirection>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct PlanReport {
    /// 所有非固定件均已拆出。false 只表示给定方向和阻挡关系下无法继续。
    pub complete: bool,
    pub steps: Vec<PlanStep>,
    pub blocked: Vec<BlockedPart>,
}

fn invalid(reason: impl Into<String>) -> SolveError {
    SolveError::InvalidModel {
        reason: reason.into(),
    }
}

// 按 id 排序后的稠密下标，避免以外部稀疏 id 分配内存。
#[derive(Clone, Copy, Default)]
struct Mask([u64; MAX_PARTS / 64]);

impl Mask {
    fn insert(&mut self, i: usize) {
        self.0[i / 64] |= 1 << (i % 64);
    }

    fn remove(&mut self, i: usize) {
        self.0[i / 64] &= !(1 << (i % 64));
    }

    fn contains(&self, i: usize) -> bool {
        self.0[i / 64] & (1 << (i % 64)) != 0
    }

    fn intersects(&self, other: &Self) -> bool {
        self.0.iter().zip(&other.0).any(|(a, b)| a & b != 0)
    }

    fn active_ids(&self, active: &Self, parts: &[&Part]) -> Vec<u32> {
        parts
            .iter()
            .enumerate()
            .filter(|(i, _)| self.contains(*i) && active.contains(*i))
            .map(|(_, p)| p.id)
            .collect()
    }
}

fn references(parts: &[&Part], owner: u32, field: &str, ids: &[u32]) -> Result<Mask, SolveError> {
    let mut mask = Mask::default();
    for &id in ids {
        let i = parts
            .binary_search_by_key(&id, |p| p.id)
            .map_err(|_| invalid(format!("零件 {owner} 的 {field} 引用未知零件 {id}")))?;
        if mask.contains(i) {
            return Err(invalid(format!(
                "零件 {owner} 的 {field} 重复引用零件 {id}"
            )));
        }
        mask.insert(i);
    }
    Ok(mask)
}

// 沿运动正方向把坐标投影到一维。其他轴必须严格穿入，且障碍物不能完全位于
// 起始尾面后方。终点已超出整个场景，因此该条件恰好覆盖平移期间的开区间相交。
fn swept_blockers(parts: &[&Part], part: &Part, dim: usize, positive: bool) -> Mask {
    let mut blockers = Mask::default();
    for (i, other) in parts.iter().enumerate() {
        if other.id == part.id {
            continue;
        }
        let ahead = if positive {
            other.max[dim] > part.min[dim]
        } else {
            other.min[dim] < part.max[dim]
        };
        if ahead
            && (0..3)
                .all(|k| k == dim || (other.max[k] > part.min[k] && other.min[k] < part.max[k]))
        {
            blockers.insert(i);
        }
    }
    blockers
}

fn exit_distance(
    part: &Part,
    dim: usize,
    positive: bool,
    boundary: f64,
    clearance: f64,
    requested: Option<f64>,
) -> Result<f64, SolveError> {
    let (tail, front) = if positive {
        (part.min[dim], part.max[dim])
    } else {
        (-part.max[dim], -part.min[dim])
    };
    // 两次加减都可能向下舍入。默认行程向外取相邻可表示值，避免零件停在包围盒内。
    let mut target = boundary + clearance;
    if target - boundary < clearance {
        target = libm::nextafter(target, f64::INFINITY);
    }
    let required = target - tail;
    let mut distance = requested.unwrap_or(required);
    if requested.is_none() && tail + distance < target {
        distance = libm::nextafter(distance, f64::INFINITY);
    }
    if !distance.is_finite()
        || distance <= 0.0
        || distance < required
        || !(front + distance).is_finite()
        || tail + distance < target
    {
        return Err(invalid(format!(
            "零件 {} 的拆出行程不足或超出有限数值范围",
            part.id
        )));
    }
    Ok(distance)
}

struct Exit {
    step: PlanStep,
    blockers: Mask,
}

struct Pending {
    index: usize,
    after: Mask,
    exits: Vec<Exit>,
}

fn compile(
    parts: &[&Part],
    index: usize,
    bounds: &[f64; 6],
    clearance: f64,
) -> Result<Pending, SolveError> {
    let p = parts[index];
    let after = references(parts, p.id, "after", &p.after)?;
    let mut allowed = [None; 6];
    for d in &p.directions {
        let k = AXES
            .iter()
            .position(|axis| *axis == d.axis)
            .ok_or_else(|| invalid(format!("零件 {} 的 axis 必须沿单一坐标轴取 ±1", p.id)))?;
        if allowed[k].replace(d).is_some() {
            return Err(invalid(format!("零件 {} 的拆出方向重复", p.id)));
        }
    }
    let mut exits = Vec::new();
    for (k, direction) in allowed.into_iter().enumerate() {
        if direction.is_none() && !p.directions.is_empty() {
            continue;
        }
        let dim = k / 2;
        let positive = k % 2 == 0;
        let distance = exit_distance(
            p,
            dim,
            positive,
            bounds[k],
            clearance,
            direction.and_then(|d| d.distance),
        )?;
        let (source, blockers) = match direction.and_then(|d| d.blockers.as_deref()) {
            None => (Source::SweptAabb, swept_blockers(parts, p, dim, positive)),
            Some(ids) => {
                let mask = references(parts, p.id, "blockers", ids)?;
                if mask.contains(index) {
                    return Err(invalid(format!("零件 {} 不能阻挡自身", p.id)));
                }
                (Source::Host, mask)
            }
        };
        let mut offset = [0.0; 3];
        offset[dim] = if positive { distance } else { -distance };
        exits.push(Exit {
            step: PlanStep {
                id: p.id,
                axis: AXES[k],
                distance,
                offset,
                source,
            },
            blockers,
        });
    }
    Ok(Pending {
        index,
        after,
        exits,
    })
}

fn scene(input: &[Part], clearance: f64) -> Result<(Vec<&Part>, [f64; 6]), SolveError> {
    if input.is_empty() || input.len() > MAX_PARTS {
        return Err(invalid(format!("零件数量必须为 1..={MAX_PARTS}")));
    }
    if !clearance.is_finite() || clearance < 0.0 {
        return Err(invalid("clearance 必须为非负有限值"));
    }
    let mut parts: Vec<_> = input.iter().collect();
    parts.sort_unstable_by_key(|p| p.id);
    // 按 AXES 顺序存放有符号外侧边界，移除零件后也不缩小。
    let mut bounds = [f64::NEG_INFINITY; 6];
    for (i, p) in parts.iter().enumerate() {
        if i > 0 && parts[i - 1].id == p.id {
            return Err(invalid(format!("零件 id {} 重复", p.id)));
        }
        if p.fixed && (!p.after.is_empty() || !p.directions.is_empty()) {
            return Err(invalid(format!("固定件 {} 不应指定拆卸条件或路径", p.id)));
        }
        for k in 0..3 {
            if !p.min[k].is_finite() || !p.max[k].is_finite() || p.min[k] >= p.max[k] {
                return Err(invalid(format!(
                    "零件 {} 的包围盒必须有限且各轴 min < max",
                    p.id
                )));
            }
            bounds[2 * k] = bounds[2 * k].max(p.max[k]);
            bounds[2 * k + 1] = bounds[2 * k + 1].max(-p.min[k]);
        }
    }
    Ok((parts, bounds))
}

/// 在所有可拆路径中选择最短行程，平局按零件 id 再按 +X、-X、+Y、-Y、+Z、-Z。
/// 移除只能减少阻挡和前置条件，因此选取任一可拆路径均不会损失后续可行性。
/// 非法输入返回 InvalidModel。有效但无法继续的装配返回已完成的步骤和剩余阻挡。
pub fn plan(input: &PlanInput) -> Result<PlanReport, SolveError> {
    let (parts, bounds) = scene(&input.parts, input.clearance)?;
    let mut active = Mask::default();
    for i in 0..parts.len() {
        active.insert(i);
    }
    let pending = parts
        .iter()
        .enumerate()
        .filter(|(_, p)| !p.fixed)
        .map(|(i, _)| compile(&parts, i, &bounds, input.clearance))
        .collect::<Result<Vec<_>, _>>()?;
    let mut steps = Vec::new();
    while let Some((index, step)) = pending
        .iter()
        .filter(|p| active.contains(p.index) && !active.intersects(&p.after))
        .flat_map(|p| p.exits.iter().map(move |exit| (p.index, exit)))
        .filter(|(_, exit)| !active.intersects(&exit.blockers))
        .map(|(i, exit)| (i, exit.step))
        .min_by(|(_, a), (_, b)| a.distance.total_cmp(&b.distance))
    {
        active.remove(index);
        steps.push(step);
    }
    let blocked: Vec<_> = pending
        .iter()
        .filter(|p| active.contains(p.index))
        .map(|p| BlockedPart {
            id: parts[p.index].id,
            after: p.after.active_ids(&active, &parts),
            directions: p
                .exits
                .iter()
                .map(|exit| BlockedDirection {
                    axis: exit.step.axis,
                    source: exit.step.source,
                    blockers: exit.blockers.active_ids(&active, &parts),
                })
                .collect(),
        })
        .collect();
    Ok(PlanReport {
        complete: blocked.is_empty(),
        steps,
        blocked,
    })
}
