//! 显式位姿与连续相位驱动。每步沿用上一个已接受的解；无全局缓存。
//!
//! 初始帧传入已经装配好的位姿。后续帧将 report.entities 及 phases 一起回灌，
//! 因为单凭两个刚体的位姿无法区分相差整圈的角度。普通 solve 仍只处理主值角。
//! 这里的行程约束仅针对所选驱动，尚未处理被动关节上的不等式。

use crate::model::{Axis3, ConstraintKind, Entity, Geometry, Model, SolveOutcome};
use crate::report::{SolveError, SolveReport};
use crate::so3::{mat3_mul_vec, rotation, v3};
use crate::{assembly, solver};
use alloc::collections::BTreeMap;
use alloc::vec::Vec;
use core::f64::consts::{FRAC_PI_2, PI, TAU};

const MAX_STEPS: u32 = 1024;
const MAX_TRIALS: u32 = 2048;
const MAX_HALVINGS: u32 = 12;

#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[cfg_attr(
    feature = "serde",
    derive(serde::Serialize, serde::Deserialize),
    serde(deny_unknown_fields)
)]
pub struct JointPhase {
    pub constraint_id: u32,
    /// 转动副连续角，单位 rad。
    pub value: f64,
}

#[derive(Debug, Clone, PartialEq)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[cfg_attr(
    feature = "serde",
    derive(serde::Serialize, serde::Deserialize),
    serde(deny_unknown_fields)
)]
pub struct MotionRequest {
    pub model: Model,
    /// 要替换 drive 的 revolute 或 prismatic 约束 id。
    pub joint_id: u32,
    /// 绝对目标，转动副使用连续弧度，移动副使用模型长度单位。
    pub target: f64,
    /// 驱动行程下界，初始位姿也必须位于允许区间内（允许模型容差）。
    pub min: Option<f64>,
    /// 驱动行程上界，单位与 target 相同。
    pub max: Option<f64>,
    /// 转角默认 1°（π/180 rad），上限 π/2 rad。移动副默认 1 长度单位。
    pub max_step: Option<f64>,
    /// 上帧所有转动副的连续角。首帧省略时将各关节主值作为初始连续角。
    #[cfg_attr(feature = "serde", serde(default))]
    pub phases: Vec<JointPhase>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[cfg_attr(
    feature = "serde",
    derive(serde::Serialize, serde::Deserialize),
    serde(rename_all = "snake_case")
)]
pub enum Limit {
    Min,
    Max,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[cfg_attr(
    feature = "serde",
    derive(serde::Serialize, serde::Deserialize),
    serde(rename_all = "snake_case")
)]
pub enum StopReason {
    InitialPose,
    BranchChange,
    Singular,
    PhaseJump,
    NotConverged,
    Budget,
}

#[derive(Debug, Clone, PartialEq)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[cfg_attr(
    feature = "serde",
    derive(serde::Serialize, serde::Deserialize),
    serde(deny_unknown_fields)
)]
pub struct MotionReport {
    /// 最后一次接受的姿态（没有成功步时为输入姿态）的真实几何诊断。
    pub report: SolveReport,
    pub requested: f64,
    /// 已实际提交的驱动值。中途停止时可能未到目标。
    pub applied: f64,
    /// 仅在目标被截断时给出限位方向。
    pub limit: Option<Limit>,
    /// 到达行程截断后的目标。调用方应先检查此值，再采纳新状态。
    pub reached: bool,
    pub stopped: Option<StopReason>,
    pub phases: Vec<JointPhase>,
    /// 平面四杆从动铰点相对对角线的有向侧别，±1 表示两支，0 为奇异，其他机构为空。
    pub branch: Option<i8>,
    /// 接受的子步数。
    pub steps: u32,
    /// 拒绝的试探步数。
    pub retries: u32,
}

fn invalid(reason: &str) -> SolveError {
    SolveError::InvalidModel {
        reason: reason.into(),
    }
}

impl MotionRequest {
    fn target_and_limit(&self) -> Result<(f64, Option<Limit>), SolveError> {
        if !self.target.is_finite()
            || self.max_step.is_some_and(|s| !s.is_finite() || s <= 0.0)
            || self.min.is_some_and(|s| !s.is_finite())
            || self.max.is_some_and(|s| !s.is_finite())
            || matches!((self.min, self.max), (Some(lo), Some(hi)) if lo > hi)
        {
            return Err(invalid(
                "驱动值及限位必须有限，min ≤ max，max_step 必须为有限正数。",
            ));
        }
        if let Some(lo) = self.min {
            if self.target < lo {
                return Ok((lo, Some(Limit::Min)));
            }
        }
        if let Some(hi) = self.max {
            if self.target > hi {
                return Ok((hi, Some(Limit::Max)));
            }
        }
        Ok((self.target, None))
    }
}

// 直接从真实坐标构造平行轴四杆的分支判据。固定支点分别记 A、B，
// 输入活动点 E，从动活动点 F。若 F 越过 EB，则切换了两圆交点的解支。
#[derive(Clone, Copy)]
pub(crate) struct Hinge {
    pub(crate) body: usize,
    pub(crate) axis: Axis3,
}

impl Hinge {
    pub(crate) fn world(&self, entities: &[Entity]) -> ([f64; 3], [f64; 3]) {
        // 索引由已通过装配校验的模型建立，solve 保持实体顺序。
        let Geometry::Rigid3 { pose } = entities[self.body].geometry else {
            unreachable!()
        };
        let r = rotation(pose.rotation.vector);
        let t = pose.translation;
        let p = self.axis.origin;
        let d = self.axis.direction;
        let scale = d.x.abs().max(d.y.abs()).max(d.z.abs());
        let n = mat3_mul_vec(&r, [d.x / scale, d.y / scale, d.z / scale]);
        (
            v3::add([t.x, t.y, t.z], mat3_mul_vec(&r, [p.x, p.y, p.z])),
            v3::scale(n, 1.0 / v3::norm(n)),
        )
    }
}

pub(crate) struct FourBar {
    hinges: [Hinge; 4],
    drive_sign: f64,
}

impl FourBar {
    fn detect(model: &Model, drive: u32) -> Option<Self> {
        // 只为一个机架、四个转动副的平面四杆启用侧别检查。
        if model.entities.len() != 4 || model.constraints.len() != 5 {
            return None;
        }
        let ground = model.constraints.iter().find_map(|c| match c.kind {
            ConstraintKind::Fixed { a, .. } => Some(a),
            _ => None,
        })?;
        let drive_sign = match model.constraints.iter().find(|c| c.id == drive)?.kind {
            ConstraintKind::Revolute { a, .. } if a == ground => 1.0,
            ConstraintKind::Revolute { b, .. } if b == ground => -1.0,
            _ => return None,
        };
        let mut current = ground;
        let mut visited = Vec::new();
        let mut hinges = Vec::new();
        let mut previous = None;
        for i in 0..4 {
            if visited.contains(&current) {
                return None;
            }
            visited.push(current);
            let (cid, next, axis) = model.constraints.iter().find_map(|c| {
                if (i == 0 && c.id != drive) || Some(c.id) == previous {
                    return None;
                }
                match c.kind {
                    ConstraintKind::Revolute { a, b, a_axis, .. } if current == a => {
                        Some((c.id, b, a_axis))
                    }
                    ConstraintKind::Revolute { a, b, b_axis, .. } if current == b => {
                        Some((c.id, a, b_axis))
                    }
                    _ => None,
                }
            })?;
            hinges.push(Hinge {
                body: model.entities.iter().position(|e| e.id == current)?,
                axis,
            });
            current = next;
            previous = Some(cid);
        }
        if current != ground {
            return None;
        }
        let hinges: [Hinge; 4] = hinges.try_into().ok()?;
        Self::planar(hinges, &model.entities, drive_sign)
    }

    pub(crate) fn planar(hinges: [Hinge; 4], entities: &[Entity], drive_sign: f64) -> Option<Self> {
        let normal = hinges[0].world(entities).1;
        if hinges[1..]
            .iter()
            .any(|h| v3::norm(v3::cross(normal, h.world(entities).1)) > 1e-7)
        {
            return None;
        }
        Some(Self { hinges, drive_sign })
    }

    /// Parallel plates can share both hinge lines. A four-edge walk with
    /// zero-length links has no pair of circle intersections to distinguish.
    pub(crate) fn has_four_links(&self, entities: &[Entity], tolerance: f64) -> bool {
        let points = self.hinges.map(|h| h.world(entities));
        (0..4).all(|i| {
            let link = v3::sub(points[i].0, points[(i + 1) % 4].0);
            v3::norm(v3::cross(points[0].1, link)) > tolerance
        })
    }

    pub(crate) fn side(&self, entities: &[Entity], tolerance: f64) -> i8 {
        let [(_, n), (e, _), (f, _), (b, _)] = self.hinges.map(|h| h.world(entities));
        let normal = v3::cross(n, v3::sub(b, e));
        let distance = v3::dot(v3::sub(f, e), normal) / v3::norm(normal);
        if !distance.is_finite() || distance.abs() <= tolerance {
            0
        } else if distance > 0.0 {
            1
        } else {
            -1
        }
    }

    /// 只比较两端的侧别可能跨过两个死点之间无法闭合的角度区间。
    /// EB 是以 E、B 为圆心的两圆心距。它的极值仅出现在输入杆和机架共线处。
    /// 检查目标和扫过的极值，防止用大步“跳过”无解区，复杂度与圈数无关。
    pub(crate) fn crosses_toggle(&self, entities: &[Entity], delta: f64, tol: f64) -> bool {
        let [(a, n), (e, _), (f, _), (b, _)] = self.hinges.map(|h| h.world(entities));
        let planar = |u, v| v3::cross(n, v3::sub(u, v));
        let base = planar(b, a);
        let arm = planar(e, a);
        let length = v3::norm(base);
        let radius = v3::norm(arm);
        let link = v3::norm(planar(f, e));
        let output = v3::norm(planar(f, b));
        let min = (link - output).abs() + tol;
        let max = link + output - tol;
        let sweep = self.drive_sign * delta;
        let toward = libm::atan2(v3::dot(n, v3::cross(arm, base)), v3::dot(arm, base));
        let angle = if sweep < 0.0 { -toward } else { toward };
        let travel = sweep.abs();
        let closest = if angle < 0.0 { angle + TAU } else { angle };
        let farthest = angle + PI;
        let end = libm::hypot(
            length - radius * libm::cos(angle - travel),
            radius * libm::sin(angle - travel),
        );
        end <= min
            || end >= max
            || (travel >= closest && (length - radius).abs() <= min)
            || (travel >= farthest && length + radius >= max)
    }
}

fn unwrap(report: &SolveReport, previous: &BTreeMap<u32, f64>) -> BTreeMap<u32, f64> {
    report
        .diagnostics
        .joints
        .iter()
        .filter(|j| j.joint_kind == "revolute")
        .map(|j| {
            let angle = match previous.get(&j.constraint_id) {
                Some(&reference) => assembly::lift_near(j.value, reference),
                None => j.value,
            };
            (j.constraint_id, angle)
        })
        .collect()
}

struct State {
    report: SolveReport,
    /// 连续转角，同时是下一个候选步的局部坐标参考。
    phases: BTreeMap<u32, f64>,
    applied: f64,
    branch: Option<i8>,
    steps: u32,
    retries: u32,
}

impl State {
    fn finish(
        self,
        requested: f64,
        limit: Option<Limit>,
        stopped: Option<StopReason>,
    ) -> MotionReport {
        MotionReport {
            report: self.report,
            requested,
            applied: self.applied,
            limit,
            reached: stopped.is_none(),
            stopped,
            phases: self
                .phases
                .into_iter()
                .map(|(constraint_id, value)| JointPhase {
                    constraint_id,
                    value,
                })
                .collect(),
            branch: self.branch,
            steps: self.steps,
            retries: self.retries,
        }
    }

    fn accept(
        &mut self,
        report: SolveReport,
        next: f64,
        mechanism: Option<&FourBar>,
        tol: f64,
    ) -> Result<(), StopReason> {
        if report.outcome != SolveOutcome::Converged {
            return Err(StopReason::NotConverged);
        }
        if let Some(linkage) = mechanism {
            match linkage.side(&report.entities, tol) {
                0 => return Err(StopReason::Singular),
                side if Some(side) != self.branch => return Err(StopReason::BranchChange),
                _ => {}
            }
        }
        let phases = unwrap(&report, &self.phases);
        // 防止被动轴或大传动比输出轴一步跨过局部展开窗口。
        if phases
            .iter()
            .any(|(id, v)| (v - self.phases[id]).abs() > FRAC_PI_2 + tol)
            || report
                .diagnostics
                .joints
                .iter()
                .zip(&self.report.diagnostics.joints)
                .any(|(new, old)| {
                    new.joint_kind == "helical" && (new.value - old.value).abs() > FRAC_PI_2 + tol
                })
        {
            return Err(StopReason::PhaseJump);
        }
        self.phases = phases;
        self.report = report;
        self.applied = next;
        self.steps += 1;
        Ok(())
    }
}

fn drive_slot(c: &mut ConstraintKind) -> &mut Option<f64> {
    match c {
        ConstraintKind::Revolute { drive, .. } | ConstraintKind::Prismatic { drive, .. } => drive,
        _ => unreachable!(),
    }
}

/// 从当前装配姿态向绝对目标推进。先检查当前姿态，在受限的局部角区间内求解，
/// 不收敛、跳相或平面四杆换支时退回上一步并二分步长。到达预算即停止，
/// 每请求最多 1024 个名义子步、2048 次试探，每次试探最多 256 次 LM 迭代。
pub fn advance(request: &MotionRequest) -> Result<MotionReport, SolveError> {
    let (goal, limit) = request.target_and_limit()?;
    solver::validate(&request.model)?;
    let mut model = request.model.clone();
    let tol = model.params.tolerance;
    let index = model
        .constraints
        .iter()
        .position(|c| c.id == request.joint_id)
        .ok_or_else(|| invalid("所选驱动关节不存在。"))?;
    let max_step = match model.constraints[index].kind {
        ConstraintKind::Revolute { .. } => request.max_step.unwrap_or(PI / 180.0).min(FRAC_PI_2),
        ConstraintKind::Prismatic { .. } => request.max_step.unwrap_or(1.0),
        _ => return Err(invalid("仅支持驱动转动副或移动副。")),
    };

    // 取消上帧的主动目标，零次迭代只测量输入，禁止把坏种子投影到另一条分支。
    *drive_slot(&mut model.constraints[index].kind) = None;
    let mut previous = BTreeMap::new();
    for p in &request.phases {
        if !p.value.is_finite() || previous.insert(p.constraint_id, p.value).is_some() {
            return Err(invalid("连续相位必须有限，每个关节至多给出一次。"));
        }
    }
    let max_iterations = model.params.max_iterations;
    model.params.max_iterations = 0;
    let initial = assembly::solve_with_phases(&model, Some(&previous))?;
    model.params.max_iterations = max_iterations.min(256);
    let phases = unwrap(&initial, &previous);
    if !previous.is_empty()
        && (previous.len() != phases.len()
            || phases
                .iter()
                .any(|(id, v)| previous.get(id).map_or(true, |old| (v - old).abs() > tol)))
    {
        return Err(invalid("请同时回灌上一帧的位姿及全部转动副的连续相位。"));
    }
    let start = phases
        .get(&request.joint_id)
        .copied()
        .or_else(|| {
            initial
                .diagnostics
                .joints
                .iter()
                .find(|j| j.constraint_id == request.joint_id)
                .map(|j| j.value)
        })
        .ok_or_else(|| invalid("未找到驱动关节的测量值。"))?;
    let linkage = FourBar::detect(&model, request.joint_id);
    let mut state = State {
        branch: linkage
            .as_ref()
            .map(|link| link.side(&initial.entities, tol)),
        applied: start,
        report: initial,
        phases,
        steps: 0,
        retries: 0,
    };
    if state.report.outcome != SolveOutcome::Converged
        || request.min.is_some_and(|min| min - start > tol)
        || request.max.is_some_and(|max| start - max > tol)
    {
        return Ok(state.finish(request.target, limit, Some(StopReason::InitialPose)));
    }
    if state.branch == Some(0) {
        return Ok(state.finish(request.target, limit, Some(StopReason::Singular)));
    }

    let distance = goal - start;
    let count = libm::ceil(distance.abs() / max_step).max(1.0);
    if !distance.is_finite() || count > MAX_STEPS as f64 {
        return Ok(state.finish(request.target, limit, Some(StopReason::Budget)));
    }
    if linkage
        .as_ref()
        .is_some_and(|link| link.crosses_toggle(&state.report.entities, distance, tol))
    {
        return Ok(state.finish(request.target, limit, Some(StopReason::Singular)));
    }
    for step in 1..=count as u32 {
        let nominal = if step == count as u32 {
            goal
        } else {
            start + distance * (step as f64 / count)
        };
        let mut trial = nominal;
        let mut halvings = 0;
        loop {
            if state.steps + state.retries >= MAX_TRIALS {
                return Ok(state.finish(request.target, limit, Some(StopReason::Budget)));
            }
            *drive_slot(&mut model.constraints[index].kind) = Some(trial);
            model.entities.clone_from(&state.report.entities);
            let candidate = assembly::solve_with_phases(&model, Some(&state.phases))?;
            match state.accept(candidate, trial, linkage.as_ref(), tol) {
                Ok(()) if trial == nominal => break,
                Ok(()) => {
                    trial = nominal;
                    halvings = 0;
                }
                Err(reason) => {
                    state.retries += 1;
                    let half = state.applied + (trial - state.applied) * 0.5;
                    if halvings >= MAX_HALVINGS
                        || half == state.applied
                        || half == trial
                        || (trial - state.applied).abs() <= tol
                    {
                        return Ok(state.finish(request.target, limit, Some(reason)));
                    }
                    trial = half;
                    halvings += 1;
                }
            }
        }
    }
    Ok(state.finish(request.target, limit, None))
}
