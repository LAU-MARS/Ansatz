/**
 * Ansatz 结构化 API 的 TypeScript 类型（与 schema/*.schema.json 契约一一对应）。
 *
 * wasm-pack 生成的 ansatz_wasm.d.ts 对 JsValue 参数只能标 any；
 * 接入方在 tsconfig 中引用本文件即可获得完整类型：
 *
 *   import type { AnsatzModel, SolveEnvelope } from 'ansatz-wasm/types/ansatz';
 *   import { solve } from 'ansatz-wasm';
 *   const env: SolveEnvelope = solve(model as AnsatzModel);
 */

export type EntityId = number;

export interface Point2 {
  x: number;
  y: number;
}

export interface Vec3 {
  x: number;
  y: number;
  z: number;
}

/** JSON 旋转向量 v = θ·û（并非全局唯一）；求解更新使用 SO(3) 三维局部切空间。 */
export interface Rotation3 {
  vector: [number, number, number];
}

export interface Pose3 {
  translation: Vec3;
  rotation: Rotation3;
}

/** 体坐标系平面：过 origin、法向 normal（不必单位化）。 */
export interface Plane3 {
  origin: Vec3;
  normal: Vec3;
}

/** 体坐标系轴：过 origin、方向 direction（不必单位化）。 */
export interface Axis3 {
  origin: Vec3;
  direction: Vec3;
}

export type Geometry =
  | { type: 'point2'; x: number; y: number }
  | { type: 'line2'; start: Point2; end: Point2 }
  | { type: 'circle2'; center: Point2; radius: number }
  | {
      type: 'arc2';
      center: Point2;
      radius: number;
      start_angle: number;
      end_angle: number;
    }
  | { type: 'rigid3'; pose: Pose3 };

export interface Entity {
  id: EntityId;
  geometry: Geometry;
}

/** 预留草图选择器。当前求解路径会拒绝尚未实现的子元素语义。 */
export type SubElement = 'start' | 'end' | 'center' | 'midpoint';
type SubPair = { a_sub?: SubElement; b_sub?: SubElement };

/** 数值输入必须有限；方向/法向必须非零，求解时归一化。 */
export type ConstraintKind =
  | ({ type: 'coincident'; a: EntityId; b: EntityId } & SubPair)
  | ({ type: 'collinear'; a: EntityId; b: EntityId; c: EntityId; c_sub?: SubElement } & SubPair)
  | ({ type: 'horizontal' | 'vertical'; a: EntityId; b?: EntityId | null } & SubPair)
  | { type: 'equal'; a: EntityId; b: EntityId }
  | { type: 'radius'; a: EntityId; value: number }
  | { type: 'parallel'; a: EntityId; b: EntityId }
  | { type: 'perpendicular'; a: EntityId; b: EntityId }
  | { type: 'tangent'; a: EntityId; b: EntityId }
  | {
      type: 'distance';
      a: EntityId;
      /** 2D：null 表示到原点；3D：必须是另一个 rigid3。 */
      b: EntityId | null;
      /** 零距离表示重合：2D 原点锁定消 2 DOF，3D 锚点重合消 3 DOF。负距离是冲突。 */
      value: number;
      a_anchor?: Vec3;
      b_anchor?: Vec3;
      a_sub?: SubElement;
      b_sub?: SubElement;
    }
  | {
      type: 'angle';
      a: EntityId;
      b: EntityId | null;
      /** 弧度，3D 下取 [0, π]；按真实弧度容差检查，精确 0/π 各消 2 个旋转 DOF。 */
      value: number;
      /** 3D 必须提供两方向；长度不改变夹角语义。 */
      a_dir?: Vec3;
      b_dir?: Vec3;
    }
  | ({ type: 'symmetric'; a: EntityId; b: EntityId; about: EntityId; about_sub?: SubElement } & SubPair)
  | { type: 'fixed'; a: EntityId; sub?: SubElement }
  | { type: 'mate'; a: EntityId; b: EntityId; a_plane: Plane3; b_plane: Plane3 }
  /** 同轴要求两轴共线且同向；反向轴不满足。 */
  | { type: 'coaxial'; a: EntityId; b: EntityId; a_axis: Axis3; b_axis: Axis3 }
  | {
      /**
       * 转动副。关节角 θ = 从 R_a·a_ref 绕 a 轴转到 R_b·b_ref 的有向角（主值）；
       * 只依赖位姿。drive 是 θ 的绝对目标（弧度），有限巨大值亦按 2π 有界折回。
       */
      type: 'revolute';
      a: EntityId;
      b: EntityId;
      a_axis: Axis3;
      b_axis: Axis3;
      offset?: number;
      a_ref?: Vec3;
      b_ref?: Vec3;
      drive?: number;
    }
  | {
      type: 'cylindrical';
      a: EntityId;
      b: EntityId;
      a_axis: Axis3;
      b_axis: Axis3;
      a_ref?: Vec3;
      b_ref?: Vec3;
    }
  | {
      /** 螺旋副。lead 为每正转一圈的有符号轴向位移，必须有限且非零。
       * rotation（连续弧度）与 slide（模型长度）驱动同一自由度，后一次替换前一次。 */
      type: 'helical';
      a: EntityId;
      b: EntityId;
      a_axis: Axis3;
      b_axis: Axis3;
      a_ref?: Vec3;
      b_ref?: Vec3;
      lead: number;
    }
  | {
      /**
       * 移动副，消 5 留 1。δ = (b 轴原点 − a 轴原点)·(a 轴方向)；drive 是 δ 的绝对目标。
       * a_ref、b_ref、roll 必须一起提供；全部缺省选确定性参考并锁零滚转，不退化为圆柱副。
       */
      type: 'prismatic';
      a: EntityId;
      b: EntityId;
      a_axis: Axis3;
      b_axis: Axis3;
      a_ref?: Vec3;
      b_ref?: Vec3;
      roll?: number;
      drive?: number;
    }
  | { type: 'spherical'; a: EntityId; b: EntityId; a_point: Vec3; b_point: Vec3 }
  | {
      /** θ_b − ratio·θ_a 按 2π 折回；joint_a/joint_b 是两个不同 revolute 约束的 id。 */
      type: 'transmission';
      joint_a: number;
      joint_b: number;
      ratio: number;
    };

export interface Constraint {
  id: number;
  kind: ConstraintKind;
  label?: string;
}

export interface SolveParams {
  /** 有限正数；长度残差和真实弧度误差的绝对容差。@default 1e-9 */
  tolerance?: number;
  /** @default 100 */
  max_iterations?: number;
}

export interface AnsatzModel {
  entities: Entity[];
  constraints: Constraint[];
  params?: SolveParams;
}

/**
 * 只描述返回位形是否满足约束。欠约束（dof_remaining > 0）与冗余
 * （redundant_constraints 非空）是正交事实，见 Diagnostics。
 * inconsistent 需要直接矛盾证明；非线性驻点的未满足模型仍为 not_converged。
 */
export type SolveOutcome = 'converged' | 'inconsistent' | 'not_converged';

export interface ConstraintGroup {
  constraint_ids: number[];
  human_message: string;
}

export interface ConstraintResidual {
  constraint_id: number;
  residual: number;
  human_message: string;
}

export interface JointState {
  constraint_id: number;
  joint_kind: 'revolute' | 'cylindrical' | 'prismatic' | 'helical';
  /** helical 为含完整圈数的连续转角（弧度）。 */
  value: number;
  human_message: string;
}

export type Suggestion =
  | { action: 'remove_constraint'; id: number; human_message: string }
  | { action: 'relax_constraint'; id: number; human_message: string }
  | { action: 'add_constraint'; dof_remaining: number; human_message: string };

export interface Diagnostics {
  dof_total: number;
  /** 自由参数数减列均衡后局部雅可比 rank；为返回位姿处的一阶局部信息。 */
  dof_remaining: number;
  iterations: number;
  /** 直接可证矛盾组（负距离/固定体不满足/同锚点容差区间不交）；非空 ⇔ inconsistent。 */
  conflicts: ConstraintGroup[];
  /** 满足位姿处的一阶冗余组（与书写顺序无关），不证明删除后全局非线性解集不变。 */
  redundant_constraints: ConstraintGroup[];
  residuals: ConstraintResidual[];
  max_residual: ConstraintResidual | null;
  suggestions: Suggestion[];
  joints: JointState[];
  /** 3D：平移/旋转列组均衡后的局部雅可比 σ_max/σ_min(非零)。 */
  jacobian_condition_estimate: number | null;
}

export interface SolveReport {
  outcome: SolveOutcome;
  entities: Entity[];
  diagnostics: Diagnostics;
}

export interface ErrorPayload {
  /** unknown_entity / unsupported_constraint / invalid_model / invalid_json / ... */
  kind: string;
  message: string;
}

/** solve / solveJson 的统一信封：成功 { ok: true, result }，失败 { ok: false, error }。 */
export type ReportEnvelope<T> =
  | { ok: true; result: T }
  | { ok: false; error: ErrorPayload };

export type SolveEnvelope = ReportEnvelope<SolveReport>;
export interface JointPhase { constraint_id: number; value: number }
export interface MotionRequest {
  model: AnsatzModel;
  joint_id: number;
  target: number;
  min?: number | null;
  max?: number | null;
  max_step?: number | null;
  phases?: JointPhase[];
}
export interface MotionReport {
  report: SolveReport;
  requested: number;
  applied: number;
  limit: 'min' | 'max' | null;
  reached: boolean;
  stopped: 'initial_pose' | 'branch_change' | 'singular' | 'phase_jump' | 'not_converged' | 'budget' | null;
  phases: JointPhase[];
  branch: -1 | 0 | 1 | null;
  steps: number;
  retries: number;
}
export interface AssemblyInput {
  model: AnsatzModel;
  welds?: [EntityId, EntityId][];
}
export type Coordinate = 'rotation' | 'slide' | 'u' | 'v' | 'rx' | 'ry' | 'rz';
export interface CoordinateState {
  joint_id: number;
  coordinate: Coordinate;
  value: number;
  target: number;
}
export interface IncrementalReport {
  dof_with_locks?: number;
  coordinates?: CoordinateState[];
  outcome: SolveOutcome;
  entities: Entity[];
  joints: JointState[];
  dof_remaining: number;
  max_residual: number;
  stats: {
    rigid_groups: number;
    components: number;
    tree_components: number;
    solved_components: number;
    reused_components: number;
    propagated_joints: number;
    iterations: number;
    affected_components: number[];
    affected_entities: EntityId[];
  };
}
export type MotionEnvelope = ReportEnvelope<MotionReport>;
export type IncrementalEnvelope = ReportEnvelope<IncrementalReport>;
export interface TrackingInput extends AssemblyInput {
  limits?: { joint_id: number; coordinate?: 'slide' | 'rotation'; min?: number | null; max?: number | null }[];
}
export interface BranchState {
  kind: 'spherical_4r' | 'rssr' | 'rccr';
  joints: [number, number, number, number];
  side: -1 | 0 | 1;
  margin: number;
}
export interface DriveProbe {
  joint_id: number;
  coordinate?: Coordinate;
  instantaneous_only: boolean;
  dof_without_drive: number;
  rank_without_drive: number;
  dof_with_drive: number;
  rank_with_drive: number;
  alternative_joint?: number;
  alternative_coordinate?: Coordinate;
  rank_with_alternative?: number;
}
export interface TrackedReport {
  coordinate?: Coordinate;
  report: IncrementalReport;
  requested: number;
  applied: number;
  reached: boolean;
  stopped: 'joint_limit' | 'collision' | 'locked_coordinate' | 'singular' | 'branch_change' | 'step_too_large' | 'not_converged' | 'budget' | null;
  blocking_joint: number | null;
  blocking_coordinate?: 'slide' | 'rotation';
  drive_probe?: DriveProbe;
  axial_lock_path?: number[];
  slider_circuit?: [number, number, number, number];
  reversal_seeds?: number;
  mobility_changes?: [number, number, number][];
  steps: number;
  retries: number;
  max_rotation: number;
  phases: JointPhase[];
  branches: BranchState[];
}
export interface TrackedPath {
  result: TrackedReport;
  frames: { applied: number; report: IncrementalReport; branches: BranchState[] }[];
}
export type TrackedEnvelope = ReportEnvelope<TrackedReport>;
/** Cylinder on a grounded +Y screw against a stationary world box. */
export interface ScrewGuard {
  moving: EntityId;
  obstacle: EntityId;
  center: [number, number, number];
  half_extents: [number, number, number];
  radius: number;
  length: number;
  /** World Y of the lower end at slide = 0. */
  front: number;
}
export interface CollisionContact {
  moving: EntityId;
  obstacle: EntityId;
  /** Fraction of the limit-clipped drive, in [0, 1]. */
  toi: number;
  point: [number, number, number];
  normal: [number, number, number];
}
export type GuardedEnvelope = ReportEnvelope<{ motion: TrackedReport; contact: CollisionContact | null }>;
/** Body-local, flat xyz coordinates and zero-based index triples. */
export interface MeshGuard {
  meshes: { entity: EntityId; positions: number[]; indices: number[] }[];
  /** Persistent intentional pair exclusions, in addition to welded groups. */
  exclude?: [EntityId, EntityId][];
  clearance: number;
}
export interface MeshContact {
  pair: [EntityId, EntityId];
  triangles: [number, number];
  /** World-space witness midpoint and direction from the first body to the second. */
  point: [number, number, number];
  normal: [number, number, number];
  gap: number;
}
export type MeshEnvelope = ReportEnvelope<{
  motion: TrackedReport;
  contact: MeshContact | null;
  stats: { pairs: number; excluded: number; candidates: number; triangle_tests: number };
}>;
export type TrackedPathEnvelope = ReportEnvelope<TrackedPath>;

/** ContactSession drives one grounded prismatic joint. Boxes are body-local. */
export interface ContactInput {
  assembly: TrackingInput;
  driver: number;
  boxes: {
    entity: EntityId;
    center: [number, number, number];
    half_extents: [number, number, number];
  }[];
  exclude?: [EntityId, EntityId][];
}
export interface ContactReport {
  report: IncrementalReport;
  requested: number;
  applied: number;
  reached: boolean;
  stopped: 'blocked' | 'joint_limit' | 'budget' | 'not_converged' | null;
  blocking_joint: number | null;
  blocking_pair: [EntityId, EntityId] | null;
  contacts: {
    pair: [EntityId, EntityId];
    point: [number, number, number];
    normal: [number, number, number];
    gap: number;
  }[];
  followers: { joint_id: number; before: number; after: number }[];
  events: { pair: [EntityId, EntityId]; at: number; kind: 'engage' | 'release' }[];
  steps: number;
}
export type ContactEnvelope = ReportEnvelope<ContactReport>;

/** Angles are unwrapped radians. All lengths share the gear module's unit. */
export interface SpurGear {
  teeth: number;
  module: number;
  pressure_angle: number;
  thinning: number;
}
export type RotaryLoad =
  | { type: 'cam'; z: number; width: number;
      cam: { radius: number; eccentricity: number; roller_radius: number; offset: number };
      return_mode: 'preloaded' | 'free'; max_lift?: number | null }
  | { type: 'ratchet'; z: number; width: number;
      ratchet: { teeth: number; root_radius: number; tip_radius: number } };
export interface RotaryInput {
  shafts: { body: EntityId; center: [number, number] }[];
  stages: { pinion: SpurGear; wheel: SpurGear; z: number; width: number }[];
  initial?: number;
  load?: RotaryLoad | null;
}
export interface RotaryGeometry {
  parts: {
    id: number;
    body: EntityId;
    kind: 'gear' | 'cam' | 'roller' | 'ratchet' | 'pawl';
    z: number;
    width: number;
    outline: [number, number][];
    pitch_radius: number | null;
    teeth: number | null;
  }[];
  meshes: {
    pair: [number, number];
    contact_ratio: number;
    backlash: number;
    working_pressure_angle: number;
  }[];
}
export interface RotaryReport {
  requested: number;
  applied: number;
  reached: boolean;
  stopped: 'locked' | 'joint_limit' | 'budget' | null;
  blocking_pair: [number, number] | null;
  poses: { body: EntityId; center: [number, number]; angle: number; lift: number | null }[];
  contacts: {
    pair: [number, number];
    point: [number, number, number];
    normal: [number, number];
    gap: number;
    teeth: [number, number] | null;
    kind: 'flank' | 'cam' | 'ramp' | 'lock';
  }[];
  events: {
    kind: 'engage' | 'release' | 'drop' | 'lock' | 'limit';
    pair: [number, number];
    at: number;
  }[];
  report: IncrementalReport;
}
export type RotaryEnvelope = ReportEnvelope<RotaryReport>;
export type RotaryGeometryEnvelope = ReportEnvelope<RotaryGeometry>;

/** plan() 按初始装配的世界坐标轴逐件拆出，完成一步后移除该零件。 */
export type PlanAxis = [1 | -1, 0, 0] | [0, 1 | -1, 0] | [0, 0, 1 | -1];
export interface PlanDirection {
  axis: PlanAxis;
  /** 缺省或 null 使用包围盒检查。显式数组完整替代检查，[] 由宿主声明畅通。 */
  blockers?: EntityId[] | null;
  /** 从装配位置到整个零件退出初始装配包围盒的行程，可显式加长。 */
  distance?: number | null;
}
export interface PlanPart {
  id: EntityId;
  min: [number, number, number];
  max: [number, number, number];
  fixed?: boolean;
  after?: EntityId[];
  /** 缺省或空数组允许六个方向。 */
  directions?: PlanDirection[];
}
export interface PlanInput {
  parts: PlanPart[];
  /** 拆出后与初始装配包围盒的轴向间距。 */
  clearance: number;
}
export type PlanSource = 'swept_aabb' | 'host';
export interface PlanStep {
  id: EntityId;
  axis: PlanAxis;
  distance: number;
  offset: [number, number, number];
  source: PlanSource;
}
export interface BlockedPart {
  id: EntityId;
  after: EntityId[];
  directions: { axis: PlanAxis; source: PlanSource; blockers: EntityId[] }[];
}
export interface PlanReport {
  complete: boolean;
  steps: PlanStep[];
  blocked: BlockedPart[];
}
export type PlanEnvelope = ReportEnvelope<PlanReport>;

/** sequence() 只在 drive 段求解。release 在帧边界移除约束，translate 平移已脱离的零件。 */
export type SequenceStep =
  | { action: 'drive'; joint_id: number; coordinate?: Coordinate | null; target: number; duration_ms: number }
  | { action: 'release'; constraints: number[] }
  | { action: 'translate'; id: EntityId; offset: [number, number, number]; duration_ms: number };
export interface SequenceInput {
  model: AnsatzModel;
  limits?: TrackingInput['limits'];
  steps: SequenceStep[];
}
export interface BodyPose {
  id: EntityId;
  translation: [number, number, number];
  /** 世界坐标系绝对旋转向量，弧度。 */
  rotation: [number, number, number];
}
export interface SequenceFrame {
  /** 段内归一化时间，使用 SLERP 插值相邻姿态。 */
  t: number;
  /** 当前段中改变的零件，未列出的保持位置。 */
  poses: BodyPose[];
}
export interface SequenceSegment {
  step: number;
  duration_ms: number;
  frames: SequenceFrame[];
  max_residual: number | null;
}
export interface BlockedStep {
  step: number;
  constraints: number[];
  stopped: TrackedReport['stopped'];
  blocking_joint: number | null;
}
export interface SequenceReport {
  complete: boolean;
  /** 仅包含已完成的操作。装入时倒序播放段和帧。 */
  segments: SequenceSegment[];
  blocked: BlockedStep | null;
  final_poses: BodyPose[];
}
export type SequenceEnvelope = ReportEnvelope<SequenceReport>;
