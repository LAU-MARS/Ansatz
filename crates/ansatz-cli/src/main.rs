//! Ansatz CLI 壳：stdin JSON → stdout JSON。
//!
//! 只做类型转换与错误映射，不含数学逻辑。规划、动作序列受阻时输出部分报告并退出 1。
//!
//! ## 退出码契约
//!
//! | 退出码 | 含义 | 输出位置 |
//! |--------|------|----------|
//! | 0 | `converged`：返回位形满足全部约束（可能仍有剩余自由度或冗余，见诊断） | 报告 JSON → stdout |
//! | 1 | 求解层失败（`inconsistent` / `not_converged`），完整诊断照常输出 | 报告 JSON → stdout |
//! | 2 | 工具错误（非法 JSON / 模型无效 / 能力未实现） | 错误 JSON → stderr |
//!
//! 「求解失败」与「工具错误」严格区分：前者是求解器对几何事实的陈述，
//! 消费方仍应读取 stdout 的诊断；后者是输入或环境问题。

use ansatz_core::{
    incremental::{AssemblyInput, CompiledAssembly, Coordinate, IncrementalReport},
    motion::{advance, MotionReport, MotionRequest},
    tracking::{MotionSession, TrackedPath, TrackedReport, TrackingInput},
};
use ansatz_core::{solve, Model, SolveError, SolveOutcome};
use ansatz_motion::{
    contact::{ContactInput, ContactReport, ContactSession},
    rotary::{RotaryGeometry, RotaryInput, RotaryReport, RotarySession},
    sequence, SequenceInput, SequenceReport,
};
use ansatz_planner::{plan, PlanInput, PlanReport};
use clap::{Parser, Subcommand, ValueEnum};
use std::io::{Read, Write};

#[derive(Parser)]
#[command(
    name = "ansatz-cli",
    version,
    about = "Ansatz 几何约束求解器 CLI：stdin JSON -> stdout JSON"
)]
struct Cli {
    #[command(subcommand)]
    command: Command,
}

#[derive(Subcommand)]
enum Command {
    /// 从 stdin 读取模型 JSON，求解并把报告 JSON 打到 stdout
    Solve,
    /// 按允许方向、阻挡件和工序依赖规划拆卸，受阻时输出已完成前缀
    Plan,
    /// 执行装拆动作，返回可逆播放的刚体轨迹
    Sequence,
    /// 接触驱动。无目标时输出初始状态。受阻后继续执行后续目标，最终退出 1
    Contact {
        /// 驱动关节的绝对位置，可重复指定，每个目标输出一行报告
        #[arg(long, allow_hyphen_values = true)]
        target: Vec<f64>,
    },
    /// 平行轴接触传动。无目标时输出快照，受阻后继续后续请求
    Rotary {
        /// 输入轴的绝对转角，单位为弧度，可跨多圈
        #[arg(long, allow_hyphen_values = true)]
        target: Vec<f64>,
        /// 仅输出局部轮廓、零件归属和啮合参数
        #[arg(long, conflicts_with = "target")]
        geometry: bool,
    },
    /// 从 stdin 读取 MotionRequest，沿连续路径推进一个关节
    Advance,
    /// 编译装配，按顺序执行零到多个 --drive ID[.COORDINATE]=TARGET 并逐行输出报告
    Incremental {
        #[arg(long, value_parser = parse_drive)]
        drive: Vec<DriveArg>,
    },
    /// 连续增量驱动。每个目标一行，首次受阻时返回最后合法姿态并退出 1
    Track {
        #[arg(long, required_unless_present = "snapshot", value_parser = parse_drive)]
        drive: Vec<DriveArg>,
        /// Compile, repair and verify travel without setting a drive.
        #[arg(long, conflicts_with_all=["drive","trace","branches"])]
        snapshot: bool,
        /// 输出每个目标的所有已接受子步及最终报告
        #[arg(long)]
        trace: bool,
        /// Initial spatial branch signs, ordered by circuit joint IDs
        #[arg(long, value_delimiter = ',', allow_hyphen_values = true)]
        branches: Option<Vec<i8>>,
    },
    /// 导出 JSON Schema（与 schema/ 目录下已提交契约比对，CI 防漂移）
    ExportSchema {
        /// 导出哪份契约
        #[arg(value_enum)]
        which: SchemaOutput,
    },
}

#[derive(Clone, Copy, ValueEnum)]
enum SchemaOutput {
    /// 输入模型契约（Model）
    Model,
    /// 输出报告契约（SolveReport，含 Diagnostics）
    SolveReport,
    MotionRequest,
    MotionReport,
    AssemblyInput,
    IncrementalReport,
    TrackingInput,
    TrackedReport,
    TrackedPath,
    PlanInput,
    PlanReport,
    SequenceInput,
    SequenceReport,
    ContactInput,
    ContactReport,
    RotaryInput,
    RotaryReport,
    RotaryGeometry,
}

fn main() {
    let cli = Cli::parse();
    let code = match cli.command {
        Command::Solve => cmd_solve(),
        Command::Plan => run_request(plan, |r| r.complete),
        Command::Sequence => run_request(sequence, |r| r.complete),
        Command::Contact { target } => cmd_contact(&target),
        Command::Rotary { target, geometry } => cmd_rotary(&target, geometry),
        Command::Advance => cmd_advance(),
        Command::Incremental { drive } => cmd_incremental(&drive),
        Command::Track {
            drive,
            snapshot: _,
            trace,
            branches,
        } => cmd_track(&drive, trace, branches.as_deref()),
        Command::ExportSchema { which } => cmd_export_schema(which),
    };
    std::process::exit(code);
}

type DriveArg = (u32, Option<Coordinate>, f64);

fn parse_drive(value: &str) -> Result<DriveArg, String> {
    let (id, target) = value
        .split_once('=')
        .ok_or("expected ID[.COORDINATE]=TARGET")?;
    let (id, channel) = if let Some((id, name)) = id.split_once('.') {
        let axis = serde_json::from_value::<Coordinate>(serde_json::Value::String(name.into()))
            .map_err(|e| e.to_string())?;
        (id, Some(axis))
    } else {
        (id, None)
    };
    Ok((
        id.parse().map_err(|_| "invalid joint id")?,
        channel,
        target.parse().map_err(|_| "invalid target")?,
    ))
}

fn request<T: serde::de::DeserializeOwned>() -> Result<T, i32> {
    let mut input = String::new();
    std::io::stdin()
        .read_to_string(&mut input)
        .map_err(|e| tool_error("io_error", &e.to_string()))?;
    serde_json::from_str(&input).map_err(|e| tool_error("invalid_json", &e.to_string()))
}

fn emit(report: &impl serde::Serialize, success: bool) -> i32 {
    match serde_json::to_string(report) {
        Ok(json) => match writeln!(std::io::stdout(), "{json}") {
            Ok(()) => i32::from(!success),
            Err(e) => tool_error("io_error", &e.to_string()),
        },
        Err(e) => tool_error("serialization", &e.to_string()),
    }
}

fn run_request<I: serde::de::DeserializeOwned, O: serde::Serialize>(
    run: fn(&I) -> Result<O, SolveError>,
    success: fn(&O) -> bool,
) -> i32 {
    let input = match request::<I>() {
        Ok(r) => r,
        Err(code) => return code,
    };
    match run(&input) {
        Ok(r) => emit(&r, success(&r)),
        Err(e) => tool_error(e.kind_name(), &e.human_message()),
    }
}

fn cmd_advance() -> i32 {
    run_request(advance, |r| {
        r.reached && r.report.outcome == SolveOutcome::Converged
    })
}

fn cmd_contact(targets: &[f64]) -> i32 {
    let input = match request::<ContactInput>() {
        Ok(input) => input,
        Err(code) => return code,
    };
    let mut session = match ContactSession::compile(input) {
        Ok(session) => session,
        Err(e) => return tool_error(e.kind_name(), &e.human_message()),
    };
    if targets.is_empty() {
        return emit(&session.snapshot(), true);
    }
    emit_drives(targets, |q| session.drive(q), |r| r.reached)
}

fn cmd_rotary(targets: &[f64], geometry: bool) -> i32 {
    let input = match request::<RotaryInput>() {
        Ok(input) => input,
        Err(code) => return code,
    };
    let mut session = match RotarySession::compile(input) {
        Ok(session) => session,
        Err(e) => return tool_error(e.kind_name(), &e.human_message()),
    };
    if geometry {
        return match session.geometry() {
            Ok(report) => emit(&report, true),
            Err(e) => tool_error(e.kind_name(), &e.human_message()),
        };
    }
    if targets.is_empty() {
        return emit(&session.snapshot(), true);
    }
    emit_drives(targets, |q| session.drive(q), |r| r.reached)
}

fn emit_drives<T: serde::Serialize>(
    targets: &[f64],
    mut drive: impl FnMut(f64) -> Result<T, SolveError>,
    reached: impl Fn(&T) -> bool,
) -> i32 {
    let mut status = 0;
    for &target in targets {
        let report = match drive(target) {
            Ok(report) => report,
            Err(e) => return tool_error(e.kind_name(), &e.human_message()),
        };
        match emit(&report, reached(&report)) {
            0 => {}
            1 => status = 1, // Later targets may reverse away from a stop.
            code => return code,
        }
    }
    status
}

fn cmd_incremental(drives: &[DriveArg]) -> i32 {
    let input = match request::<AssemblyInput>() {
        Ok(r) => r,
        Err(code) => return code,
    };
    let mut session = match CompiledAssembly::compile(input) {
        Ok(s) => s,
        Err(e) => return tool_error(e.kind_name(), &e.human_message()),
    };
    let initial = session.snapshot();
    if drives.is_empty() || initial.outcome != SolveOutcome::Converged {
        return emit(&initial, initial.outcome == SolveOutcome::Converged);
    }
    for &(id, channel, target) in drives {
        let response = match channel {
            None => session.drive(id, target),
            Some(c) => session.drive_coordinate(id, c, target),
        };
        let code = match response {
            Ok(r) => emit(&r, r.outcome == SolveOutcome::Converged),
            Err(e) => tool_error(e.kind_name(), &e.human_message()),
        };
        if code != 0 {
            return code;
        }
    }
    0
}

fn cmd_track(drives: &[DriveArg], trace: bool, branches: Option<&[i8]>) -> i32 {
    let input = match request::<TrackingInput>() {
        Ok(r) => r,
        Err(code) => return code,
    };
    let mut session = match MotionSession::compile(input) {
        Ok(s) => s,
        Err(e) => return tool_error(e.kind_name(), &e.human_message()),
    };
    if drives.is_empty() {
        return emit(&session.snapshot(), true);
    }
    if let Some(signs) = branches {
        if let Err(e) = session.select_branches(drives[0].0, signs) {
            return tool_error(e.kind_name(), &e.human_message());
        }
    }
    for &(id, channel, target) in drives {
        let code = if trace {
            match channel {
                None => session.drive_traced(id, target),
                Some(c) => session.drive_coordinate_traced(id, c, target),
            }
            .map(|p| emit(&p, p.result.reached))
        } else {
            match channel {
                None => session.drive(id, target),
                Some(c) => session.drive_coordinate(id, c, target),
            }
            .map(|r| emit(&r, r.reached))
        };
        match code {
            Ok(0) => {}
            Ok(code) => return code,
            Err(e) => return tool_error(e.kind_name(), &e.human_message()),
        }
    }
    0
}

fn cmd_solve() -> i32 {
    let mut input = String::new();
    if let Err(e) = std::io::stdin().read_to_string(&mut input) {
        return tool_error("io_error", &format!("读取 stdin 失败：{e}"));
    }
    let model: Model = match serde_json::from_str(&input) {
        Ok(model) => model,
        Err(e) => {
            return tool_error(
                "invalid_json",
                &format!("输入不是合法的模型 JSON（应符合 schema/model.schema.json）：{e}"),
            )
        }
    };
    match solve(&model) {
        Ok(report) => {
            match serde_json::to_string_pretty(&report) {
                Ok(json) => {
                    // stdout 可能被消费方管道化，写完后立刻冲刷
                    let _ = writeln!(std::io::stdout(), "{json}");
                }
                Err(e) => return tool_error("serialization", &format!("报告序列化失败：{e}")),
            }
            match report.outcome {
                SolveOutcome::Converged => 0,
                _ => 1,
            }
        }
        Err(e) => tool_error(solve_error_kind(&e), &e.human_message()),
    }
}

fn solve_error_kind(e: &SolveError) -> &'static str {
    e.kind_name()
}

fn tool_error(kind: &str, message: &str) -> i32 {
    // 工具错误写 stderr，与 stdout 的求解报告彻底分离
    let payload = serde_json::json!({ "kind": kind, "message": message });
    let _ = writeln!(std::io::stderr(), "{payload}");
    2
}

fn cmd_export_schema(which: SchemaOutput) -> i32 {
    let schema_json = match which {
        SchemaOutput::PlanInput => serde_json::to_string_pretty(&schemars::schema_for!(PlanInput)),
        SchemaOutput::PlanReport => {
            serde_json::to_string_pretty(&schemars::schema_for!(PlanReport))
        }
        SchemaOutput::SequenceInput => {
            serde_json::to_string_pretty(&schemars::schema_for!(SequenceInput))
        }
        SchemaOutput::SequenceReport => {
            serde_json::to_string_pretty(&schemars::schema_for!(SequenceReport))
        }
        SchemaOutput::ContactInput => {
            serde_json::to_string_pretty(&schemars::schema_for!(ContactInput))
        }
        SchemaOutput::ContactReport => {
            serde_json::to_string_pretty(&schemars::schema_for!(ContactReport))
        }
        SchemaOutput::RotaryInput => {
            serde_json::to_string_pretty(&schemars::schema_for!(RotaryInput))
        }
        SchemaOutput::RotaryReport => {
            serde_json::to_string_pretty(&schemars::schema_for!(RotaryReport))
        }
        SchemaOutput::RotaryGeometry => {
            serde_json::to_string_pretty(&schemars::schema_for!(RotaryGeometry))
        }
        SchemaOutput::MotionRequest => {
            serde_json::to_string_pretty(&schemars::schema_for!(MotionRequest))
        }
        SchemaOutput::MotionReport => {
            serde_json::to_string_pretty(&schemars::schema_for!(MotionReport))
        }
        SchemaOutput::AssemblyInput => {
            serde_json::to_string_pretty(&schemars::schema_for!(AssemblyInput))
        }
        SchemaOutput::IncrementalReport => {
            serde_json::to_string_pretty(&schemars::schema_for!(IncrementalReport))
        }
        SchemaOutput::TrackingInput => {
            serde_json::to_string_pretty(&schemars::schema_for!(TrackingInput))
        }
        SchemaOutput::TrackedReport => {
            serde_json::to_string_pretty(&schemars::schema_for!(TrackedReport))
        }
        SchemaOutput::TrackedPath => {
            serde_json::to_string_pretty(&schemars::schema_for!(TrackedPath))
        }
        SchemaOutput::Model => serde_json::to_string_pretty(&schemars::schema_for!(Model)),
        SchemaOutput::SolveReport => {
            serde_json::to_string_pretty(&schemars::schema_for!(ansatz_core::SolveReport))
        }
    };
    match schema_json {
        Ok(json) => {
            println!("{json}");
            0
        }
        Err(e) => tool_error("serialization", &format!("Schema 序列化失败：{e}")),
    }
}
