//! Ansatz wasm 壳：wasm-bindgen，产出带 .d.ts 的 npm 包（wasm-pack）。
//!
//! 只做类型转换与错误映射，不含数学逻辑。
//!
//! ## 线程契约
//!
//! **单线程可用**：不启用 atomics/postMessage 线程化，不依赖
//! SharedArrayBuffer / COOP-COEP，任意页面（含 file://）与 Node 均可加载。
//!
//! ## JS API（与 ansatz-node 同名同签名，宿主可无痛切换）
//!
//! - `solve(model)`：结构化调用。`model` 为符合 schema/model.schema.json 的
//!   JS 对象，返回信封 `{ ok, result | error }`，**永不 throw**。
//! - `solveJson(modelJson: string): string`：字符串调用，返回与 FFI 完全
//!   相同的 JSON 信封字符串。
//! - `version(): string`。
//!
//! 结构化调用的 TypeScript 类型见 `types/ansatz.d.ts`（与 JSON Schema
//! 一一对应；wasm-pack 不会自动拷入 pkg，接入时按需复制并在 tsconfig
//! 里引用）。

use wasm_bindgen::prelude::*;

use ansatz_core::{
    incremental::{AssemblyInput, CompiledAssembly},
    motion::{advance as advance_core, MotionRequest},
    report::ReportEnvelope,
    tracking::{MotionSession as CoreSession, TrackingInput},
    SolveError,
};
use ansatz_core::{solve as solve_core, Envelope, Model};
use serde::Serialize;
use serde_wasm_bindgen::{from_value, Serializer};

fn envelope_to_js(envelope: &impl Serialize) -> JsValue {
    // Flattened diagnostic actions must be plain objects, and absent optional
    // values must be null, just like the JSON and native shells.
    envelope
        .serialize(&Serializer::json_compatible())
        .unwrap_or(JsValue::NULL)
}

fn envelope_json(envelope: &Envelope) -> String {
    serde_json::to_string(envelope).unwrap_or_else(|_| {
        r#"{"ok":false,"error":{"kind":"serialization","message":"internal serialization failure"}}"#
            .to_string()
    })
}

fn solve_envelope(model_json: &str) -> Envelope {
    let model: Model = match serde_json::from_str(model_json) {
        Ok(model) => model,
        Err(e) => return Envelope::error("invalid_json", &format!("输入不是合法的模型 JSON：{e}")),
    };
    match solve_core(&model) {
        Ok(report) => Envelope::ok(report),
        Err(e) => Envelope::from_solve_error(&e),
    }
}

/// 结构化求解：`model` 为 JS 对象（符合 model.schema.json），返回信封，永不 throw。
#[wasm_bindgen(js_name = solve)]
pub fn solve(model: &JsValue) -> JsValue {
    let model: Model = match from_value(model.clone()) {
        Ok(model) => model,
        Err(e) => {
            return envelope_to_js(&Envelope::error(
                "invalid_json",
                &format!("输入不符合模型 schema：{e}"),
            ))
        }
    };
    match solve_core(&model) {
        Ok(report) => envelope_to_js(&Envelope::ok(report)),
        Err(e) => envelope_to_js(&Envelope::from_solve_error(&e)),
    }
}

fn result_to_js<T: Serialize>(result: Result<T, SolveError>) -> JsValue {
    match result {
        Ok(report) => envelope_to_js(&ReportEnvelope::ok(report)),
        Err(e) => envelope_to_js(&Envelope::from_solve_error(&e)),
    }
}

/// Plan axial removals. A blocked prefix is a successful report with complete=false.
#[wasm_bindgen]
pub fn plan(request: &JsValue) -> JsValue {
    match from_value::<ansatz_planner::PlanInput>(request.clone()) {
        Ok(input) => result_to_js(ansatz_planner::plan(&input)),
        Err(e) => envelope_to_js(&Envelope::error("invalid_json", &e.to_string())),
    }
}

/// Evaluate an assembly sequence and return its reversible rigid-body frames.
#[wasm_bindgen]
pub fn sequence(request: &JsValue) -> JsValue {
    match from_value::<ansatz_motion::SequenceInput>(request.clone()) {
        Ok(input) => result_to_js(ansatz_motion::sequence(&input)),
        Err(e) => envelope_to_js(&Envelope::error("invalid_json", &e.to_string())),
    }
}

/// Drive one joint from an explicit pose and optional unwrapped phases.
#[wasm_bindgen]
pub fn advance(request: &JsValue) -> JsValue {
    match from_value::<MotionRequest>(request.clone()) {
        Ok(input) => result_to_js(advance_core(&input)),
        Err(e) => envelope_to_js(&Envelope::error("invalid_json", &e.to_string())),
    }
}

/// Owns a compiled assembly and its last successful component solutions.
#[wasm_bindgen]
pub struct AssemblySession {
    assembly: CompiledAssembly,
}

#[wasm_bindgen]
impl AssemblySession {
    /// Construction errors are structured JS errors. Call free() on disposal.
    #[wasm_bindgen(constructor)]
    pub fn new(request: &JsValue) -> Result<AssemblySession, JsValue> {
        let input: AssemblyInput = from_value(request.clone())
            .map_err(|e| envelope_to_js(&Envelope::error("invalid_json", &e.to_string())))?;
        let assembly = CompiledAssembly::compile(input)
            .map_err(|e| envelope_to_js(&Envelope::from_solve_error(&e)))?;
        Ok(Self { assembly })
    }

    pub fn snapshot(&self) -> JsValue {
        envelope_to_js(&ReportEnvelope::ok(self.assembly.snapshot()))
    }

    pub fn drive(&mut self, joint_id: u32, target: f64) -> JsValue {
        result_to_js(self.assembly.drive(joint_id, target))
    }
    #[wasm_bindgen(js_name = coordinateValue)]
    pub fn coordinate_value(&self, joint_id: u32, channel: &JsValue) -> JsValue {
        match from_value::<ansatz_core::incremental::Coordinate>(channel.clone()) {
            Ok(axis) => result_to_js(self.assembly.coordinate_value(joint_id, axis)),
            Err(e) => envelope_to_js(&Envelope::error("invalid_json", &e.to_string())),
        }
    }

    #[wasm_bindgen(js_name = driveCoordinate)]
    pub fn drive_coordinate(&mut self, joint_id: u32, channel: &JsValue, target: f64) -> JsValue {
        match from_value::<ansatz_core::incremental::Coordinate>(channel.clone()) {
            Ok(axis) => result_to_js(self.assembly.drive_coordinate(joint_id, axis, target)),
            Err(e) => envelope_to_js(&Envelope::error("invalid_json", &e.to_string())),
        }
    }
}

/// Unilateral contact motion. A blocked drive returns an ok envelope with
/// reached=false and can be followed by a reversal. Call free() when done.
#[wasm_bindgen]
pub struct ContactSession {
    session: ansatz_motion::contact::ContactSession,
}

// Direct struct decoding in serde-wasm-bindgen only visits declared keys.
// Untagged decoding buffers all keys (including nested ones) and preserves
// nonfinite JS numbers so optional limits cannot silently turn into null.
fn contact_input<T: serde::de::DeserializeOwned>(
    request: &JsValue,
) -> Result<T, serde_wasm_bindgen::Error> {
    #[derive(serde::Deserialize)]
    #[serde(untagged)]
    enum Input<T> {
        Valid(T),
        // Recover the field-specific serde error for malformed requests.
        Invalid(serde_json::Value),
    }
    match from_value(request.clone())? {
        Input::Valid(input) => Ok(input),
        Input::Invalid(value) => {
            serde_json::from_value(value).map_err(serde_wasm_bindgen::Error::new)
        }
    }
}

#[wasm_bindgen]
impl ContactSession {
    #[wasm_bindgen(constructor)]
    pub fn new(request: &JsValue) -> Result<ContactSession, JsValue> {
        let input = contact_input(request)
            .map_err(|e| envelope_to_js(&Envelope::error("invalid_json", &e.to_string())))?;
        let session = ansatz_motion::contact::ContactSession::compile(input)
            .map_err(|e| envelope_to_js(&Envelope::from_solve_error(&e)))?;
        Ok(Self { session })
    }

    pub fn snapshot(&self) -> JsValue {
        envelope_to_js(&ReportEnvelope::ok(self.session.snapshot()))
    }

    pub fn drive(&mut self, target: f64) -> JsValue {
        result_to_js(self.session.drive(target))
    }
}

/// Parallel-axis contact train. The driver uses absolute unwrapped radians.
#[wasm_bindgen]
pub struct RotarySession {
    session: ansatz_motion::rotary::RotarySession,
}

#[wasm_bindgen]
impl RotarySession {
    #[wasm_bindgen(constructor)]
    pub fn new(request: &JsValue) -> Result<RotarySession, JsValue> {
        let input = contact_input(request)
            .map_err(|e| envelope_to_js(&Envelope::error("invalid_json", &e.to_string())))?;
        let session = ansatz_motion::rotary::RotarySession::compile(input)
            .map_err(|e| envelope_to_js(&Envelope::from_solve_error(&e)))?;
        Ok(Self { session })
    }

    pub fn geometry(&self) -> JsValue {
        result_to_js(self.session.geometry())
    }

    pub fn snapshot(&self) -> JsValue {
        envelope_to_js(&ReportEnvelope::ok(self.session.snapshot()))
    }

    pub fn drive(&mut self, target: f64) -> JsValue {
        result_to_js(self.session.drive(target))
    }
}

/// A continuously guarded assembly. Meshes are decoded and indexed only once.
#[wasm_bindgen]
pub struct MeshMotionSession {
    session: ansatz_collision::mesh::MeshMotionSession,
}

#[wasm_bindgen]
impl MeshMotionSession {
    #[wasm_bindgen(constructor)]
    pub fn new(request: &JsValue, guard: &JsValue) -> Result<MeshMotionSession, JsValue> {
        let decode = |e: serde_wasm_bindgen::Error| {
            envelope_to_js(&Envelope::error("invalid_json", &e.to_string()))
        };
        let input = from_value(request.clone()).map_err(decode)?;
        // Preserve unknown keys (including mistyped exclusions). Direct
        // struct deserialization only visits known keys in serde-wasm-bindgen.
        let geometry = from_value::<serde_json::Value>(guard.clone())
            .and_then(|value| serde_json::from_value(value).map_err(serde_wasm_bindgen::Error::new))
            .map_err(decode)?;
        let session = ansatz_collision::mesh::MeshMotionSession::compile(input, geometry)
            .map_err(|e| envelope_to_js(&Envelope::from_solve_error(&e)))?;
        Ok(Self { session })
    }

    pub fn snapshot(&self) -> JsValue {
        envelope_to_js(&ReportEnvelope::ok(self.session.snapshot()))
    }

    /// Pass null for a scalar joint or the coordinate name for a multi-axis joint.
    pub fn drive(&mut self, joint_id: u32, channel: &JsValue, target: f64) -> JsValue {
        match from_value(channel.clone()) {
            Ok(axis) => result_to_js(self.session.drive(joint_id, axis, target)),
            Err(e) => envelope_to_js(&Envelope::error("invalid_json", &e.to_string())),
        }
    }
}

/// Continuous drive session. A stopped request still returns an ok envelope
/// with reached=false and the last accepted pose. Call free() when done.
#[wasm_bindgen]
pub struct MotionSession {
    session: CoreSession,
}

#[wasm_bindgen]
impl MotionSession {
    #[wasm_bindgen(constructor)]
    pub fn new(request: &JsValue) -> Result<MotionSession, JsValue> {
        let input: TrackingInput = from_value(request.clone())
            .map_err(|e| envelope_to_js(&Envelope::error("invalid_json", &e.to_string())))?;
        let session = CoreSession::compile(input)
            .map_err(|e| envelope_to_js(&Envelope::from_solve_error(&e)))?;
        Ok(Self { session })
    }

    pub fn snapshot(&self) -> JsValue {
        envelope_to_js(&ReportEnvelope::ok(self.session.snapshot()))
    }

    pub fn drive(&mut self, joint_id: u32, target: f64) -> JsValue {
        result_to_js(self.session.drive(joint_id, target))
    }
    #[wasm_bindgen(js_name = coordinateValue)]
    pub fn coordinate_value(&self, joint_id: u32, channel: &JsValue) -> JsValue {
        match from_value::<ansatz_core::incremental::Coordinate>(channel.clone()) {
            Ok(axis) => result_to_js(self.session.coordinate_value(joint_id, axis)),
            Err(e) => envelope_to_js(&Envelope::error("invalid_json", &e.to_string())),
        }
    }

    #[wasm_bindgen(js_name = driveCoordinate)]
    pub fn drive_coordinate(&mut self, joint_id: u32, channel: &JsValue, target: f64) -> JsValue {
        match from_value::<ansatz_core::incremental::Coordinate>(channel.clone()) {
            Ok(axis) => result_to_js(self.session.drive_coordinate(joint_id, axis, target)),
            Err(e) => envelope_to_js(&Envelope::error("invalid_json", &e.to_string())),
        }
    }

    /// Continuous cylinder/box guard on a grounded screw. The report contains
    /// the original request, the last accepted pose and an optional contact.
    #[wasm_bindgen(js_name = driveCoordinateGuarded)]
    pub fn drive_coordinate_guarded(
        &mut self,
        joint_id: u32,
        channel: &JsValue,
        target: f64,
        guard: &JsValue,
    ) -> JsValue {
        // serde-wasm-bindgen visits only declared fields when decoding a
        // struct directly. Preserve every key for deny_unknown_fields.
        let args = from_value(channel.clone()).and_then(|axis| {
            let value: serde_json::Value = from_value(guard.clone())?;
            serde_json::from_value(value)
                .map(|g| (axis, g))
                .map_err(serde_wasm_bindgen::Error::new)
        });
        match args {
            Ok((axis, geometry)) => result_to_js(ansatz_collision::drive_coordinate_guarded(
                &mut self.session,
                joint_id,
                axis,
                target,
                &geometry,
            )),
            Err(e) => envelope_to_js(&Envelope::error("invalid_json", &e.to_string())),
        }
    }

    #[wasm_bindgen(js_name = driveCoordinateTrace)]
    pub fn drive_coordinate_traced(
        &mut self,
        joint_id: u32,
        channel: &JsValue,
        target: f64,
    ) -> JsValue {
        match from_value::<ansatz_core::incremental::Coordinate>(channel.clone()) {
            Ok(axis) => result_to_js(self.session.drive_coordinate_traced(joint_id, axis, target)),
            Err(e) => envelope_to_js(&Envelope::error("invalid_json", &e.to_string())),
        }
    }

    #[wasm_bindgen(js_name = driveTrace)]
    pub fn drive_traced(&mut self, joint_id: u32, target: f64) -> JsValue {
        result_to_js(self.session.drive_traced(joint_id, target))
    }

    /// Discrete initialization on a new session, before any motion.
    #[wasm_bindgen(js_name = selectBranches)]
    pub fn select_branches(&mut self, joint_id: u32, signs: &JsValue) -> JsValue {
        match from_value::<Vec<i8>>(signs.clone()) {
            Ok(values) => result_to_js(self.session.select_branches(joint_id, &values)),
            Err(e) => envelope_to_js(&Envelope::error("invalid_json", &e.to_string())),
        }
    }
}

/// 字符串求解：与 FFI `ansatz_solve_json` 的 JSON 信封完全一致。
#[wasm_bindgen(js_name = solveJson)]
pub fn solve_json(model_json: &str) -> String {
    envelope_json(&solve_envelope(model_json))
}

/// 核心版本号。
#[wasm_bindgen(js_name = version)]
pub fn version() -> String {
    ansatz_core::VERSION.to_string()
}
