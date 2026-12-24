//! Headless replay of a guarded drive sequence. Read one JSON request from stdin.
use ansatz_collision::mesh::{MeshGuard, MeshMotionSession};
use ansatz_core::{incremental::Coordinate, tracking::TrackingInput};
use serde::Deserialize;
use std::io;

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Request {
    input: TrackingInput,
    guard: MeshGuard,
    driver: u32,
    channel: Option<Coordinate>,
    targets: Vec<f64>,
}

fn main() -> Result<(), String> {
    let request: Request =
        serde_json::from_reader(io::stdin().lock()).map_err(|e| e.to_string())?;
    let mut session =
        MeshMotionSession::compile(request.input, request.guard).map_err(|e| format!("{e:?}"))?;
    let mut results = Vec::new();
    for target in request.targets {
        let report = session
            .drive(request.driver, request.channel, target)
            .map_err(|e| format!("{e:?}"))?;
        results.push(report);
    }
    serde_json::to_writer(io::stdout().lock(), &results).map_err(|e| e.to_string())
}
