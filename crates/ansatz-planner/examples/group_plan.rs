//! Experimental group planner. JSON in and out, exit 0 complete, 1 blocked, 2 invalid.
use ansatz_planner::groups::{plan_groups, GroupInput};
use serde_json::json;
use std::{io, process::ExitCode};

fn main() -> ExitCode {
    let request: GroupInput = match serde_json::from_reader(io::stdin().lock()) {
        Ok(input) => input,
        Err(error) => {
            eprintln!(
                "{}",
                json!({"kind":"invalid_json", "message":error.to_string()})
            );
            return ExitCode::from(2);
        }
    };
    match plan_groups(&request) {
        Ok(report) => {
            println!("{}", json!(report));
            ExitCode::from(u8::from(!report.complete))
        }
        Err(error) => {
            eprintln!(
                "{}",
                json!({"kind":error.kind_name(), "message":error.to_string()})
            );
            ExitCode::from(2)
        }
    }
}
