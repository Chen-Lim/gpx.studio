//! Output formatting layer: structured JSON envelopes for AI Agents and readable text for humans.

use std::cell::Cell;
use std::io::{self, IsTerminal, Write};

use clap::ValueEnum;
use serde::{Deserialize, Serialize};

use crate::types::{CliError, CliResult};

thread_local! {
    static SUPPRESS_COMMAND_RESULTS: Cell<bool> = const { Cell::new(false) };
}

/// Restores the previous command-result printing state when dropped.
pub struct SuppressCommandResults {
    previous: bool,
}

impl Drop for SuppressCommandResults {
    fn drop(&mut self) {
        SUPPRESS_COMMAND_RESULTS.with(|flag| flag.set(self.previous));
    }
}

/// Suppresses [`print_result`] on this thread until the guard is dropped.
///
/// Batch uses this so inner per-file summaries do not mix with the batch report.
pub fn suppress_command_results() -> SuppressCommandResults {
    let previous = SUPPRESS_COMMAND_RESULTS.with(|flag| flag.replace(true));
    SuppressCommandResults { previous }
}

fn command_results_suppressed() -> bool {
    SUPPRESS_COMMAND_RESULTS.with(Cell::get)
}

/// Output mode controlling whether `gpx-cli` emits structured JSON or human-readable text.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, ValueEnum, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum OutputMode {
    /// JSON when stdout is not a TTY (pipes/agents), human text when interactive.
    #[default]
    Auto,
    Json,
    Text,
}

impl OutputMode {
    /// Resolves whether JSON output should be emitted.
    pub fn is_json(self) -> bool {
        match self {
            OutputMode::Json => true,
            OutputMode::Text => false,
            OutputMode::Auto => !io::stdout().is_terminal(),
        }
    }
}

#[derive(Serialize)]
struct SuccessEnvelope<'a, T: Serialize> {
    ok: bool,
    data: &'a T,
}

#[derive(Serialize)]
struct ErrorEnvelope<'a> {
    ok: bool,
    error: ErrorBody<'a>,
    #[serde(skip_serializing_if = "Option::is_none")]
    data: Option<&'a serde_json::Value>,
}

#[derive(Serialize)]
struct ErrorBody<'a> {
    code: &'a str,
    message: String,
    exit_code: i32,
}

/// Prints a successful command result to stdout in either JSON envelope or human text form.
pub fn print_result<T: Serialize>(
    mode: OutputMode,
    data: &T,
    human_text: impl FnOnce() -> String,
) -> CliResult<()> {
    if command_results_suppressed() {
        return Ok(());
    }
    let mut out = io::stdout().lock();
    if mode.is_json() {
        let envelope = SuccessEnvelope { ok: true, data };
        serde_json::to_writer_pretty(&mut out, &envelope)
            .map_err(|e| CliError::General(format!("failed to serialize output JSON: {e}")))?;
        writeln!(out)?;
    } else {
        let text = human_text();
        if text.ends_with('\n') {
            write!(out, "{text}")?;
        } else {
            writeln!(out, "{text}")?;
        }
    }
    Ok(())
}

/// Prints a command error to stderr (as JSON envelope in JSON mode, or concise text in Text mode).
pub fn print_error(mode: OutputMode, err: &CliError) {
    let mut stderr = io::stderr().lock();
    if mode.is_json() {
        let envelope = ErrorEnvelope {
            ok: false,
            error: ErrorBody {
                code: err.code(),
                message: err.to_string(),
                exit_code: err.exit_code(),
            },
            data: err.details(),
        };
        if let Ok(json) = serde_json::to_string_pretty(&envelope) {
            let _ = writeln!(stderr, "{json}");
            return;
        }
    }
    let _ = writeln!(stderr, "error [{}]: {err}", err.code());
}
