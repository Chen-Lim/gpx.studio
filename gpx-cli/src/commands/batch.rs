//! Directory batch processing: collect top-level GPX inputs and replay one inner command.

use std::collections::HashMap;
use std::ffi::OsStr;
use std::fs;
use std::path::{Path, PathBuf};

use clap::{Args, Parser};
use serde::Serialize;

use crate::commands::edit::OutputFormat;
use crate::commands::elevation_cmd::ElevationAction;
use crate::commands::inspect::{self, parse_slice};
use crate::commands::io::{
    OutputArgs, OutputTarget, apply_selector, load_single_file, write_bytes_to_target,
};
use crate::commands::pipeline::{self, PipelineSpec};
use crate::commands::waypoint::{self, WaypointAction};
use crate::commands::{Commands, dispatch};
use crate::config::Config;
use crate::output::{OutputMode, print_result, suppress_command_results};
use crate::types::{CliError, CliResult};

const PLACEHOLDER_INPUT: &str = "__gpx_cli_batch_input__";

/// Kind of file a batch run writes for each input GPX.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BatchOutputKind {
    /// Keep the original GPX file name.
    Gpx,
    /// Replace the extension with `.geojson`.
    Geojson,
    /// Write `<stem>.info.json`.
    InfoJson,
    /// Write `<stem>.stats.json`.
    StatsJson,
    /// Write `<stem>.waypoints.json`.
    WaypointsJson,
}

/// One top-level GPX file discovered in `--in-dir`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct BatchInput {
    pub path: PathBuf,
    pub file_name: String,
}

/// Top-level GPX inputs plus directory entries that look like GPX but cannot be processed.
#[derive(Debug, Clone)]
pub struct CollectedBatchInputs {
    pub inputs: Vec<BatchInput>,
    pub failures: Vec<BatchFailure>,
}

/// Arguments for `gpx-cli batch`.
#[derive(Debug, Args)]
pub struct BatchArgs {
    /// Directory of GPX files to process (top level only).
    #[arg(long = "in-dir")]
    pub in_dir: PathBuf,

    /// Directory that receives one output file per input GPX.
    #[arg(long = "out-dir", alias = "output-dir")]
    pub out_dir: PathBuf,

    /// Inner subcommand and flags. Separate with `--`. Batch injects each file path and `-o`.
    #[arg(
        trailing_var_arg = true,
        allow_hyphen_values = true,
        required = true,
        num_args = 1..
    )]
    pub command: Vec<String>,
}

#[derive(Debug, Parser)]
#[command(
    name = "gpx-cli",
    disable_help_flag = true,
    disable_version_flag = true
)]
struct InnerCli {
    #[command(subcommand)]
    command: Commands,
}

#[derive(Debug, Serialize)]
struct BatchSuccess {
    input: String,
    output: String,
}

/// One batch input that could not be processed.
#[derive(Debug, Clone, Serialize)]
pub struct BatchFailure {
    path: String,
    code: String,
    message: String,
    exit_code: i32,
}

#[derive(Debug, Serialize)]
struct BatchRunSummary {
    ok: usize,
    failed: usize,
    out_dir: String,
    succeeded: Vec<BatchSuccess>,
    failures: Vec<BatchFailure>,
}

/// Returns true when `name` has a `.gpx` extension, ignoring ASCII case.
pub fn is_gpx_file_name(name: &str) -> bool {
    is_gpx_os_name(OsStr::new(name))
}

fn is_gpx_os_name(name: &OsStr) -> bool {
    Path::new(name)
        .extension()
        .and_then(|ext| ext.to_str())
        .is_some_and(|ext| ext.eq_ignore_ascii_case("gpx"))
}

fn batch_failure_from_error(path: &Path, err: &CliError) -> BatchFailure {
    BatchFailure {
        path: path.display().to_string(),
        code: err.code().to_owned(),
        message: err.to_string(),
        exit_code: err.exit_code(),
    }
}

/// File stem used for sidecar JSON names (`track.GPX` → `track`).
pub fn gpx_file_stem(file_name: &str) -> &str {
    Path::new(file_name)
        .file_stem()
        .and_then(|stem| stem.to_str())
        .filter(|stem| !stem.is_empty())
        .unwrap_or(file_name)
}

/// Maps an input GPX file name to the batch output file name.
pub fn batch_output_file_name(input_file_name: &str, kind: BatchOutputKind) -> String {
    match kind {
        BatchOutputKind::Gpx => input_file_name.to_owned(),
        BatchOutputKind::Geojson => format!("{}.geojson", gpx_file_stem(input_file_name)),
        BatchOutputKind::InfoJson => format!("{}.info.json", gpx_file_stem(input_file_name)),
        BatchOutputKind::StatsJson => format!("{}.stats.json", gpx_file_stem(input_file_name)),
        BatchOutputKind::WaypointsJson => {
            format!("{}.waypoints.json", gpx_file_stem(input_file_name))
        }
    }
}

/// Collects top-level `.gpx` files in `in_dir`, sorted by file name.
///
/// Subdirectories and non-GPX files are skipped. Non-UTF-8 `.gpx` names and
/// broken `.gpx` symlinks are recorded as failures instead of being dropped.
/// A directory with neither processable GPX files nor such failures is invalid
/// input (exit code 2).
pub fn collect_batch_inputs(in_dir: &Path) -> CliResult<CollectedBatchInputs> {
    if !in_dir.exists() {
        return Err(CliError::FileError(format!(
            "batch input directory '{}' does not exist",
            in_dir.display()
        )));
    }
    if !in_dir.is_dir() {
        return Err(CliError::InvalidInput(format!(
            "batch --in-dir '{}' is not a directory",
            in_dir.display()
        )));
    }

    let entries = fs::read_dir(in_dir).map_err(|e| {
        CliError::FileError(format!(
            "failed to read batch input directory '{}': {e}",
            in_dir.display()
        ))
    })?;

    let mut inputs = Vec::new();
    let mut failures = Vec::new();
    for entry in entries {
        let entry = entry.map_err(|e| {
            CliError::FileError(format!(
                "failed to read an entry in '{}': {e}",
                in_dir.display()
            ))
        })?;
        let path = entry.path();
        let file_name_os = entry.file_name();
        if !is_gpx_os_name(&file_name_os) {
            continue;
        }

        let file_type = entry.file_type().map_err(|e| {
            CliError::FileError(format!("failed to inspect '{}': {e}", path.display()))
        })?;
        if file_type.is_dir() {
            continue;
        }
        if file_type.is_symlink() {
            match fs::metadata(&path) {
                Ok(meta) if meta.is_file() => {}
                Ok(_) => continue,
                Err(e) => {
                    failures.push(batch_failure_from_error(
                        &path,
                        &CliError::FileError(format!(
                            "broken GPX symlink '{}': {e}",
                            path.display()
                        )),
                    ));
                    continue;
                }
            }
        } else if !file_type.is_file() {
            continue;
        }

        let Some(file_name) = file_name_os.to_str().map(ToOwned::to_owned) else {
            failures.push(batch_failure_from_error(
                &path,
                &CliError::InvalidInput(format!(
                    "GPX file name is not valid UTF-8: '{}'",
                    path.display()
                )),
            ));
            continue;
        };
        inputs.push(BatchInput { path, file_name });
    }

    inputs.sort_by(|a, b| a.file_name.cmp(&b.file_name));
    failures.sort_by(|a, b| a.path.cmp(&b.path));

    if inputs.is_empty() && failures.is_empty() {
        return Err(CliError::InvalidInput(format!(
            "no GPX files found in '{}'",
            in_dir.display()
        )));
    }

    Ok(CollectedBatchInputs { inputs, failures })
}

/// Canonical path used to compare directories and files that may not exist yet.
fn resolve_path_for_compare(path: &Path) -> PathBuf {
    if let Ok(canonical) = fs::canonicalize(path) {
        return canonical;
    }
    let parent = path
        .parent()
        .filter(|parent| !parent.as_os_str().is_empty())
        .unwrap_or_else(|| Path::new("."));
    let Some(name) = path.file_name() else {
        return path.to_path_buf();
    };
    match fs::canonicalize(parent) {
        Ok(canonical_parent) => canonical_parent.join(name),
        Err(_) => path.to_path_buf(),
    }
}

fn paths_equal_after_resolve(left: &Path, right: &Path) -> bool {
    resolve_path_for_compare(left) == resolve_path_for_compare(right)
}

/// Fails when `--in-dir` and `--out-dir` are the same directory, or any output
/// path would overwrite its source GPX. Exit code 2.
pub fn ensure_batch_outputs_do_not_overwrite_inputs(
    in_dir: &Path,
    out_dir: &Path,
    inputs: &[BatchInput],
    kind: BatchOutputKind,
) -> CliResult<()> {
    if in_dir.exists() && out_dir.exists() {
        let in_resolved = fs::canonicalize(in_dir).map_err(|e| {
            CliError::FileError(format!(
                "failed to resolve batch input directory '{}': {e}",
                in_dir.display()
            ))
        })?;
        let out_resolved = fs::canonicalize(out_dir).map_err(|e| {
            CliError::FileError(format!(
                "failed to resolve batch output directory '{}': {e}",
                out_dir.display()
            ))
        })?;
        if in_resolved == out_resolved {
            return Err(CliError::InvalidInput(format!(
                "batch --in-dir and --out-dir resolve to the same directory '{}'; refusing to overwrite source GPX files",
                in_resolved.display()
            )));
        }
    }

    for input in inputs {
        let out_path = out_dir.join(batch_output_file_name(&input.file_name, kind));
        if paths_equal_after_resolve(&input.path, &out_path) {
            return Err(CliError::InvalidInput(format!(
                "batch output '{}' would overwrite source '{}'",
                out_path.display(),
                input.path.display()
            )));
        }
    }
    Ok(())
}

/// Fails when two inputs would write the same `--out-dir` file name.
pub fn ensure_unique_batch_outputs(inputs: &[BatchInput], kind: BatchOutputKind) -> CliResult<()> {
    let mut seen: HashMap<String, &str> = HashMap::new();
    for input in inputs {
        let out_name = batch_output_file_name(&input.file_name, kind);
        if let Some(previous) = seen.get(&out_name) {
            return Err(CliError::InvalidInput(format!(
                "batch outputs collide: '{previous}' and '{}' both write '{out_name}'",
                input.file_name
            )));
        }
        seen.insert(out_name, input.file_name.as_str());
    }
    Ok(())
}

pub fn run_batch(args: BatchArgs, config: &Config, output: OutputMode) -> CliResult<()> {
    let inner = parse_and_validate_inner(&args.command)?;
    let pipeline_spec = match &inner {
        Commands::Pipeline(pipeline_args) => {
            Some(pipeline::load_pipeline_spec(&pipeline_args.spec)?)
        }
        _ => None,
    };
    let output_kind = if let Some(spec) = &pipeline_spec {
        match pipeline::pipeline_output_format(spec) {
            OutputFormat::Geojson => BatchOutputKind::Geojson,
            OutputFormat::Gpx => BatchOutputKind::Gpx,
        }
    } else {
        output_kind_for(&inner)?
    };
    let collected = collect_batch_inputs(&args.in_dir)?;
    let inputs = collected.inputs;
    ensure_unique_batch_outputs(&inputs, output_kind)?;
    ensure_batch_outputs_do_not_overwrite_inputs(
        &args.in_dir,
        &args.out_dir,
        &inputs,
        output_kind,
    )?;
    fs::create_dir_all(&args.out_dir).map_err(|e| {
        CliError::FileError(format!(
            "failed to create batch output directory '{}': {e}",
            args.out_dir.display()
        ))
    })?;
    ensure_batch_outputs_do_not_overwrite_inputs(
        &args.in_dir,
        &args.out_dir,
        &inputs,
        output_kind,
    )?;

    let mut succeeded = Vec::new();
    let mut failures = collected.failures;
    for input in &inputs {
        let out_name = batch_output_file_name(&input.file_name, output_kind);
        let out_path = args.out_dir.join(&out_name);
        match run_inner_on_file(
            &args.command,
            input,
            &out_path,
            output_kind,
            pipeline_spec.as_ref(),
            config,
            output,
        ) {
            Ok(()) => succeeded.push(BatchSuccess {
                input: input.path.display().to_string(),
                output: out_path.display().to_string(),
            }),
            Err(err) => failures.push(BatchFailure {
                path: input.path.display().to_string(),
                code: err.code().to_owned(),
                message: err.to_string(),
                exit_code: err.exit_code(),
            }),
        }
    }

    let summary = BatchRunSummary {
        ok: succeeded.len(),
        failed: failures.len(),
        out_dir: args.out_dir.display().to_string(),
        succeeded,
        failures,
    };
    if summary.failed > 0 {
        let details = serde_json::to_value(&summary).map_err(|e| {
            CliError::General(format!("failed to serialize batch failure summary: {e}"))
        })?;
        return Err(CliError::Failed {
            message: format!(
                "{}\nbatch completed with {} failure(s)",
                format_batch_summary(&summary),
                summary.failed
            ),
            details,
        });
    }
    print_result(output, &summary, || format_batch_summary(&summary))?;
    Ok(())
}

fn format_batch_summary(summary: &BatchRunSummary) -> String {
    let mut lines = vec![format!(
        "batch: {} succeeded, {} failed -> {}",
        summary.ok, summary.failed, summary.out_dir
    )];
    if !summary.succeeded.is_empty() {
        lines.push("succeeded:".to_owned());
        for item in &summary.succeeded {
            lines.push(format!("  {} -> {}", item.input, item.output));
        }
    }
    if !summary.failures.is_empty() {
        lines.push("failed:".to_owned());
        for item in &summary.failures {
            lines.push(format!("  {} [{}]: {}", item.path, item.code, item.message));
        }
    }
    lines.join("\n")
}

fn parse_and_validate_inner(inner_args: &[String]) -> CliResult<Commands> {
    if inner_args.is_empty() {
        return Err(CliError::InvalidInput(
            "batch requires an inner command after `--`".to_owned(),
        ));
    }

    if let Ok(cmd) = try_parse_inner(inner_args) {
        reject_unsupported_inner(&cmd)?;
        reject_inner_io_overrides(&cmd)?;
        if matches!(cmd, Commands::Pipeline(_)) {
            return Ok(cmd);
        }
        return Err(CliError::InvalidInput(
            "inner command must not include an input path; batch injects each --in-dir file"
                .to_owned(),
        ));
    }

    let with_placeholder = insert_placeholder_input(inner_args)?;
    let cmd = try_parse_inner(&with_placeholder).map_err(|e| {
        CliError::InvalidInput(format!("invalid inner batch command: {}", e.render()))
    })?;
    reject_unsupported_inner(&cmd)?;
    reject_inner_io_overrides(&cmd)?;
    ensure_placeholder_input(&cmd)?;
    Ok(cmd)
}

fn try_parse_inner(inner_args: &[String]) -> Result<Commands, clap::Error> {
    let mut argv = Vec::with_capacity(inner_args.len() + 1);
    argv.push("gpx-cli".to_owned());
    argv.extend(inner_args.iter().cloned());
    InnerCli::try_parse_from(argv).map(|cli| cli.command)
}

fn command_prefix_len(inner_args: &[String]) -> CliResult<usize> {
    let Some(cmd) = inner_args.first().map(String::as_str) else {
        return Err(CliError::InvalidInput(
            "batch requires an inner command after `--`".to_owned(),
        ));
    };
    match cmd {
        "elevation" | "waypoint" => {
            if inner_args.len() < 2 {
                return Err(CliError::InvalidInput(format!(
                    "inner `{cmd}` command requires an action"
                )));
            }
            Ok(2)
        }
        _ => Ok(1),
    }
}

fn insert_placeholder_input(inner_args: &[String]) -> CliResult<Vec<String>> {
    let prefix = command_prefix_len(inner_args)?;
    let mut out = inner_args[..prefix].to_vec();
    out.push(PLACEHOLDER_INPUT.to_owned());
    out.extend_from_slice(&inner_args[prefix..]);
    Ok(out)
}

/// Makes a filesystem path safe to pass as a clap positional or option value.
///
/// Paths that start with `-` would otherwise be parsed as flags.
fn cli_path_arg(path: &str) -> String {
    if path.starts_with('-') {
        format!("./{path}")
    } else {
        path.to_owned()
    }
}

fn argv_for_file(
    inner_args: &[String],
    input_path: &str,
    output_path: Option<&str>,
) -> CliResult<Vec<String>> {
    let prefix = command_prefix_len(inner_args)?;
    let mut argv = inner_args[..prefix].to_vec();
    argv.push(cli_path_arg(input_path));
    argv.extend_from_slice(&inner_args[prefix..]);
    if let Some(output_path) = output_path {
        argv.push("-o".to_owned());
        argv.push(cli_path_arg(output_path));
    }
    Ok(argv)
}

fn reject_unsupported_inner(cmd: &Commands) -> CliResult<()> {
    let name = match cmd {
        Commands::Route(_) => Some("route"),
        Commands::Region(_) => Some("region"),
        Commands::Split(_) => Some("split"),
        Commands::Merge(_) => Some("merge"),
        Commands::Extract(_) => Some("extract"),
        Commands::Config(_) => Some("config"),
        Commands::Batch(_) => Some("batch"),
        Commands::Elevation(args) if matches!(args.action, ElevationAction::Sample { .. }) => {
            Some("elevation sample")
        }
        Commands::Pipeline(_) => None,
        _ => None,
    };
    if let Some(name) = name {
        return Err(CliError::InvalidInput(format!(
            "batch does not support inner command `{name}`"
        )));
    }
    Ok(())
}

fn reject_inner_io_overrides(cmd: &Commands) -> CliResult<()> {
    if let Some(out) = inner_output_args(cmd)
        && (out.out.is_some() || out.in_place)
    {
        return Err(CliError::InvalidInput(
            "inner command must not use -o/--output or --in-place; batch writes into --out-dir"
                .to_owned(),
        ));
    }
    if let Commands::Split(args) = cmd
        && (args.out.is_some() || args.in_place)
    {
        return Err(CliError::InvalidInput(
            "inner command must not use -o/--output or --in-place; batch writes into --out-dir"
                .to_owned(),
        ));
    }
    if let Commands::Extract(args) = cmd
        && args.out.is_some()
    {
        return Err(CliError::InvalidInput(
            "inner command must not use -o/--output or --in-place; batch writes into --out-dir"
                .to_owned(),
        ));
    }
    if let Commands::Pipeline(args) = cmd
        && (args.input.is_some() || args.out.is_some())
    {
        return Err(CliError::InvalidInput(
            "inner pipeline must not use -i/--input or -o/--output; batch injects each file path"
                .to_owned(),
        ));
    }
    Ok(())
}

fn ensure_placeholder_input(cmd: &Commands) -> CliResult<()> {
    match inner_input_path(cmd) {
        Some(PLACEHOLDER_INPUT) | None => Ok(()),
        Some(_) => Err(CliError::InvalidInput(
            "inner command must not include an input path; batch injects each --in-dir file"
                .to_owned(),
        )),
    }
}

fn inner_input_path(cmd: &Commands) -> Option<&str> {
    match cmd {
        Commands::Match(args) => Some(&args.input),
        Commands::Info(args) => Some(&args.input),
        Commands::Stats(args) => Some(&args.input),
        Commands::Simplify(args) => Some(&args.input),
        Commands::Clip(args) => Some(&args.input),
        Commands::Crop(args) => Some(&args.input),
        Commands::Split(args) => Some(&args.input),
        Commands::Extract(args) => Some(&args.input),
        Commands::Reverse(args) => Some(&args.input),
        Commands::RoundTrip(args) => Some(&args.input),
        Commands::LoopStart(args) => Some(&args.input),
        Commands::Convert(args) => Some(&args.input),
        Commands::Time(args) => Some(&args.input),
        Commands::Metadata(args) => Some(&args.input),
        Commands::Style(args) => Some(&args.input),
        Commands::Smooth(args) => Some(&args.input),
        Commands::InsertAnchor(args) => Some(&args.input),
        Commands::Export(args) => Some(&args.input),
        Commands::Crs(args) => Some(&args.input),
        Commands::Elevation(args) => match &args.action {
            ElevationAction::Calibrate { input, .. } => Some(input),
            ElevationAction::Sample { .. } => None,
        },
        Commands::Waypoint(args) => match &args.action {
            WaypointAction::List { input }
            | WaypointAction::Add { input, .. }
            | WaypointAction::Edit { input, .. }
            | WaypointAction::Move { input, .. }
            | WaypointAction::Remove { input, .. } => Some(input),
        },
        Commands::Merge(_)
        | Commands::Route(_)
        | Commands::Region(_)
        | Commands::Config(_)
        | Commands::Pipeline(_)
        | Commands::Batch(_) => None,
    }
}

fn inner_output_args(cmd: &Commands) -> Option<&OutputArgs> {
    match cmd {
        Commands::Match(args) => Some(&args.out),
        Commands::Simplify(args) => Some(&args.out),
        Commands::Clip(args) => Some(&args.out),
        Commands::Crop(args) => Some(&args.out),
        Commands::Reverse(args) => Some(&args.out),
        Commands::RoundTrip(args) => Some(&args.out),
        Commands::LoopStart(args) => Some(&args.out),
        Commands::Convert(args) => Some(&args.out),
        Commands::Time(args) => Some(&args.out),
        Commands::Metadata(args) => Some(&args.out),
        Commands::Style(args) => Some(&args.out),
        Commands::Smooth(args) => Some(&args.out),
        Commands::InsertAnchor(args) => Some(&args.out),
        Commands::Export(args) => Some(&args.out),
        Commands::Crs(args) => Some(&args.out),
        Commands::Merge(args) => Some(&args.out),
        Commands::Elevation(args) => match &args.action {
            ElevationAction::Calibrate { out, .. } => Some(out),
            ElevationAction::Sample { .. } => None,
        },
        Commands::Waypoint(args) => match &args.action {
            WaypointAction::List { .. } => None,
            WaypointAction::Add { out, .. }
            | WaypointAction::Edit { out, .. }
            | WaypointAction::Move { out, .. }
            | WaypointAction::Remove { out, .. } => Some(out),
        },
        Commands::Info(_)
        | Commands::Stats(_)
        | Commands::Split(_)
        | Commands::Extract(_)
        | Commands::Route(_)
        | Commands::Region(_)
        | Commands::Config(_)
        | Commands::Pipeline(_)
        | Commands::Batch(_) => None,
    }
}

fn output_kind_for(cmd: &Commands) -> CliResult<BatchOutputKind> {
    Ok(match cmd {
        Commands::Info(_) => BatchOutputKind::InfoJson,
        Commands::Stats(_) => BatchOutputKind::StatsJson,
        Commands::Waypoint(args) if matches!(args.action, WaypointAction::List { .. }) => {
            BatchOutputKind::WaypointsJson
        }
        Commands::Export(args) if args.output_format == OutputFormat::Geojson => {
            BatchOutputKind::Geojson
        }
        _ => BatchOutputKind::Gpx,
    })
}

fn run_inner_on_file(
    inner_args: &[String],
    input: &BatchInput,
    out_path: &Path,
    output_kind: BatchOutputKind,
    pipeline_spec: Option<&PipelineSpec>,
    config: &Config,
    output: OutputMode,
) -> CliResult<()> {
    let input_path = input.path.display().to_string();
    if let Some(spec) = pipeline_spec {
        let _guard = suppress_command_results();
        return pipeline::run_pipeline_spec(
            spec,
            input_path,
            Some(out_path.display().to_string()),
            config,
            output,
        );
    }
    match output_kind {
        BatchOutputKind::InfoJson => write_info_sidecar(&input_path, out_path),
        BatchOutputKind::StatsJson => {
            let argv = argv_for_file(inner_args, &input_path, None)?;
            let cmd = try_parse_inner(&argv).map_err(|e| {
                CliError::InvalidInput(format!("invalid inner batch command: {}", e.render()))
            })?;
            let Commands::Stats(args) = cmd else {
                return Err(CliError::General(
                    "expected inner stats command while writing batch stats".to_owned(),
                ));
            };
            write_stats_sidecar(args, out_path)
        }
        BatchOutputKind::WaypointsJson => write_waypoints_sidecar(&input_path, out_path),
        BatchOutputKind::Gpx | BatchOutputKind::Geojson => {
            let argv = argv_for_file(
                inner_args,
                &input_path,
                Some(&out_path.display().to_string()),
            )?;
            let cmd = try_parse_inner(&argv).map_err(|e| {
                CliError::InvalidInput(format!("invalid inner batch command: {}", e.render()))
            })?;
            let _guard = suppress_command_results();
            dispatch(cmd, config, output)
        }
    }
}

fn write_info_sidecar(input_path: &str, out_path: &Path) -> CliResult<()> {
    let (engine, file_id) = load_single_file(input_path)?;
    let info = inspect::build_info(&engine, file_id)?;
    write_json_file(out_path, &info)
}

fn write_stats_sidecar(args: inspect::StatsArgs, out_path: &Path) -> CliResult<()> {
    let (mut engine, file_id) = load_single_file(&args.input)?;
    apply_selector(&mut engine, file_id, &args.selector)?;
    let slice = args.slice.as_deref().map(parse_slice).transpose()?;
    let stats = inspect::build_stats(&engine, slice, args.points, args.slope_segments)?;
    write_json_file(out_path, &stats)
}

fn write_waypoints_sidecar(input_path: &str, out_path: &Path) -> CliResult<()> {
    let (engine, file_id) = load_single_file(input_path)?;
    let list = waypoint::list_waypoints(&engine, file_id)?;
    write_json_file(out_path, &list)
}

fn write_json_file(path: &Path, value: &impl Serialize) -> CliResult<()> {
    let mut bytes = serde_json::to_vec_pretty(value)
        .map_err(|e| CliError::General(format!("failed to serialize batch JSON output: {e}")))?;
    bytes.push(b'\n');
    write_bytes_to_target(&bytes, &OutputTarget::File(path.to_path_buf()))
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::fs;

    use crate::commands::inspect::build_info;
    use crate::commands::io::file_counts;

    fn fixture(name: &str) -> PathBuf {
        PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("../gpx-rs/data")
            .join(name)
    }

    fn copy_fixture(dir: &Path, fixture_name: &str, dest_name: &str) {
        fs::copy(fixture(fixture_name), dir.join(dest_name)).unwrap();
    }

    #[test]
    fn test_is_gpx_file_name_is_case_insensitive() {
        assert!(is_gpx_file_name("track.gpx"));
        assert!(is_gpx_file_name("track.GPX"));
        assert!(is_gpx_file_name("track.Gpx"));
        assert!(!is_gpx_file_name("track.geojson"));
        assert!(!is_gpx_file_name("track.gpx.bak"));
        assert!(!is_gpx_file_name("gpx"));
    }

    #[test]
    fn test_batch_output_file_name_keeps_original_or_replaces_extension() {
        assert_eq!(
            batch_output_file_name("Monday.GPX", BatchOutputKind::Gpx),
            "Monday.GPX"
        );
        assert_eq!(
            batch_output_file_name("Monday.GPX", BatchOutputKind::Geojson),
            "Monday.geojson"
        );
        assert_eq!(
            batch_output_file_name("week.gpx", BatchOutputKind::InfoJson),
            "week.info.json"
        );
        assert_eq!(
            batch_output_file_name("week.gpx", BatchOutputKind::StatsJson),
            "week.stats.json"
        );
        assert_eq!(
            batch_output_file_name("week.gpx", BatchOutputKind::WaypointsJson),
            "week.waypoints.json"
        );
    }

    #[test]
    fn test_collect_batch_inputs_sorts_skips_and_stays_top_level() {
        let dir = tempfile::tempdir().unwrap();
        let nested = dir.path().join("nested");
        fs::create_dir(&nested).unwrap();
        fs::write(dir.path().join("b.gpx"), b"<gpx/>").unwrap();
        fs::write(dir.path().join("A.GPX"), b"<gpx/>").unwrap();
        fs::write(dir.path().join("notes.txt"), b"skip").unwrap();
        fs::write(dir.path().join("track.geojson"), b"{}").unwrap();
        fs::write(nested.join("hidden.gpx"), b"<gpx/>").unwrap();
        fs::create_dir(dir.path().join("folder.gpx")).unwrap();

        let collected = collect_batch_inputs(dir.path()).unwrap();
        let names: Vec<_> = collected
            .inputs
            .iter()
            .map(|i| i.file_name.as_str())
            .collect();
        assert_eq!(names, vec!["A.GPX", "b.gpx"]);
        assert!(collected.failures.is_empty());
        assert!(
            collected
                .inputs
                .iter()
                .all(|i| i.path.parent() == Some(dir.path()))
        );
    }

    #[cfg(unix)]
    #[test]
    fn test_collect_batch_inputs_records_non_utf8_names_and_broken_symlinks() {
        use std::os::unix::ffi::OsStrExt;

        let dir = tempfile::tempdir().unwrap();
        fs::write(dir.path().join("ok.gpx"), b"<gpx/>").unwrap();
        let non_utf8 = OsStr::from_bytes(b"\xff.gpx");
        fs::write(dir.path().join(non_utf8), b"<gpx/>").unwrap();
        std::os::unix::fs::symlink("does-not-exist.gpx", dir.path().join("missing.gpx")).unwrap();

        let collected = collect_batch_inputs(dir.path()).unwrap();
        let names: Vec<_> = collected
            .inputs
            .iter()
            .map(|i| i.file_name.as_str())
            .collect();
        assert_eq!(names, vec!["ok.gpx"]);
        assert_eq!(collected.failures.len(), 2);
        assert!(
            collected
                .failures
                .iter()
                .any(|failure| failure.message.contains("not valid UTF-8"))
        );
        assert!(
            collected
                .failures
                .iter()
                .any(|failure| failure.message.contains("broken GPX symlink"))
        );
    }

    #[cfg(unix)]
    #[test]
    fn test_batch_fails_when_directory_only_has_unreadable_gpx_entries() {
        use std::os::unix::ffi::OsStrExt;

        let dir = tempfile::tempdir().unwrap();
        let in_dir = dir.path().join("in");
        let out_dir = dir.path().join("out");
        fs::create_dir(&in_dir).unwrap();
        fs::write(in_dir.join(OsStr::from_bytes(b"\xff.gpx")), b"<gpx/>").unwrap();
        std::os::unix::fs::symlink("gone.gpx", in_dir.join("missing.gpx")).unwrap();

        let err = run_batch(
            BatchArgs {
                in_dir,
                out_dir,
                command: vec!["info".into()],
            },
            &Config::default(),
            OutputMode::Text,
        )
        .unwrap_err();
        assert_eq!(err.exit_code(), 1);
        let details = err.details().expect("batch failure details");
        assert_eq!(details["failed"], 2);
        assert_eq!(details["ok"], 0);
    }

    #[cfg(unix)]
    #[test]
    fn test_batch_continues_after_non_utf8_name_and_broken_symlink() {
        use std::os::unix::ffi::OsStrExt;

        let dir = tempfile::tempdir().unwrap();
        let in_dir = dir.path().join("in");
        let out_dir = dir.path().join("out");
        fs::create_dir(&in_dir).unwrap();
        copy_fixture(&in_dir, "simple.gpx", "ok.gpx");
        fs::write(in_dir.join(OsStr::from_bytes(b"\xff.gpx")), b"<gpx/>").unwrap();
        std::os::unix::fs::symlink("gone.gpx", in_dir.join("missing.gpx")).unwrap();

        let err = run_batch(
            BatchArgs {
                in_dir,
                out_dir: out_dir.clone(),
                command: vec!["reverse".into()],
            },
            &Config::default(),
            OutputMode::Text,
        )
        .unwrap_err();
        assert_eq!(err.exit_code(), 1);
        assert!(out_dir.join("ok.gpx").exists());
        let details = err.details().expect("batch failure details");
        assert_eq!(details["ok"], 1);
        assert_eq!(details["failed"], 2);
    }

    #[test]
    fn test_collect_batch_inputs_empty_directory_is_invalid() {
        let dir = tempfile::tempdir().unwrap();
        fs::write(dir.path().join("readme.txt"), b"no gpx").unwrap();
        let err = collect_batch_inputs(dir.path()).unwrap_err();
        assert_eq!(err.exit_code(), 2);
        assert!(err.to_string().contains("no GPX files"));
    }

    #[test]
    fn test_collect_batch_inputs_missing_directory_is_file_error() {
        let dir = tempfile::tempdir().unwrap();
        let missing = dir.path().join("does-not-exist");
        let err = collect_batch_inputs(&missing).unwrap_err();
        assert_eq!(err.exit_code(), 3);
    }

    #[test]
    fn test_parse_inner_rejects_merge_output_and_input_path() {
        let merge_err = parse_and_validate_inner(&["merge".into()]).unwrap_err();
        assert!(merge_err.to_string().contains("merge"));

        let output_err = parse_and_validate_inner(&[
            "simplify".into(),
            "--tolerance".into(),
            "10".into(),
            "-o".into(),
            "out.gpx".into(),
        ])
        .unwrap_err();
        assert!(output_err.to_string().contains("-o/--output"));

        let inplace_err =
            parse_and_validate_inner(&["reverse".into(), "--in-place".into()]).unwrap_err();
        assert!(inplace_err.to_string().contains("--in-place"));

        let input_err = parse_and_validate_inner(&[
            "simplify".into(),
            "track.gpx".into(),
            "--tolerance".into(),
            "10".into(),
        ])
        .unwrap_err();
        assert!(input_err.to_string().contains("input path"));
    }

    #[test]
    fn test_batch_simplify_and_export_geojson_and_info() {
        let dir = tempfile::tempdir().unwrap();
        let in_dir = dir.path().join("in");
        let out_dir = dir.path().join("out");
        fs::create_dir(&in_dir).unwrap();
        copy_fixture(&in_dir, "simple.gpx", "alpha.gpx");
        copy_fixture(&in_dir, "with_hr.gpx", "beta.gpx");
        fs::write(in_dir.join("skip.txt"), b"nope").unwrap();

        run_batch(
            BatchArgs {
                in_dir: in_dir.clone(),
                out_dir: out_dir.clone(),
                command: vec!["simplify".into(), "--max-points".into(), "12".into()],
            },
            &Config::default(),
            OutputMode::Text,
        )
        .unwrap();
        assert!(out_dir.join("alpha.gpx").exists());
        assert!(out_dir.join("beta.gpx").exists());
        let (engine, id) =
            load_single_file(&out_dir.join("alpha.gpx").display().to_string()).unwrap();
        let (pts, _) = file_counts(&engine, id);
        assert!((2..=12).contains(&pts));

        let geo_dir = dir.path().join("geo");
        run_batch(
            BatchArgs {
                in_dir: in_dir.clone(),
                out_dir: geo_dir.clone(),
                command: vec![
                    "export".into(),
                    "--output-format".into(),
                    "geojson".into(),
                    "--no-hr".into(),
                ],
            },
            &Config::default(),
            OutputMode::Text,
        )
        .unwrap();
        let geojson: serde_json::Value =
            serde_json::from_slice(&fs::read(geo_dir.join("beta.geojson")).unwrap()).unwrap();
        assert_eq!(geojson["type"], "FeatureCollection");
        assert!(geojson["features"][0]["properties"].get("hr").is_none());
        assert!(!geo_dir.join("beta.gpx").exists());

        let info_dir = dir.path().join("info");
        run_batch(
            BatchArgs {
                in_dir,
                out_dir: info_dir.clone(),
                command: vec!["info".into()],
            },
            &Config::default(),
            OutputMode::Text,
        )
        .unwrap();
        let info: serde_json::Value =
            serde_json::from_slice(&fs::read(info_dir.join("alpha.info.json")).unwrap()).unwrap();
        assert_eq!(info["track_count"], 1);
        let (orig, orig_id) =
            load_single_file(&fixture("simple.gpx").display().to_string()).unwrap();
        assert_eq!(
            info["point_count"],
            build_info(&orig, orig_id).unwrap().point_count
        );
    }

    #[test]
    fn test_batch_pipeline_overrides_paths_without_rewriting_spec() {
        let dir = tempfile::tempdir().unwrap();
        let in_dir = dir.path().join("in");
        let out_dir = dir.path().join("out");
        fs::create_dir(&in_dir).unwrap();
        copy_fixture(&in_dir, "simple.gpx", "one.gpx");
        copy_fixture(&in_dir, "with_hr.gpx", "two.gpx");

        let spec_path = dir.path().join("clean.json");
        let spec = serde_json::json!({
            "input": "unused-input.gpx",
            "output": "unused-output.gpx",
            "steps": [
                { "op": "simplify", "max_points": 10 },
                { "op": "export", "format": "geojson", "hr": false }
            ]
        });
        let spec_text = serde_json::to_string_pretty(&spec).unwrap();
        fs::write(&spec_path, &spec_text).unwrap();

        run_batch(
            BatchArgs {
                in_dir,
                out_dir: out_dir.clone(),
                command: vec![
                    "pipeline".into(),
                    "--spec".into(),
                    spec_path.display().to_string(),
                ],
            },
            &Config::default(),
            OutputMode::Text,
        )
        .unwrap();

        assert_eq!(fs::read_to_string(&spec_path).unwrap(), spec_text);
        assert!(!dir.path().join("unused-output.gpx").exists());
        let geojson: serde_json::Value =
            serde_json::from_slice(&fs::read(out_dir.join("one.geojson")).unwrap()).unwrap();
        assert_eq!(geojson["type"], "FeatureCollection");
        assert!(out_dir.join("two.geojson").exists());
        assert!(!out_dir.join("one.gpx").exists());

        let override_err = parse_and_validate_inner(&[
            "pipeline".into(),
            "--spec".into(),
            spec_path.display().to_string(),
            "-i".into(),
            "other.gpx".into(),
        ])
        .unwrap_err();
        assert!(override_err.to_string().contains("-i/--input"));
    }

    #[test]
    fn test_batch_continues_after_one_corrupt_file() {
        let dir = tempfile::tempdir().unwrap();
        let in_dir = dir.path().join("in");
        let out_dir = dir.path().join("out");
        fs::create_dir(&in_dir).unwrap();
        copy_fixture(&in_dir, "simple.gpx", "good.gpx");
        fs::write(in_dir.join("bad.gpx"), b"\xff\xfe\x00\x00").unwrap();

        let err = run_batch(
            BatchArgs {
                in_dir,
                out_dir: out_dir.clone(),
                command: vec!["simplify".into(), "--max-points".into(), "12".into()],
            },
            &Config::default(),
            OutputMode::Text,
        )
        .unwrap_err();
        assert_eq!(err.exit_code(), 1);
        assert!(out_dir.join("good.gpx").exists());
        assert!(!out_dir.join("bad.gpx").exists());
    }

    #[test]
    fn test_batch_all_files_fail() {
        let dir = tempfile::tempdir().unwrap();
        let in_dir = dir.path().join("in");
        let out_dir = dir.path().join("out");
        fs::create_dir(&in_dir).unwrap();
        fs::write(in_dir.join("a.gpx"), b"\xff\xfe\x00\x00").unwrap();
        fs::write(in_dir.join("b.gpx"), b"\xff\xfe\x00\x01").unwrap();

        let err = run_batch(
            BatchArgs {
                in_dir,
                out_dir: out_dir.clone(),
                command: vec!["info".into()],
            },
            &Config::default(),
            OutputMode::Text,
        )
        .unwrap_err();
        assert_eq!(err.exit_code(), 1);
        assert!(!out_dir.join("a.info.json").exists());
        assert!(!out_dir.join("b.info.json").exists());
    }

    #[test]
    fn test_batch_illegal_inner_args_fail_before_processing() {
        let dir = tempfile::tempdir().unwrap();
        let in_dir = dir.path().join("in");
        let out_dir = dir.path().join("out");
        fs::create_dir(&in_dir).unwrap();
        copy_fixture(&in_dir, "simple.gpx", "keep.gpx");

        let err = run_batch(
            BatchArgs {
                in_dir,
                out_dir: out_dir.clone(),
                command: vec!["merge".into()],
            },
            &Config::default(),
            OutputMode::Text,
        )
        .unwrap_err();
        assert_eq!(err.exit_code(), 2);
        assert!(!out_dir.exists() || fs::read_dir(&out_dir).unwrap().next().is_none());
    }

    fn case_colliding_inputs() -> Vec<BatchInput> {
        vec![
            BatchInput {
                path: PathBuf::from("ride.gpx"),
                file_name: "ride.gpx".to_owned(),
            },
            BatchInput {
                path: PathBuf::from("ride.GPX"),
                file_name: "ride.GPX".to_owned(),
            },
        ]
    }

    fn filesystem_holds_both_case_names(dir: &Path) -> bool {
        fs::write(dir.join("ride.gpx"), b"lower").unwrap();
        fs::write(dir.join("ride.GPX"), b"upper").unwrap();
        let mut names: Vec<_> = fs::read_dir(dir)
            .unwrap()
            .filter_map(Result::ok)
            .filter_map(|entry| entry.file_name().into_string().ok())
            .filter(|name| is_gpx_file_name(name))
            .collect();
        names.sort();
        names == ["ride.GPX", "ride.gpx"]
    }

    #[test]
    fn test_batch_rejects_colliding_sidecar_output_names_before_writing() {
        let inputs = case_colliding_inputs();
        let info_err = ensure_unique_batch_outputs(&inputs, BatchOutputKind::InfoJson).unwrap_err();
        assert_eq!(info_err.exit_code(), 2);
        assert!(info_err.to_string().contains("collide"));
        assert!(info_err.to_string().contains("ride.info.json"));

        let geo_err = ensure_unique_batch_outputs(&inputs, BatchOutputKind::Geojson).unwrap_err();
        assert_eq!(geo_err.exit_code(), 2);
        assert!(geo_err.to_string().contains("ride.geojson"));

        ensure_unique_batch_outputs(&inputs, BatchOutputKind::Gpx).unwrap();

        let dir = tempfile::tempdir().unwrap();
        let in_dir = dir.path().join("in");
        let out_dir = dir.path().join("out");
        fs::create_dir(&in_dir).unwrap();
        if !filesystem_holds_both_case_names(&in_dir) {
            return;
        }
        copy_fixture(&in_dir, "simple.gpx", "ride.gpx");
        copy_fixture(&in_dir, "with_hr.gpx", "ride.GPX");

        let err = run_batch(
            BatchArgs {
                in_dir,
                out_dir: out_dir.clone(),
                command: vec!["info".into()],
            },
            &Config::default(),
            OutputMode::Text,
        )
        .unwrap_err();
        assert_eq!(err.exit_code(), 2);
        assert!(err.to_string().contains("collide"));
        assert!(err.to_string().contains("ride.info.json"));
        assert!(!out_dir.exists() || fs::read_dir(&out_dir).unwrap().next().is_none());

        let geo_err = run_batch(
            BatchArgs {
                in_dir: dir.path().join("in"),
                out_dir: dir.path().join("geo"),
                command: vec!["export".into(), "--output-format".into(), "geojson".into()],
            },
            &Config::default(),
            OutputMode::Text,
        )
        .unwrap_err();
        assert_eq!(geo_err.exit_code(), 2);
        assert!(geo_err.to_string().contains("ride.geojson"));
        assert!(!dir.path().join("geo").exists());
    }

    #[test]
    fn test_batch_rejects_same_in_and_out_dir_without_overwriting() {
        let dir = tempfile::tempdir().unwrap();
        let same = dir.path().join("same");
        fs::create_dir(&same).unwrap();
        copy_fixture(&same, "simple.gpx", "a.gpx");
        let original = fs::read(same.join("a.gpx")).unwrap();

        let err = run_batch(
            BatchArgs {
                in_dir: same.clone(),
                out_dir: same.clone(),
                command: vec!["reverse".into()],
            },
            &Config::default(),
            OutputMode::Text,
        )
        .unwrap_err();
        assert_eq!(err.exit_code(), 2);
        assert!(err.to_string().contains("same directory"));
        assert_eq!(fs::read(same.join("a.gpx")).unwrap(), original);

        let dotted = dir.path().join("same").join(".");
        let dotted_err = run_batch(
            BatchArgs {
                in_dir: same.clone(),
                out_dir: dotted,
                command: vec!["reverse".into()],
            },
            &Config::default(),
            OutputMode::Text,
        )
        .unwrap_err();
        assert_eq!(dotted_err.exit_code(), 2);
        assert_eq!(fs::read(same.join("a.gpx")).unwrap(), original);
    }

    #[test]
    fn test_batch_rejects_output_path_that_equals_input_path() {
        let dir = tempfile::tempdir().unwrap();
        let in_dir = dir.path().join("in");
        let out_dir = dir.path().join("out");
        fs::create_dir(&in_dir).unwrap();
        fs::create_dir(&out_dir).unwrap();
        copy_fixture(&in_dir, "simple.gpx", "ride.gpx");
        let original = fs::read(in_dir.join("ride.gpx")).unwrap();

        #[cfg(unix)]
        {
            std::os::unix::fs::symlink(in_dir.join("ride.gpx"), out_dir.join("ride.gpx")).unwrap();
            let err = run_batch(
                BatchArgs {
                    in_dir: in_dir.clone(),
                    out_dir: out_dir.clone(),
                    command: vec!["reverse".into()],
                },
                &Config::default(),
                OutputMode::Text,
            )
            .unwrap_err();
            assert_eq!(err.exit_code(), 2);
            assert!(err.to_string().contains("overwrite"));
            assert_eq!(fs::read(in_dir.join("ride.gpx")).unwrap(), original);
        }

        let inputs = vec![BatchInput {
            path: in_dir.join("ride.gpx"),
            file_name: "ride.gpx".to_owned(),
        }];
        let same_path_err = ensure_batch_outputs_do_not_overwrite_inputs(
            &in_dir,
            &in_dir,
            &inputs,
            BatchOutputKind::Gpx,
        )
        .unwrap_err();
        assert_eq!(same_path_err.exit_code(), 2);
        assert_eq!(fs::read(in_dir.join("ride.gpx")).unwrap(), original);
    }

    #[test]
    fn test_cli_path_arg_prefixes_hyphen_leading_paths() {
        assert_eq!(cli_path_arg("week/ride.gpx"), "week/ride.gpx");
        assert_eq!(cli_path_arg("-week/ride.gpx"), "./-week/ride.gpx");
        assert_eq!(cli_path_arg("-out/ride.gpx"), "./-out/ride.gpx");
        let argv = argv_for_file(
            &["simplify".into(), "--tolerance".into(), "10".into()],
            "-week/ride.gpx",
            Some("-out/ride.gpx"),
        )
        .unwrap();
        assert_eq!(
            argv,
            vec![
                "simplify",
                "./-week/ride.gpx",
                "--tolerance",
                "10",
                "-o",
                "./-out/ride.gpx"
            ]
        );
        let parsed = try_parse_inner(&argv).unwrap();
        match parsed {
            Commands::Simplify(args) => {
                assert_eq!(args.input, "./-week/ride.gpx");
                assert_eq!(args.out.out.as_deref(), Some("./-out/ride.gpx"));
            }
            other => panic!("expected simplify, got {other:?}"),
        }
    }
}
