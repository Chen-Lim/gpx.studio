//! Shared I/O, GPX engine loading, element selection, and output writing helpers.

use std::fs;
use std::io::{self, Read, Write};
use std::path::{Path, PathBuf};

use chrono::DateTime;
use clap::Args;
use gpx_engine::api::{commands as gpx_cmd, dto, queries};
use gpx_engine::{Engine, ExportOptions, FileId, GlobalHistory, LngLatBounds, SelectMode};
use serde::Serialize;
use uuid::Uuid;

use crate::output::{OutputMode, print_result};
use crate::types::{BBox, CliError, CliResult};

/// Canonical engine type used by stateless CLI commands.
pub type GpxEngine = Engine<GlobalHistory>;

/// Sub-element selector arguments for single-file commands (0-based indices).
#[derive(Debug, Clone, Default, Args)]
pub struct SelectorArgs {
    /// Select a single 0-based track index (default: whole file).
    #[arg(long, conflicts_with = "route")]
    pub track: Option<usize>,

    /// Select a single 0-based segment index within the selected track (defaults to track 0).
    #[arg(long, conflicts_with = "route")]
    pub segment: Option<usize>,

    /// Select a single 0-based route index (default: whole file).
    #[arg(long, conflicts_with_all = ["track", "segment"])]
    pub route: Option<usize>,
}

/// Output destination arguments for mutating single-file GPX commands.
#[derive(Debug, Clone, Default, Args)]
pub struct OutputArgs {
    /// Output GPX file path, or `-` for stdout (default: stdout when omitted).
    #[arg(
        short = 'o',
        long = "output",
        alias = "out",
        alias = "output-file",
        conflicts_with = "in_place"
    )]
    pub out: Option<String>,

    /// Overwrite the input GPX file in place (cannot be used with stdin `-`).
    #[arg(long, conflicts_with = "out")]
    pub in_place: bool,
}

/// Shared data-source mode arguments (`--mode`, `--offline`, `--online`, `--region`).
#[derive(Debug, Clone, Default, Args)]
pub struct DataModeArgs {
    /// Data source mode: auto (local region if present, else online), offline, or online.
    #[arg(
        long,
        value_enum,
        default_value_t = crate::types::DataMode::Auto,
        conflicts_with_all = ["offline", "online"]
    )]
    pub mode: crate::types::DataMode,

    /// Shorthand for `--mode offline` (never hits the network; exits 4 if local data is missing).
    #[arg(long, conflicts_with = "online")]
    pub offline: bool,

    /// Shorthand for `--mode online` (bypass local regions; in-memory HTTPS only).
    #[arg(long, conflicts_with = "offline")]
    pub online: bool,

    /// Preferred installed offline region name.
    #[arg(long)]
    pub region: Option<String>,
}

impl DataModeArgs {
    pub fn resolve_mode(&self) -> crate::types::DataMode {
        if self.offline {
            crate::types::DataMode::Offline
        } else if self.online {
            crate::types::DataMode::Online
        } else {
            self.mode
        }
    }
}

/// Resolved output target for a GPX write.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum OutputTarget {
    Stdout,
    File(PathBuf),
}

impl OutputTarget {
    pub fn is_stdout(&self) -> bool {
        matches!(self, OutputTarget::Stdout)
    }

    pub fn display_string(&self) -> String {
        match self {
            OutputTarget::Stdout => "-".to_owned(),
            OutputTarget::File(p) => p.display().to_string(),
        }
    }
}

/// Decoded exportable extension flags from `gpx_engine::api::queries::exportable_data`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
pub struct ExportableExtensions {
    pub time: bool,
    pub hr: bool,
    pub cad: bool,
    pub atemp: bool,
    pub power: bool,
    pub osm: bool,
}

impl ExportableExtensions {
    pub fn from_bits(bits: u8) -> Self {
        Self {
            time: (bits & 1) != 0,
            hr: (bits & 2) != 0,
            cad: (bits & 4) != 0,
            atemp: (bits & 8) != 0,
            power: (bits & 16) != 0,
            osm: (bits & 32) != 0,
        }
    }
}

/// Standard summary returned by mutating single-file commands when writing to a file.
#[derive(Debug, Clone, Serialize)]
pub struct EditSummary {
    pub operation: String,
    pub input: String,
    pub output: String,
    pub bytes_written: usize,
    pub points_before: usize,
    pub points_after: usize,
    pub waypoints_before: usize,
    pub waypoints_after: usize,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub details: Option<serde_json::Value>,
}

/// Checks a `gpx_engine` command `Outcome`, turning errors into `CliError::InvalidInput`.
pub fn check_outcome(outcome: &dto::Outcome, context: &str) -> CliResult<()> {
    if outcome.has_error() {
        let msg = serde_json::to_value(outcome)
            .ok()
            .and_then(|v| v.get("error").and_then(|e| e.as_str()).map(str::to_owned))
            .unwrap_or_else(|| "operation failed".to_owned());
        return Err(CliError::InvalidInput(format!("{context}: {msg}")));
    }
    Ok(())
}

/// Reads raw GPX bytes and default file name from a file path or `-` (stdin).
pub fn read_input_bytes(input: &str) -> CliResult<(Vec<u8>, String)> {
    if input == "-" {
        let mut buf = Vec::new();
        io::stdin()
            .read_to_end(&mut buf)
            .map_err(|e| CliError::FileError(format!("failed to read stdin: {e}")))?;
        Ok((buf, "stdin".to_owned()))
    } else {
        let path = Path::new(input);
        let buf = fs::read(path).map_err(|e| {
            CliError::FileError(format!("failed to read '{}': {e}", path.display()))
        })?;
        let name = path
            .file_stem()
            .and_then(|s| s.to_str())
            .filter(|s| !s.is_empty())
            .unwrap_or("track")
            .to_owned();
        Ok((buf, name))
    }
}

/// Loads a single GPX file from bytes into a fresh `GpxEngine` and returns its `Uuid`.
pub fn load_single_file_from_bytes(data: &[u8], name: &str) -> CliResult<(GpxEngine, Uuid)> {
    let mut engine = GpxEngine::default();
    let lengths = [data.len()];
    let names = [name.to_owned()];
    let outcome = gpx_cmd::load_files(&mut engine, data, &lengths, &names);
    check_outcome(&outcome, "load GPX")?;
    let file_id = engine
        .order()
        .first()
        .map(|id| id.0)
        .ok_or_else(|| CliError::InvalidInput(format!("failed to parse GPX '{name}'")))?;
    Ok((engine, file_id))
}

/// Loads a single GPX file from a path (or `-` for stdin) into a fresh `GpxEngine`.
pub fn load_single_file(input: &str) -> CliResult<(GpxEngine, Uuid)> {
    let (data, name) = read_input_bytes(input)?;
    load_single_file_from_bytes(&data, &name)
}

/// Loads multiple GPX files into a single `GpxEngine` and selects all of them.
pub fn load_multiple_files(inputs: &[String]) -> CliResult<(GpxEngine, Vec<Uuid>)> {
    if inputs.is_empty() {
        return Err(CliError::InvalidInput(
            "at least one input GPX file is required".to_owned(),
        ));
    }
    let mut combined = Vec::new();
    let mut lengths = Vec::with_capacity(inputs.len());
    let mut names = Vec::with_capacity(inputs.len());
    let mut stdin_used = false;
    for input in inputs {
        if input == "-" {
            if stdin_used {
                return Err(CliError::InvalidInput(
                    "stdin '-' can only be specified once".to_owned(),
                ));
            }
            stdin_used = true;
        }
        let (data, name) = read_input_bytes(input)?;
        lengths.push(data.len());
        names.push(name);
        combined.extend_from_slice(&data);
    }

    let mut engine = GpxEngine::default();
    let outcome = gpx_cmd::load_files(&mut engine, &combined, &lengths, &names);
    check_outcome(&outcome, "load GPX files")?;
    let ids: Vec<Uuid> = engine.order().iter().map(|id| id.0).collect();
    if ids.len() != inputs.len() {
        return Err(CliError::InvalidInput(format!(
            "loaded {} of {} GPX files (one or more files were invalid)",
            ids.len(),
            inputs.len()
        )));
    }
    let sel_outcome = gpx_cmd::select(&mut engine, &ids, SelectMode::Replace);
    check_outcome(&sel_outcome, "select loaded files")?;
    Ok((engine, ids))
}

/// Applies `--track`, `--segment`, or `--route` selectors to `engine` for `file_id`.
/// When no selector is given, selects the whole file.
pub fn apply_selector(engine: &mut GpxEngine, file_id: Uuid, sel: &SelectorArgs) -> CliResult<()> {
    let structure = engine
        .file_structure(&FileId(file_id))
        .ok_or_else(|| CliError::InvalidInput("file not found in engine".to_owned()))?
        .clone();

    if let Some(route_idx) = sel.route {
        let rte = structure.routes.get(route_idx).ok_or_else(|| {
            CliError::InvalidInput(format!(
                "route index {route_idx} out of range (file has {} route(s))",
                structure.routes.len()
            ))
        })?;
        let out = gpx_cmd::select_routes(engine, file_id, &[rte.id.0], SelectMode::Replace);
        check_outcome(&out, "select route")?;
    } else if let Some(seg_idx) = sel.segment {
        let trk_idx = sel.track.unwrap_or(0);
        let trk = structure.tracks.get(trk_idx).ok_or_else(|| {
            CliError::InvalidInput(format!(
                "track index {trk_idx} out of range (file has {} track(s))",
                structure.tracks.len()
            ))
        })?;
        let seg = trk.segments.get(seg_idx).ok_or_else(|| {
            CliError::InvalidInput(format!(
                "segment index {seg_idx} out of range (track {trk_idx} has {} segment(s))",
                trk.segments.len()
            ))
        })?;
        let out =
            gpx_cmd::select_segments(engine, file_id, trk.id.0, &[seg.id.0], SelectMode::Replace);
        check_outcome(&out, "select segment")?;
    } else if let Some(trk_idx) = sel.track {
        let trk = structure.tracks.get(trk_idx).ok_or_else(|| {
            CliError::InvalidInput(format!(
                "track index {trk_idx} out of range (file has {} track(s))",
                structure.tracks.len()
            ))
        })?;
        let out = gpx_cmd::select_tracks(engine, file_id, &[trk.id.0], SelectMode::Replace);
        check_outcome(&out, "select track")?;
    } else {
        let out = gpx_cmd::select(engine, &[file_id], SelectMode::Replace);
        check_outcome(&out, "select file")?;
    }
    Ok(())
}

/// Resolves `-o/--out` and `--in-place` against `input`.
pub fn resolve_output_target(input: &str, out: &OutputArgs) -> CliResult<OutputTarget> {
    if out.in_place {
        if input == "-" {
            return Err(CliError::InvalidInput(
                "--in-place cannot be used when reading from stdin '-'".to_owned(),
            ));
        }
        return Ok(OutputTarget::File(PathBuf::from(input)));
    }
    match out.out.as_deref() {
        None | Some("-") => Ok(OutputTarget::Stdout),
        Some(path) => Ok(OutputTarget::File(PathBuf::from(path))),
    }
}

/// Exports `file_id` from `engine` and writes the GPX XML to `target`, returning byte count.
pub fn write_gpx_output(
    engine: &GpxEngine,
    file_id: Uuid,
    options: ExportOptions,
    target: &OutputTarget,
) -> CliResult<usize> {
    let bytes = queries::export_file(engine, file_id, options)
        .ok_or_else(|| CliError::General("failed to export GPX file from engine".to_owned()))?;
    write_bytes_to_target(&bytes, target)?;
    Ok(bytes.len())
}

/// Writes raw bytes to stdout or a file (creating parent directories if needed).
pub fn write_bytes_to_target(bytes: &[u8], target: &OutputTarget) -> CliResult<()> {
    match target {
        OutputTarget::Stdout => {
            let mut stdout = io::stdout().lock();
            stdout.write_all(bytes)?;
            stdout.flush()?;
        }
        OutputTarget::File(path) => {
            if let Some(parent) = path.parent()
                && !parent.as_os_str().is_empty()
            {
                fs::create_dir_all(parent).map_err(|e| {
                    CliError::FileError(format!(
                        "failed to create directory '{}': {e}",
                        parent.display()
                    ))
                })?;
            }
            fs::write(path, bytes).map_err(|e| {
                CliError::FileError(format!("failed to write '{}': {e}", path.display()))
            })?;
        }
    }
    Ok(())
}

/// Emits a mutating command's summary to stdout ONLY when GPX was written to a file.
/// When GPX is written to stdout (`-o -`), stdout must remain pure GPX XML.
pub fn emit_edit_summary(
    output_mode: OutputMode,
    target: &OutputTarget,
    summary: &EditSummary,
) -> CliResult<()> {
    if target.is_stdout() {
        return Ok(());
    }
    print_result(output_mode, summary, || {
        format!(
            "{}: {} -> {} ({} -> {} points, {} -> {} waypoints, {} bytes)",
            summary.operation,
            summary.input,
            summary.output,
            summary.points_before,
            summary.points_after,
            summary.waypoints_before,
            summary.waypoints_after,
            summary.bytes_written
        )
    })
}

/// Counts total trackpoints and waypoints in a file.
pub fn file_counts(engine: &GpxEngine, file_id: Uuid) -> (usize, usize) {
    let Some(s) = engine.file_structure(&FileId(file_id)) else {
        return (0, 0);
    };
    let track_pts: usize = s
        .tracks
        .iter()
        .flat_map(|t| t.segments.iter())
        .map(|seg| seg.len)
        .sum();
    let route_pts: usize = s.routes.iter().map(|r| r.segment.len).sum();
    (track_pts + route_pts, s.waypoints.len())
}

/// Converts `gpx_engine::LngLatBounds` into `Option<BBox>` (None if bounds are empty/inverted).
pub fn bbox_from_engine_bounds(bounds: &LngLatBounds) -> Option<BBox> {
    let (sw, ne) = (&bounds.sw, &bounds.ne);
    if sw.lng.is_finite()
        && ne.lng.is_finite()
        && sw.lat.is_finite()
        && ne.lat.is_finite()
        && sw.lng <= ne.lng
        && sw.lat <= ne.lat
    {
        Some(BBox {
            west: sw.lng,
            south: sw.lat,
            east: ne.lng,
            north: ne.lat,
        })
    } else {
        None
    }
}

/// Parses an RFC3339 timestamp string into milliseconds since the Unix epoch.
pub fn parse_rfc3339_ms(raw: &str) -> CliResult<f64> {
    let dt = DateTime::parse_from_rfc3339(raw)
        .map_err(|e| CliError::InvalidInput(format!("invalid RFC3339 timestamp '{raw}': {e}")))?;
    Ok(dt.timestamp_millis() as f64)
}

/// Sanitizes a GPX file/track name into a safe filename stem.
pub fn sanitize_stem(name: &str) -> String {
    let cleaned: String = name
        .chars()
        .map(|c| {
            if c.is_ascii_alphanumeric() || c == '-' || c == '_' {
                c
            } else {
                '_'
            }
        })
        .collect();
    let trimmed = cleaned.trim_matches('_');
    if trimmed.is_empty() {
        "track".to_owned()
    } else {
        trimmed.to_owned()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_load_rejects_non_gpx_root() {
        let err =
            load_single_file_from_bytes(b"<!DOCTYPE html><html><body>page</body></html>", "page")
                .unwrap_err();
        assert!(matches!(err, CliError::InvalidInput(_)));
        let message = err.to_string();
        assert!(
            message.contains("html") || message.contains("gpx"),
            "{message}"
        );
    }

    #[test]
    fn test_load_accepts_empty_gpx_document() {
        let (engine, file_id) =
            load_single_file_from_bytes(br#"<gpx version="1.1"></gpx>"#, "empty").unwrap();
        let (points, waypoints) = file_counts(&engine, file_id);
        assert_eq!((points, waypoints), (0, 0));
    }

    #[test]
    fn test_load_rejects_invalid_or_missing_coordinates() {
        for xml in [
            br#"<gpx><trk><trkseg><trkpt lat="not-a-number" lon="also-bad"/></trkseg></trk></gpx>"#
                .as_slice(),
            br#"<gpx><trk><trkseg><trkpt lon="4.4"/></trkseg></trk></gpx>"#.as_slice(),
            br#"<gpx><trk><trkseg><trkpt lat="91" lon="200"/></trkseg></trk></gpx>"#.as_slice(),
        ] {
            let err = load_single_file_from_bytes(xml, "bad").unwrap_err();
            assert!(matches!(err, CliError::InvalidInput(_)), "{err}");
        }
    }
}
