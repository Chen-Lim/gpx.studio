//! Mutating GPX commands backed by `gpx-engine`:
//! `simplify` (`reduce`), `clip` (`clean`), `crop`, `split`, `merge`, `extract`,
//! `reverse`, `round-trip`, `loop-start`, `convert`, `time`, `metadata`, `style`,
//! `smooth`, `insert-anchor`, `export`.

use std::fs;
use std::path::{Path, PathBuf};

use clap::{Args, ValueEnum};
use gpx_engine::api::{commands as gpx_cmd, queries};
use gpx_engine::{CleanType, ExportOptions, FileId, MergeType, SelectMode, SplitType};
use serde::{Deserialize, Serialize};
use uuid::Uuid;

use crate::commands::io::{
    EditSummary, GpxEngine, OutputArgs, OutputTarget, SelectorArgs, apply_selector, check_outcome,
    emit_edit_summary, file_counts, load_multiple_files, load_single_file, parse_rfc3339_ms,
    resolve_output_target, sanitize_stem, write_bytes_to_target, write_gpx_output,
};
use crate::geojson::export_geojson;
use crate::output::{OutputMode, print_result};
use crate::types::{BBox, CliError, CliResult, LatLon};

// ---------------------------------------------------------------------------
// simplify (alias: reduce)
// ---------------------------------------------------------------------------

#[derive(Debug, Args)]
pub struct SimplifyArgs {
    /// Input GPX file path (or `-` for stdin).
    pub input: String,

    #[command(flatten)]
    pub selector: SelectorArgs,

    #[command(flatten)]
    pub out: OutputArgs,

    /// Douglas-Peucker distance tolerance in meters.
    #[arg(long, conflicts_with = "max_points")]
    pub tolerance: Option<f64>,

    /// Target maximum number of trackpoints (computes exact tolerance via reduction distances).
    #[arg(long, conflicts_with = "tolerance")]
    pub max_points: Option<usize>,
}

/// Computes the exact tolerance (meters) to reduce the current selection to at most `max_points`,
/// or `None` if the selection already has `<= max_points`.
pub fn compute_tolerance_for_max_points(
    engine: &GpxEngine,
    max_points: usize,
) -> CliResult<Option<f64>> {
    if max_points < 2 {
        return Err(CliError::InvalidInput(
            "--max-points must be at least 2".to_owned(),
        ));
    }
    let mut dists = queries::reduction_distances(engine);
    if dists.len() <= max_points {
        return Ok(None);
    }
    // Sort descending; infinite values (segment endpoints) sort first.
    dists.sort_by(|a, b| b.total_cmp(a));
    let drop_dist = dists[max_points];
    let keep_dist = dists[max_points - 1];
    if !drop_dist.is_finite() {
        // More segment endpoints than max_points: drop all interior points.
        return Ok(Some(1e12));
    }
    let tol = if keep_dist.is_finite() && keep_dist > drop_dist {
        (drop_dist + keep_dist) * 0.5
    } else {
        drop_dist + 1e-6
    };
    Ok(Some(tol.max(1e-9)))
}

/// Applies simplification to the currently selected elements in `engine`.
/// Returns the effective tolerance used (if any reduction was applied).
pub fn apply_simplify(
    engine: &mut GpxEngine,
    tolerance: Option<f64>,
    max_points: Option<usize>,
) -> CliResult<Option<f64>> {
    let tol = match (tolerance, max_points) {
        (Some(t), None) => {
            if !(t.is_finite() && t > 0.0) {
                return Err(CliError::InvalidInput(format!(
                    "tolerance must be positive and finite, got {t}"
                )));
            }
            Some(t)
        }
        (None, Some(n)) => compute_tolerance_for_max_points(engine, n)?,
        (None, None) => {
            return Err(CliError::InvalidInput(
                "specify either --tolerance <meters> or --max-points <N>".to_owned(),
            ));
        }
        (Some(_), Some(_)) => {
            return Err(CliError::InvalidInput(
                "--tolerance and --max-points cannot be used together".to_owned(),
            ));
        }
    };

    if let Some(t) = tol {
        let outcome = gpx_cmd::reduce(engine, t);
        // If reduce reports "nothing to do" (no point within tolerance), treat as a valid no-op.
        if outcome.has_error() {
            let msg = serde_json::to_value(&outcome)
                .ok()
                .and_then(|v| v.get("error").and_then(|e| e.as_str()).map(str::to_owned))
                .unwrap_or_default();
            if !msg.to_ascii_lowercase().contains("nothing to do") {
                return Err(CliError::InvalidInput(format!("simplify: {msg}")));
            }
        }
    }
    Ok(tol)
}

pub fn run_simplify(args: SimplifyArgs, output: OutputMode) -> CliResult<()> {
    let target = resolve_output_target(&args.input, &args.out)?;
    let (mut engine, file_id) = load_single_file(&args.input)?;
    let (pts_before, wpt_before) = file_counts(&engine, file_id);
    apply_selector(&mut engine, file_id, &args.selector)?;
    let tol = apply_simplify(&mut engine, args.tolerance, args.max_points)?;
    let (pts_after, wpt_after) = file_counts(&engine, file_id);
    let bytes_written = write_gpx_output(&engine, file_id, ExportOptions::ALL, &target)?;
    let summary = EditSummary {
        operation: "simplify".to_owned(),
        input: args.input,
        output: target.display_string(),
        bytes_written,
        points_before: pts_before,
        points_after: pts_after,
        waypoints_before: wpt_before,
        waypoints_after: wpt_after,
        details: Some(serde_json::json!({
            "tolerance_m": tol,
            "max_points": args.max_points,
        })),
    };
    emit_edit_summary(output, &target, &summary)
}

// ---------------------------------------------------------------------------
// clip (alias: clean)
// ---------------------------------------------------------------------------

#[derive(Debug, Args)]
pub struct ClipArgs {
    /// Input GPX file path (or `-` for stdin).
    pub input: String,

    #[command(flatten)]
    pub selector: SelectorArgs,

    #[command(flatten)]
    pub out: OutputArgs,

    /// Bounding box `west,south,east,north` (WGS84 degrees).
    #[arg(long)]
    pub bbox: BBox,

    /// Remove points OUTSIDE the bounding box instead of inside.
    #[arg(long, visible_alias = "outside")]
    pub invert: bool,

    /// Remove matching trackpoints (if neither --trackpoints nor --waypoints is given, both are enabled).
    #[arg(long)]
    pub trackpoints: bool,

    /// Remove matching waypoints (if neither --trackpoints nor --waypoints is given, both are enabled).
    #[arg(long)]
    pub waypoints: bool,
}

pub fn apply_clip(
    engine: &mut GpxEngine,
    bbox: BBox,
    invert: bool,
    trackpoints: Option<bool>,
    waypoints: Option<bool>,
) -> CliResult<()> {
    let (trkpt, wpt) = match (trackpoints, waypoints) {
        (None, None) | (Some(false), Some(false)) => (true, true),
        (t, w) => (t.unwrap_or(false), w.unwrap_or(false)),
    };
    let clean_type = if invert {
        CleanType::Outside
    } else {
        CleanType::Inside
    };
    let outcome = gpx_cmd::clean(
        engine, bbox.west, bbox.south, bbox.east, bbox.north, clean_type, trkpt, wpt,
    );
    check_outcome(&outcome, "clip")
}

pub fn run_clip(args: ClipArgs, output: OutputMode) -> CliResult<()> {
    let target = resolve_output_target(&args.input, &args.out)?;
    let (mut engine, file_id) = load_single_file(&args.input)?;
    let (pts_before, wpt_before) = file_counts(&engine, file_id);
    apply_selector(&mut engine, file_id, &args.selector)?;
    let (trk_opt, wpt_opt) = if !args.trackpoints && !args.waypoints {
        (Some(true), Some(true))
    } else {
        (Some(args.trackpoints), Some(args.waypoints))
    };
    apply_clip(&mut engine, args.bbox, args.invert, trk_opt, wpt_opt)?;
    let (pts_after, wpt_after) = file_counts(&engine, file_id);
    let bytes_written = write_gpx_output(&engine, file_id, ExportOptions::ALL, &target)?;
    let summary = EditSummary {
        operation: "clip".to_owned(),
        input: args.input,
        output: target.display_string(),
        bytes_written,
        points_before: pts_before,
        points_after: pts_after,
        waypoints_before: wpt_before,
        waypoints_after: wpt_after,
        details: Some(serde_json::json!({
            "bbox": args.bbox,
            "mode": if args.invert { "outside" } else { "inside" },
        })),
    };
    emit_edit_summary(output, &target, &summary)
}

// ---------------------------------------------------------------------------
// crop
// ---------------------------------------------------------------------------

#[derive(Debug, Args)]
pub struct CropArgs {
    /// Input GPX file path (or `-` for stdin).
    pub input: String,

    #[command(flatten)]
    pub selector: SelectorArgs,

    #[command(flatten)]
    pub out: OutputArgs,

    /// First trackpoint index to keep (0-based, inclusive). Without `--track`, `--segment`,
    /// or `--route`, the range is applied independently to each track and route.
    #[arg(long, default_value_t = 0)]
    pub start: u32,

    /// Last trackpoint index to keep (0-based, inclusive).
    #[arg(long)]
    pub end: u32,
}

pub fn apply_crop(engine: &mut GpxEngine, start: u32, end: u32) -> CliResult<()> {
    let outcome = gpx_cmd::crop(engine, start, end);
    check_outcome(&outcome, "crop")
}

fn outcome_is_nothing_to_do(outcome: &gpx_engine::api::dto::Outcome) -> bool {
    serde_json::to_value(outcome)
        .ok()
        .and_then(|v| v.get("error").and_then(|e| e.as_str()).map(str::to_owned))
        .is_some_and(|msg| msg.to_ascii_lowercase().contains("nothing to do"))
}

/// Crops the current selection, or each track and route independently when no selector is given.
pub fn apply_crop_with_selector(
    engine: &mut GpxEngine,
    file_id: uuid::Uuid,
    selector: &SelectorArgs,
    start: u32,
    end: u32,
) -> CliResult<()> {
    if selector.track.is_some() || selector.segment.is_some() || selector.route.is_some() {
        apply_selector(engine, file_id, selector)?;
        return apply_crop(engine, start, end);
    }

    let structure = engine
        .file_structure(&FileId(file_id))
        .ok_or_else(|| CliError::InvalidInput("file not found in engine".to_owned()))?
        .clone();
    let mut changed = false;
    for track in &structure.tracks {
        let sel = gpx_cmd::select_tracks(
            engine,
            file_id,
            &[track.id.0],
            gpx_engine::SelectMode::Replace,
        );
        check_outcome(&sel, "select track for crop")?;
        let outcome = gpx_cmd::crop(engine, start, end);
        if outcome.has_error() {
            if outcome_is_nothing_to_do(&outcome) {
                continue;
            }
            check_outcome(&outcome, "crop")?;
        } else {
            changed = true;
        }
    }
    for route in &structure.routes {
        let sel = gpx_cmd::select_routes(
            engine,
            file_id,
            &[route.id.0],
            gpx_engine::SelectMode::Replace,
        );
        check_outcome(&sel, "select route for crop")?;
        let outcome = gpx_cmd::crop(engine, start, end);
        if outcome.has_error() {
            if outcome_is_nothing_to_do(&outcome) {
                continue;
            }
            check_outcome(&outcome, "crop")?;
        } else {
            changed = true;
        }
    }
    if !changed {
        return Err(CliError::InvalidInput("crop: nothing to do".to_owned()));
    }
    Ok(())
}

pub fn run_crop(args: CropArgs, output: OutputMode) -> CliResult<()> {
    let target = resolve_output_target(&args.input, &args.out)?;
    let (mut engine, file_id) = load_single_file(&args.input)?;
    let (pts_before, wpt_before) = file_counts(&engine, file_id);
    apply_crop_with_selector(&mut engine, file_id, &args.selector, args.start, args.end)?;
    let (pts_after, wpt_after) = file_counts(&engine, file_id);
    let bytes_written = write_gpx_output(&engine, file_id, ExportOptions::ALL, &target)?;
    let summary = EditSummary {
        operation: "crop".to_owned(),
        input: args.input,
        output: target.display_string(),
        bytes_written,
        points_before: pts_before,
        points_after: pts_after,
        waypoints_before: wpt_before,
        waypoints_after: wpt_after,
        details: Some(serde_json::json!({
            "start": args.start,
            "end": args.end,
        })),
    };
    emit_edit_summary(output, &target, &summary)
}

// ---------------------------------------------------------------------------
// split
// ---------------------------------------------------------------------------

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, ValueEnum, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum SplitLevel {
    #[default]
    File,
    Route,
    Track,
    Segment,
}

impl From<SplitLevel> for SplitType {
    fn from(level: SplitLevel) -> Self {
        match level {
            SplitLevel::File => SplitType::Files,
            SplitLevel::Route => SplitType::Routes,
            SplitLevel::Track => SplitType::Tracks,
            SplitLevel::Segment => SplitType::Segments,
        }
    }
}

#[derive(Debug, Args)]
pub struct SplitArgs {
    /// Input GPX file path (or `-` for stdin).
    pub input: String,

    #[command(flatten)]
    pub selector: SelectorArgs,

    /// Trackpoint index at which to cut (0-based).
    #[arg(long)]
    pub at: u32,

    /// Hierarchy level to split: file, route, track, or segment.
    #[arg(long, value_enum, default_value_t = SplitLevel::File)]
    pub level: SplitLevel,

    /// Output path (for `file` level: directory or stem pattern; for others: GPX file or `-`).
    #[arg(
        short = 'o',
        long = "output",
        alias = "out",
        alias = "output-file",
        conflicts_with = "in_place"
    )]
    pub out: Option<String>,

    /// Overwrite input file in place (for `route`, `track`, or `segment` levels).
    #[arg(long, conflicts_with = "out")]
    pub in_place: bool,
}

#[derive(Debug, Serialize)]
pub struct MultiFileOutput {
    pub operation: String,
    pub input: String,
    pub outputs: Vec<WrittenFileInfo>,
}

#[derive(Debug, Serialize)]
pub struct WrittenFileInfo {
    pub path: String,
    pub name: String,
    pub points: usize,
    pub waypoints: usize,
    pub bytes_written: usize,
}

fn resolve_split_paths(input: &str, out: Option<&str>, count: usize) -> CliResult<Vec<PathBuf>> {
    let default_stem = if input == "-" {
        "split".to_owned()
    } else {
        Path::new(input)
            .file_stem()
            .and_then(|s| s.to_str())
            .filter(|s| !s.is_empty())
            .unwrap_or("split")
            .to_owned()
    };

    match out {
        None => {
            let parent = if input == "-" {
                PathBuf::from(".")
            } else {
                Path::new(input)
                    .parent()
                    .filter(|p| !p.as_os_str().is_empty())
                    .unwrap_or_else(|| Path::new("."))
                    .to_path_buf()
            };
            Ok((1..=count)
                .map(|i| parent.join(format!("{default_stem}_{i}.gpx")))
                .collect())
        }
        Some(spec) => {
            if spec == "-" {
                return Err(CliError::InvalidInput(
                    "cannot write multiple split files to stdout '-'; pass an output directory or stem"
                        .to_owned(),
                ));
            }
            if spec.contains("{i}") || spec.contains("{n}") {
                return Ok((1..=count)
                    .map(|i| {
                        let s = spec
                            .replace("{i}", &i.to_string())
                            .replace("{n}", &i.to_string());
                        PathBuf::from(s)
                    })
                    .collect());
            }
            let p = Path::new(spec);
            let is_dir = p.is_dir()
                || spec.ends_with('/')
                || spec.ends_with(std::path::MAIN_SEPARATOR)
                || p.extension().is_none();
            if is_dir {
                fs::create_dir_all(p).map_err(|e| {
                    CliError::FileError(format!(
                        "failed to create output directory '{}': {e}",
                        p.display()
                    ))
                })?;
                Ok((1..=count)
                    .map(|i| p.join(format!("{default_stem}_{i}.gpx")))
                    .collect())
            } else {
                let parent = p
                    .parent()
                    .filter(|d| !d.as_os_str().is_empty())
                    .unwrap_or_else(|| Path::new("."));
                let stem = p
                    .file_stem()
                    .and_then(|s| s.to_str())
                    .unwrap_or(&default_stem);
                let ext = p.extension().and_then(|e| e.to_str()).unwrap_or("gpx");
                Ok((1..=count)
                    .map(|i| parent.join(format!("{stem}_{i}.{ext}")))
                    .collect())
            }
        }
    }
}

pub fn run_split(args: SplitArgs, output: OutputMode) -> CliResult<()> {
    let (mut engine, file_id) = load_single_file(&args.input)?;
    let (pts_before, wpt_before) = file_counts(&engine, file_id);
    apply_selector(&mut engine, file_id, &args.selector)?;

    let rev = queries::routing_revision(&engine);
    let outcome = gpx_cmd::split(&mut engine, rev, args.at, args.level.into());
    check_outcome(&outcome, "split")?;

    if args.level == SplitLevel::File {
        if args.in_place {
            return Err(CliError::InvalidInput(
                "--in-place cannot be used with --level file (produces multiple files)".to_owned(),
            ));
        }
        let ids: Vec<Uuid> = engine.order().iter().map(|id| id.0).collect();
        let paths = resolve_split_paths(&args.input, args.out.as_deref(), ids.len())?;
        let mut outputs = Vec::with_capacity(ids.len());
        for (id, path) in ids.into_iter().zip(paths) {
            let name = engine
                .file_structure(&FileId(id))
                .map(|s| s.name.clone())
                .unwrap_or_default();
            let (pts, wpts) = file_counts(&engine, id);
            let target = OutputTarget::File(path.clone());
            let bytes_written = write_gpx_output(&engine, id, ExportOptions::ALL, &target)?;
            outputs.push(WrittenFileInfo {
                path: path.display().to_string(),
                name,
                points: pts,
                waypoints: wpts,
                bytes_written,
            });
        }
        let result = MultiFileOutput {
            operation: "split".to_owned(),
            input: args.input,
            outputs,
        };
        return print_result(output, &result, || {
            result
                .outputs
                .iter()
                .map(|o| format!("{} ({} pts, {} bytes)", o.path, o.points, o.bytes_written))
                .collect::<Vec<_>>()
                .join("\n")
        });
    }

    let out_args = OutputArgs {
        out: args.out,
        in_place: args.in_place,
    };
    let target = resolve_output_target(&args.input, &out_args)?;
    let (pts_after, wpt_after) = file_counts(&engine, file_id);
    let bytes_written = write_gpx_output(&engine, file_id, ExportOptions::ALL, &target)?;
    let summary = EditSummary {
        operation: "split".to_owned(),
        input: args.input,
        output: target.display_string(),
        bytes_written,
        points_before: pts_before,
        points_after: pts_after,
        waypoints_before: wpt_before,
        waypoints_after: wpt_after,
        details: Some(serde_json::json!({
            "at": args.at,
            "level": args.level,
        })),
    };
    emit_edit_summary(output, &target, &summary)
}

// ---------------------------------------------------------------------------
// merge
// ---------------------------------------------------------------------------

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, ValueEnum, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum MergeKind {
    /// Connect trackpoints into a single continuous trace (`MergeType::Connect`).
    #[default]
    #[value(alias = "connect")]
    Traces,
    /// Keep separate tracks/segments grouped in one file (`MergeType::Group`).
    #[value(alias = "group")]
    Tracks,
}

impl From<MergeKind> for MergeType {
    fn from(kind: MergeKind) -> Self {
        match kind {
            MergeKind::Traces => MergeType::Connect,
            MergeKind::Tracks => MergeType::Group,
        }
    }
}

#[derive(Debug, Args)]
pub struct MergeArgs {
    /// One or more input GPX files to merge.
    #[arg(required = true)]
    pub inputs: Vec<String>,

    #[command(flatten)]
    pub out: OutputArgs,

    /// Merge mode: `traces` (connect into single segment) or `tracks` (group as separate tracks).
    #[arg(long, value_enum, default_value_t = MergeKind::Traces)]
    pub kind: MergeKind,

    /// Close time gaps between merged parts when timestamps are present.
    #[arg(long)]
    pub remove_gaps: bool,
}

pub fn run_merge(args: MergeArgs, output: OutputMode) -> CliResult<()> {
    let first_input =
        args.inputs.first().cloned().ok_or_else(|| {
            CliError::InvalidInput("at least one input file is required".to_owned())
        })?;
    let target = resolve_output_target(&first_input, &args.out)?;

    let (mut engine, ids) = load_multiple_files(&args.inputs)?;
    let pts_before: usize = ids.iter().map(|&id| file_counts(&engine, id).0).sum();
    let wpt_before: usize = ids.iter().map(|&id| file_counts(&engine, id).1).sum();

    if ids.len() == 1 {
        // Merging within a single file: select all tracks, or all segments of track 0, or all routes.
        let file_id = ids[0];
        let structure = engine
            .file_structure(&FileId(file_id))
            .ok_or_else(|| CliError::General("missing file structure".to_owned()))?
            .clone();
        if structure.tracks.len() > 1 {
            let trk_ids: Vec<Uuid> = structure.tracks.iter().map(|t| t.id.0).collect();
            let sel = gpx_cmd::select_tracks(&mut engine, file_id, &trk_ids, SelectMode::Replace);
            check_outcome(&sel, "select tracks for merge")?;
        } else if structure.tracks.len() == 1 && structure.tracks[0].segments.len() > 1 {
            let trk = &structure.tracks[0];
            let seg_ids: Vec<Uuid> = trk.segments.iter().map(|s| s.id.0).collect();
            let sel = gpx_cmd::select_segments(
                &mut engine,
                file_id,
                trk.id.0,
                &seg_ids,
                SelectMode::Replace,
            );
            check_outcome(&sel, "select segments for merge")?;
        } else if structure.routes.len() > 1 {
            let rte_ids: Vec<Uuid> = structure.routes.iter().map(|r| r.id.0).collect();
            let sel = gpx_cmd::select_routes(&mut engine, file_id, &rte_ids, SelectMode::Replace);
            check_outcome(&sel, "select routes for merge")?;
        }
    }

    let outcome = gpx_cmd::merge(&mut engine, args.kind.into(), args.remove_gaps);
    check_outcome(&outcome, "merge")?;

    let merged_id = engine
        .order()
        .first()
        .map(|id| id.0)
        .ok_or_else(|| CliError::General("no file remained after merge".to_owned()))?;
    let (pts_after, wpt_after) = file_counts(&engine, merged_id);
    let bytes_written = write_gpx_output(&engine, merged_id, ExportOptions::ALL, &target)?;
    let summary = EditSummary {
        operation: "merge".to_owned(),
        input: args.inputs.join(","),
        output: target.display_string(),
        bytes_written,
        points_before: pts_before,
        points_after: pts_after,
        waypoints_before: wpt_before,
        waypoints_after: wpt_after,
        details: Some(serde_json::json!({
            "input_count": args.inputs.len(),
            "kind": args.kind,
            "remove_gaps": args.remove_gaps,
        })),
    };
    emit_edit_summary(output, &target, &summary)
}

// ---------------------------------------------------------------------------
// extract
// ---------------------------------------------------------------------------

#[derive(Debug, Args)]
pub struct ExtractArgs {
    /// Input GPX file path (or `-` for stdin).
    pub input: String,

    #[command(flatten)]
    pub selector: SelectorArgs,

    /// Output directory for extracted GPX files (default: current directory).
    #[arg(short = 'o', long = "output", alias = "out", alias = "output-dir")]
    pub out: Option<PathBuf>,
}

pub fn run_extract(args: ExtractArgs, output: OutputMode) -> CliResult<()> {
    let (mut engine, file_id) = load_single_file(&args.input)?;
    apply_selector(&mut engine, file_id, &args.selector)?;

    let outcome = gpx_cmd::extract(&mut engine);
    check_outcome(&outcome, "extract")?;

    let ids: Vec<Uuid> = engine.order().iter().map(|id| id.0).collect();
    let out_dir = args.out.unwrap_or_else(|| PathBuf::from("."));
    fs::create_dir_all(&out_dir).map_err(|e| {
        CliError::FileError(format!(
            "failed to create output directory '{}': {e}",
            out_dir.display()
        ))
    })?;

    let mut outputs = Vec::with_capacity(ids.len());
    for (idx, id) in ids.into_iter().enumerate() {
        let name = engine
            .file_structure(&FileId(id))
            .map(|s| s.name.clone())
            .unwrap_or_else(|| format!("extracted_{}", idx + 1));
        let stem = sanitize_stem(&name);
        let filename = format!("{}_{}.gpx", stem, idx + 1);
        let path = out_dir.join(filename);
        let (pts, wpts) = file_counts(&engine, id);
        let target = OutputTarget::File(path.clone());
        let bytes_written = write_gpx_output(&engine, id, ExportOptions::ALL, &target)?;
        outputs.push(WrittenFileInfo {
            path: path.display().to_string(),
            name,
            points: pts,
            waypoints: wpts,
            bytes_written,
        });
    }

    let result = MultiFileOutput {
        operation: "extract".to_owned(),
        input: args.input,
        outputs,
    };
    print_result(output, &result, || {
        result
            .outputs
            .iter()
            .map(|o| format!("{} ({} pts, {} bytes)", o.path, o.points, o.bytes_written))
            .collect::<Vec<_>>()
            .join("\n")
    })
}

// ---------------------------------------------------------------------------
// reverse
// ---------------------------------------------------------------------------

#[derive(Debug, Args)]
pub struct ReverseArgs {
    /// Input GPX file path (or `-` for stdin).
    pub input: String,

    #[command(flatten)]
    pub selector: SelectorArgs,

    #[command(flatten)]
    pub out: OutputArgs,
}

pub fn apply_reverse(engine: &mut GpxEngine) -> CliResult<()> {
    let outcome = gpx_cmd::reverse(engine);
    check_outcome(&outcome, "reverse")
}

pub fn run_reverse(args: ReverseArgs, output: OutputMode) -> CliResult<()> {
    let target = resolve_output_target(&args.input, &args.out)?;
    let (mut engine, file_id) = load_single_file(&args.input)?;
    let (pts_before, wpt_before) = file_counts(&engine, file_id);
    apply_selector(&mut engine, file_id, &args.selector)?;
    apply_reverse(&mut engine)?;
    let (pts_after, wpt_after) = file_counts(&engine, file_id);
    let bytes_written = write_gpx_output(&engine, file_id, ExportOptions::ALL, &target)?;
    let summary = EditSummary {
        operation: "reverse".to_owned(),
        input: args.input,
        output: target.display_string(),
        bytes_written,
        points_before: pts_before,
        points_after: pts_after,
        waypoints_before: wpt_before,
        waypoints_after: wpt_after,
        details: None,
    };
    emit_edit_summary(output, &target, &summary)
}

// ---------------------------------------------------------------------------
// round-trip
// ---------------------------------------------------------------------------

#[derive(Debug, Args)]
pub struct RoundTripArgs {
    /// Input GPX file path (or `-` for stdin).
    pub input: String,

    #[command(flatten)]
    pub selector: SelectorArgs,

    #[command(flatten)]
    pub out: OutputArgs,
}

pub fn apply_round_trip(engine: &mut GpxEngine) -> CliResult<()> {
    let outcome = gpx_cmd::round_trip(engine);
    check_outcome(&outcome, "round-trip")
}

pub fn run_round_trip(args: RoundTripArgs, output: OutputMode) -> CliResult<()> {
    let target = resolve_output_target(&args.input, &args.out)?;
    let (mut engine, file_id) = load_single_file(&args.input)?;
    let (pts_before, wpt_before) = file_counts(&engine, file_id);
    apply_selector(&mut engine, file_id, &args.selector)?;
    apply_round_trip(&mut engine)?;
    let (pts_after, wpt_after) = file_counts(&engine, file_id);
    let bytes_written = write_gpx_output(&engine, file_id, ExportOptions::ALL, &target)?;
    let summary = EditSummary {
        operation: "round-trip".to_owned(),
        input: args.input,
        output: target.display_string(),
        bytes_written,
        points_before: pts_before,
        points_after: pts_after,
        waypoints_before: wpt_before,
        waypoints_after: wpt_after,
        details: None,
    };
    emit_edit_summary(output, &target, &summary)
}

// ---------------------------------------------------------------------------
// loop-start
// ---------------------------------------------------------------------------

#[derive(Debug, Args)]
pub struct LoopStartArgs {
    /// Input GPX file path (or `-` for stdin).
    pub input: String,

    #[command(flatten)]
    pub selector: SelectorArgs,

    #[command(flatten)]
    pub out: OutputArgs,

    /// 0-based trackpoint index to become the new start of the loop.
    #[arg(long)]
    pub index: u32,
}

pub fn apply_loop_start(engine: &mut GpxEngine, index: u32) -> CliResult<()> {
    let rev = queries::routing_revision(engine);
    let outcome = gpx_cmd::change_loop_start(engine, rev, index);
    check_outcome(&outcome, "loop-start")
}

pub fn run_loop_start(args: LoopStartArgs, output: OutputMode) -> CliResult<()> {
    let target = resolve_output_target(&args.input, &args.out)?;
    let (mut engine, file_id) = load_single_file(&args.input)?;
    let (pts_before, wpt_before) = file_counts(&engine, file_id);
    apply_selector(&mut engine, file_id, &args.selector)?;
    apply_loop_start(&mut engine, args.index)?;
    let (pts_after, wpt_after) = file_counts(&engine, file_id);
    let bytes_written = write_gpx_output(&engine, file_id, ExportOptions::ALL, &target)?;
    let summary = EditSummary {
        operation: "loop-start".to_owned(),
        input: args.input,
        output: target.display_string(),
        bytes_written,
        points_before: pts_before,
        points_after: pts_after,
        waypoints_before: wpt_before,
        waypoints_after: wpt_after,
        details: Some(serde_json::json!({ "index": args.index })),
    };
    emit_edit_summary(output, &target, &summary)
}

// ---------------------------------------------------------------------------
// convert
// ---------------------------------------------------------------------------

#[derive(Debug, Args)]
pub struct ConvertArgs {
    /// Input GPX file path (or `-` for stdin).
    pub input: String,

    #[command(flatten)]
    pub selector: SelectorArgs,

    #[command(flatten)]
    pub out: OutputArgs,
}

pub fn apply_convert(engine: &mut GpxEngine) -> CliResult<()> {
    let outcome = gpx_cmd::convert(engine);
    check_outcome(&outcome, "convert")
}

pub fn run_convert(args: ConvertArgs, output: OutputMode) -> CliResult<()> {
    let target = resolve_output_target(&args.input, &args.out)?;
    let (mut engine, file_id) = load_single_file(&args.input)?;
    let (pts_before, wpt_before) = file_counts(&engine, file_id);
    apply_selector(&mut engine, file_id, &args.selector)?;
    apply_convert(&mut engine)?;
    let (pts_after, wpt_after) = file_counts(&engine, file_id);
    let bytes_written = write_gpx_output(&engine, file_id, ExportOptions::ALL, &target)?;
    let structure = engine.file_structure(&FileId(file_id));
    let summary = EditSummary {
        operation: "convert".to_owned(),
        input: args.input,
        output: target.display_string(),
        bytes_written,
        points_before: pts_before,
        points_after: pts_after,
        waypoints_before: wpt_before,
        waypoints_after: wpt_after,
        details: structure.map(|s| {
            serde_json::json!({
                "tracks": s.tracks.len(),
                "routes": s.routes.len(),
            })
        }),
    };
    emit_edit_summary(output, &target, &summary)
}

// ---------------------------------------------------------------------------
// time
// ---------------------------------------------------------------------------

#[derive(Debug, Args)]
pub struct TimeArgs {
    /// Input GPX file path (or `-` for stdin).
    pub input: String,

    #[command(flatten)]
    pub selector: SelectorArgs,

    #[command(flatten)]
    pub out: OutputArgs,

    /// Start timestamp in RFC3339 format (e.g. `2026-01-01T08:00:00Z`).
    #[arg(long)]
    pub start: Option<String>,

    /// Speed in km/h (for artificial timestamps or filling missing timestamps).
    #[arg(long)]
    pub speed: Option<f64>,

    /// Duration scale ratio for existing timestamps (default: 1.0).
    #[arg(long)]
    pub ratio: Option<f64>,

    /// Generate artificial timestamps from scratch instead of shifting/scaling existing ones.
    #[arg(long)]
    pub artificial: bool,

    /// Total duration in seconds (for `--artificial`; alternative to `--speed`).
    #[arg(long)]
    pub duration: Option<f64>,
}

pub fn apply_time(
    engine: &mut GpxEngine,
    start: Option<&str>,
    speed: Option<f64>,
    ratio: Option<f64>,
    artificial: bool,
    duration: Option<f64>,
) -> CliResult<()> {
    let global = &engine.statistics().global;
    let start_ms = match start {
        Some(raw) => parse_rfc3339_ms(raw)?,
        None => global.start_time.map(|t| t as f64).ok_or_else(|| {
            CliError::InvalidInput(
                "--start <RFC3339> is required when the GPX has no existing timestamps".to_owned(),
            )
        })?,
    };

    if artificial {
        let total_time_s = match (duration, speed) {
            (Some(d), _) => {
                if !(d.is_finite() && d > 0.0) {
                    return Err(CliError::InvalidInput(format!(
                        "--duration must be positive, got {d}"
                    )));
                }
                d
            }
            (None, Some(v)) => {
                if !(v.is_finite() && v > 0.0) {
                    return Err(CliError::InvalidInput(format!(
                        "--speed must be positive, got {v}"
                    )));
                }
                if global.total_distance <= 0.0 {
                    return Err(CliError::InvalidInput(
                        "cannot derive duration from --speed on a zero-distance track; pass --duration"
                            .to_owned(),
                    ));
                }
                (global.total_distance / v) * 3600.0
            }
            (None, None) => {
                return Err(CliError::InvalidInput(
                    "--artificial requires either --duration <secs> or --speed <km/h>".to_owned(),
                ));
            }
        };
        let outcome = gpx_cmd::create_artificial_timestamps(engine, start_ms, total_time_s);
        check_outcome(&outcome, "time (artificial)")
    } else {
        let eff_speed = speed
            .or_else(|| global.moving_speed())
            .or_else(|| global.total_speed())
            .unwrap_or(10.0);
        let eff_ratio = ratio.unwrap_or(1.0);
        if !(eff_speed.is_finite() && eff_speed > 0.0) {
            return Err(CliError::InvalidInput(format!(
                "--speed must be positive, got {eff_speed}"
            )));
        }
        if !(eff_ratio.is_finite() && eff_ratio > 0.0) {
            return Err(CliError::InvalidInput(format!(
                "--ratio must be positive, got {eff_ratio}"
            )));
        }
        let outcome = gpx_cmd::change_timestamps(engine, start_ms, eff_speed, eff_ratio);
        check_outcome(&outcome, "time")
    }
}

pub fn run_time(args: TimeArgs, output: OutputMode) -> CliResult<()> {
    let target = resolve_output_target(&args.input, &args.out)?;
    let (mut engine, file_id) = load_single_file(&args.input)?;
    let (pts_before, wpt_before) = file_counts(&engine, file_id);
    apply_selector(&mut engine, file_id, &args.selector)?;
    apply_time(
        &mut engine,
        args.start.as_deref(),
        args.speed,
        args.ratio,
        args.artificial,
        args.duration,
    )?;
    let (pts_after, wpt_after) = file_counts(&engine, file_id);
    let bytes_written = write_gpx_output(&engine, file_id, ExportOptions::ALL, &target)?;
    let g = &engine.statistics().global;
    let summary = EditSummary {
        operation: "time".to_owned(),
        input: args.input,
        output: target.display_string(),
        bytes_written,
        points_before: pts_before,
        points_after: pts_after,
        waypoints_before: wpt_before,
        waypoints_after: wpt_after,
        details: Some(serde_json::json!({
            "artificial": args.artificial,
            "start_time_ms": g.start_time,
            "end_time_ms": g.end_time,
            "total_time_s": g.total_time.map(|ms| ms as f64 / 1000.0),
        })),
    };
    emit_edit_summary(output, &target, &summary)
}

// ---------------------------------------------------------------------------
// metadata
// ---------------------------------------------------------------------------

#[derive(Debug, Args)]
pub struct MetadataArgs {
    /// Input GPX file path (or `-` for stdin).
    pub input: String,

    #[command(flatten)]
    pub selector: SelectorArgs,

    #[command(flatten)]
    pub out: OutputArgs,

    /// Set name metadata.
    #[arg(long)]
    pub name: Option<String>,

    /// Set description metadata.
    #[arg(long)]
    pub desc: Option<String>,
}

pub fn apply_metadata(
    engine: &mut GpxEngine,
    file_id: Uuid,
    selector: &SelectorArgs,
    name: Option<&str>,
    desc: Option<&str>,
) -> CliResult<()> {
    if name.is_none() && desc.is_none() {
        return Err(CliError::InvalidInput(
            "specify at least one of --name or --desc".to_owned(),
        ));
    }
    let structure = engine
        .file_structure(&FileId(file_id))
        .ok_or_else(|| CliError::General("missing file structure".to_owned()))?;
    let (cur_name, cur_desc) = if let Some(r_idx) = selector.route {
        let r = &structure.routes[r_idx];
        (
            r.info.name.clone().unwrap_or_default(),
            r.info.desc.clone().unwrap_or_default(),
        )
    } else if let Some(t_idx) = selector.track {
        let t = &structure.tracks[t_idx];
        (
            t.info.name.clone().unwrap_or_default(),
            t.info.desc.clone().unwrap_or_default(),
        )
    } else {
        (
            structure.name.clone(),
            structure.desc.clone().unwrap_or_default(),
        )
    };
    let final_name = name.map(str::to_owned).unwrap_or(cur_name);
    let final_desc = desc.map(str::to_owned).unwrap_or(cur_desc);
    let outcome = gpx_cmd::metadata(engine, &final_name, &final_desc);
    check_outcome(&outcome, "metadata")
}

pub fn run_metadata(args: MetadataArgs, output: OutputMode) -> CliResult<()> {
    let target = resolve_output_target(&args.input, &args.out)?;
    let (mut engine, file_id) = load_single_file(&args.input)?;
    let (pts_before, wpt_before) = file_counts(&engine, file_id);
    apply_selector(&mut engine, file_id, &args.selector)?;
    apply_metadata(
        &mut engine,
        file_id,
        &args.selector,
        args.name.as_deref(),
        args.desc.as_deref(),
    )?;
    let (pts_after, wpt_after) = file_counts(&engine, file_id);
    let bytes_written = write_gpx_output(&engine, file_id, ExportOptions::ALL, &target)?;
    let summary = EditSummary {
        operation: "metadata".to_owned(),
        input: args.input,
        output: target.display_string(),
        bytes_written,
        points_before: pts_before,
        points_after: pts_after,
        waypoints_before: wpt_before,
        waypoints_after: wpt_after,
        details: Some(serde_json::json!({
            "name": args.name,
            "desc": args.desc,
        })),
    };
    emit_edit_summary(output, &target, &summary)
}

// ---------------------------------------------------------------------------
// style
// ---------------------------------------------------------------------------

#[derive(Debug, Args)]
pub struct StyleArgs {
    /// Input GPX file path (or `-` for stdin).
    pub input: String,

    #[command(flatten)]
    pub selector: SelectorArgs,

    #[command(flatten)]
    pub out: OutputArgs,

    /// Line color (e.g. `#ff0000`).
    #[arg(long)]
    pub color: Option<String>,

    /// Line opacity (`0.0`..=`1.0`).
    #[arg(long)]
    pub opacity: Option<f64>,

    /// Line width in pixels.
    #[arg(long)]
    pub width: Option<f64>,
}

pub fn apply_style(
    engine: &mut GpxEngine,
    color: Option<&str>,
    opacity: Option<f64>,
    width: Option<f64>,
) -> CliResult<()> {
    if color.is_none() && opacity.is_none() && width.is_none() {
        return Err(CliError::InvalidInput(
            "specify at least one of --color, --opacity, or --width".to_owned(),
        ));
    }
    let outcome = gpx_cmd::style(engine, color, opacity, width);
    check_outcome(&outcome, "style")
}

pub fn run_style(args: StyleArgs, output: OutputMode) -> CliResult<()> {
    let target = resolve_output_target(&args.input, &args.out)?;
    let (mut engine, file_id) = load_single_file(&args.input)?;
    let (pts_before, wpt_before) = file_counts(&engine, file_id);
    apply_selector(&mut engine, file_id, &args.selector)?;
    apply_style(&mut engine, args.color.as_deref(), args.opacity, args.width)?;
    let (pts_after, wpt_after) = file_counts(&engine, file_id);
    let bytes_written = write_gpx_output(&engine, file_id, ExportOptions::ALL, &target)?;
    let summary = EditSummary {
        operation: "style".to_owned(),
        input: args.input,
        output: target.display_string(),
        bytes_written,
        points_before: pts_before,
        points_after: pts_after,
        waypoints_before: wpt_before,
        waypoints_after: wpt_after,
        details: Some(serde_json::json!({
            "color": args.color,
            "opacity": args.opacity,
            "width": args.width,
        })),
    };
    emit_edit_summary(output, &target, &summary)
}

// ---------------------------------------------------------------------------
// export
// ---------------------------------------------------------------------------

/// File format written by `export` and by a pipeline `export` step.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, ValueEnum, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum OutputFormat {
    /// GPX 1.1 XML (default).
    #[default]
    Gpx,
    /// GeoJSON FeatureCollection with track properties.
    Geojson,
}

impl OutputFormat {
    pub fn as_str(self) -> &'static str {
        match self {
            OutputFormat::Gpx => "gpx",
            OutputFormat::Geojson => "geojson",
        }
    }
}

/// Writes `file_id` as GPX or GeoJSON according to `format`.
pub fn write_export_output(
    engine: &mut GpxEngine,
    file_id: Uuid,
    options: ExportOptions,
    format: OutputFormat,
    target: &OutputTarget,
) -> CliResult<usize> {
    match format {
        OutputFormat::Gpx => write_gpx_output(engine, file_id, options, target),
        OutputFormat::Geojson => {
            let bytes = export_geojson(engine, file_id, options)?;
            write_bytes_to_target(&bytes, target)?;
            Ok(bytes.len())
        }
    }
}

#[derive(Debug, Args)]
pub struct ExportArgs {
    /// Input GPX file path (or `-` for stdin).
    pub input: String,

    #[command(flatten)]
    pub out: OutputArgs,

    /// File format to write: `gpx` (default) or `geojson`. A `.geojson` path does not change this.
    #[arg(long, value_enum, default_value_t = OutputFormat::Gpx)]
    pub output_format: OutputFormat,

    /// Strip `<time>` timestamps.
    #[arg(long)]
    pub no_time: bool,

    /// Strip heart-rate (`hr`) extensions.
    #[arg(long)]
    pub no_hr: bool,

    /// Strip cadence (`cad`) extensions.
    #[arg(long)]
    pub no_cad: bool,

    /// Strip temperature (`atemp`) extensions.
    #[arg(long)]
    pub no_atemp: bool,

    /// Strip power (`power`) extensions.
    #[arg(long)]
    pub no_power: bool,

    /// Strip OpenStreetMap surface/highway/scale extensions.
    #[arg(long)]
    pub no_osm: bool,
}

pub fn run_export(args: ExportArgs, output: OutputMode) -> CliResult<()> {
    if args.output_format == OutputFormat::Geojson && args.out.in_place {
        return Err(CliError::InvalidInput(
            "--output-format geojson cannot be used with --in-place".to_owned(),
        ));
    }
    let target = resolve_output_target(&args.input, &args.out)?;
    let (mut engine, file_id) = load_single_file(&args.input)?;
    let (pts, wpts) = file_counts(&engine, file_id);
    let options = ExportOptions {
        time: !args.no_time,
        hr: !args.no_hr,
        cad: !args.no_cad,
        atemp: !args.no_atemp,
        power: !args.no_power,
        osm: !args.no_osm,
    };
    let bytes_written =
        write_export_output(&mut engine, file_id, options, args.output_format, &target)?;
    let summary = EditSummary {
        operation: "export".to_owned(),
        input: args.input,
        output: target.display_string(),
        bytes_written,
        points_before: pts,
        points_after: pts,
        waypoints_before: wpts,
        waypoints_after: wpts,
        details: Some(serde_json::json!({
            "output_format": args.output_format,
            "time": options.time,
            "hr": options.hr,
            "cad": options.cad,
            "atemp": options.atemp,
            "power": options.power,
            "osm": options.osm,
        })),
    };
    emit_edit_summary(output, &target, &summary)
}

// ---------------------------------------------------------------------------
// smooth
// ---------------------------------------------------------------------------

/// Default elevation smoothing window, matching the engine statistics window of 0.1 km.
pub const DEFAULT_SMOOTH_WINDOW_M: f64 = 100.0;

#[derive(Debug, Args)]
pub struct SmoothArgs {
    /// Input GPX file path (or `-` for stdin).
    pub input: String,

    #[command(flatten)]
    pub selector: SelectorArgs,

    #[command(flatten)]
    pub out: OutputArgs,

    /// Averaging window in meters along the track (engine statistics use 100 m).
    #[arg(long, default_value_t = DEFAULT_SMOOTH_WINDOW_M)]
    pub window: f64,
}

fn elevation_is_present(ele: f64, present: bool) -> bool {
    present && ele.is_finite()
}

/// Window-average elevations inside each selected segment, keeping the segment endpoints.
/// Points whose GPX had no `<ele>` are skipped and left unchanged. A real `0` m elevation is kept.
pub fn smoothed_elevations(
    ele: &[f64],
    dist_km: &[f64],
    segment_starts: &[u32],
    window_m: f64,
    present: &[bool],
) -> CliResult<Vec<f64>> {
    if !(window_m.is_finite() && window_m > 0.0) {
        return Err(CliError::InvalidInput(format!(
            "smooth --window must be positive and finite, got {window_m}"
        )));
    }
    if ele.len() != dist_km.len() || ele.len() != present.len() {
        return Err(CliError::General(
            "elevation, distance, and presence buffers differ in length".to_owned(),
        ));
    }
    if ele.is_empty() {
        return Ok(Vec::new());
    }

    let mut bounds: Vec<usize> = if segment_starts.is_empty() {
        vec![0]
    } else {
        segment_starts.iter().map(|&s| s as usize).collect()
    };
    if bounds[0] != 0 {
        bounds.insert(0, 0);
    }
    bounds.push(ele.len());

    let window_km = window_m / 1000.0;
    let mut out = ele.to_vec();
    for pair in bounds.windows(2) {
        let start = pair[0];
        let end = pair[1];
        if end <= start + 2 {
            continue;
        }
        for i in (start + 1)..(end - 1) {
            if !elevation_is_present(ele[i], present[i]) {
                continue;
            }
            let mut sum = 0.0;
            let mut count = 0usize;
            for (j, elevation) in ele.iter().enumerate().take(end).skip(start) {
                if elevation_is_present(*elevation, present[j])
                    && (dist_km[j] - dist_km[i]).abs() <= window_km
                {
                    sum += *elevation;
                    count += 1;
                }
            }
            if count > 0 {
                out[i] = sum / count as f64;
            }
        }
    }
    for (value, present) in out.iter_mut().zip(present) {
        if !present {
            *value = f64::NAN;
        }
    }
    Ok(out)
}

pub fn apply_smooth(engine: &mut GpxEngine, window_m: f64) -> CliResult<()> {
    let ele = queries::ele(engine);
    if ele.is_empty() {
        return Err(CliError::InvalidInput(
            "smooth: selection has no trackpoints".to_owned(),
        ));
    }
    let present = queries::ele_present(engine);
    let smoothed = smoothed_elevations(
        ele,
        queries::total_distance(engine),
        queries::segment_starts(engine),
        window_m,
        present,
    )?;
    let outcome = gpx_cmd::elevation(engine, &smoothed);
    check_outcome(&outcome, "smooth")
}

pub fn run_smooth(args: SmoothArgs, output: OutputMode) -> CliResult<()> {
    let target = resolve_output_target(&args.input, &args.out)?;
    let (mut engine, file_id) = load_single_file(&args.input)?;
    let (pts_before, wpt_before) = file_counts(&engine, file_id);
    apply_selector(&mut engine, file_id, &args.selector)?;
    apply_smooth(&mut engine, args.window)?;
    let (pts_after, wpt_after) = file_counts(&engine, file_id);
    let bytes_written = write_gpx_output(&engine, file_id, ExportOptions::ALL, &target)?;
    let summary = EditSummary {
        operation: "smooth".to_owned(),
        input: args.input,
        output: target.display_string(),
        bytes_written,
        points_before: pts_before,
        points_after: pts_after,
        waypoints_before: wpt_before,
        waypoints_after: wpt_after,
        details: Some(serde_json::json!({
            "window_m": args.window,
        })),
    };
    emit_edit_summary(output, &target, &summary)
}

// ---------------------------------------------------------------------------
// insert-anchor
// ---------------------------------------------------------------------------

#[derive(Debug, Args)]
pub struct InsertAnchorArgs {
    /// Input GPX file path (or `-` for stdin).
    pub input: String,

    #[command(flatten)]
    pub selector: SelectorArgs,

    #[command(flatten)]
    pub out: OutputArgs,

    /// Anchor coordinate as `lat,lon`.
    #[arg(long)]
    pub at: LatLon,
}

pub fn apply_insert_anchor(engine: &mut GpxEngine, at: LatLon) -> CliResult<()> {
    if queries::lat(engine).is_empty() {
        return Err(CliError::InvalidInput(
            "insert-anchor: selection has no track segments".to_owned(),
        ));
    }
    let rev = queries::routing_revision(engine);
    let outcome = gpx_cmd::insert_anchor(engine, rev, at.lon, at.lat);
    if outcome.has_error() {
        let msg = serde_json::to_value(&outcome)
            .ok()
            .and_then(|v| v.get("error").and_then(|e| e.as_str()).map(str::to_owned))
            .unwrap_or_default();
        // The engine also returns "nothing to do" when the snapped point is already an
        // anchor. That is a successful no-op only after we know the selection has segments.
        if msg.to_ascii_lowercase().contains("nothing to do") {
            return Ok(());
        }
        return Err(CliError::InvalidInput(format!("insert-anchor: {msg}")));
    }
    Ok(())
}

pub fn run_insert_anchor(args: InsertAnchorArgs, output: OutputMode) -> CliResult<()> {
    let target = resolve_output_target(&args.input, &args.out)?;
    let (mut engine, file_id) = load_single_file(&args.input)?;
    let (pts_before, wpt_before) = file_counts(&engine, file_id);
    apply_selector(&mut engine, file_id, &args.selector)?;
    apply_insert_anchor(&mut engine, args.at)?;
    let (pts_after, wpt_after) = file_counts(&engine, file_id);
    let bytes_written = write_gpx_output(&engine, file_id, ExportOptions::ALL, &target)?;
    let summary = EditSummary {
        operation: "insert-anchor".to_owned(),
        input: args.input,
        output: target.display_string(),
        bytes_written,
        points_before: pts_before,
        points_after: pts_after,
        waypoints_before: wpt_before,
        waypoints_after: wpt_after,
        details: Some(serde_json::json!({
            "lat": args.at.lat,
            "lon": args.at.lon,
        })),
    };
    emit_edit_summary(output, &target, &summary)
}
