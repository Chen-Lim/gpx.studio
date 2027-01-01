//! Stateless in-memory multi-step GPX `pipeline` runner.

use std::fs;
use std::io::{self, Read};

use clap::Args;
use gpx_engine::api::commands as gpx_cmd;
use gpx_engine::{ExportOptions, FileId, WaypointId};
use serde::{Deserialize, Serialize};
use uuid::Uuid;

use crate::commands::crs_cmd::{CrsApply, CrsKind, apply_crs, mask_from_args};
use crate::commands::edit::{
    DEFAULT_SMOOTH_WINDOW_M, OutputFormat, apply_clip, apply_convert, apply_crop_with_selector,
    apply_insert_anchor, apply_loop_start, apply_metadata, apply_reverse, apply_round_trip,
    apply_simplify, apply_smooth, apply_style, apply_time, write_export_output,
};
use crate::commands::elevation_cmd::apply_calibrate_elevation;
use crate::commands::io::{
    GpxEngine, OutputTarget, SelectorArgs, apply_selector, check_outcome, file_counts,
    load_single_file,
};
use crate::commands::match_cmd::apply_match_on_engine;
use crate::commands::waypoint::resolve_waypoint_id;
use crate::config::Config;
use crate::matching::MatchOptions;
use crate::output::{OutputMode, print_result};
use crate::types::{BBox, CliError, CliResult, DataMode, GapStrategy, LatLon, RoutingProfile};

#[derive(Debug, Args)]
pub struct PipelineArgs {
    /// Path to JSON pipeline spec file, or `-` to read spec from stdin.
    #[arg(long)]
    pub spec: String,

    /// Override the `input` GPX path declared in the pipeline spec.
    #[arg(short = 'i', long)]
    pub input: Option<String>,

    /// Override the `output` GPX path declared in the pipeline spec (`-` for stdout).
    #[arg(short = 'o', long = "output", alias = "out", alias = "output-file")]
    pub out: Option<String>,
}

/// JSON specification for an in-memory GPX processing pipeline.
#[derive(Debug, Clone, Deserialize)]
pub struct PipelineSpec {
    pub input: String,
    #[serde(default)]
    pub output: Option<String>,
    pub steps: Vec<PipelineStep>,
}

/// Accepts a bounding box either as `{ west, south, east, north }` or `"west,south,east,north"`.
#[derive(Debug, Clone, Deserialize)]
#[serde(untagged)]
pub enum BBoxSpec {
    Struct(BBox),
    Str(String),
}

impl BBoxSpec {
    pub fn to_bbox(&self) -> CliResult<BBox> {
        match self {
            BBoxSpec::Struct(b) => BBox::new(b.west, b.south, b.east, b.north),
            BBoxSpec::Str(s) => s.parse(),
        }
    }
}

fn default_true() -> bool {
    true
}

/// Optional sub-element selector embedded inside a pipeline step.
#[derive(Debug, Clone, Default, Deserialize)]
pub struct StepSelector {
    pub track: Option<usize>,
    pub segment: Option<usize>,
    pub route: Option<usize>,
}

impl From<&StepSelector> for SelectorArgs {
    fn from(s: &StepSelector) -> Self {
        SelectorArgs {
            track: s.track,
            segment: s.segment,
            route: s.route,
        }
    }
}

/// Ordered operations supported by `gpx-cli pipeline`.
#[derive(Debug, Clone, Deserialize)]
#[serde(tag = "op", rename_all = "snake_case")]
pub enum PipelineStep {
    #[serde(alias = "reduce")]
    Simplify {
        #[serde(default)]
        tolerance: Option<f64>,
        #[serde(default)]
        max_points: Option<usize>,
        #[serde(flatten)]
        selector: StepSelector,
    },
    #[serde(alias = "clean")]
    Clip {
        bbox: BBoxSpec,
        #[serde(default, alias = "outside")]
        invert: bool,
        #[serde(default)]
        trackpoints: Option<bool>,
        #[serde(default)]
        waypoints: Option<bool>,
        #[serde(flatten)]
        selector: StepSelector,
    },
    Crop {
        #[serde(default)]
        start: u32,
        end: u32,
        #[serde(flatten)]
        selector: StepSelector,
    },
    Reverse {
        #[serde(flatten)]
        selector: StepSelector,
    },
    #[serde(alias = "round-trip")]
    RoundTrip {
        #[serde(flatten)]
        selector: StepSelector,
    },
    #[serde(alias = "loop-start")]
    LoopStart {
        index: u32,
        #[serde(flatten)]
        selector: StepSelector,
    },
    Convert {
        #[serde(flatten)]
        selector: StepSelector,
    },
    Time {
        #[serde(default)]
        start: Option<String>,
        #[serde(default)]
        speed: Option<f64>,
        #[serde(default)]
        ratio: Option<f64>,
        #[serde(default)]
        artificial: bool,
        #[serde(default)]
        duration: Option<f64>,
        #[serde(flatten)]
        selector: StepSelector,
    },
    Metadata {
        #[serde(default)]
        name: Option<String>,
        #[serde(default)]
        desc: Option<String>,
        #[serde(flatten)]
        selector: StepSelector,
    },
    Style {
        #[serde(default)]
        color: Option<String>,
        #[serde(default)]
        opacity: Option<f64>,
        #[serde(default)]
        width: Option<f64>,
        #[serde(flatten)]
        selector: StepSelector,
    },
    Smooth {
        #[serde(default = "default_smooth_window")]
        window: f64,
        #[serde(flatten)]
        selector: StepSelector,
    },
    #[serde(alias = "insert-anchor")]
    InsertAnchor {
        lat: f64,
        lon: f64,
        #[serde(flatten)]
        selector: StepSelector,
    },
    #[serde(alias = "waypoint-add")]
    WaypointAdd {
        lat: f64,
        lon: f64,
        #[serde(default)]
        ele: Option<f64>,
        #[serde(default)]
        name: String,
        #[serde(default)]
        desc: String,
        #[serde(default)]
        icon: String,
        #[serde(default)]
        link: String,
    },
    #[serde(alias = "waypoint-move")]
    WaypointMove {
        index: String,
        lat: f64,
        lon: f64,
        #[serde(default)]
        ele: Option<f64>,
    },
    #[serde(alias = "waypoint-remove")]
    WaypointRemove { index: String },
    #[serde(alias = "elevation", alias = "drape", alias = "calibrate-elevation")]
    CalibrateElevation {
        #[serde(default)]
        mode: DataMode,
        #[serde(default)]
        region: Option<String>,
        #[serde(flatten)]
        selector: StepSelector,
    },
    Match {
        #[serde(default)]
        profile: RoutingProfile,
        #[serde(default)]
        mode: DataMode,
        #[serde(default)]
        region: Option<String>,
        #[serde(default = "default_match_radius")]
        radius: f64,
        #[serde(default = "default_gps_accuracy")]
        gps_accuracy: f64,
        #[serde(default)]
        gap_strategy: GapStrategy,
        #[serde(default)]
        allow_private: bool,
        #[serde(default)]
        calibrate_elevation: bool,
        #[serde(flatten)]
        selector: StepSelector,
    },
    Crs {
        from: CrsKind,
        to: CrsKind,
        #[serde(default)]
        mask_bbox: Option<BBoxSpec>,
        #[serde(default)]
        exclude_bbox: Vec<BBoxSpec>,
        #[serde(default)]
        force_mask: bool,
        #[serde(default)]
        offline: bool,
        #[serde(flatten)]
        selector: StepSelector,
    },
    Export {
        #[serde(default)]
        format: OutputFormat,
        #[serde(default = "default_true")]
        time: bool,
        #[serde(default = "default_true")]
        hr: bool,
        #[serde(default = "default_true")]
        cad: bool,
        #[serde(default = "default_true")]
        atemp: bool,
        #[serde(default = "default_true")]
        power: bool,
        #[serde(default = "default_true")]
        osm: bool,
    },
}

fn default_match_radius() -> f64 {
    50.0
}

fn default_gps_accuracy() -> f64 {
    15.0
}

fn default_smooth_window() -> f64 {
    DEFAULT_SMOOTH_WINDOW_M
}

impl PipelineStep {
    fn op_name(&self) -> &'static str {
        match self {
            PipelineStep::Simplify { .. } => "simplify",
            PipelineStep::Clip { .. } => "clip",
            PipelineStep::Crop { .. } => "crop",
            PipelineStep::Reverse { .. } => "reverse",
            PipelineStep::RoundTrip { .. } => "round_trip",
            PipelineStep::LoopStart { .. } => "loop_start",
            PipelineStep::Convert { .. } => "convert",
            PipelineStep::Time { .. } => "time",
            PipelineStep::Metadata { .. } => "metadata",
            PipelineStep::Style { .. } => "style",
            PipelineStep::Smooth { .. } => "smooth",
            PipelineStep::InsertAnchor { .. } => "insert_anchor",
            PipelineStep::WaypointAdd { .. } => "waypoint_add",
            PipelineStep::WaypointMove { .. } => "waypoint_move",
            PipelineStep::WaypointRemove { .. } => "waypoint_remove",
            PipelineStep::CalibrateElevation { .. } => "calibrate_elevation",
            PipelineStep::Match { .. } => "match",
            PipelineStep::Crs { .. } => "crs",
            PipelineStep::Export { .. } => "export",
        }
    }
}

#[derive(Debug, Clone, Serialize)]
pub struct StepReport {
    pub step: usize,
    pub op: String,
    pub points_after: usize,
    pub waypoints_after: usize,
}

#[derive(Debug, Clone, Serialize)]
pub struct PipelineSummary {
    pub input: String,
    pub output: String,
    pub steps_executed: usize,
    pub points_before: usize,
    pub points_after: usize,
    pub waypoints_before: usize,
    pub waypoints_after: usize,
    pub bytes_written: usize,
    pub steps: Vec<StepReport>,
}

/// Executes all pipeline steps in memory on a single `GpxEngine`.
///
/// Returns `(export_options, output_format, reports)`. The last `export` step wins; missing
/// `format` stays GPX.
pub fn execute_pipeline_steps(
    engine: &mut GpxEngine,
    file_id: Uuid,
    steps: &[PipelineStep],
    config: &Config,
) -> CliResult<(ExportOptions, OutputFormat, Vec<StepReport>)> {
    let mut export_options = ExportOptions::ALL;
    let mut output_format = OutputFormat::Gpx;
    let mut reports = Vec::with_capacity(steps.len());

    for (idx, step) in steps.iter().enumerate() {
        let op = step.op_name();
        match step {
            PipelineStep::Simplify {
                tolerance,
                max_points,
                selector,
            } => {
                apply_selector(engine, file_id, &selector.into())?;
                apply_simplify(engine, *tolerance, *max_points)?;
            }
            PipelineStep::Clip {
                bbox,
                invert,
                trackpoints,
                waypoints,
                selector,
            } => {
                apply_selector(engine, file_id, &selector.into())?;
                let b = bbox.to_bbox()?;
                apply_clip(engine, b, *invert, *trackpoints, *waypoints)?;
            }
            PipelineStep::Crop {
                start,
                end,
                selector,
            } => {
                apply_crop_with_selector(engine, file_id, &selector.into(), *start, *end)?;
            }
            PipelineStep::Reverse { selector } => {
                apply_selector(engine, file_id, &selector.into())?;
                apply_reverse(engine)?;
            }
            PipelineStep::RoundTrip { selector } => {
                apply_selector(engine, file_id, &selector.into())?;
                apply_round_trip(engine)?;
            }
            PipelineStep::LoopStart { index, selector } => {
                apply_selector(engine, file_id, &selector.into())?;
                apply_loop_start(engine, *index)?;
            }
            PipelineStep::Convert { selector } => {
                apply_selector(engine, file_id, &selector.into())?;
                apply_convert(engine)?;
            }
            PipelineStep::Time {
                start,
                speed,
                ratio,
                artificial,
                duration,
                selector,
            } => {
                apply_selector(engine, file_id, &selector.into())?;
                apply_time(
                    engine,
                    start.as_deref(),
                    *speed,
                    *ratio,
                    *artificial,
                    *duration,
                )?;
            }
            PipelineStep::Metadata {
                name,
                desc,
                selector,
            } => {
                let sel: SelectorArgs = selector.into();
                apply_selector(engine, file_id, &sel)?;
                apply_metadata(engine, file_id, &sel, name.as_deref(), desc.as_deref())?;
            }
            PipelineStep::Style {
                color,
                opacity,
                width,
                selector,
            } => {
                apply_selector(engine, file_id, &selector.into())?;
                apply_style(engine, color.as_deref(), *opacity, *width)?;
            }
            PipelineStep::Smooth { window, selector } => {
                apply_selector(engine, file_id, &selector.into())?;
                apply_smooth(engine, *window)?;
            }
            PipelineStep::InsertAnchor { lat, lon, selector } => {
                apply_selector(engine, file_id, &selector.into())?;
                apply_insert_anchor(engine, LatLon::new(*lat, *lon)?)?;
            }
            PipelineStep::WaypointAdd {
                lat,
                lon,
                ele,
                name,
                desc,
                icon,
                link,
            } => {
                let p = LatLon::new(*lat, *lon)?;
                apply_selector(engine, file_id, &SelectorArgs::default())?;
                let outcome = gpx_cmd::new_waypoint(
                    engine,
                    p.lon,
                    p.lat,
                    ele.unwrap_or(f64::NAN),
                    name,
                    desc,
                    icon,
                    link,
                );
                check_outcome(&outcome, "pipeline waypoint_add")?;
            }
            PipelineStep::WaypointMove {
                index,
                lat,
                lon,
                ele,
            } => {
                let p = LatLon::new(*lat, *lon)?;
                let wpt_id = resolve_waypoint_id(engine, file_id, index)?;
                let current = engine.waypoint(&FileId(file_id), &WaypointId(wpt_id));
                let new_ele = match (*ele, current) {
                    (Some(value), _) => value,
                    (None, Some(waypoint)) if waypoint.has_ele => waypoint.ele,
                    _ => f64::NAN,
                };
                let outcome =
                    gpx_cmd::move_waypoint(engine, file_id, wpt_id, p.lon, p.lat, new_ele);
                check_outcome(&outcome, "pipeline waypoint_move")?;
            }
            PipelineStep::WaypointRemove { index } => {
                let wpt_id = resolve_waypoint_id(engine, file_id, index)?;
                let outcome = gpx_cmd::delete_waypoint(engine, file_id, wpt_id);
                check_outcome(&outcome, "pipeline waypoint_remove")?;
            }
            PipelineStep::CalibrateElevation {
                mode,
                region,
                selector,
            } => {
                apply_selector(engine, file_id, &selector.into())?;
                apply_calibrate_elevation(engine, config, *mode, region.clone())?;
            }
            PipelineStep::Match {
                profile,
                mode,
                region,
                radius,
                gps_accuracy,
                gap_strategy,
                allow_private,
                calibrate_elevation,
                selector,
            } => {
                let sel: SelectorArgs = selector.into();
                let options = MatchOptions {
                    profile: *profile,
                    mode: *mode,
                    gap_strategy: *gap_strategy,
                    gps_accuracy_m: *gps_accuracy,
                    search_radius_m: *radius,
                    allow_private: *allow_private,
                    region: region.clone(),
                };
                apply_match_on_engine(
                    engine,
                    file_id,
                    &sel,
                    config,
                    &options,
                    *calibrate_elevation,
                )?;
            }
            PipelineStep::Crs {
                from,
                to,
                mask_bbox,
                exclude_bbox,
                force_mask,
                offline,
                selector,
            } => {
                apply_selector(engine, file_id, &selector.into())?;
                let include_waypoints = selector.track.is_none()
                    && selector.segment.is_none()
                    && selector.route.is_none();
                let mask_bbox = mask_bbox.as_ref().map(BBoxSpec::to_bbox).transpose()?;
                let exclude = exclude_bbox
                    .iter()
                    .map(BBoxSpec::to_bbox)
                    .collect::<CliResult<Vec<_>>>()?;
                let mask = mask_from_args(mask_bbox, &exclude, *force_mask);
                apply_crs(
                    engine,
                    file_id,
                    CrsApply {
                        from: *from,
                        to: *to,
                        mask,
                        include_waypoints,
                        config,
                        offline: *offline,
                    },
                )?;
            }
            PipelineStep::Export {
                format,
                time,
                hr,
                cad,
                atemp,
                power,
                osm,
            } => {
                output_format = *format;
                export_options = ExportOptions {
                    time: *time,
                    hr: *hr,
                    cad: *cad,
                    atemp: *atemp,
                    power: *power,
                    osm: *osm,
                };
            }
        }

        let (pts, wpts) = file_counts(engine, file_id);
        reports.push(StepReport {
            step: idx,
            op: op.to_owned(),
            points_after: pts,
            waypoints_after: wpts,
        });
    }

    Ok((export_options, output_format, reports))
}

fn read_spec_string(spec_path: &str) -> CliResult<String> {
    if spec_path == "-" {
        let mut s = String::new();
        io::stdin().read_to_string(&mut s).map_err(|e| {
            CliError::FileError(format!("failed to read pipeline spec from stdin: {e}"))
        })?;
        Ok(s)
    } else {
        fs::read_to_string(spec_path).map_err(|e| {
            CliError::FileError(format!("failed to read pipeline spec '{spec_path}': {e}"))
        })
    }
}

/// Loads a pipeline spec from a file path or stdin (`-`).
pub fn load_pipeline_spec(spec_path: &str) -> CliResult<PipelineSpec> {
    let raw = read_spec_string(spec_path)?;
    serde_json::from_str(&raw)
        .map_err(|e| CliError::InvalidInput(format!("invalid pipeline JSON spec: {e}")))
}

/// Last `export` step wins; a spec with no export step writes GPX.
pub fn pipeline_output_format(spec: &PipelineSpec) -> OutputFormat {
    let mut output_format = OutputFormat::Gpx;
    for step in &spec.steps {
        if let PipelineStep::Export { format, .. } = step {
            output_format = *format;
        }
    }
    output_format
}

pub fn run_pipeline(args: PipelineArgs, config: &Config, output: OutputMode) -> CliResult<()> {
    let spec = load_pipeline_spec(&args.spec)?;
    let input_path = args.input.unwrap_or_else(|| spec.input.clone());
    let output_spec = args.out.or_else(|| spec.output.clone());
    run_pipeline_spec(&spec, input_path, output_spec, config, output)
}

/// Runs a loaded pipeline spec, overriding `input` / `output` without rewriting the spec file.
pub fn run_pipeline_spec(
    spec: &PipelineSpec,
    input_path: String,
    output_spec: Option<String>,
    config: &Config,
    output: OutputMode,
) -> CliResult<()> {
    let target = match output_spec.as_deref() {
        None | Some("-") => OutputTarget::Stdout,
        Some(p) => OutputTarget::File(p.into()),
    };

    let (mut engine, file_id) = load_single_file(&input_path)?;
    let (pts_before, wpt_before) = file_counts(&engine, file_id);
    let (export_options, output_format, reports) =
        execute_pipeline_steps(&mut engine, file_id, &spec.steps, config)?;
    let (pts_after, wpt_after) = file_counts(&engine, file_id);
    let bytes_written =
        write_export_output(&mut engine, file_id, export_options, output_format, &target)?;

    if target.is_stdout() {
        return Ok(());
    }

    let summary = PipelineSummary {
        input: input_path,
        output: target.display_string(),
        steps_executed: reports.len(),
        points_before: pts_before,
        points_after: pts_after,
        waypoints_before: wpt_before,
        waypoints_after: wpt_after,
        bytes_written,
        steps: reports,
    };
    print_result(output, &summary, || {
        format!(
            "pipeline: {} step(s), {} -> {} ({} -> {} points, {} -> {} waypoints, {} bytes)",
            summary.steps_executed,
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
