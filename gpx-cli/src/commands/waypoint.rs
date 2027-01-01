//! Waypoint CRUD subcommands: `list`, `add`, `edit`, `move`, `remove`.

use clap::{Args, Subcommand};
use gpx_engine::api::{commands as gpx_cmd, queries};
use gpx_engine::{ExportOptions, FileId, Waypoint, WaypointId};
use serde::Serialize;
use uuid::Uuid;

use crate::commands::io::{
    EditSummary, GpxEngine, OutputArgs, check_outcome, emit_edit_summary, file_counts,
    load_single_file, resolve_output_target, write_gpx_output,
};
use crate::output::{OutputMode, print_result};
use crate::types::{CliError, CliResult, LatLon};

#[derive(Debug, Args)]
pub struct WaypointArgs {
    #[command(subcommand)]
    pub action: WaypointAction,
}

#[derive(Debug, Subcommand)]
pub enum WaypointAction {
    /// List all waypoints in a GPX file.
    List {
        /// Input GPX file path (or `-` for stdin).
        input: String,
    },
    /// Add a new waypoint to a GPX file.
    Add {
        /// Input GPX file path (or `-` for stdin).
        input: String,
        #[command(flatten)]
        out: OutputArgs,
        /// Waypoint coordinates as `lat,lon`.
        #[arg(long)]
        at: LatLon,
        /// Elevation in meters. Omitted when not given, rather than written as 0.
        #[arg(long)]
        ele: Option<f64>,
        /// Waypoint name.
        #[arg(long, default_value = "")]
        name: String,
        /// Waypoint description.
        #[arg(long, default_value = "")]
        desc: String,
        /// Waypoint icon / symbol (`<sym>`).
        #[arg(long, default_value = "")]
        icon: String,
        /// Waypoint link URL (`<link href=...>`).
        #[arg(long, default_value = "")]
        link: String,
    },
    /// Edit an existing waypoint's fields by 0-based index or UUID.
    Edit {
        /// Input GPX file path (or `-` for stdin).
        input: String,
        #[command(flatten)]
        out: OutputArgs,
        /// 0-based waypoint index or waypoint UUID.
        #[arg(long)]
        index: String,
        /// New coordinates as `lat,lon` (optional, preserves existing if omitted).
        #[arg(long)]
        at: Option<LatLon>,
        /// New elevation in meters (optional, preserves existing if omitted).
        #[arg(long)]
        ele: Option<f64>,
        /// New name (optional, preserves existing if omitted).
        #[arg(long)]
        name: Option<String>,
        /// New description (optional, preserves existing if omitted).
        #[arg(long)]
        desc: Option<String>,
        /// New icon/symbol (optional, preserves existing if omitted).
        #[arg(long)]
        icon: Option<String>,
        /// New link URL (optional, preserves existing if omitted).
        #[arg(long)]
        link: Option<String>,
    },
    /// Move a waypoint to new coordinates by 0-based index or UUID.
    Move {
        /// Input GPX file path (or `-` for stdin).
        input: String,
        #[command(flatten)]
        out: OutputArgs,
        /// 0-based waypoint index or waypoint UUID.
        #[arg(long)]
        index: String,
        /// New coordinates as `lat,lon`.
        #[arg(long)]
        at: LatLon,
        /// New elevation in meters (preserves existing elevation if omitted).
        #[arg(long)]
        ele: Option<f64>,
    },
    /// Remove a waypoint by 0-based index or UUID.
    Remove {
        /// Input GPX file path (or `-` for stdin).
        input: String,
        #[command(flatten)]
        out: OutputArgs,
        /// 0-based waypoint index or waypoint UUID.
        #[arg(long)]
        index: String,
    },
}

#[derive(Debug, Serialize)]
pub struct WaypointLinkView {
    pub href: String,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub text: Option<String>,
}

#[derive(Debug, Serialize)]
pub struct WaypointView {
    pub index: usize,
    pub id: String,
    pub lat: f64,
    pub lon: f64,
    pub ele: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub time_ms: Option<i64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub name: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub desc: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub cmt: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub sym: Option<String>,
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub links: Vec<WaypointLinkView>,
}

#[derive(Debug, Serialize)]
pub struct WaypointListOutput {
    pub count: usize,
    pub waypoints: Vec<WaypointView>,
}

/// Resolves a waypoint specifier (0-based integer index or hyphenated UUID) to its `Uuid`.
pub fn resolve_waypoint_id(
    engine: &GpxEngine,
    file_id: Uuid,
    index_or_id: &str,
) -> CliResult<Uuid> {
    let structure = engine
        .file_structure(&FileId(file_id))
        .ok_or_else(|| CliError::General("file not found in engine".to_owned()))?;

    if let Ok(idx) = index_or_id.parse::<usize>() {
        return structure.waypoints.get(idx).map(|w| w.id.0).ok_or_else(|| {
            CliError::InvalidInput(format!(
                "waypoint index {idx} out of range (file has {} waypoint(s))",
                structure.waypoints.len()
            ))
        });
    }

    if let Ok(uuid) = Uuid::parse_str(index_or_id) {
        if structure.waypoints.iter().any(|w| w.id.0 == uuid) {
            return Ok(uuid);
        }
        return Err(CliError::InvalidInput(format!(
            "waypoint UUID '{uuid}' not found in file"
        )));
    }

    Err(CliError::InvalidInput(format!(
        "invalid waypoint selector '{index_or_id}': expected 0-based index or UUID"
    )))
}

/// Elevation passed to the engine: a finite value is stored, NaN means the waypoint has none.
fn engine_elevation(ele: Option<f64>, existing: Option<&Waypoint>) -> f64 {
    match ele {
        Some(value) => value,
        None => existing
            .filter(|waypoint| waypoint.has_ele)
            .map(|waypoint| waypoint.ele)
            .unwrap_or(f64::NAN),
    }
}

/// Lists all waypoints of `file_id` with named `{ lat, lon }` coordinates.
pub fn list_waypoints(engine: &GpxEngine, file_id: Uuid) -> CliResult<WaypointListOutput> {
    let structure = engine
        .file_structure(&FileId(file_id))
        .ok_or_else(|| CliError::General("file not found in engine".to_owned()))?;

    let mut waypoints = Vec::with_capacity(structure.waypoints.len());
    for (index, node) in structure.waypoints.iter().enumerate() {
        let Some(wpt) = engine.waypoint(&FileId(file_id), &WaypointId(node.id.0)) else {
            continue;
        };
        waypoints.push(WaypointView {
            index,
            id: wpt.id.0.to_string(),
            lat: wpt.coordinates.lat,
            lon: wpt.coordinates.lng,
            ele: (wpt.has_ele && wpt.ele.is_finite()).then_some(wpt.ele),
            time_ms: wpt.time,
            name: wpt.name.clone(),
            desc: wpt.desc.clone(),
            cmt: wpt.cmt.clone(),
            sym: wpt.sym.clone(),
            links: wpt
                .links
                .iter()
                .map(|l| WaypointLinkView {
                    href: l.href.clone(),
                    text: l.text.clone(),
                })
                .collect(),
        });
    }
    Ok(WaypointListOutput {
        count: waypoints.len(),
        waypoints,
    })
}

pub fn run_waypoint(args: WaypointArgs, output: OutputMode) -> CliResult<()> {
    match args.action {
        WaypointAction::List { input } => {
            let (engine, file_id) = load_single_file(&input)?;
            let list = list_waypoints(&engine, file_id)?;
            print_result(output, &list, || {
                if list.waypoints.is_empty() {
                    return "No waypoints.".to_owned();
                }
                list.waypoints
                    .iter()
                    .map(|w| {
                        let label = w.name.as_deref().unwrap_or("(unnamed)");
                        let ele = w
                            .ele
                            .map(|value| format!("{value:.1} m"))
                            .unwrap_or_else(|| "n/a".to_owned());
                        format!(
                            "[{}] {} ({:.6}, {:.6}, ele {ele}) id={}",
                            w.index, label, w.lat, w.lon, w.id
                        )
                    })
                    .collect::<Vec<_>>()
                    .join("\n")
            })
        }
        WaypointAction::Add {
            input,
            out,
            at,
            ele,
            name,
            desc,
            icon,
            link,
        } => {
            let target = resolve_output_target(&input, &out)?;
            let (mut engine, file_id) = load_single_file(&input)?;
            let (pts_before, wpt_before) = file_counts(&engine, file_id);
            let outcome = gpx_cmd::new_waypoint(
                &mut engine,
                at.lon,
                at.lat,
                engine_elevation(ele, None),
                &name,
                &desc,
                &icon,
                &link,
            );
            check_outcome(&outcome, "add waypoint")?;
            let (pts_after, wpt_after) = file_counts(&engine, file_id);
            let bytes_written = write_gpx_output(&engine, file_id, ExportOptions::ALL, &target)?;
            let summary = EditSummary {
                operation: "waypoint add".to_owned(),
                input,
                output: target.display_string(),
                bytes_written,
                points_before: pts_before,
                points_after: pts_after,
                waypoints_before: wpt_before,
                waypoints_after: wpt_after,
                details: Some(serde_json::json!({
                    "lat": at.lat,
                    "lon": at.lon,
                    "ele": ele,
                    "name": if name.is_empty() { None } else { Some(name) },
                })),
            };
            emit_edit_summary(output, &target, &summary)
        }
        WaypointAction::Edit {
            input,
            out,
            index,
            at,
            ele,
            name,
            desc,
            icon,
            link,
        } => {
            let target = resolve_output_target(&input, &out)?;
            let (mut engine, file_id) = load_single_file(&input)?;
            let (pts_before, wpt_before) = file_counts(&engine, file_id);
            let wpt_id = resolve_waypoint_id(&engine, file_id, &index)?;
            let existing = engine
                .waypoint(&FileId(file_id), &WaypointId(wpt_id))
                .ok_or_else(|| CliError::InvalidInput("waypoint not found".to_owned()))?
                .clone();

            let new_lon = at.map(|p| p.lon).unwrap_or(existing.coordinates.lng);
            let new_lat = at.map(|p| p.lat).unwrap_or(existing.coordinates.lat);
            let new_ele = engine_elevation(ele, Some(&existing));
            let new_name = name.unwrap_or_else(|| existing.name.unwrap_or_default());
            let new_desc = desc.unwrap_or_else(|| existing.desc.unwrap_or_default());
            let new_icon = icon.unwrap_or_else(|| existing.sym.unwrap_or_default());
            let new_link = link.unwrap_or_else(|| {
                existing
                    .links
                    .first()
                    .map(|l| l.href.clone())
                    .unwrap_or_default()
            });

            let outcome = gpx_cmd::update_waypoint(
                &mut engine,
                file_id,
                wpt_id,
                new_lon,
                new_lat,
                new_ele,
                &new_name,
                &new_desc,
                &new_icon,
                &new_link,
            );
            check_outcome(&outcome, "edit waypoint")?;
            let (pts_after, wpt_after) = file_counts(&engine, file_id);
            let bytes_written = write_gpx_output(&engine, file_id, ExportOptions::ALL, &target)?;
            let summary = EditSummary {
                operation: "waypoint edit".to_owned(),
                input,
                output: target.display_string(),
                bytes_written,
                points_before: pts_before,
                points_after: pts_after,
                waypoints_before: wpt_before,
                waypoints_after: wpt_after,
                details: Some(serde_json::json!({
                    "waypoint_id": wpt_id.to_string(),
                    "lat": new_lat,
                    "lon": new_lon,
                    "ele": new_ele,
                })),
            };
            emit_edit_summary(output, &target, &summary)
        }
        WaypointAction::Move {
            input,
            out,
            index,
            at,
            ele,
        } => {
            let target = resolve_output_target(&input, &out)?;
            let (mut engine, file_id) = load_single_file(&input)?;
            let (pts_before, wpt_before) = file_counts(&engine, file_id);
            let wpt_id = resolve_waypoint_id(&engine, file_id, &index)?;
            let existing = engine
                .waypoint(&FileId(file_id), &WaypointId(wpt_id))
                .cloned();
            let new_ele = engine_elevation(ele, existing.as_ref());

            let outcome =
                gpx_cmd::move_waypoint(&mut engine, file_id, wpt_id, at.lon, at.lat, new_ele);
            check_outcome(&outcome, "move waypoint")?;
            let (pts_after, wpt_after) = file_counts(&engine, file_id);
            let bytes_written = write_gpx_output(&engine, file_id, ExportOptions::ALL, &target)?;
            let summary = EditSummary {
                operation: "waypoint move".to_owned(),
                input,
                output: target.display_string(),
                bytes_written,
                points_before: pts_before,
                points_after: pts_after,
                waypoints_before: wpt_before,
                waypoints_after: wpt_after,
                details: Some(serde_json::json!({
                    "waypoint_id": wpt_id.to_string(),
                    "lat": at.lat,
                    "lon": at.lon,
                    "ele": new_ele,
                })),
            };
            emit_edit_summary(output, &target, &summary)
        }
        WaypointAction::Remove { input, out, index } => {
            let target = resolve_output_target(&input, &out)?;
            let (mut engine, file_id) = load_single_file(&input)?;
            let (pts_before, wpt_before) = file_counts(&engine, file_id);
            let wpt_id = resolve_waypoint_id(&engine, file_id, &index)?;
            // Confirm existence via queries::waypoint as well
            let _ = queries::waypoint(&engine, file_id, wpt_id);
            let outcome = gpx_cmd::delete_waypoint(&mut engine, file_id, wpt_id);
            check_outcome(&outcome, "remove waypoint")?;
            let (pts_after, wpt_after) = file_counts(&engine, file_id);
            let bytes_written = write_gpx_output(&engine, file_id, ExportOptions::ALL, &target)?;
            let summary = EditSummary {
                operation: "waypoint remove".to_owned(),
                input,
                output: target.display_string(),
                bytes_written,
                points_before: pts_before,
                points_after: pts_after,
                waypoints_before: wpt_before,
                waypoints_after: wpt_after,
                details: Some(serde_json::json!({
                    "removed_waypoint_id": wpt_id.to_string(),
                })),
            };
            emit_edit_summary(output, &target, &summary)
        }
    }
}
