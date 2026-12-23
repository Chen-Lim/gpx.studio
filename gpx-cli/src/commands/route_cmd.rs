//! `route` subcommand: plan point-to-point or multi-waypoint routes (offline A* / online GraphHopper & BRouter).

use std::fs;
use std::path::PathBuf;

use clap::Args;
use gpx_engine::ExportOptions;
use gpx_engine::api::{commands as gpx_cmd, queries};
use serde::{Deserialize, Serialize};

use crate::commands::io::{
    DataModeArgs, GpxEngine, OutputTarget, bbox_from_engine_bounds, check_outcome, write_gpx_output,
};
use crate::config::Config;
use crate::dem::{DemProvider, DualModeDemProvider};
use crate::output::{OutputMode, print_result};
use crate::routing::{DEFAULT_SNAP_RADIUS_M, RouteRequest, compute_route, route_straight_line};
use crate::types::{BBox, CliError, CliResult, LatLon, RoutingProfile};

#[derive(Debug, Args)]
pub struct RouteArgs {
    /// Routing activity profile.
    #[arg(long, value_enum, default_value_t = RoutingProfile::Foot)]
    pub profile: RoutingProfile,

    /// Waypoint coordinate `lat,lon` (repeatable, at least 2 total including `--via-file`).
    #[arg(long = "via")]
    pub via: Vec<LatLon>,

    /// Path to JSON file containing an array of waypoints (`[{ "lat": .., "lon": .. }]` or `["lat,lon"]`).
    #[arg(long)]
    pub via_file: Option<PathBuf>,

    #[command(flatten)]
    pub data: DataModeArgs,

    /// Maximum candidate snapping radius in meters for offline road/rail graph routing.
    #[arg(long, default_value_t = DEFAULT_SNAP_RADIUS_M)]
    pub snap_radius: f64,

    /// Allow routing across OSM `access=private` ways.
    #[arg(long)]
    pub allow_private: bool,

    /// Connect waypoints with straight lines (50 m interpolation) instead of road/trail routing.
    #[arg(long)]
    pub no_routing: bool,

    /// Route back from the last waypoint to the starting waypoint.
    #[arg(long)]
    pub back_to_start: bool,

    /// Append a reversed copy of the routed track to form an out-and-back round trip.
    #[arg(long)]
    pub round_trip: bool,

    /// Calibrate/drape trackpoint elevations from DEM tiles (local region or online).
    #[arg(long)]
    pub calibrate_elevation: bool,

    /// Track/file name metadata.
    #[arg(long)]
    pub name: Option<String>,

    /// Track/file description metadata.
    #[arg(long)]
    pub desc: Option<String>,

    /// Output GPX file path, or `-` for stdout (default: stdout when omitted).
    #[arg(short = 'o', long = "output", alias = "out", alias = "output-file")]
    pub out: Option<String>,
}

#[derive(Debug, Deserialize)]
#[serde(untagged)]
enum ViaEntry {
    Obj(LatLon),
    Str(String),
}

fn load_via_file(path: &PathBuf) -> CliResult<Vec<LatLon>> {
    let raw = fs::read_to_string(path).map_err(|e| {
        CliError::FileError(format!(
            "failed to read --via-file '{}': {e}",
            path.display()
        ))
    })?;
    let entries: Vec<ViaEntry> = serde_json::from_str(&raw).map_err(|e| {
        CliError::InvalidInput(format!(
            "invalid JSON in --via-file '{}': {e}",
            path.display()
        ))
    })?;
    entries
        .into_iter()
        .map(|entry| match entry {
            ViaEntry::Obj(p) => LatLon::new(p.lat, p.lon),
            ViaEntry::Str(s) => s.parse(),
        })
        .collect()
}

#[derive(Debug, Serialize)]
pub struct RouteSummary {
    pub profile: RoutingProfile,
    pub mode: crate::types::DataMode,
    pub no_routing: bool,
    pub output: String,
    pub bytes_written: usize,
    pub waypoint_count: usize,
    pub point_count: usize,
    pub total_distance_km: f64,
    pub elevation_gain_m: f64,
    pub elevation_loss_m: f64,
    pub elevation_calibrated: bool,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub bbox: Option<BBox>,
}

pub fn run_route(args: RouteArgs, config: &Config, output: OutputMode) -> CliResult<()> {
    if !args.snap_radius.is_finite() || args.snap_radius <= 0.0 {
        return Err(CliError::InvalidInput(format!(
            "--snap-radius must be a positive finite number of meters, got {}",
            args.snap_radius
        )));
    }

    let mut waypoints = Vec::new();
    if let Some(ref path) = args.via_file {
        waypoints.extend(load_via_file(path)?);
    }
    waypoints.extend(args.via);

    if waypoints.len() < 2 {
        return Err(CliError::InvalidInput(
            "route requires at least 2 waypoints via --via and/or --via-file".to_owned(),
        ));
    }

    if args.back_to_start {
        let first = waypoints[0];
        let last = *waypoints.last().unwrap();
        if (first.lat - last.lat).abs() > 1e-7 || (first.lon - last.lon).abs() > 1e-7 {
            waypoints.push(first);
        }
    }

    let mode = args.data.resolve_mode();
    let region = args.data.region.clone();

    let mut calibrated_inline = false;
    let routed = if args.no_routing {
        if args.calibrate_elevation {
            let dem = DualModeDemProvider::new(config, mode, region.clone())?;
            calibrated_inline = true;
            route_straight_line(&waypoints, Some(&dem))?
        } else {
            route_straight_line(&waypoints, None)?
        }
    } else {
        let req = RouteRequest {
            waypoints: waypoints.clone(),
            profile: args.profile,
            mode,
            allow_private: args.allow_private,
            region: region.clone(),
            no_routing: false,
            snap_radius_m: Some(args.snap_radius),
        };
        compute_route(config, &req)?
    };

    if routed.is_empty() {
        return Err(CliError::Routing(
            "router returned an empty path".to_owned(),
        ));
    }

    let mut engine = GpxEngine::default();
    let file_name = args.name.as_deref().unwrap_or("Route");
    let new_out = gpx_cmd::new_file(&mut engine, file_name, None, None, None, false);
    check_outcome(&new_out, "create route file")?;
    let file_id = engine
        .order()
        .first()
        .map(|id| id.0)
        .ok_or_else(|| CliError::General("failed to create GPX file in engine".to_owned()))?;

    let rev = queries::routing_revision(&engine);
    let attrs = routed.to_route_attributes();
    let anchors: Vec<u32> = if routed.len() >= 2 {
        vec![0, (routed.len() - 1) as u32]
    } else {
        vec![0]
    };
    let route_out = gpx_cmd::route(
        &mut engine,
        rev,
        0,
        0,
        &routed.lng,
        &routed.lat,
        &routed.ele,
        &attrs,
        &anchors,
    );
    check_outcome(&route_out, "apply routed trackpoints")?;

    if args.round_trip {
        let rt_out = gpx_cmd::round_trip(&mut engine);
        check_outcome(&rt_out, "round-trip")?;
    }

    if args.calibrate_elevation && (!calibrated_inline || args.round_trip) {
        let lats = queries::lat(&engine);
        let lngs = queries::lng(&engine);
        let coords: Vec<LatLon> = lats
            .iter()
            .zip(lngs.iter())
            .map(|(&lat, &lon)| LatLon { lat, lon })
            .collect();
        let dem = DualModeDemProvider::new(config, mode, region)?;
        let eles = dem.elevations(&coords)?;
        let ele_out = gpx_cmd::elevation(&mut engine, &eles);
        check_outcome(&ele_out, "calibrate elevation")?;
    }

    if args.name.is_some() || args.desc.is_some() {
        let name = args.name.as_deref().unwrap_or(file_name);
        let desc = args.desc.as_deref().unwrap_or("");
        let meta_out = gpx_cmd::metadata(&mut engine, name, desc);
        check_outcome(&meta_out, "set route metadata")?;
    }

    let target = match args.out.as_deref() {
        None | Some("-") => OutputTarget::Stdout,
        Some(p) => OutputTarget::File(PathBuf::from(p)),
    };
    let bytes_written = write_gpx_output(&engine, file_id, ExportOptions::ALL, &target)?;

    if target.is_stdout() {
        return Ok(());
    }

    let stats = engine.statistics();
    let summary = RouteSummary {
        profile: args.profile,
        mode,
        no_routing: args.no_routing,
        output: target.display_string(),
        bytes_written,
        waypoint_count: waypoints.len(),
        point_count: stats.len(),
        total_distance_km: stats.global.total_distance,
        elevation_gain_m: stats.global.elevation_gain,
        elevation_loss_m: stats.global.elevation_loss,
        elevation_calibrated: args.calibrate_elevation,
        bbox: bbox_from_engine_bounds(&stats.global.bounds),
    };

    print_result(output, &summary, || {
        format!(
            "route ({}): {} -> {} ({} points, {:.2} km, +{:.0} m / -{:.0} m, {} bytes)",
            summary.profile.as_str(),
            summary.waypoint_count,
            summary.output,
            summary.point_count,
            summary.total_distance_km,
            summary.elevation_gain_m,
            summary.elevation_loss_m,
            summary.bytes_written
        )
    })
}
