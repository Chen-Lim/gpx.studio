//! `elevation` subcommand: DEM elevation calibration (`calibrate`/`drape`) and point sampling (`sample`).

use clap::{Args, Subcommand};
use gpx_engine::ExportOptions;
use gpx_engine::api::{commands as gpx_cmd, queries};
use serde::Serialize;

use crate::commands::io::{
    DataModeArgs, EditSummary, GpxEngine, OutputArgs, SelectorArgs, apply_selector, check_outcome,
    emit_edit_summary, file_counts, load_single_file, resolve_output_target, write_gpx_output,
};
use crate::config::Config;
use crate::dem::{DemProvider, DualModeDemProvider};
use crate::output::{OutputMode, print_result};
use crate::types::{CliError, CliResult, DataMode, LatLon};

#[derive(Debug, Args)]
pub struct ElevationArgs {
    #[command(subcommand)]
    pub action: ElevationAction,
}

#[derive(Debug, Subcommand)]
pub enum ElevationAction {
    /// Calibrate/drape trackpoint elevations from DEM tiles.
    #[command(alias = "drape")]
    Calibrate {
        /// Input GPX file path, or `-` for stdin.
        input: String,

        #[command(flatten)]
        selector: SelectorArgs,

        #[command(flatten)]
        out: OutputArgs,

        #[command(flatten)]
        data: DataModeArgs,
    },

    /// Sample DEM elevation (meters) at one or more `lat,lon` coordinates.
    Sample {
        /// Coordinate `lat,lon` to sample (repeatable).
        #[arg(long = "at", required = true)]
        at: Vec<LatLon>,

        #[command(flatten)]
        data: DataModeArgs,
    },
}

#[derive(Debug, Serialize)]
pub struct SampledPoint {
    pub lat: f64,
    pub lon: f64,
    pub ele: f64,
}

#[derive(Debug, Serialize)]
pub struct SampleResponse {
    pub points: Vec<SampledPoint>,
}

/// Applies DEM elevation calibration to the current selection of `engine`, returning the point count updated.
pub fn apply_calibrate_elevation(
    engine: &mut GpxEngine,
    config: &Config,
    mode: DataMode,
    region: Option<String>,
) -> CliResult<usize> {
    let lats = queries::lat(engine);
    let lngs = queries::lng(engine);
    if lats.is_empty() {
        return Err(CliError::InvalidInput(
            "selection has no trackpoints to calibrate elevation".to_owned(),
        ));
    }
    let coords: Vec<LatLon> = lats
        .iter()
        .zip(lngs.iter())
        .map(|(&lat, &lon)| LatLon { lat, lon })
        .collect();
    let dem = DualModeDemProvider::new(config, mode, region)?;
    let eles = dem.elevations(&coords)?;
    let outcome = gpx_cmd::elevation(engine, &eles);
    check_outcome(&outcome, "calibrate elevation")?;
    Ok(eles.len())
}

pub fn run_elevation(args: ElevationArgs, config: &Config, output: OutputMode) -> CliResult<()> {
    match args.action {
        ElevationAction::Calibrate {
            input,
            selector,
            out,
            data,
        } => {
            let target = resolve_output_target(&input, &out)?;
            let (mut engine, file_id) = load_single_file(&input)?;
            let (pts_before, wpts_before) = file_counts(&engine, file_id);
            apply_selector(&mut engine, file_id, &selector)?;

            let updated =
                apply_calibrate_elevation(&mut engine, config, data.resolve_mode(), data.region)?;
            let (pts_after, wpts_after) = file_counts(&engine, file_id);
            let bytes_written = write_gpx_output(&engine, file_id, ExportOptions::ALL, &target)?;

            let stats = engine.statistics();
            let summary = EditSummary {
                operation: "elevation_calibrate".to_owned(),
                input,
                output: target.display_string(),
                bytes_written,
                points_before: pts_before,
                points_after: pts_after,
                waypoints_before: wpts_before,
                waypoints_after: wpts_after,
                details: Some(serde_json::json!({
                    "points_calibrated": updated,
                    "elevation_gain_m": stats.global.elevation_gain,
                    "elevation_loss_m": stats.global.elevation_loss,
                })),
            };
            emit_edit_summary(output, &target, &summary)
        }
        ElevationAction::Sample { at, data } => {
            let dem = DualModeDemProvider::new(config, data.resolve_mode(), data.region)?;
            let eles = dem.elevations(&at)?;
            let points: Vec<SampledPoint> = at
                .into_iter()
                .zip(eles)
                .map(|(p, ele)| SampledPoint {
                    lat: p.lat,
                    lon: p.lon,
                    ele,
                })
                .collect();
            let resp = SampleResponse { points };
            print_result(output, &resp, || {
                resp.points
                    .iter()
                    .map(|p| format!("{:.6},{:.6}: {:.2} m", p.lat, p.lon, p.ele))
                    .collect::<Vec<_>>()
                    .join("\n")
            })
        }
    }
}
