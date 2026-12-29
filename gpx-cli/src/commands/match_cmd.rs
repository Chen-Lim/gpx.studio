//! `match` subcommand: HMM Viterbi map matching with full sensor preservation and optional DEM calibration.

use clap::Args;
use gpx_engine::api::{commands as gpx_cmd, queries};
use gpx_engine::{ExportOptions, LngLat, TrackSegment, Trackpoint, TrackpointCategories};
use serde::Serialize;
use uuid::Uuid;

use crate::commands::io::{
    DataModeArgs, GpxEngine, OutputArgs, SelectorArgs, apply_selector, bbox_from_engine_bounds,
    check_outcome, file_counts, load_single_file, resolve_output_target, write_gpx_output,
};
use crate::config::Config;
use crate::dem::{DemProvider, DualModeDemProvider};
use crate::matching::{MatchOptions, MatchReport, TracePoint, match_trace_with_sensors};
use crate::output::{OutputMode, print_result};
use crate::types::{BBox, CliError, CliResult, GapStrategy, LatLon, RoutingProfile};

#[derive(Debug, Args)]
pub struct MatchArgs {
    /// Input GPX file path, or `-` for stdin.
    pub input: String,

    #[command(flatten)]
    pub selector: SelectorArgs,

    #[command(flatten)]
    pub out: OutputArgs,

    /// Routing/matching activity profile.
    #[arg(long, value_enum, default_value_t = RoutingProfile::Foot)]
    pub profile: RoutingProfile,

    /// Maximum candidate search radius around each GPS point in meters.
    #[arg(long, default_value_t = 50.0)]
    pub radius: f64,

    /// Assumed GPS horizontal accuracy sigma in meters (emission probability).
    #[arg(long, default_value_t = 15.0)]
    pub gps_accuracy: f64,

    /// Strategy for unmatched off-network GPS gaps (`keep`, `route`, `strict`).
    #[arg(long, value_enum, default_value_t = GapStrategy::Keep)]
    pub gap_strategy: GapStrategy,

    /// Allow matching onto OSM `access=private` ways.
    #[arg(long)]
    pub allow_private: bool,

    #[command(flatten)]
    pub data: DataModeArgs,

    /// Re-calibrate matched trackpoint elevations from DEM tiles.
    #[arg(long)]
    pub calibrate_elevation: bool,
}

#[derive(Debug, Serialize)]
pub struct MatchSummary {
    pub input: String,
    pub output: String,
    pub profile: RoutingProfile,
    pub bytes_written: usize,
    pub points_before: usize,
    pub points_after: usize,
    pub elevation_calibrated: bool,
    pub total_distance_km: f64,
    pub elevation_gain_m: f64,
    pub elevation_loss_m: f64,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub bbox: Option<BBox>,
    pub report: MatchReport,
}

fn match_segment_in_place(
    seg: &mut TrackSegment,
    categories: &mut TrackpointCategories,
    config: &Config,
    options: &MatchOptions,
    calibrate_elevation: bool,
) -> CliResult<MatchReport> {
    let trace: Vec<TracePoint> = seg
        .iter()
        .map(|p| TracePoint {
            lat: p.coordinates.lat,
            lon: p.coordinates.lng,
            ele: p.has_ele.then_some(p.ele),
            time_ms: p.time,
            hr: p.hr.map(f64::from),
            cad: p.cad.map(f64::from),
            atemp: p.atemp.map(f64::from),
            power: p.power.map(f64::from),
        })
        .collect();

    if trace.is_empty() {
        return Ok(MatchReport::default());
    }

    let mut matched = match_trace_with_sensors(config, &trace, options)?;

    if calibrate_elevation && !matched.path.is_empty() {
        let coords: Vec<LatLon> = matched
            .path
            .lat
            .iter()
            .zip(matched.path.lng.iter())
            .map(|(&lat, &lon)| LatLon { lat, lon })
            .collect();
        let dem = DualModeDemProvider::new(config, options.mode, options.region.clone())?;
        matched.path.ele = dem.elevations(&coords)?;
    }

    let n = matched.path.len();
    let mut new_points = Vec::with_capacity(n);
    for i in 0..n {
        let surface = matched
            .path
            .surface
            .get(i)
            .and_then(|s| s.as_deref())
            .and_then(|s| categories.surface.code(s));
        let highway = matched
            .path
            .highway
            .get(i)
            .and_then(|s| s.as_deref())
            .and_then(|s| categories.highway.code(s));
        let sac_scale = matched
            .path
            .sac_scale
            .get(i)
            .and_then(|s| s.as_deref())
            .and_then(|s| categories.sac_scale.code(s));
        let mtb_scale = matched
            .path
            .mtb_scale
            .get(i)
            .and_then(|s| s.as_deref())
            .and_then(|s| categories.mtb_scale.code(s));

        let hr = matched
            .hr
            .get(i)
            .copied()
            .flatten()
            .filter(|v| v.is_finite())
            .map(|v| v.round().clamp(0.0, u16::MAX as f64) as u16);
        let cad = matched
            .cad
            .get(i)
            .copied()
            .flatten()
            .filter(|v| v.is_finite())
            .map(|v| v.round().clamp(0.0, u16::MAX as f64) as u16);
        let atemp = matched
            .atemp
            .get(i)
            .copied()
            .flatten()
            .filter(|v| v.is_finite())
            .map(|v| v.round().clamp(i16::MIN as f64, i16::MAX as f64) as i16);
        let power = matched
            .power
            .get(i)
            .copied()
            .flatten()
            .filter(|v| v.is_finite())
            .map(|v| v.round().clamp(0.0, u16::MAX as f64) as u16);

        new_points.push(Trackpoint {
            coordinates: LngLat {
                lng: matched.path.lng[i],
                lat: matched.path.lat[i],
            },
            ele: if matched.path.ele[i].is_finite() {
                matched.path.ele[i]
            } else {
                0.0
            },
            has_ele: matched.path.ele[i].is_finite(),
            time: matched.time_ms.get(i).copied().flatten(),
            atemp,
            hr,
            cad,
            power,
            surface,
            highway,
            sac_scale,
            mtb_scale,
            anchor: if i == 0 || i + 1 == n { Some(0) } else { None },
        });
    }

    seg.splice(0, seg.len(), new_points);
    Ok(matched.report)
}

fn merge_reports(reports: Vec<MatchReport>) -> MatchReport {
    if reports.len() == 1 {
        return reports.into_iter().next().unwrap();
    }
    let mut agg = MatchReport::default();
    let mut weighted_err_sum = 0.0;
    let mut offset = 0usize;
    for r in reports {
        agg.input_points += r.input_points;
        agg.matched_points += r.matched_points;
        agg.unmatched_points += r.unmatched_points;
        weighted_err_sum += r.mean_error_m * (r.matched_points as f64);
        if r.max_error_m > agg.max_error_m {
            agg.max_error_m = r.max_error_m;
        }
        if agg.data_source.is_empty() && !r.data_source.is_empty() {
            agg.data_source = r.data_source;
        }
        for mut seg in r.unmatched_segments {
            seg.start_index += offset;
            seg.end_index += offset;
            agg.unmatched_segments.push(seg);
        }
        offset += r.input_points;
    }
    agg.matched_ratio = if agg.input_points > 0 {
        agg.matched_points as f64 / agg.input_points as f64
    } else {
        0.0
    };
    agg.mean_error_m = if agg.matched_points > 0 {
        weighted_err_sum / agg.matched_points as f64
    } else {
        0.0
    };
    agg
}

/// Map-matches the selected tracks/segments/route of `file_id` inside `engine`, preserving
/// all sensor extensions (`time`, `hr`, `cad`, `atemp`, `power`), OSM tags, waypoints, and metadata.
pub fn apply_match_on_engine(
    engine: &mut GpxEngine,
    file_id: Uuid,
    selector: &SelectorArgs,
    config: &Config,
    options: &MatchOptions,
    calibrate_elevation: bool,
) -> CliResult<MatchReport> {
    let raw_bytes = queries::export_file(engine, file_id, ExportOptions::ALL).ok_or_else(|| {
        CliError::General("failed to export GPX file for map matching".to_owned())
    })?;
    let mut categories = TrackpointCategories::default();
    let mut file = gpx_engine::parse(&raw_bytes, &mut categories)
        .map_err(|e| CliError::InvalidInput(format!("failed to parse GPX for matching: {e}")))?;

    let mut reports = Vec::new();

    if let Some(route_idx) = selector.route {
        let rte_len = file.rte.len();
        let rte = file.rte.get_mut(route_idx).ok_or_else(|| {
            CliError::InvalidInput(format!(
                "route index {route_idx} out of range (file has {rte_len} route(s))"
            ))
        })?;
        reports.push(match_segment_in_place(
            &mut rte.seg,
            &mut categories,
            config,
            options,
            calibrate_elevation,
        )?);
    } else if let Some(seg_idx) = selector.segment {
        let trk_idx = selector.track.unwrap_or(0);
        let trk_len = file.trk.len();
        let trk = file.trk.get_mut(trk_idx).ok_or_else(|| {
            CliError::InvalidInput(format!(
                "track index {trk_idx} out of range (file has {trk_len} track(s))"
            ))
        })?;
        let seg_len = trk.trkseg.len();
        let seg = trk.trkseg.get_mut(seg_idx).ok_or_else(|| {
            CliError::InvalidInput(format!(
                "segment index {seg_idx} out of range (track {trk_idx} has {seg_len} segment(s))"
            ))
        })?;
        reports.push(match_segment_in_place(
            seg,
            &mut categories,
            config,
            options,
            calibrate_elevation,
        )?);
    } else if let Some(trk_idx) = selector.track {
        let trk_len = file.trk.len();
        let trk = file.trk.get_mut(trk_idx).ok_or_else(|| {
            CliError::InvalidInput(format!(
                "track index {trk_idx} out of range (file has {trk_len} track(s))"
            ))
        })?;
        for seg in &mut trk.trkseg {
            reports.push(match_segment_in_place(
                seg,
                &mut categories,
                config,
                options,
                calibrate_elevation,
            )?);
        }
    } else {
        for trk in &mut file.trk {
            for seg in &mut trk.trkseg {
                reports.push(match_segment_in_place(
                    seg,
                    &mut categories,
                    config,
                    options,
                    calibrate_elevation,
                )?);
            }
        }
        if reports.is_empty() {
            for rte in &mut file.rte {
                reports.push(match_segment_in_place(
                    &mut rte.seg,
                    &mut categories,
                    config,
                    options,
                    calibrate_elevation,
                )?);
            }
        }
    }

    if reports.is_empty() {
        return Err(CliError::InvalidInput(
            "GPX file has no track or route segments to match".to_owned(),
        ));
    }

    let updated_bytes = gpx_engine::write(&file, &categories, ExportOptions::ALL);
    let file_name = file.info.name.clone();
    let sync_out = gpx_cmd::sync_files(engine, &[(file_id, &updated_bytes, &file_name)], &[]);
    check_outcome(&sync_out, "sync matched GPX into engine")?;
    apply_selector(engine, file_id, selector)?;

    Ok(merge_reports(reports))
}

pub fn run_match(args: MatchArgs, config: &Config, output: OutputMode) -> CliResult<()> {
    let target = resolve_output_target(&args.input, &args.out)?;
    let (mut engine, file_id) = load_single_file(&args.input)?;
    let (pts_before, _) = file_counts(&engine, file_id);

    let options = MatchOptions {
        profile: args.profile,
        mode: args.data.resolve_mode(),
        gap_strategy: args.gap_strategy,
        gps_accuracy_m: args.gps_accuracy,
        search_radius_m: args.radius,
        allow_private: args.allow_private,
        region: args.data.region.clone(),
    };

    let report = apply_match_on_engine(
        &mut engine,
        file_id,
        &args.selector,
        config,
        &options,
        args.calibrate_elevation,
    )?;

    let (pts_after, _) = file_counts(&engine, file_id);
    let bytes_written = write_gpx_output(&engine, file_id, ExportOptions::ALL, &target)?;

    if target.is_stdout() {
        return Ok(());
    }

    let stats = engine.statistics();
    let summary = MatchSummary {
        input: args.input,
        output: target.display_string(),
        profile: args.profile,
        bytes_written,
        points_before: pts_before,
        points_after: pts_after,
        elevation_calibrated: args.calibrate_elevation,
        total_distance_km: stats.global.total_distance,
        elevation_gain_m: stats.global.elevation_gain,
        elevation_loss_m: stats.global.elevation_loss,
        bbox: bbox_from_engine_bounds(&stats.global.bounds),
        report,
    };

    print_result(output, &summary, || {
        format!(
            "match ({}): {} -> {} ({} -> {} points, {:.1}% matched, mean err {:.1} m, {:.2} km, {} bytes)",
            summary.profile.as_str(),
            summary.input,
            summary.output,
            summary.points_before,
            summary.points_after,
            summary.report.matched_ratio * 100.0,
            summary.report.mean_error_m,
            summary.total_distance_km,
            summary.bytes_written
        )
    })
}
