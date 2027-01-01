//! Inspection commands: `info` and `stats`.

use std::collections::BTreeMap;

use clap::Args;
use gpx_engine::FileId;
use gpx_engine::api::queries;
use serde::Serialize;
use uuid::Uuid;

use crate::commands::io::{
    ExportableExtensions, GpxEngine, SelectorArgs, apply_selector, bbox_from_engine_bounds,
    load_single_file,
};
use crate::output::{OutputMode, print_result};
use crate::types::{BBox, CliError, CliResult};

#[derive(Debug, Args)]
pub struct InfoArgs {
    /// Input GPX file path (or `-` for stdin).
    pub input: String,
}

#[derive(Debug, Serialize)]
pub struct SegmentSummary {
    pub index: usize,
    pub point_count: usize,
}

#[derive(Debug, Serialize)]
pub struct TrackSummary {
    pub index: usize,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub name: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub desc: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub color: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub opacity: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub width: Option<f64>,
    pub segment_count: usize,
    pub point_count: usize,
    pub segments: Vec<SegmentSummary>,
}

#[derive(Debug, Serialize)]
pub struct RouteSummary {
    pub index: usize,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub name: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub desc: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub color: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub opacity: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub width: Option<f64>,
    pub point_count: usize,
}

#[derive(Debug, Serialize)]
pub struct InfoOutput {
    pub name: String,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub desc: Option<String>,
    pub track_count: usize,
    pub route_count: usize,
    pub segment_count: usize,
    pub point_count: usize,
    pub waypoint_count: usize,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub bbox: Option<BBox>,
    pub extensions: ExportableExtensions,
    pub tracks: Vec<TrackSummary>,
    pub routes: Vec<RouteSummary>,
}

pub fn build_info(engine: &GpxEngine, file_id: Uuid) -> CliResult<InfoOutput> {
    let structure = engine
        .file_structure(&FileId(file_id))
        .ok_or_else(|| CliError::General("missing file structure in engine".to_owned()))?;
    let stats = engine
        .file_statistics(&FileId(file_id))
        .ok_or_else(|| CliError::General("missing file statistics in engine".to_owned()))?;
    let bits = queries::exportable_data(engine, &[file_id]);
    let extensions = ExportableExtensions::from_bits(bits);

    let mut total_segments = 0usize;
    let mut total_points = 0usize;

    let tracks: Vec<TrackSummary> = structure
        .tracks
        .iter()
        .enumerate()
        .map(|(index, trk)| {
            let segments: Vec<SegmentSummary> = trk
                .segments
                .iter()
                .enumerate()
                .map(|(seg_idx, seg)| SegmentSummary {
                    index: seg_idx,
                    point_count: seg.len,
                })
                .collect();
            let point_count: usize = segments.iter().map(|s| s.point_count).sum();
            total_segments += segments.len();
            total_points += point_count;
            TrackSummary {
                index,
                name: trk.info.name.clone(),
                desc: trk.info.desc.clone(),
                color: trk.info.color.clone(),
                opacity: trk.info.opacity,
                width: trk.info.width,
                segment_count: segments.len(),
                point_count,
                segments,
            }
        })
        .collect();

    let routes: Vec<RouteSummary> = structure
        .routes
        .iter()
        .enumerate()
        .map(|(index, rte)| {
            total_points += rte.segment.len;
            RouteSummary {
                index,
                name: rte.info.name.clone(),
                desc: rte.info.desc.clone(),
                color: rte.info.color.clone(),
                opacity: rte.info.opacity,
                width: rte.info.width,
                point_count: rte.segment.len,
            }
        })
        .collect();

    Ok(InfoOutput {
        name: structure.name.clone(),
        desc: structure.desc.clone(),
        track_count: tracks.len(),
        route_count: routes.len(),
        segment_count: total_segments,
        point_count: total_points,
        waypoint_count: structure.waypoints.len(),
        bbox: bbox_from_engine_bounds(&stats.bounds),
        extensions,
        tracks,
        routes,
    })
}

pub fn run_info(args: InfoArgs, output: OutputMode) -> CliResult<()> {
    let (engine, file_id) = load_single_file(&args.input)?;
    let info = build_info(&engine, file_id)?;
    print_result(output, &info, || format_info_text(&info))
}

fn format_info_text(info: &InfoOutput) -> String {
    let mut lines = vec![
        format!("Name: {}", info.name),
        format!(
            "Structure: {} track(s), {} segment(s), {} route(s), {} point(s), {} waypoint(s)",
            info.track_count,
            info.segment_count,
            info.route_count,
            info.point_count,
            info.waypoint_count
        ),
    ];
    if let Some(desc) = &info.desc {
        lines.push(format!("Description: {desc}"));
    }
    if let Some(bbox) = info.bbox {
        lines.push(format!("BBox (W,S,E,N): {bbox}"));
    }
    let mut exts = Vec::new();
    if info.extensions.time {
        exts.push("time");
    }
    if info.extensions.hr {
        exts.push("hr");
    }
    if info.extensions.cad {
        exts.push("cad");
    }
    if info.extensions.atemp {
        exts.push("atemp");
    }
    if info.extensions.power {
        exts.push("power");
    }
    if info.extensions.osm {
        exts.push("osm");
    }
    lines.push(format!(
        "Extensions: {}",
        if exts.is_empty() {
            "none".to_owned()
        } else {
            exts.join(", ")
        }
    ));
    lines.join("\n")
}

// ---------------------------------------------------------------------------
// stats
// ---------------------------------------------------------------------------

#[derive(Debug, Args)]
pub struct StatsArgs {
    /// Input GPX file path (or `-` for stdin).
    pub input: String,

    #[command(flatten)]
    pub selector: SelectorArgs,

    /// Optional inclusive trackpoint index slice `start..end` (0-based).
    #[arg(long)]
    pub slice: Option<String>,

    /// Include per-trackpoint details array in output.
    #[arg(long)]
    pub points: bool,

    /// Include smoothed elevation slope segments in output.
    #[arg(long)]
    pub slope_segments: bool,
}

#[derive(Debug, Serialize)]
pub struct SensorSummary {
    pub avg: f64,
    pub min: f64,
    pub max: f64,
}

#[derive(Debug, Serialize)]
pub struct CategoryBreakdown {
    pub name: String,
    pub distance_km: f64,
    pub fraction: f64,
}

#[derive(Debug, Serialize)]
pub struct NearbyWaypointInfo {
    pub index: usize,
    pub t: f64,
    pub waypoint_id: String,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub name: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub lat: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub lon: Option<f64>,
}

#[derive(Debug, Serialize)]
pub struct SlopeSegmentInfo {
    pub start: u32,
    pub end: u32,
    pub slope_pct: f64,
    pub distance_km: f64,
}

#[derive(Debug, Serialize)]
pub struct PointStats {
    pub index: usize,
    pub lat: f64,
    pub lon: f64,
    pub ele: Option<f64>,
    pub distance_km: f64,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub slope_pct: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub time_ms: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub speed_kmh: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub hr: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub cad: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub atemp: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub power: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub surface: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub highway: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub sac_scale: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub mtb_scale: Option<String>,
}

#[derive(Debug, Serialize)]
pub struct StatsOutput {
    pub point_count: usize,
    pub total_distance_km: f64,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub moving_distance_km: Option<f64>,
    pub elevation_gain_m: f64,
    pub elevation_loss_m: f64,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub total_time_s: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub moving_time_s: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub total_speed_kmh: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub moving_speed_kmh: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub start_time_ms: Option<i64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub end_time_ms: Option<i64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub bbox: Option<BBox>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub hr: Option<SensorSummary>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub cad: Option<SensorSummary>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub atemp: Option<SensorSummary>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub power: Option<SensorSummary>,
    pub surface: Vec<CategoryBreakdown>,
    pub highway: Vec<CategoryBreakdown>,
    pub sac_scale: Vec<CategoryBreakdown>,
    pub mtb_scale: Vec<CategoryBreakdown>,
    pub nearby_waypoints: Vec<NearbyWaypointInfo>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub points: Option<Vec<PointStats>>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub slope_segments: Option<Vec<SlopeSegmentInfo>>,
}

pub fn parse_slice(raw: &str) -> CliResult<(usize, usize)> {
    let (a, b) = raw.split_once("..").ok_or_else(|| {
        CliError::InvalidInput(format!("expected slice 'start..end', got '{raw}'"))
    })?;
    let start: usize = a
        .trim()
        .parse()
        .map_err(|_| CliError::InvalidInput(format!("invalid slice start '{a}'")))?;
    let end: usize = b
        .trim()
        .parse()
        .map_err(|_| CliError::InvalidInput(format!("invalid slice end '{b}'")))?;
    if start > end {
        return Err(CliError::InvalidInput(format!(
            "slice start ({start}) must be <= end ({end})"
        )));
    }
    Ok((start, end))
}

fn summarize_sensor(buf: Option<&[f64]>, start: usize, end_excl: usize) -> Option<SensorSummary> {
    let slice = buf?.get(start..end_excl)?;
    let mut sum = 0.0;
    let mut min = f64::INFINITY;
    let mut max = f64::NEG_INFINITY;
    let mut count = 0usize;
    for &v in slice {
        if v.is_finite() {
            sum += v;
            if v < min {
                min = v;
            }
            if v > max {
                max = v;
            }
            count += 1;
        }
    }
    if count == 0 {
        None
    } else {
        Some(SensorSummary {
            avg: sum / count as f64,
            min,
            max,
        })
    }
}

fn category_breakdown(
    starts: &[u32],
    values: &[u8],
    names: &[String],
    distances: &[f64],
    slice_start: usize,
    slice_end_incl: usize,
) -> Vec<CategoryBreakdown> {
    if starts.is_empty() || distances.is_empty() || slice_start >= slice_end_incl {
        return vec![];
    }
    let total_len = distances.len();
    let mut totals: BTreeMap<String, f64> = BTreeMap::new();
    let mut sum_dist = 0.0;

    for i in 0..starts.len() {
        let iv_start = starts[i] as usize;
        let iv_end = starts.get(i + 1).map(|&s| s as usize).unwrap_or(total_len);
        // Clamp interval to [slice_start, slice_end_incl]
        let a = iv_start.max(slice_start);
        let b = iv_end.min(slice_end_incl + 1);
        if a >= b {
            continue;
        }
        // Distance covered by points [a..b] using distance[end_pt] - distance[start_pt]
        let d_start = distances[a];
        let d_end_idx = b.min(slice_end_incl);
        let d = (distances[d_end_idx] - d_start).max(0.0);
        if d <= 0.0 {
            continue;
        }
        let code = values[i];
        let label = match code.checked_sub(1).and_then(|idx| names.get(idx as usize)) {
            Some(name) => name.clone(),
            None => "unknown".to_owned(),
        };
        *totals.entry(label).or_insert(0.0) += d;
        sum_dist += d;
    }

    if sum_dist <= 0.0 || (totals.len() == 1 && totals.contains_key("unknown")) {
        return vec![];
    }

    let mut items: Vec<CategoryBreakdown> = totals
        .into_iter()
        .map(|(name, distance_km)| CategoryBreakdown {
            name,
            distance_km,
            fraction: distance_km / sum_dist,
        })
        .collect();
    items.sort_by(|a, b| {
        b.distance_km
            .partial_cmp(&a.distance_km)
            .unwrap_or(std::cmp::Ordering::Equal)
    });
    items
}

pub fn build_stats(
    engine: &GpxEngine,
    slice: Option<(usize, usize)>,
    include_points: bool,
    include_slope_segments: bool,
) -> CliResult<StatsOutput> {
    let stats_buf = engine.statistics();
    let total_points = stats_buf.len();

    let (sliced_global, start_idx, end_incl) = match slice {
        Some((s, e)) => {
            let g = stats_buf.slice(s, e).ok_or_else(|| {
                CliError::InvalidInput(format!(
                    "slice {s}..{e} out of bounds (selection has {total_points} point(s))"
                ))
            })?;
            (Some(g), s, e)
        }
        None => (None, 0, total_points.saturating_sub(1)),
    };
    let global = sliced_global.as_ref().unwrap_or(&stats_buf.global);

    let end_excl = if total_points == 0 { 0 } else { end_incl + 1 };
    let point_count = if total_points == 0 {
        0
    } else {
        end_excl - start_idx
    };

    let distances = queries::total_distance(engine);
    let surface = category_breakdown(
        queries::surface_starts(engine),
        queries::surface_values(engine),
        queries::surfaces(engine),
        distances,
        start_idx,
        end_incl,
    );
    let highway = category_breakdown(
        queries::highway_starts(engine),
        queries::highway_values(engine),
        queries::highways(engine),
        distances,
        start_idx,
        end_incl,
    );
    let sac_scale = category_breakdown(
        queries::sac_scale_starts(engine),
        queries::sac_scale_values(engine),
        queries::sac_scales(engine),
        distances,
        start_idx,
        end_incl,
    );
    let mtb_scale = category_breakdown(
        queries::mtb_scale_starts(engine),
        queries::mtb_scale_values(engine),
        queries::mtb_scales(engine),
        distances,
        start_idx,
        end_incl,
    );

    let nearby_waypoints: Vec<NearbyWaypointInfo> = engine
        .nearby_waypoints()
        .into_iter()
        .filter(|nw| nw.index >= start_idx && nw.index <= end_incl)
        .map(|nw| {
            let wpt = engine.waypoint(&nw.file_id, &nw.waypoint_id);
            NearbyWaypointInfo {
                index: nw.index,
                t: nw.t,
                waypoint_id: nw.waypoint_id.0.to_string(),
                name: wpt.and_then(|w| w.name.clone()),
                lat: wpt.map(|w| w.coordinates.lat),
                lon: wpt.map(|w| w.coordinates.lng),
            }
        })
        .collect();

    let points = if include_points && total_points > 0 {
        let lats = queries::lat(engine);
        let lngs = queries::lng(engine);
        let eles = queries::ele(engine);
        let ele_present = queries::ele_present(engine);
        let speeds = queries::speed(engine);
        let hrs = queries::hr(engine);
        let cads = queries::cad(engine);
        let atemps = queries::atemp(engine);
        let powers = queries::power(engine);
        let finite_at = |buf: Option<&[f64]>, idx: usize| -> Option<f64> {
            buf.and_then(|b| b.get(idx).copied())
                .filter(|v| v.is_finite())
        };
        let mut pts = Vec::with_capacity(point_count);
        for idx in start_idx..end_excl {
            let sp = queries::selection_point(engine, idx);
            pts.push(PointStats {
                index: idx,
                lat: lats[idx],
                lon: lngs[idx],
                ele: (ele_present.get(idx).copied().unwrap_or(false) && eles[idx].is_finite())
                    .then_some(eles[idx]),
                distance_km: distances[idx],
                slope_pct: sp.as_ref().and_then(|p| p.slope),
                time_ms: sp.as_ref().and_then(|p| p.time),
                speed_kmh: finite_at(speeds, idx),
                hr: finite_at(hrs, idx),
                cad: finite_at(cads, idx),
                atemp: finite_at(atemps, idx),
                power: finite_at(powers, idx),
                surface: sp.as_ref().and_then(|p| p.surface.clone()),
                highway: sp.as_ref().and_then(|p| p.highway.clone()),
                sac_scale: sp.as_ref().and_then(|p| p.sac_scale.clone()),
                mtb_scale: sp.as_ref().and_then(|p| p.mtb_scale.clone()),
            });
        }
        Some(pts)
    } else if include_points {
        Some(vec![])
    } else {
        None
    };

    let slope_segments = if include_slope_segments {
        let ss = &stats_buf.slope_segments;
        let mut segs = Vec::with_capacity(ss.starts.len());
        for i in 0..ss.starts.len() {
            let s = ss.starts[i];
            let e = ss
                .starts
                .get(i + 1)
                .copied()
                .unwrap_or(total_points as u32)
                .saturating_sub(1);
            if (e as usize) < start_idx || (s as usize) > end_incl {
                continue;
            }
            segs.push(SlopeSegmentInfo {
                start: s,
                end: e,
                slope_pct: ss.slopes[i],
                distance_km: ss.distances[i],
            });
        }
        Some(segs)
    } else {
        None
    };

    Ok(StatsOutput {
        point_count,
        total_distance_km: global.total_distance,
        moving_distance_km: global.moving_distance,
        elevation_gain_m: global.elevation_gain,
        elevation_loss_m: global.elevation_loss,
        total_time_s: global.total_time.map(|ms| ms as f64 / 1000.0),
        moving_time_s: global.moving_time.map(|ms| ms as f64 / 1000.0),
        total_speed_kmh: global.total_speed(),
        moving_speed_kmh: global.moving_speed(),
        start_time_ms: global.start_time,
        end_time_ms: global.end_time,
        bbox: bbox_from_engine_bounds(&global.bounds),
        hr: summarize_sensor(queries::hr(engine), start_idx, end_excl),
        cad: summarize_sensor(queries::cad(engine), start_idx, end_excl),
        atemp: summarize_sensor(queries::atemp(engine), start_idx, end_excl),
        power: summarize_sensor(queries::power(engine), start_idx, end_excl),
        surface,
        highway,
        sac_scale,
        mtb_scale,
        nearby_waypoints,
        points,
        slope_segments,
    })
}

pub fn run_stats(args: StatsArgs, output: OutputMode) -> CliResult<()> {
    let (mut engine, file_id) = load_single_file(&args.input)?;
    apply_selector(&mut engine, file_id, &args.selector)?;
    let slice = args.slice.as_deref().map(parse_slice).transpose()?;
    let stats = build_stats(&engine, slice, args.points, args.slope_segments)?;
    print_result(output, &stats, || format_stats_text(&stats))
}

fn format_stats_text(s: &StatsOutput) -> String {
    let mut lines = vec![
        format!("Points: {}", s.point_count),
        format!("Distance: {:.2} km", s.total_distance_km),
        format!(
            "Elevation: +{:.0} m / -{:.0} m",
            s.elevation_gain_m, s.elevation_loss_m
        ),
    ];
    if let Some(t) = s.total_time_s {
        let moving = s
            .moving_time_s
            .map(|m| format!(" (moving: {m:.0} s)"))
            .unwrap_or_default();
        lines.push(format!("Time: {t:.0} s{moving}"));
    }
    if let Some(v) = s.total_speed_kmh {
        let moving = s
            .moving_speed_kmh
            .map(|m| format!(" (moving: {m:.2} km/h)"))
            .unwrap_or_default();
        lines.push(format!("Speed: {v:.2} km/h{moving}"));
    }
    if let Some(hr) = &s.hr {
        lines.push(format!(
            "Heart Rate: avg {:.1} bpm (min {:.0}, max {:.0})",
            hr.avg, hr.min, hr.max
        ));
    }
    if let Some(cad) = &s.cad {
        lines.push(format!("Cadence: avg {:.1} rpm", cad.avg));
    }
    if let Some(atemp) = &s.atemp {
        lines.push(format!("Temperature: avg {:.1} °C", atemp.avg));
    }
    if let Some(power) = &s.power {
        lines.push(format!("Power: avg {:.1} W", power.avg));
    }
    lines.join("\n")
}
