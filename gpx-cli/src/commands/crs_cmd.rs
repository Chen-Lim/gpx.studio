//! `crs` subcommand: explicit WGS84 ↔ GCJ-02 conversion. BD-09 is added in a later commit.

use clap::{Args, ValueEnum};
use gpx_engine::api::{commands as gpx_cmd, queries};
use gpx_engine::{ConversionMask, CrsBBox, ExportOptions, LocalCrs};
use serde::Serialize;
use uuid::Uuid;

use crate::commands::io::{
    EditSummary, GpxEngine, OutputArgs, SelectorArgs, apply_selector, check_outcome,
    emit_edit_summary, file_counts, load_single_file, resolve_output_target, write_gpx_output,
};
use crate::output::OutputMode;
use crate::types::{BBox, CliResult};

/// Coordinate systems accepted by `crs` in the GCJ-02-only commit.
#[derive(Debug, Clone, Copy, PartialEq, Eq, ValueEnum, Serialize)]
#[serde(rename_all = "lowercase")]
pub enum CrsKind {
    Wgs84,
    Gcj02,
}

impl CrsKind {
    fn local(self) -> LocalCrs {
        match self {
            Self::Wgs84 => LocalCrs::Wgs84,
            Self::Gcj02 => LocalCrs::Gcj02,
        }
    }

    fn algorithm(self, to: Self) -> &'static str {
        if self == to {
            "identity"
        } else {
            "gcj02-community-iterative"
        }
    }
}

#[derive(Debug, Args)]
pub struct CrsArgs {
    /// Input GPX file path, or `-` for stdin.
    pub input: String,

    #[command(flatten)]
    pub selector: SelectorArgs,

    #[command(flatten)]
    pub out: OutputArgs,

    /// Source coordinate system of the numbers in the file.
    #[arg(long = "from", value_enum)]
    pub from: CrsKind,

    /// Target coordinate system to write.
    #[arg(long = "to", value_enum)]
    pub to: CrsKind,

    /// Replace the default mainland rectangle (`west,south,east,north`).
    #[arg(long = "mask-bbox")]
    pub mask_bbox: Option<BBox>,

    /// Extra rectangle that stays unchanged (`west,south,east,north`). Repeatable.
    #[arg(long = "exclude-bbox")]
    pub exclude_bbox: Vec<BBox>,

    /// Convert every selected point, including Hong Kong, Macau and Taiwan.
    #[arg(long = "force-mask")]
    pub force_mask: bool,
}

/// Counts reported in the `crs` summary.
#[derive(Debug, Clone, Copy, Serialize)]
pub struct CrsCounts {
    pub converted: usize,
    pub skipped: usize,
}

pub fn mask_from_args(
    mask_bbox: Option<BBox>,
    exclude_bbox: &[BBox],
    force_mask: bool,
) -> ConversionMask {
    if force_mask {
        return ConversionMask::force_all();
    }
    let mut mask = ConversionMask::mainland_default();
    if let Some(bbox) = mask_bbox {
        mask.include = CrsBBox {
            west: bbox.west,
            south: bbox.south,
            east: bbox.east,
            north: bbox.north,
        };
    }
    for bbox in exclude_bbox {
        mask.exclude.push(CrsBBox {
            west: bbox.west,
            south: bbox.south,
            east: bbox.east,
            north: bbox.north,
        });
    }
    mask
}

fn snapshot_selected(
    engine: &GpxEngine,
    file_id: Uuid,
    include_waypoints: bool,
) -> Vec<(f64, f64)> {
    let lng = queries::lng(engine);
    let lat = queries::lat(engine);
    let mut points: Vec<(f64, f64)> = lng.iter().copied().zip(lat.iter().copied()).collect();
    if include_waypoints {
        let coords = queries::waypoint_coordinates(engine, file_id);
        for pair in coords.chunks_exact(2) {
            points.push((pair[0], pair[1]));
        }
    }
    points
}

fn count_changes(before: &[(f64, f64)], after: &[(f64, f64)]) -> CrsCounts {
    let mut converted = 0usize;
    let mut skipped = 0usize;
    for (a, b) in before.iter().zip(after.iter()) {
        if a == b {
            skipped += 1;
        } else {
            converted += 1;
        }
    }
    CrsCounts { converted, skipped }
}

/// Converts the current selection. `from == to` leaves coordinates unchanged.
pub fn apply_crs(
    engine: &mut GpxEngine,
    file_id: Uuid,
    from: CrsKind,
    to: CrsKind,
    mask: ConversionMask,
    include_waypoints: bool,
) -> CliResult<CrsCounts> {
    let before = snapshot_selected(engine, file_id, include_waypoints);
    if from != to {
        let outcome = gpx_cmd::transform_crs(engine, from.local(), to.local(), mask);
        check_outcome(&outcome, "crs")?;
    }
    let after = snapshot_selected(engine, file_id, include_waypoints);
    Ok(count_changes(&before, &after))
}

pub fn run_crs(args: CrsArgs, output: OutputMode) -> CliResult<()> {
    let target = resolve_output_target(&args.input, &args.out)?;
    let (mut engine, file_id) = load_single_file(&args.input)?;
    let (pts_before, wpt_before) = file_counts(&engine, file_id);
    apply_selector(&mut engine, file_id, &args.selector)?;
    let include_waypoints = args.selector.track.is_none()
        && args.selector.segment.is_none()
        && args.selector.route.is_none();
    let mask = mask_from_args(args.mask_bbox, &args.exclude_bbox, args.force_mask);
    let counts = apply_crs(
        &mut engine,
        file_id,
        args.from,
        args.to,
        mask,
        include_waypoints,
    )?;
    let (pts_after, wpt_after) = file_counts(&engine, file_id);
    let bytes_written = write_gpx_output(&engine, file_id, ExportOptions::ALL, &target)?;
    let summary = EditSummary {
        operation: "crs".to_owned(),
        input: args.input,
        output: target.display_string(),
        bytes_written,
        points_before: pts_before,
        points_after: pts_after,
        waypoints_before: wpt_before,
        waypoints_after: wpt_after,
        details: Some(serde_json::json!({
            "from": args.from,
            "to": args.to,
            "converted": counts.converted,
            "skipped": counts.skipped,
            "algorithm": args.from.algorithm(args.to),
        })),
    };
    emit_edit_summary(output, &target, &summary)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::commands::io::load_single_file_from_bytes;

    const MIXED: &[u8] = br#"<?xml version="1.0" encoding="UTF-8"?>
<gpx version="1.1" creator="test">
  <wpt lat="39.90923" lon="116.397428"><name>beijing</name></wpt>
  <wpt lat="22.5281800" lon="114.1135146"><name>lowu</name></wpt>
  <trk><trkseg>
    <trkpt lat="39.90923" lon="116.397428"/>
    <trkpt lat="22.5281800" lon="114.1135146"/>
  </trkseg></trk>
</gpx>"#;

    #[test]
    fn converts_beijing_and_skips_hong_kong() {
        let (mut engine, file_id) = load_single_file_from_bytes(MIXED, "mixed").unwrap();
        gpx_cmd::select(&mut engine, &[file_id], gpx_engine::SelectMode::Replace);
        let counts = apply_crs(
            &mut engine,
            file_id,
            CrsKind::Wgs84,
            CrsKind::Gcj02,
            ConversionMask::mainland_default(),
            true,
        )
        .unwrap();
        assert_eq!(counts.converted, 2);
        assert_eq!(counts.skipped, 2);
        let xml =
            String::from_utf8(queries::export_file(&engine, file_id, ExportOptions::ALL).unwrap())
                .unwrap();
        assert!(xml.contains("lat=\"22.52818\"") || xml.contains("lat=\"22.5281800\""));
        assert!(!xml.contains("lon=\"116.397428\""));
    }
}
