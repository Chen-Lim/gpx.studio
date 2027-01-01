//! `crs` subcommand: explicit conversion among WGS84, GCJ-02 and BD-09.

use clap::{Args, ValueEnum};
use gpx_engine::api::{commands as gpx_cmd, queries};
use gpx_engine::{ConversionMask, CrsBBox, ExportOptions, LocalCrs, gcj02_to_wgs84};
use serde::{Deserialize, Serialize};
use uuid::Uuid;

use crate::baidu::{GeoconvModel, geoconv};
use crate::commands::io::{
    EditSummary, GpxEngine, OutputArgs, SelectorArgs, apply_selector, check_outcome,
    emit_edit_summary, file_counts, load_single_file, resolve_output_target, write_gpx_output,
};
use crate::config::Config;
use crate::output::OutputMode;
use crate::types::{BBox, CliError, CliResult};

/// Coordinate systems accepted by `crs`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, ValueEnum, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum CrsKind {
    Wgs84,
    Gcj02,
    Bd09,
}

impl CrsKind {
    fn local(self) -> Option<LocalCrs> {
        match self {
            Self::Wgs84 => Some(LocalCrs::Wgs84),
            Self::Gcj02 => Some(LocalCrs::Gcj02),
            Self::Bd09 => None,
        }
    }

    fn needs_baidu(self, to: Self) -> bool {
        self != to && (self == Self::Bd09 || to == Self::Bd09)
    }

    fn algorithm(self, to: Self) -> &'static str {
        if self == to {
            "identity"
        } else if self.needs_baidu(to) {
            "baidu-geoconv"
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

    /// Replace the default mainland rectangle (`west,south,east,north`). Drops the default
    /// Hong Kong / Macau / Taiwan exclusions so a fuzzy border can be judged by hand.
    #[arg(long = "mask-bbox")]
    pub mask_bbox: Option<BBox>,

    /// Extra rectangle that stays unchanged (`west,south,east,north`). Repeatable.
    #[arg(long = "exclude-bbox")]
    pub exclude_bbox: Vec<BBox>,

    /// Ignore the default mainland rectangle and the default Hong Kong / Macau / Taiwan
    /// exclusions. `--mask-bbox` and `--exclude-bbox` still apply. The GCJ-02 formula stays
    /// the identity outside the community China rectangle.
    #[arg(long = "force-mask")]
    pub force_mask: bool,

    /// Refuse BD-09 conversion, which needs the Baidu network service.
    #[arg(long)]
    pub offline: bool,
}

/// Counts reported in the `crs` summary.
#[derive(Debug, Clone, Copy, Serialize)]
pub struct CrsCounts {
    pub converted: usize,
    pub skipped: usize,
}

fn bbox_to_crs(bbox: BBox) -> CrsBBox {
    CrsBBox {
        west: bbox.west,
        south: bbox.south,
        east: bbox.east,
        north: bbox.north,
    }
}

/// World rectangle used when `--force-mask` is set without `--mask-bbox`.
const WORLD_MASK: CrsBBox = CrsBBox {
    west: -180.0,
    south: -90.0,
    east: 180.0,
    north: 90.0,
};

pub fn mask_from_args(
    mask_bbox: Option<BBox>,
    exclude_bbox: &[BBox],
    force_mask: bool,
) -> ConversionMask {
    let mut mask = if force_mask {
        ConversionMask {
            include: mask_bbox.map(bbox_to_crs).unwrap_or(WORLD_MASK),
            exclude: Vec::new(),
            force: false,
        }
    } else if let Some(bbox) = mask_bbox {
        // Manual include replaces the default mainland rectangle and drops the default
        // HMT exclusions. The caller can put Hong Kong back with `--exclude-bbox`.
        ConversionMask {
            include: bbox_to_crs(bbox),
            exclude: Vec::new(),
            force: false,
        }
    } else {
        ConversionMask::mainland_default()
    };
    for bbox in exclude_bbox {
        mask.exclude.push(bbox_to_crs(*bbox));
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

fn baidu_model(from: CrsKind, to: CrsKind) -> CliResult<GeoconvModel> {
    match (from, to) {
        (CrsKind::Gcj02, CrsKind::Bd09) => Ok(GeoconvModel::Gcj02ToBd09),
        (CrsKind::Wgs84, CrsKind::Bd09) => Ok(GeoconvModel::Wgs84ToBd09),
        (CrsKind::Bd09, CrsKind::Gcj02 | CrsKind::Wgs84) => Ok(GeoconvModel::Bd09ToGcj02),
        _ => Err(CliError::InvalidInput(
            "internal error: Baidu model requested for a local conversion".to_owned(),
        )),
    }
}

fn convert_with_baidu(
    points: &[(f64, f64)],
    from: CrsKind,
    to: CrsKind,
    mask: &ConversionMask,
    config: &Config,
) -> CliResult<Vec<(f64, f64)>> {
    let mut selected = Vec::new();
    let mut index_map = Vec::new();
    for (i, &(lng, lat)) in points.iter().enumerate() {
        if mask.should_convert(lng, lat) {
            selected.push((lng, lat));
            index_map.push(i);
        }
    }
    let mut converted = geoconv(config, &selected, baidu_model(from, to)?)?;
    if to == CrsKind::Wgs84 {
        converted = converted
            .into_iter()
            .map(|(lng, lat)| gcj02_to_wgs84(lng, lat))
            .collect();
    }
    let mut out = points.to_vec();
    for (dst, src) in index_map.into_iter().zip(converted) {
        out[dst] = src;
    }
    Ok(out)
}

/// Options for one in-memory `crs` conversion.
pub struct CrsApply<'a> {
    pub from: CrsKind,
    pub to: CrsKind,
    pub mask: ConversionMask,
    pub include_waypoints: bool,
    pub config: &'a Config,
    pub offline: bool,
}

/// Converts the current selection. `from == to` leaves coordinates unchanged.
pub fn apply_crs(
    engine: &mut GpxEngine,
    file_id: Uuid,
    opts: CrsApply<'_>,
) -> CliResult<CrsCounts> {
    let CrsApply {
        from,
        to,
        mask,
        include_waypoints,
        config,
        offline,
    } = opts;
    let before = snapshot_selected(engine, file_id, include_waypoints);
    if from != to {
        if from.needs_baidu(to) {
            if offline {
                return Err(CliError::OfflineDataMissing(
                    "BD-09 conversion needs Baidu geoconv; omit --offline or convert GCJ-02 locally"
                        .to_owned(),
                ));
            }
            let after_pts = convert_with_baidu(&before, from, to, &mask, config)?;
            let lng: Vec<f64> = after_pts.iter().map(|p| p.0).collect();
            let lat: Vec<f64> = after_pts.iter().map(|p| p.1).collect();
            let outcome = gpx_cmd::replace_coordinates(engine, &lng, &lat);
            check_outcome(&outcome, "crs")?;
        } else {
            let outcome = gpx_cmd::transform_crs(
                engine,
                from.local().expect("local crs"),
                to.local().expect("local crs"),
                mask,
            );
            check_outcome(&outcome, "crs")?;
        }
    }
    let after = snapshot_selected(engine, file_id, include_waypoints);
    Ok(count_changes(&before, &after))
}

pub fn run_crs(args: CrsArgs, config: &Config, output: OutputMode) -> CliResult<()> {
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
        CrsApply {
            from: args.from,
            to: args.to,
            mask,
            include_waypoints,
            config,
            offline: args.offline,
        },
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
    fn default_mask_converts_luohu_and_huanggang() {
        let mask = ConversionMask::mainland_default();
        assert!(mask.should_convert(114.1178, 22.5317));
        assert!(mask.should_convert(114.0750, 22.5200));
        assert!(!mask.should_convert(114.1135146, 22.5281800));
    }

    #[test]
    fn converts_beijing_and_skips_hong_kong() {
        let (mut engine, file_id) = load_single_file_from_bytes(MIXED, "mixed").unwrap();
        gpx_cmd::select(&mut engine, &[file_id], gpx_engine::SelectMode::Replace);
        let counts = apply_crs(
            &mut engine,
            file_id,
            CrsApply {
                from: CrsKind::Wgs84,
                to: CrsKind::Gcj02,
                mask: ConversionMask::mainland_default(),
                include_waypoints: true,
                config: &crate::config::Config::default(),
                offline: false,
            },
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

    #[test]
    fn mask_bbox_drops_default_hmt_exclusions() {
        let shenzhen = BBox::new(113.75, 22.45, 114.65, 22.90).unwrap();
        let mask = mask_from_args(Some(shenzhen), &[], false);
        // Futian converts, and so does Lo Wu unless the caller adds --exclude-bbox.
        assert!(mask.should_convert(114.0514, 22.5408));
        assert!(mask.should_convert(114.1135146, 22.5281800));
        let hong_kong = BBox::new(113.825, 22.143, 114.442, 22.530).unwrap();
        let masked = mask_from_args(Some(shenzhen), &[hong_kong], false);
        assert!(masked.should_convert(114.0514, 22.5408));
        assert!(!masked.should_convert(114.1135146, 22.5281800));
    }

    #[test]
    fn force_mask_still_honors_exclude_bbox() {
        let beijing = BBox::new(116.0, 39.0, 117.0, 40.0).unwrap();
        let mask = mask_from_args(None, &[beijing], true);
        assert!(!mask.should_convert(116.397428, 39.90923));
        assert!(mask.should_convert(114.1135146, 22.5281800));
    }

    #[test]
    fn bd09_to_wgs84_uses_mock_baidu_then_local_inverse() {
        use std::io::{Read, Write};
        use std::net::TcpListener;
        use std::thread;

        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let addr = listener.local_addr().unwrap();
        thread::spawn(move || {
            let (mut stream, _) = listener.accept().unwrap();
            let mut buf = [0u8; 4096];
            let _ = stream.read(&mut buf);
            // Beijing GCJ-02-ish numbers; the local inverse then moves them.
            let body = r#"{"status":0,"result":[{"x":116.403632,"y":39.910125}]}"#;
            let response = format!(
                "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{body}",
                body.len()
            );
            let _ = stream.write_all(response.as_bytes());
        });

        let gpx = br#"<?xml version="1.0"?><gpx version="1.1" creator="t">
          <trk><trkseg><trkpt lat="39.915" lon="116.404"/></trkseg></trk>
        </gpx>"#;
        let (mut engine, file_id) = load_single_file_from_bytes(gpx, "bd").unwrap();
        gpx_cmd::select(&mut engine, &[file_id], gpx_engine::SelectMode::Replace);
        let config = crate::config::Config {
            baidu_ak: Some("test-ak".to_owned()),
            baidu_geoconv_url: format!("http://{addr}/geoconv/v2/"),
            ..crate::config::Config::default()
        };
        let counts = apply_crs(
            &mut engine,
            file_id,
            CrsApply {
                from: CrsKind::Bd09,
                to: CrsKind::Wgs84,
                mask: ConversionMask::force_all(),
                include_waypoints: true,
                config: &config,
                offline: false,
            },
        )
        .unwrap();
        assert_eq!(counts.converted, 1);
        let lat = queries::lat(&engine)[0];
        let lng = queries::lng(&engine)[0];
        assert!((lng - 116.404).abs() > 1e-6 || (lat - 39.915).abs() > 1e-6);
    }
}
