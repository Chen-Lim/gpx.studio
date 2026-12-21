//! CLI subcommand definitions and dispatch for `gpx-cli`.
//!
//! Wave 3 hook point: add `Route`, `Match`, `Elevation`, and `Region` variants to [`Commands`]
//! and wire them in [`dispatch`].

pub mod config_cmd;
pub mod edit;
pub mod elevation_cmd;
pub mod inspect;
pub mod io;
pub mod match_cmd;
pub mod pipeline;
pub mod region_cmd;
pub mod route_cmd;
pub mod waypoint;

use clap::Subcommand;

use crate::config::Config;
use crate::output::OutputMode;
use crate::types::CliResult;

#[derive(Debug, Subcommand)]
pub enum Commands {
    /// Plan a point-to-point or multi-waypoint route (offline A* or online GraphHopper/BRouter).
    Route(route_cmd::RouteArgs),

    /// Snap a noisy GPS trace onto the road/trail network via HMM Viterbi map matching.
    Match(match_cmd::MatchArgs),

    /// Calibrate GPX elevations from DEM tiles or sample elevation at coordinates.
    Elevation(elevation_cmd::ElevationArgs),

    /// Download, import, update, inspect, verify, or remove named offline region packs.
    Region(region_cmd::RegionArgs),

    /// Inspect GPX file structure, counts, bounding box, and exportable extensions.
    Info(inspect::InfoArgs),

    /// Compute full track/selection statistics (distance, elevation, speed, sensors, OSM categories).
    Stats(inspect::StatsArgs),

    /// Simplify track geometry with Douglas-Peucker (`--tolerance` or `--max-points`).
    #[command(alias = "reduce")]
    Simplify(edit::SimplifyArgs),

    /// Remove trackpoints and/or waypoints inside (or outside) a bounding box.
    #[command(alias = "clean")]
    Clip(edit::ClipArgs),

    /// Keep only trackpoints within an inclusive index range `--start .. --end`.
    Crop(edit::CropArgs),

    /// Split a file, route, track, or segment at trackpoint index `--at`.
    Split(edit::SplitArgs),

    /// Merge multiple GPX files (or tracks/segments within a single file).
    Merge(edit::MergeArgs),

    /// Extract tracks or segments into separate GPX files.
    Extract(edit::ExtractArgs),

    /// Reverse track/segment direction.
    Reverse(edit::ReverseArgs),

    /// Append a reversed copy of each selected segment to form a round trip.
    RoundTrip(edit::RoundTripArgs),

    /// Rotate the start point of a closed loop to `--index`.
    LoopStart(edit::LoopStartArgs),

    /// Convert tracks/segments to routes, or routes to tracks.
    Convert(edit::ConvertArgs),

    /// Shift/scale timestamps or generate artificial timestamps.
    Time(edit::TimeArgs),

    /// List, add, edit, move, or remove waypoints.
    Waypoint(waypoint::WaypointArgs),

    /// Set name and/or description metadata.
    Metadata(edit::MetadataArgs),

    /// Set track/route display style (`--color`, `--opacity`, `--width`).
    Style(edit::StyleArgs),

    /// Export GPX with selective extension stripping (`--no-time`, `--no-hr`, etc.).
    Export(edit::ExportArgs),

    /// Show, initialize, or locate `gpx-cli` configuration.
    Config(config_cmd::ConfigArgs),

    /// Execute a multi-step JSON processing pipeline in memory.
    Pipeline(pipeline::PipelineArgs),
}

pub fn dispatch(cmd: Commands, config: &Config, output: OutputMode) -> CliResult<()> {
    match cmd {
        Commands::Route(args) => route_cmd::run_route(args, config, output),
        Commands::Match(args) => match_cmd::run_match(args, config, output),
        Commands::Elevation(args) => elevation_cmd::run_elevation(args, config, output),
        Commands::Region(args) => region_cmd::run_region(args, config, output),
        Commands::Info(args) => inspect::run_info(args, output),
        Commands::Stats(args) => inspect::run_stats(args, output),
        Commands::Simplify(args) => edit::run_simplify(args, output),
        Commands::Clip(args) => edit::run_clip(args, output),
        Commands::Crop(args) => edit::run_crop(args, output),
        Commands::Split(args) => edit::run_split(args, output),
        Commands::Merge(args) => edit::run_merge(args, output),
        Commands::Extract(args) => edit::run_extract(args, output),
        Commands::Reverse(args) => edit::run_reverse(args, output),
        Commands::RoundTrip(args) => edit::run_round_trip(args, output),
        Commands::LoopStart(args) => edit::run_loop_start(args, output),
        Commands::Convert(args) => edit::run_convert(args, output),
        Commands::Time(args) => edit::run_time(args, output),
        Commands::Waypoint(args) => waypoint::run_waypoint(args, output),
        Commands::Metadata(args) => edit::run_metadata(args, output),
        Commands::Style(args) => edit::run_style(args, output),
        Commands::Export(args) => edit::run_export(args, output),
        Commands::Config(args) => config_cmd::run_config(args, config, output),
        Commands::Pipeline(args) => pipeline::run_pipeline(args, config, output),
    }
}

#[cfg(test)]
mod tests {
    use std::fs;
    use std::path::PathBuf;

    use gpx_engine::FileId;
    use gpx_engine::api::queries;

    use super::*;
    use crate::commands::config_cmd::{build_config_paths, init_config_at};
    use crate::commands::edit::{
        ClipArgs, ConvertArgs, CropArgs, ExportArgs, ExtractArgs, LoopStartArgs, MergeArgs,
        MergeKind, MetadataArgs, ReverseArgs, RoundTripArgs, SimplifyArgs, SplitArgs, SplitLevel,
        StyleArgs, TimeArgs,
    };
    use crate::commands::inspect::{build_info, build_stats, parse_slice};
    use crate::commands::io::{OutputArgs, SelectorArgs, file_counts, load_single_file};
    use crate::commands::pipeline::{PipelineArgs, PipelineSpec, execute_pipeline_steps};
    use crate::commands::waypoint::{WaypointAction, WaypointArgs, list_waypoints};
    use crate::types::{BBox, LatLon};

    fn fixture(name: &str) -> String {
        let p = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("../gpx-rs/data")
            .join(name);
        assert!(p.exists(), "missing fixture: {}", p.display());
        p.display().to_string()
    }

    #[test]
    fn test_info_simple_and_extensions() {
        let (engine, id) = load_single_file(&fixture("simple.gpx")).unwrap();
        let info = build_info(&engine, id).unwrap();
        assert_eq!(info.track_count, 1);
        assert_eq!(info.route_count, 0);
        assert_eq!(info.segment_count, 1);
        assert!(info.point_count > 10);
        assert!(info.bbox.is_some());
        assert!(!info.extensions.hr);

        let (hr_engine, hr_id) = load_single_file(&fixture("with_hr.gpx")).unwrap();
        let hr_info = build_info(&hr_engine, hr_id).unwrap();
        assert!(hr_info.extensions.hr);

        let (time_engine, time_id) = load_single_file(&fixture("with_time.gpx")).unwrap();
        let time_info = build_info(&time_engine, time_id).unwrap();
        assert!(time_info.extensions.time);

        let (surf_engine, surf_id) = load_single_file(&fixture("with_surface.gpx")).unwrap();
        let surf_info = build_info(&surf_engine, surf_id).unwrap();
        assert!(surf_info.extensions.osm);
    }

    #[test]
    fn test_stats_time_hr_surface_slice_and_points() {
        let (engine, _) = load_single_file(&fixture("with_hr.gpx")).unwrap();
        let stats = build_stats(&engine, None, true, true).unwrap();
        assert!(stats.point_count > 10);
        assert!(stats.total_distance_km > 0.0);
        assert!(stats.hr.is_some());
        assert!(stats.hr.as_ref().unwrap().avg > 50.0);
        assert_eq!(stats.points.as_ref().unwrap().len(), stats.point_count);
        assert!(stats.slope_segments.is_some());

        let (time_engine, _) = load_single_file(&fixture("with_time.gpx")).unwrap();
        let time_stats = build_stats(&time_engine, None, false, false).unwrap();
        assert!(time_stats.total_time_s.is_some());
        assert!(time_stats.total_speed_kmh.is_some());

        let (s, e) = parse_slice("0..5").unwrap();
        let sliced = build_stats(&engine, Some((s, e)), false, false).unwrap();
        assert_eq!(sliced.point_count, 6);
        assert!(sliced.total_distance_km < stats.total_distance_km);

        let (surf_engine, _) = load_single_file(&fixture("with_surface.gpx")).unwrap();
        let surf_stats = build_stats(&surf_engine, None, false, false).unwrap();
        assert!(!surf_stats.surface.is_empty());
    }

    #[test]
    fn test_simplify_tolerance_and_max_points() {
        let dir = tempfile::tempdir().unwrap();
        let out_tol = dir.path().join("simplified_tol.gpx");
        let out_max = dir.path().join("simplified_max.gpx");

        let (orig_engine, orig_id) = load_single_file(&fixture("simple.gpx")).unwrap();
        let (orig_pts, _) = file_counts(&orig_engine, orig_id);

        edit::run_simplify(
            SimplifyArgs {
                input: fixture("simple.gpx"),
                selector: SelectorArgs::default(),
                out: OutputArgs {
                    out: Some(out_tol.display().to_string()),
                    in_place: false,
                },
                tolerance: Some(25.0),
                max_points: None,
            },
            OutputMode::Json,
        )
        .unwrap();
        let (tol_engine, tol_id) = load_single_file(&out_tol.display().to_string()).unwrap();
        let (tol_pts, _) = file_counts(&tol_engine, tol_id);
        assert!(tol_pts < orig_pts && tol_pts >= 2);

        let target_max = 15usize;
        edit::run_simplify(
            SimplifyArgs {
                input: fixture("simple.gpx"),
                selector: SelectorArgs::default(),
                out: OutputArgs {
                    out: Some(out_max.display().to_string()),
                    in_place: false,
                },
                tolerance: None,
                max_points: Some(target_max),
            },
            OutputMode::Json,
        )
        .unwrap();
        let (max_engine, max_id) = load_single_file(&out_max.display().to_string()).unwrap();
        let (max_pts, _) = file_counts(&max_engine, max_id);
        assert!(
            max_pts <= target_max && max_pts >= 2,
            "expected <= {target_max} points, got {max_pts}"
        );
    }

    #[test]
    fn test_clip_inside_and_outside() {
        let dir = tempfile::tempdir().unwrap();
        let out_path = dir.path().join("clipped.gpx");
        let (orig, orig_id) = load_single_file(&fixture("simple.gpx")).unwrap();
        let info = build_info(&orig, orig_id).unwrap();
        let bbox = info.bbox.unwrap();
        let mid_lon = (bbox.west + bbox.east) * 0.5;
        let half_bbox = BBox::new(bbox.west, bbox.south, mid_lon, bbox.north).unwrap();

        edit::run_clip(
            ClipArgs {
                input: fixture("simple.gpx"),
                selector: SelectorArgs::default(),
                out: OutputArgs {
                    out: Some(out_path.display().to_string()),
                    in_place: false,
                },
                bbox: half_bbox,
                invert: false,
                trackpoints: true,
                waypoints: false,
            },
            OutputMode::Json,
        )
        .unwrap();
        let (clipped, clipped_id) = load_single_file(&out_path.display().to_string()).unwrap();
        let (clipped_pts, _) = file_counts(&clipped, clipped_id);
        assert!(clipped_pts < info.point_count && clipped_pts > 0);
    }

    #[test]
    fn test_crop() {
        let dir = tempfile::tempdir().unwrap();
        let out_path = dir.path().join("cropped.gpx");
        edit::run_crop(
            CropArgs {
                input: fixture("simple.gpx"),
                selector: SelectorArgs::default(),
                out: OutputArgs {
                    out: Some(out_path.display().to_string()),
                    in_place: false,
                },
                start: 2,
                end: 10,
            },
            OutputMode::Json,
        )
        .unwrap();
        let (cropped, id) = load_single_file(&out_path.display().to_string()).unwrap();
        let (pts, _) = file_counts(&cropped, id);
        assert_eq!(pts, 9);
    }

    #[test]
    fn test_split_file_and_segment() {
        let dir = tempfile::tempdir().unwrap();
        let split_dir = dir.path().join("split_files");
        edit::run_split(
            SplitArgs {
                input: fixture("simple.gpx"),
                selector: SelectorArgs::default(),
                at: 10,
                level: SplitLevel::File,
                out: Some(split_dir.display().to_string()),
                in_place: false,
            },
            OutputMode::Json,
        )
        .unwrap();
        let p1 = split_dir.join("simple_1.gpx");
        let p2 = split_dir.join("simple_2.gpx");
        assert!(p1.exists() && p2.exists());
        let (e1, id1) = load_single_file(&p1.display().to_string()).unwrap();
        let (e2, id2) = load_single_file(&p2.display().to_string()).unwrap();
        assert_eq!(file_counts(&e1, id1).0, 11);
        assert!(file_counts(&e2, id2).0 > 1);

        let split_seg = dir.path().join("split_seg.gpx");
        edit::run_split(
            SplitArgs {
                input: fixture("simple.gpx"),
                selector: SelectorArgs::default(),
                at: 10,
                level: SplitLevel::Segment,
                out: Some(split_seg.display().to_string()),
                in_place: false,
            },
            OutputMode::Json,
        )
        .unwrap();
        let (es, ids) = load_single_file(&split_seg.display().to_string()).unwrap();
        assert_eq!(build_info(&es, ids).unwrap().segment_count, 2);
    }

    #[test]
    fn test_merge_multiple_and_extract() {
        let dir = tempfile::tempdir().unwrap();
        let merged_path = dir.path().join("merged.gpx");
        let f1 = fixture("simple.gpx");
        let f2 = fixture("with_waypoint.gpx");

        edit::run_merge(
            MergeArgs {
                inputs: vec![f1.clone(), f2.clone()],
                out: OutputArgs {
                    out: Some(merged_path.display().to_string()),
                    in_place: false,
                },
                kind: MergeKind::Tracks,
                remove_gaps: false,
            },
            OutputMode::Json,
        )
        .unwrap();
        let (merged, merged_id) = load_single_file(&merged_path.display().to_string()).unwrap();
        let merged_info = build_info(&merged, merged_id).unwrap();
        assert_eq!(merged_info.track_count, 2);

        // Extract tracks from with_tracks_and_segments.gpx
        let extract_dir = dir.path().join("extracted");
        edit::run_extract(
            ExtractArgs {
                input: fixture("with_tracks_and_segments.gpx"),
                selector: SelectorArgs::default(),
                out: Some(extract_dir.clone()),
            },
            OutputMode::Json,
        )
        .unwrap();
        let entries: Vec<_> = fs::read_dir(&extract_dir)
            .unwrap()
            .filter_map(Result::ok)
            .collect();
        assert!(entries.len() >= 2);
    }

    #[test]
    fn test_reverse_round_trip_and_convert() {
        let dir = tempfile::tempdir().unwrap();
        let rev_path = dir.path().join("reversed.gpx");
        let rt_path = dir.path().join("round_trip.gpx");
        let conv_path = dir.path().join("converted.gpx");

        let (orig, _) = load_single_file(&fixture("simple.gpx")).unwrap();
        let first_lat = queries::lat(&orig)[0];
        let last_lat = *queries::lat(&orig).last().unwrap();
        let orig_len = queries::lat(&orig).len();

        edit::run_reverse(
            ReverseArgs {
                input: fixture("simple.gpx"),
                selector: SelectorArgs::default(),
                out: OutputArgs {
                    out: Some(rev_path.display().to_string()),
                    in_place: false,
                },
            },
            OutputMode::Json,
        )
        .unwrap();
        let (rev, _) = load_single_file(&rev_path.display().to_string()).unwrap();
        assert!((queries::lat(&rev)[0] - last_lat).abs() < 1e-6);
        assert!((*queries::lat(&rev).last().unwrap() - first_lat).abs() < 1e-6);

        edit::run_round_trip(
            RoundTripArgs {
                input: fixture("simple.gpx"),
                selector: SelectorArgs::default(),
                out: OutputArgs {
                    out: Some(rt_path.display().to_string()),
                    in_place: false,
                },
            },
            OutputMode::Json,
        )
        .unwrap();
        let (rt, _) = load_single_file(&rt_path.display().to_string()).unwrap();
        assert_eq!(queries::lat(&rt).len(), orig_len * 2 - 1);

        // Convert routes -> tracks on with_routes.gpx
        edit::run_convert(
            ConvertArgs {
                input: fixture("with_routes.gpx"),
                selector: SelectorArgs::default(),
                out: OutputArgs {
                    out: Some(conv_path.display().to_string()),
                    in_place: false,
                },
            },
            OutputMode::Json,
        )
        .unwrap();
        let (conv, conv_id) = load_single_file(&conv_path.display().to_string()).unwrap();
        let conv_info = build_info(&conv, conv_id).unwrap();
        assert!(conv_info.track_count > 0);
        assert_eq!(conv_info.route_count, 0);
    }

    #[test]
    fn test_loop_start_on_round_trip() {
        let dir = tempfile::tempdir().unwrap();
        let rt_path = dir.path().join("loop.gpx");
        let rot_path = dir.path().join("rotated.gpx");

        edit::run_round_trip(
            RoundTripArgs {
                input: fixture("simple.gpx"),
                selector: SelectorArgs::default(),
                out: OutputArgs {
                    out: Some(rt_path.display().to_string()),
                    in_place: false,
                },
            },
            OutputMode::Json,
        )
        .unwrap();
        let (loop_e, _) = load_single_file(&rt_path.display().to_string()).unwrap();
        let expected_start_lat = queries::lat(&loop_e)[5];

        edit::run_loop_start(
            LoopStartArgs {
                input: rt_path.display().to_string(),
                selector: SelectorArgs::default(),
                out: OutputArgs {
                    out: Some(rot_path.display().to_string()),
                    in_place: false,
                },
                index: 5,
            },
            OutputMode::Json,
        )
        .unwrap();
        let (rot, _) = load_single_file(&rot_path.display().to_string()).unwrap();
        assert!((queries::lat(&rot)[0] - expected_start_lat).abs() < 1e-6);
    }

    #[test]
    fn test_time_change_and_artificial() {
        let dir = tempfile::tempdir().unwrap();
        let shifted = dir.path().join("shifted.gpx");
        let artificial = dir.path().join("artificial.gpx");

        edit::run_time(
            TimeArgs {
                input: fixture("with_time.gpx"),
                selector: SelectorArgs::default(),
                out: OutputArgs {
                    out: Some(shifted.display().to_string()),
                    in_place: false,
                },
                start: Some("2026-06-01T09:00:00Z".to_owned()),
                speed: None,
                ratio: Some(0.5),
                artificial: false,
                duration: None,
            },
            OutputMode::Json,
        )
        .unwrap();
        let (sh_e, _) = load_single_file(&shifted.display().to_string()).unwrap();
        let sh_stats = build_stats(&sh_e, None, false, false).unwrap();
        assert!(sh_stats.start_time_ms.is_some());
        assert!(sh_stats.total_time_s.unwrap() > 0.0);

        edit::run_time(
            TimeArgs {
                input: fixture("simple.gpx"),
                selector: SelectorArgs::default(),
                out: OutputArgs {
                    out: Some(artificial.display().to_string()),
                    in_place: false,
                },
                start: Some("2026-06-01T10:00:00Z".to_owned()),
                speed: None,
                ratio: None,
                artificial: true,
                duration: Some(3600.0),
            },
            OutputMode::Json,
        )
        .unwrap();
        let (art_e, _) = load_single_file(&artificial.display().to_string()).unwrap();
        let art_stats = build_stats(&art_e, None, false, false).unwrap();
        assert!((art_stats.total_time_s.unwrap() - 3600.0).abs() < 5.0);
    }

    #[test]
    fn test_waypoint_crud() {
        let dir = tempfile::tempdir().unwrap();
        let p1 = dir.path().join("wpt_added.gpx");
        let p2 = dir.path().join("wpt_edited.gpx");
        let p3 = dir.path().join("wpt_moved.gpx");
        let p4 = dir.path().join("wpt_removed.gpx");

        let (orig, orig_id) = load_single_file(&fixture("with_waypoint.gpx")).unwrap();
        let orig_list = list_waypoints(&orig, orig_id).unwrap();
        assert!(orig_list.count >= 1);

        // Add
        waypoint::run_waypoint(
            WaypointArgs {
                action: WaypointAction::Add {
                    input: fixture("with_waypoint.gpx"),
                    out: OutputArgs {
                        out: Some(p1.display().to_string()),
                        in_place: false,
                    },
                    at: LatLon::new(46.52, 6.63).unwrap(),
                    ele: 450.0,
                    name: "Water Stop".to_owned(),
                    desc: "Fountain".to_owned(),
                    icon: "Drinking Water".to_owned(),
                    link: "https://example.org".to_owned(),
                },
            },
            OutputMode::Json,
        )
        .unwrap();
        let (e1, id1) = load_single_file(&p1.display().to_string()).unwrap();
        let l1 = list_waypoints(&e1, id1).unwrap();
        assert_eq!(l1.count, orig_list.count + 1);
        let added_idx = (l1.count - 1).to_string();
        assert_eq!(
            l1.waypoints.last().unwrap().name.as_deref(),
            Some("Water Stop")
        );

        // Edit
        waypoint::run_waypoint(
            WaypointArgs {
                action: WaypointAction::Edit {
                    input: p1.display().to_string(),
                    out: OutputArgs {
                        out: Some(p2.display().to_string()),
                        in_place: false,
                    },
                    index: added_idx.clone(),
                    at: None,
                    ele: Some(475.0),
                    name: Some("Fresh Water".to_owned()),
                    desc: None,
                    icon: None,
                    link: None,
                },
            },
            OutputMode::Json,
        )
        .unwrap();
        let (e2, id2) = load_single_file(&p2.display().to_string()).unwrap();
        let l2 = list_waypoints(&e2, id2).unwrap();
        assert_eq!(
            l2.waypoints.last().unwrap().name.as_deref(),
            Some("Fresh Water")
        );
        assert!((l2.waypoints.last().unwrap().ele - 475.0).abs() < 1e-6);

        // Move
        waypoint::run_waypoint(
            WaypointArgs {
                action: WaypointAction::Move {
                    input: p2.display().to_string(),
                    out: OutputArgs {
                        out: Some(p3.display().to_string()),
                        in_place: false,
                    },
                    index: added_idx.clone(),
                    at: LatLon::new(46.55, 6.65).unwrap(),
                    ele: None,
                },
            },
            OutputMode::Json,
        )
        .unwrap();
        let (e3, id3) = load_single_file(&p3.display().to_string()).unwrap();
        let l3 = list_waypoints(&e3, id3).unwrap();
        assert!((l3.waypoints.last().unwrap().lat - 46.55).abs() < 1e-6);
        assert!((l3.waypoints.last().unwrap().lon - 6.65).abs() < 1e-6);

        // Remove
        waypoint::run_waypoint(
            WaypointArgs {
                action: WaypointAction::Remove {
                    input: p3.display().to_string(),
                    out: OutputArgs {
                        out: Some(p4.display().to_string()),
                        in_place: false,
                    },
                    index: added_idx,
                },
            },
            OutputMode::Json,
        )
        .unwrap();
        let (e4, id4) = load_single_file(&p4.display().to_string()).unwrap();
        assert_eq!(list_waypoints(&e4, id4).unwrap().count, orig_list.count);
    }

    #[test]
    fn test_metadata_style_and_export_stripping() {
        let dir = tempfile::tempdir().unwrap();
        let meta_path = dir.path().join("meta.gpx");
        let style_path = dir.path().join("style.gpx");
        let export_path = dir.path().join("stripped.gpx");

        edit::run_metadata(
            MetadataArgs {
                input: fixture("simple.gpx"),
                selector: SelectorArgs::default(),
                out: OutputArgs {
                    out: Some(meta_path.display().to_string()),
                    in_place: false,
                },
                name: Some("Alpine Loop".to_owned()),
                desc: Some("Morning ride".to_owned()),
            },
            OutputMode::Json,
        )
        .unwrap();
        let (em, idm) = load_single_file(&meta_path.display().to_string()).unwrap();
        let info_m = build_info(&em, idm).unwrap();
        assert_eq!(info_m.name, "Alpine Loop");
        assert_eq!(info_m.desc.as_deref(), Some("Morning ride"));

        edit::run_style(
            StyleArgs {
                input: meta_path.display().to_string(),
                selector: SelectorArgs::default(),
                out: OutputArgs {
                    out: Some(style_path.display().to_string()),
                    in_place: false,
                },
                color: Some("#ff0000".to_owned()),
                opacity: Some(0.8),
                width: Some(4.0),
            },
            OutputMode::Json,
        )
        .unwrap();
        let (es, ids) = load_single_file(&style_path.display().to_string()).unwrap();
        let st = es.file_structure(&FileId(ids)).unwrap();
        assert_eq!(st.tracks[0].info.color.as_deref(), Some("ff0000"));
        assert_eq!(st.tracks[0].info.opacity, Some(0.8));
        assert_eq!(st.tracks[0].info.width, Some(4.0));

        // Strip HR and time from with_hr.gpx
        edit::run_export(
            ExportArgs {
                input: fixture("with_hr.gpx"),
                out: OutputArgs {
                    out: Some(export_path.display().to_string()),
                    in_place: false,
                },
                no_time: true,
                no_hr: true,
                no_cad: false,
                no_atemp: false,
                no_power: false,
                no_osm: false,
            },
            OutputMode::Json,
        )
        .unwrap();
        let (ex, idx) = load_single_file(&export_path.display().to_string()).unwrap();
        let ex_info = build_info(&ex, idx).unwrap();
        assert!(!ex_info.extensions.hr);
        assert!(!ex_info.extensions.time);
    }

    #[test]
    fn test_config_init_and_paths() {
        let dir = tempfile::tempdir().unwrap();
        let cfg_path = dir.path().join("nested/config.toml");

        let created = init_config_at(&cfg_path, false).unwrap();
        assert!(!created.overwritten);
        assert!(cfg_path.exists());

        // Second init without --force must fail
        assert!(init_config_at(&cfg_path, false).is_err());

        // With --force succeeds
        let overwritten = init_config_at(&cfg_path, true).unwrap();
        assert!(overwritten.overwritten);

        let cfg = Config::default();
        let paths = build_config_paths(&cfg);
        assert_eq!(paths.regions_dir, cfg.data_dir.join("regions"));
        assert_eq!(paths.dem_cache_dir, cfg.data_dir.join("dem-cache"));
    }

    #[test]
    fn test_multi_step_pipeline_in_memory() {
        let dir = tempfile::tempdir().unwrap();
        let spec_path = dir.path().join("pipe.json");
        let out_path = dir.path().join("pipe_out.gpx");

        let spec_json = serde_json::json!({
            "input": fixture("with_hr.gpx"),
            "output": out_path.display().to_string(),
            "steps": [
                { "op": "simplify", "max_points": 25 },
                { "op": "reverse" },
                { "op": "time", "artificial": true, "start": "2026-06-01T08:00:00Z", "duration": 1800.0 },
                { "op": "metadata", "name": "Pipeline Track", "desc": "Processed in memory" },
                { "op": "style", "color": "#00ff00", "width": 3.0 },
                { "op": "waypoint_add", "lat": 46.5, "lon": 6.6, "ele": 500.0, "name": "Summit" },
                { "op": "export", "hr": false, "time": true }
            ]
        });
        fs::write(
            &spec_path,
            serde_json::to_string_pretty(&spec_json).unwrap(),
        )
        .unwrap();

        pipeline::run_pipeline(
            PipelineArgs {
                spec: spec_path.display().to_string(),
                input: None,
                out: None,
            },
            &Config::default(),
            OutputMode::Json,
        )
        .unwrap();

        let (res, id) = load_single_file(&out_path.display().to_string()).unwrap();
        let info = build_info(&res, id).unwrap();
        assert!(info.point_count <= 25 && info.point_count >= 2);
        assert_eq!(info.name, "Pipeline Track");
        assert_eq!(info.desc.as_deref(), Some("Processed in memory"));
        assert_eq!(info.waypoint_count, 1);
        assert!(!info.extensions.hr);
        assert!(info.extensions.time);

        // Also test direct execute_pipeline_steps with crop + round_trip
        let (mut eng, eid) = load_single_file(&fixture("simple.gpx")).unwrap();
        let raw_spec: PipelineSpec = serde_json::from_value(serde_json::json!({
            "input": "unused",
            "steps": [
                { "op": "crop", "start": 0, "end": 5 },
                { "op": "round_trip" }
            ]
        }))
        .unwrap();
        let (_, reports) =
            execute_pipeline_steps(&mut eng, eid, &raw_spec.steps, &Config::default()).unwrap();
        assert_eq!(reports.len(), 2);
        assert_eq!(reports[0].points_after, 6);
        assert_eq!(reports[1].points_after, 11);
    }

    #[test]
    fn test_clap_cli_integrity_and_aliases() {
        use clap::{CommandFactory, Parser};

        #[derive(Debug, Parser)]
        struct TestCli {
            #[arg(long, global = true, value_enum, default_value_t = OutputMode::Auto)]
            format: OutputMode,
            #[arg(long, global = true, conflicts_with = "format")]
            json: bool,
            #[command(subcommand)]
            command: Commands,
        }

        // Verifies no conflicting short/long flags across global --format and all subcommands
        TestCli::command().debug_assert();

        // Verify gpx.studio aliases `reduce` and `clean` + `-o`/`--output` flag
        let parsed = TestCli::try_parse_from([
            "gpx-cli",
            "--json",
            "reduce",
            "in.gpx",
            "--tolerance",
            "10",
            "--output",
            "out.gpx",
        ])
        .unwrap();
        assert!(parsed.json);
        assert!(matches!(parsed.command, Commands::Simplify(_)));

        let parsed_clean = TestCli::try_parse_from([
            "gpx-cli",
            "clean",
            "in.gpx",
            "--bbox",
            "6.0,46.0,7.0,47.0",
            "--outside",
            "-o",
            "-",
        ])
        .unwrap();
        assert!(matches!(parsed_clean.command, Commands::Clip(_)));

        let parsed_route = TestCli::try_parse_from([
            "gpx-cli",
            "route",
            "--profile",
            "foot",
            "--via",
            "46.5,6.6",
            "--via",
            "46.6,6.7",
            "--calibrate-elevation",
            "--output",
            "hike.gpx",
        ])
        .unwrap();
        assert!(matches!(parsed_route.command, Commands::Route(_)));
    }
}
