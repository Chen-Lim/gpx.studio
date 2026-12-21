//! End-to-end integration tests exercising the compiled `gpx-cli` binary.

use std::fs;
use std::io::Cursor;
use std::path::{Path, PathBuf};

use assert_cmd::Command;
use gpx_cli::dem::{DemTileStore, bbox_to_tiles, encode_terrarium_rgb};
use gpx_cli::graph::{RoadEdge, RoadGraph, RoadNode, access, haversine_meters};
use gpx_cli::region::RegionManifest;
use gpx_cli::types::{BBox, exit_code};
use image::{ImageFormat, Rgb, RgbImage};
use serde_json::Value;

fn gpx_cli_cmd() -> Command {
    Command::new(assert_cmd::cargo::cargo_bin!("gpx-cli"))
}

fn fixture_path(name: &str) -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../gpx-rs/data")
        .join(name)
}

fn make_sloped_terrarium_png(width: u32, height: u32, base_ele: f64, slope_m: f64) -> Vec<u8> {
    let mut img = RgbImage::new(width, height);
    for y in 0..height {
        for x in 0..width {
            let fx = x as f64 / (width.saturating_sub(1).max(1)) as f64;
            let fy = y as f64 / (height.saturating_sub(1).max(1)) as f64;
            let ele = base_ele + slope_m * (fx + (1.0 - fy)) * 0.5;
            let (r, g, b) = encode_terrarium_rgb(ele);
            img.put_pixel(x, y, Rgb([r, g, b]));
        }
    }
    let mut buf = Cursor::new(Vec::new());
    img.write_to(&mut buf, ImageFormat::Png).unwrap();
    buf.into_inner()
}

/// Builds a synthetic offline region `"alpine-test"` under `<data_dir>/regions/alpine-test`
/// containing:
/// - `manifest.json`
/// - `dem.sqlite` with sloped Terrarium PNG tiles (800 m .. 1400 m)
/// - `roads.bin` with a 5-node hiking trail (`highway=path`, `surface=gravel`, `sac_scale=mountain_hiking`)
fn build_synthetic_alpine_region(data_dir: &Path) -> BBox {
    let bbox = BBox::new(6.600, 46.500, 6.640, 46.530).unwrap();
    let region_dir = data_dir.join("regions").join("alpine-test");
    fs::create_dir_all(&region_dir).unwrap();

    // 1. Build RoadGraph along a hiking trail from (46.505, 6.605) -> (46.525, 6.635)
    let mut graph = RoadGraph::new(bbox);
    let hw_path = graph.intern_string("path");
    let surf_gravel = graph.intern_string("gravel");
    let sac_t2 = graph.intern_string("mountain_hiking");

    let coords = [
        (46.5050, 6.6050),
        (46.5100, 6.6125),
        (46.5150, 6.6200),
        (46.5200, 6.6275),
        (46.5250, 6.6350),
    ];
    for (i, &(lat, lon)) in coords.iter().enumerate() {
        graph.nodes.push(RoadNode {
            id: (i + 1) as i64,
            lat,
            lon,
        });
    }
    for i in 0..(coords.len() - 1) {
        let len_m = haversine_meters(graph.nodes[i].lat_lon(), graph.nodes[i + 1].lat_lon()) as f32;
        graph.edges.push(RoadEdge {
            from: i as u32,
            to: (i + 1) as u32,
            length_m: len_m,
            oneway: false,
            highway: hw_path,
            surface: surf_gravel,
            sac_scale: sac_t2,
            mtb_scale: None,
            access_flags: access::FOOT | access::BIKE,
        });
    }
    let roads_path = region_dir.join("roads.bin");
    graph.save_to_file(&roads_path).unwrap();

    // 2. Build DEM SQLite store with sloped Terrarium PNG tiles at zoom 12
    let zoom = 12u8;
    let tiles = bbox_to_tiles(&bbox, zoom);
    let dem_path = region_dir.join("dem.sqlite");
    let store = DemTileStore::open(&dem_path).unwrap();
    let png = make_sloped_terrarium_png(64, 64, 800.0, 600.0);
    for &(tx, ty) in &tiles {
        store
            .put_tile(
                zoom,
                tx,
                ty,
                &png,
                Some("\"e2e-etag\""),
                None,
                "2026-06-01T00:00:00Z",
            )
            .unwrap();
    }
    let tile_count = store.tile_count().unwrap();
    drop(store);

    // 3. Write manifest.json
    let size_bytes =
        fs::metadata(&roads_path).unwrap().len() + fs::metadata(&dem_path).unwrap().len();
    let manifest = RegionManifest {
        name: "alpine-test".to_owned(),
        bbox,
        has_dem: true,
        has_graph: true,
        dem_zoom: Some(zoom),
        created_at: "2026-06-01T00:00:00Z".to_owned(),
        updated_at: None,
        dem_tile_count: tile_count,
        graph_nodes: graph.nodes.len(),
        graph_edges: graph.edges.len(),
        source: Some("synthetic".to_owned()),
        size_bytes,
    };
    fs::write(
        region_dir.join("manifest.json"),
        serde_json::to_string_pretty(&manifest).unwrap(),
    )
    .unwrap();

    bbox
}

/// Scenario 1 E2E: Hiking route planning + DEM calibration + export + stats verification.
#[test]
fn test_e2e_scenario1_hiking_route_planning_and_dem_calibration() {
    let dir = tempfile::tempdir().unwrap();
    let data_dir = dir.path().join("data");
    build_synthetic_alpine_region(&data_dir);

    let out_gpx = dir.path().join("test_hike.gpx");

    let output = gpx_cli_cmd()
        .args([
            "--data-dir",
            data_dir.to_str().unwrap(),
            "--json",
            "route",
            "--profile",
            "foot",
            "--offline",
            "--via",
            "46.5050,6.6050",
            "--via",
            "46.5250,6.6350",
            "--calibrate-elevation",
            "--name",
            "Test Hike",
            "-o",
            out_gpx.to_str().unwrap(),
        ])
        .assert()
        .success()
        .get_output()
        .stdout
        .clone();

    let json: Value = serde_json::from_slice(&output).unwrap();
    assert_eq!(json["ok"], true);
    assert_eq!(json["data"]["profile"], "foot");
    assert_eq!(json["data"]["elevation_calibrated"], true);
    assert!(json["data"]["total_distance_km"].as_f64().unwrap() > 2.5);
    assert!(json["data"]["elevation_gain_m"].as_f64().unwrap() > 10.0);

    let xml = fs::read_to_string(&out_gpx).unwrap();
    assert!(xml.contains("<name>Test Hike</name>"));
    assert!(xml.contains("<highway>path</highway>"));
    assert!(xml.contains("<surface>gravel</surface>"));
    assert!(xml.contains("<sac_scale>mountain_hiking</sac_scale>"));

    // Verify with `gpx-cli stats`
    let stats_out = gpx_cli_cmd()
        .args(["--json", "stats", out_gpx.to_str().unwrap()])
        .assert()
        .success()
        .get_output()
        .stdout
        .clone();
    let stats_json: Value = serde_json::from_slice(&stats_out).unwrap();
    assert_eq!(stats_json["ok"], true);
    assert!(stats_json["data"]["total_distance_km"].as_f64().unwrap() > 2.5);
    assert!(stats_json["data"]["elevation_gain_m"].as_f64().unwrap() > 10.0);
}

/// Scenario 2 E2E: Noisy watch GPX map matching + sensor preservation + DEM calibration.
#[test]
fn test_e2e_scenario2_watch_gpx_map_matching_sensor_preservation_and_dem() {
    let dir = tempfile::tempdir().unwrap();
    let data_dir = dir.path().join("data");
    build_synthetic_alpine_region(&data_dir);

    // Construct a noisy watch GPX along the trail (with ~12m drift + an off-trail detour gap >150m)
    // carrying time, HR, cadence, temperature, and power on every point.
    let raw_points = [
        // On-trail with slight GPS noise (~10-15 m)
        (46.5051, 6.6050, "2026-06-01T08:00:00Z", 128, 82, 14, 210),
        (46.5076, 6.6088, "2026-06-01T08:05:00Z", 136, 84, 14, 225),
        (46.5101, 6.6126, "2026-06-01T08:10:00Z", 144, 85, 13, 240),
        // Off-trail gap (~350m south of trail -> unmatched under radius=50m)
        (46.5120, 6.6200, "2026-06-01T08:15:00Z", 150, 86, 13, 250),
        (46.5125, 6.6210, "2026-06-01T08:16:00Z", 152, 86, 13, 255),
        // Back on-trail
        (46.5201, 6.6274, "2026-06-01T08:25:00Z", 158, 88, 12, 265),
        (46.5249, 6.6350, "2026-06-01T08:30:00Z", 162, 90, 12, 275),
    ];

    let mut trkpts = String::new();
    for &(lat, lon, ts, hr, cad, atemp, pwr) in &raw_points {
        trkpts.push_str(&format!(
            r#"      <trkpt lat="{lat}" lon="{lon}">
        <ele>10.0</ele>
        <time>{ts}</time>
        <extensions>
          <gpxtpx:TrackPointExtension>
            <gpxtpx:atemp>{atemp}</gpxtpx:atemp>
            <gpxtpx:hr>{hr}</gpxtpx:hr>
            <gpxtpx:cad>{cad}</gpxtpx:cad>
          </gpxtpx:TrackPointExtension>
          <gpxpx:PowerInWatts>{pwr}</gpxpx:PowerInWatts>
        </extensions>
      </trkpt>
"#
        ));
    }

    let watch_gpx = format!(
        r#"<?xml version="1.0" encoding="UTF-8"?>
<gpx version="1.1" creator="TestWatch"
  xmlns="http://www.topografix.com/GPX/1/1"
  xmlns:gpxtpx="http://www.garmin.com/xmlschemas/TrackPointExtension/v1"
  xmlns:gpxpx="http://www.garmin.com/xmlschemas/PowerExtension/v1">
  <metadata><name>Watch Hike</name></metadata>
  <trk>
    <name>Watch Hike</name>
    <trkseg>
{trkpts}    </trkseg>
  </trk>
</gpx>
"#
    );

    let in_gpx = dir.path().join("watch.gpx");
    let out_gpx = dir.path().join("matched.gpx");
    fs::write(&in_gpx, watch_gpx).unwrap();

    let output = gpx_cli_cmd()
        .args([
            "--data-dir",
            data_dir.to_str().unwrap(),
            "--json",
            "match",
            in_gpx.to_str().unwrap(),
            "--profile",
            "foot",
            "--offline",
            "--radius",
            "50",
            "--calibrate-elevation",
            "-o",
            out_gpx.to_str().unwrap(),
        ])
        .assert()
        .success()
        .get_output()
        .stdout
        .clone();

    let json: Value = serde_json::from_slice(&output).unwrap();
    assert_eq!(json["ok"], true);
    let report = &json["data"]["report"];
    assert!(report["matched_ratio"].as_f64().unwrap() > 0.5);
    assert!(report["mean_error_m"].as_f64().unwrap() < 30.0);
    assert!(!report["unmatched_segments"].as_array().unwrap().is_empty());

    // Inspect output GPX XML for snapped OSM tags, calibrated elevations, and ALL watch sensors!
    let xml = fs::read_to_string(&out_gpx).unwrap();
    assert!(xml.contains("<time>"), "timestamps must be preserved");
    assert!(xml.contains("<gpxtpx:hr>"), "heart rate must be preserved");
    assert!(xml.contains("<gpxtpx:cad>"), "cadence must be preserved");
    assert!(
        xml.contains("<gpxtpx:atemp>"),
        "temperature must be preserved"
    );
    assert!(
        xml.contains("<gpxpx:PowerInWatts>"),
        "power must be preserved"
    );
    assert!(
        xml.contains("<highway>path</highway>"),
        "OSM highway tag must be attached"
    );
    assert!(
        xml.contains("<surface>gravel</surface>"),
        "OSM surface tag must be attached"
    );

    // Verify via gpx-engine parsing that elevations were calibrated above 800m (from initial 10m)
    let mut cats = gpx_engine::TrackpointCategories::default();
    let parsed = gpx_engine::parse(xml.as_bytes(), &mut cats).unwrap();
    let pts: Vec<_> = parsed.trk[0].trkseg[0].iter().collect();
    assert!(pts.len() >= raw_points.len());
    assert!(pts.iter().all(|p| p.ele > 750.0));
    assert!(pts.iter().any(|p| p.hr.is_some()));
    assert!(pts.iter().any(|p| p.cad.is_some()));
    assert!(pts.iter().any(|p| p.atemp.is_some()));
    assert!(pts.iter().any(|p| p.power.is_some()));
    assert!(pts.iter().any(|p| p.time.is_some()));
}

/// Region management CRUD and strict `--offline` exit code 4 verification.
#[test]
fn test_e2e_region_crud_and_strict_offline_exit_code() {
    let dir = tempfile::tempdir().unwrap();
    let data_dir = dir.path().join("data");
    build_synthetic_alpine_region(&data_dir);

    // region list
    let list_out = gpx_cli_cmd()
        .args([
            "--data-dir",
            data_dir.to_str().unwrap(),
            "--json",
            "region",
            "list",
        ])
        .assert()
        .success()
        .get_output()
        .stdout
        .clone();
    let list_json: Value = serde_json::from_slice(&list_out).unwrap();
    assert_eq!(list_json["data"].as_array().unwrap().len(), 1);
    assert_eq!(list_json["data"][0]["name"], "alpine-test");

    // region info
    let info_out = gpx_cli_cmd()
        .args([
            "--data-dir",
            data_dir.to_str().unwrap(),
            "--json",
            "region",
            "info",
            "alpine-test",
        ])
        .assert()
        .success()
        .get_output()
        .stdout
        .clone();
    let info_json: Value = serde_json::from_slice(&info_out).unwrap();
    assert_eq!(info_json["data"]["manifest"]["has_dem"], true);
    assert_eq!(info_json["data"]["manifest"]["has_graph"], true);

    // region verify
    let verify_out = gpx_cli_cmd()
        .args([
            "--data-dir",
            data_dir.to_str().unwrap(),
            "--json",
            "region",
            "verify",
            "alpine-test",
        ])
        .assert()
        .success()
        .get_output()
        .stdout
        .clone();
    let verify_json: Value = serde_json::from_slice(&verify_out).unwrap();
    assert_eq!(verify_json["data"]["valid"], true);

    // elevation sample inside region succeeds offline
    let sample_out = gpx_cli_cmd()
        .args([
            "--data-dir",
            data_dir.to_str().unwrap(),
            "--json",
            "elevation",
            "sample",
            "--offline",
            "--at",
            "46.5150,6.6200",
        ])
        .assert()
        .success()
        .get_output()
        .stdout
        .clone();
    let sample_json: Value = serde_json::from_slice(&sample_out).unwrap();
    assert!(sample_json["data"]["points"][0]["ele"].as_f64().unwrap() > 750.0);

    // Strict offline outside region must return exit code 4 (OfflineDataMissing)
    gpx_cli_cmd()
        .args([
            "--data-dir",
            data_dir.to_str().unwrap(),
            "--json",
            "route",
            "--offline",
            "--via",
            "48.8566,2.3522",
            "--via",
            "48.8606,2.3376",
        ])
        .assert()
        .code(exit_code::OFFLINE_DATA_MISSING);

    // region remove
    gpx_cli_cmd()
        .args([
            "--data-dir",
            data_dir.to_str().unwrap(),
            "--json",
            "region",
            "remove",
            "alpine-test",
        ])
        .assert()
        .success();

    let list_after = gpx_cli_cmd()
        .args([
            "--data-dir",
            data_dir.to_str().unwrap(),
            "--json",
            "region",
            "list",
        ])
        .assert()
        .success()
        .get_output()
        .stdout
        .clone();
    let list_after_json: Value = serde_json::from_slice(&list_after).unwrap();
    assert!(list_after_json["data"].as_array().unwrap().is_empty());
}

/// Core GPX tools & multi-step pipeline (match -> calibrate_elevation -> simplify -> metadata) E2E.
#[test]
fn test_e2e_core_tools_and_full_pipeline() {
    let dir = tempfile::tempdir().unwrap();
    let data_dir = dir.path().join("data");
    build_synthetic_alpine_region(&data_dir);

    let simple_gpx = fixture_path("simple.gpx");
    let with_hr_gpx = fixture_path("with_hr.gpx");
    let with_wpt_gpx = fixture_path("with_waypoint.gpx");

    // 1. info
    let info_out = gpx_cli_cmd()
        .args(["--json", "info", simple_gpx.to_str().unwrap()])
        .assert()
        .success()
        .get_output()
        .stdout
        .clone();
    let info_json: Value = serde_json::from_slice(&info_out).unwrap();
    assert_eq!(info_json["data"]["track_count"], 1);

    // 2. simplify via `reduce` alias
    let reduced = dir.path().join("reduced.gpx");
    gpx_cli_cmd()
        .args([
            "--json",
            "reduce",
            simple_gpx.to_str().unwrap(),
            "--max-points",
            "12",
            "--output",
            reduced.to_str().unwrap(),
        ])
        .assert()
        .success();
    assert!(reduced.exists());

    // 3. clip via `clean` alias (clip western half of simple.gpx)
    let cleaned = dir.path().join("cleaned.gpx");
    let b = &info_json["data"]["bbox"];
    let west = b["west"].as_f64().unwrap();
    let south = b["south"].as_f64().unwrap();
    let east = b["east"].as_f64().unwrap();
    let north = b["north"].as_f64().unwrap();
    let half_bbox = format!("{west},{south},{},{north}", (west + east) * 0.5);
    gpx_cli_cmd()
        .args([
            "--json",
            "clean",
            simple_gpx.to_str().unwrap(),
            "--bbox",
            &half_bbox,
            "--output",
            cleaned.to_str().unwrap(),
        ])
        .assert()
        .success();

    // 4. merge
    let merged = dir.path().join("merged.gpx");
    gpx_cli_cmd()
        .args([
            "--json",
            "merge",
            simple_gpx.to_str().unwrap(),
            with_wpt_gpx.to_str().unwrap(),
            "-o",
            merged.to_str().unwrap(),
        ])
        .assert()
        .success();

    // 5. export --no-hr
    let no_hr = dir.path().join("no_hr.gpx");
    gpx_cli_cmd()
        .args([
            "--json",
            "export",
            with_hr_gpx.to_str().unwrap(),
            "--no-hr",
            "-o",
            no_hr.to_str().unwrap(),
        ])
        .assert()
        .success();
    let no_hr_xml = fs::read_to_string(&no_hr).unwrap();
    assert!(!no_hr_xml.contains("<gpxtpx:hr>"));

    // 6. waypoint add + list
    let wpt_out = dir.path().join("with_added_wpt.gpx");
    gpx_cli_cmd()
        .args([
            "--json",
            "waypoint",
            "add",
            simple_gpx.to_str().unwrap(),
            "--at",
            "46.51,6.61",
            "--name",
            "Trailhead",
            "-o",
            wpt_out.to_str().unwrap(),
        ])
        .assert()
        .success();
    let wpt_list_out = gpx_cli_cmd()
        .args(["--json", "waypoint", "list", wpt_out.to_str().unwrap()])
        .assert()
        .success()
        .get_output()
        .stdout
        .clone();
    let wpt_list: Value = serde_json::from_slice(&wpt_list_out).unwrap();
    assert_eq!(wpt_list["data"]["count"], 1);
    assert_eq!(wpt_list["data"]["waypoints"][0]["name"], "Trailhead");

    // 7. config init / show / path
    let cfg_path = dir.path().join("cfg/config.toml");
    gpx_cli_cmd()
        .args([
            "--json",
            "config",
            "init",
            "--path",
            cfg_path.to_str().unwrap(),
        ])
        .assert()
        .success();
    assert!(cfg_path.exists());
    gpx_cli_cmd()
        .args([
            "--config",
            cfg_path.to_str().unwrap(),
            "--json",
            "config",
            "show",
        ])
        .assert()
        .success();
    gpx_cli_cmd()
        .args(["--json", "config", "path"])
        .assert()
        .success();

    // 8. Multi-step pipeline: match -> calibrate_elevation -> simplify -> metadata
    let pipe_in = dir.path().join("pipe_in.gpx");
    let pipe_out = dir.path().join("pipe_out.gpx");
    let pipe_spec = dir.path().join("pipe_spec.json");
    fs::write(
        &pipe_in,
        r#"<?xml version="1.0" encoding="UTF-8"?>
<gpx version="1.1" xmlns="http://www.topografix.com/GPX/1/1">
  <trk><name>Raw</name><trkseg>
    <trkpt lat="46.5051" lon="6.6050"><ele>0</ele></trkpt>
    <trkpt lat="46.5101" lon="6.6125"><ele>0</ele></trkpt>
    <trkpt lat="46.5151" lon="6.6200"><ele>0</ele></trkpt>
    <trkpt lat="46.5201" lon="6.6275"><ele>0</ele></trkpt>
    <trkpt lat="46.5250" lon="6.6350"><ele>0</ele></trkpt>
  </trkseg></trk>
</gpx>"#,
    )
    .unwrap();

    let spec = serde_json::json!({
        "input": pipe_in.to_str().unwrap(),
        "output": pipe_out.to_str().unwrap(),
        "steps": [
            { "op": "match", "profile": "foot", "mode": "offline", "radius": 50.0 },
            { "op": "calibrate_elevation", "mode": "offline" },
            { "op": "simplify", "tolerance": 5.0 },
            { "op": "metadata", "name": "Matched & Calibrated" }
        ]
    });
    fs::write(&pipe_spec, serde_json::to_string_pretty(&spec).unwrap()).unwrap();

    let pipe_res = gpx_cli_cmd()
        .args([
            "--data-dir",
            data_dir.to_str().unwrap(),
            "--json",
            "pipeline",
            "--spec",
            pipe_spec.to_str().unwrap(),
        ])
        .assert()
        .success()
        .get_output()
        .stdout
        .clone();
    let pipe_json: Value = serde_json::from_slice(&pipe_res).unwrap();
    assert_eq!(pipe_json["ok"], true);
    assert_eq!(pipe_json["data"]["steps_executed"], 4);

    let pipe_xml = fs::read_to_string(&pipe_out).unwrap();
    assert!(pipe_xml.contains("<name>Matched &amp; Calibrated</name>"));
    assert!(pipe_xml.contains("<highway>path</highway>"));
}
