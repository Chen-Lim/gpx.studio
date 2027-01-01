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
    assert!(wpt_list["data"]["waypoints"][0]["ele"].is_null());
    let added_xml = fs::read_to_string(&wpt_out).unwrap();
    let wpt_xml = added_xml
        .split("<wpt ")
        .nth(1)
        .and_then(|rest| rest.split("</wpt>").next())
        .unwrap_or("");
    assert!(
        !wpt_xml.contains("<ele>"),
        "waypoint add without --ele must omit elevation: {wpt_xml}"
    );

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

/// Issue #1 E2E: Multi-line railway hub Top-K snapping, `--snap-radius` tuning, and `--mode auto`
/// offline-to-online API fallback.
#[test]
fn test_e2e_route_multi_line_hub_snap_radius_and_auto_fallback() {
    use std::io::{Read, Write};
    use std::net::TcpListener;

    let dir = tempfile::tempdir().unwrap();
    let data_dir = dir.path().join("data");
    let region_dir = data_dir.join("regions").join("hk-rail-hub");
    fs::create_dir_all(&region_dir).unwrap();

    let bbox = BBox::new(114.10, 22.27, 114.22, 22.54).unwrap();
    let mut graph = RoadGraph::new(bbox);
    let hw_tram = graph.intern_string("tram");
    let hw_rail = graph.intern_string("rail");

    // Dense disconnected tramway segments ~6 m from Admiralty concourse (22.279347, 114.165694).
    for i in 0..=20 {
        graph.nodes.push(RoadNode {
            id: (i + 1) as i64,
            lat: 22.27930,
            lon: 114.16500 + (i as f64) * 0.00006,
        });
        if i > 0 {
            let u = (i - 1) as u32;
            let v = i as u32;
            let len_m = haversine_meters(
                graph.nodes[u as usize].lat_lon(),
                graph.nodes[v as usize].lat_lon(),
            ) as f32;
            graph.edges.push(RoadEdge {
                from: u,
                to: v,
                length_m: len_m,
                oneway: true,
                highway: hw_tram,
                surface: None,
                sac_scale: None,
                mtb_scale: None,
                access_flags: access::RAIL,
            });
        }
    }

    // Parallel East Rail Line `oneway=yes` tracks (~360-396 m from Admiralty concourse),
    // with the wrong-way Northbound track placed closer than the Southbound track.
    let base_nb = graph.nodes.len() as u32;
    for (k, &(lat, lon)) in [
        (22.27625, 114.16388),
        (22.27659, 114.16426),
        (22.52820, 114.11349),
    ]
    .iter()
    .enumerate()
    {
        graph.nodes.push(RoadNode {
            id: (100 + k) as i64,
            lat,
            lon,
        });
    }
    for k in 0..2u32 {
        let u = base_nb + k;
        let v = base_nb + k + 1;
        let len_m = haversine_meters(
            graph.nodes[u as usize].lat_lon(),
            graph.nodes[v as usize].lat_lon(),
        ) as f32;
        graph.edges.push(RoadEdge {
            from: u,
            to: v,
            length_m: len_m,
            oneway: true,
            highway: hw_rail,
            surface: None,
            sac_scale: None,
            mtb_scale: None,
            access_flags: access::RAIL,
        });
    }

    let base_sb = graph.nodes.len() as u32;
    for (k, &(lat, lon)) in [
        (22.5281800, 114.1135146),
        (22.2765500, 114.1642292),
        (22.2762195, 114.1638568),
    ]
    .iter()
    .enumerate()
    {
        graph.nodes.push(RoadNode {
            id: (200 + k) as i64,
            lat,
            lon,
        });
    }
    for k in 0..2u32 {
        let u = base_sb + k;
        let v = base_sb + k + 1;
        let len_m = haversine_meters(
            graph.nodes[u as usize].lat_lon(),
            graph.nodes[v as usize].lat_lon(),
        ) as f32;
        graph.edges.push(RoadEdge {
            from: u,
            to: v,
            length_m: len_m,
            oneway: true,
            highway: hw_rail,
            surface: None,
            sac_scale: None,
            mtb_scale: None,
            access_flags: access::RAIL,
        });
    }

    let roads_path = region_dir.join("roads.bin");
    graph.save_to_file(&roads_path).unwrap();
    let manifest = RegionManifest {
        name: "hk-rail-hub".to_owned(),
        bbox,
        has_dem: false,
        has_graph: true,
        dem_zoom: None,
        created_at: "2026-12-22T00:00:00Z".to_owned(),
        updated_at: None,
        dem_tile_count: 0,
        graph_nodes: graph.nodes.len(),
        graph_edges: graph.edges.len(),
        source: Some("synthetic".to_owned()),
        size_bytes: fs::metadata(&roads_path).unwrap().len(),
    };
    fs::write(
        region_dir.join("manifest.json"),
        serde_json::to_string_pretty(&manifest).unwrap(),
    )
    .unwrap();

    // 1. Invalid `--snap-radius 0` exits with code 2 (`invalid_input`).
    gpx_cli_cmd()
        .args([
            "--data-dir",
            data_dir.to_str().unwrap(),
            "--json",
            "route",
            "--profile",
            "railway",
            "--offline",
            "--snap-radius",
            "0",
            "--via",
            "22.52821,114.113485",
            "--via",
            "22.279347,114.165694",
        ])
        .assert()
        .code(exit_code::INVALID_INPUT);

    // 2. Tight `--snap-radius 100` in `--offline` mode only reaches tramway (~6 m) at Admiralty,
    //    missing East Rail (~360 m) -> exits with code 6 (`routing_error`).
    gpx_cli_cmd()
        .args([
            "--data-dir",
            data_dir.to_str().unwrap(),
            "--json",
            "route",
            "--profile",
            "railway",
            "--offline",
            "--snap-radius",
            "100",
            "--via",
            "22.52821,114.113485",
            "--via",
            "22.279347,114.165694",
        ])
        .assert()
        .code(exit_code::ROUTING);

    // 3. Default `--snap-radius` (500 m) in `--offline` mode resolves the connected southbound
    //    East Rail Line track despite 20 closer tram edges and the closer northbound track.
    let out_rail = dir.path().join("eal_sb.gpx");
    let ok_out = gpx_cli_cmd()
        .args([
            "--data-dir",
            data_dir.to_str().unwrap(),
            "--json",
            "route",
            "--profile",
            "railway",
            "--offline",
            "--via",
            "22.52821,114.113485",
            "--via",
            "22.279347,114.165694",
            "-o",
            out_rail.to_str().unwrap(),
        ])
        .assert()
        .success()
        .get_output()
        .stdout
        .clone();
    let ok_json: Value = serde_json::from_slice(&ok_out).unwrap();
    assert_eq!(ok_json["ok"], true);
    assert_eq!(ok_json["data"]["profile"], "railway");
    assert!(ok_json["data"]["total_distance_km"].as_f64().unwrap() > 25.0);

    // 4. In `--mode auto`, when offline routing fails (under `--snap-radius 100`), `gpx-cli`
    //    automatically falls back to the online BRouter API!
    let listener = TcpListener::bind("127.0.0.1:0").unwrap();
    let addr = listener.local_addr().unwrap();
    std::thread::spawn(move || {
        if let Ok((mut stream, _)) = listener.accept() {
            let mut buf = [0u8; 2048];
            let _ = stream.read(&mut buf);
            let body = r#"{"type":"FeatureCollection","features":[{"type":"Feature","properties":{},"geometry":{"type":"LineString","coordinates":[[114.1135146,22.52818,12.0],[114.1638568,22.2762195,5.0]]}}]}"#;
            let resp = format!(
                "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{body}",
                body.len()
            );
            let _ = stream.write_all(resp.as_bytes());
            let _ = stream.flush();
        }
    });

    let out_fallback = dir.path().join("eal_fallback.gpx");
    let fb_out = gpx_cli_cmd()
        .env("GPX_CLI_BROUTER_URL", format!("http://{addr}/brouter"))
        .args([
            "--data-dir",
            data_dir.to_str().unwrap(),
            "--json",
            "route",
            "--profile",
            "railway",
            "--mode",
            "auto",
            "--snap-radius",
            "100",
            "--via",
            "22.52821,114.113485",
            "--via",
            "22.279347,114.165694",
            "-o",
            out_fallback.to_str().unwrap(),
        ])
        .assert()
        .success()
        .get_output()
        .stdout
        .clone();
    let fb_json: Value = serde_json::from_slice(&fb_out).unwrap();
    assert_eq!(fb_json["ok"], true);
    assert_eq!(fb_json["data"]["point_count"], 2);
}

/// GeoJSON export keeps time/HR properties, honors `--no-hr`, and leaves default export as GPX.
#[test]
fn test_e2e_export_geojson_properties_and_default_gpx() {
    let dir = tempfile::tempdir().unwrap();
    let time_gpx = fixture_path("with_time.gpx");
    let hr_gpx = fixture_path("with_hr.gpx");
    let simple_gpx = fixture_path("simple.gpx");

    let time_out = gpx_cli_cmd()
        .args([
            "export",
            time_gpx.to_str().unwrap(),
            "--output-format",
            "geojson",
            "-o",
            "-",
        ])
        .assert()
        .success()
        .get_output()
        .stdout
        .clone();
    let time_json: Value = serde_json::from_slice(&time_out).unwrap();
    assert_eq!(time_json["type"], "FeatureCollection");
    assert!(time_json.get("ok").is_none());
    let time_props = &time_json["features"][0]["properties"];
    let times = time_props["time"].as_array().unwrap();
    assert!(!times.is_empty());
    chrono::DateTime::parse_from_rfc3339(times[0].as_str().unwrap()).unwrap();

    let hr_path = dir.path().join("with_hr.geojson");
    gpx_cli_cmd()
        .args([
            "--json",
            "export",
            hr_gpx.to_str().unwrap(),
            "--output-format",
            "geojson",
            "-o",
            hr_path.to_str().unwrap(),
        ])
        .assert()
        .success();
    let hr_json: Value = serde_json::from_slice(&fs::read(&hr_path).unwrap()).unwrap();
    assert!(
        hr_json["features"][0]["properties"]["hr"]
            .as_array()
            .unwrap()
            .iter()
            .any(|v| v.as_f64() == Some(150.0))
    );

    let no_hr_path = dir.path().join("no_hr.geojson");
    gpx_cli_cmd()
        .args([
            "export",
            hr_gpx.to_str().unwrap(),
            "--output-format",
            "geojson",
            "--no-hr",
            "-o",
            no_hr_path.to_str().unwrap(),
        ])
        .assert()
        .success();
    let no_hr_json: Value = serde_json::from_slice(&fs::read(&no_hr_path).unwrap()).unwrap();
    assert!(no_hr_json["features"][0]["properties"].get("hr").is_none());

    let default_out = dir.path().join("default.gpx");
    gpx_cli_cmd()
        .args([
            "export",
            simple_gpx.to_str().unwrap(),
            "-o",
            default_out.to_str().unwrap(),
        ])
        .assert()
        .success();
    let default_xml = fs::read_to_string(&default_out).unwrap();
    assert!(default_xml.contains("<gpx"));
    assert!(!default_xml.contains("FeatureCollection"));

    gpx_cli_cmd()
        .args([
            "export",
            simple_gpx.to_str().unwrap(),
            "--output-format",
            "geojson",
            "--in-place",
        ])
        .assert()
        .failure();
}

/// Directory batch keeps original names, continues after a bad file, and supports pipeline/GeoJSON.
#[test]
fn test_e2e_batch_directory_simplify_failure_pipeline_and_geojson() {
    let dir = tempfile::tempdir().unwrap();
    let in_dir = dir.path().join("week");
    let out_dir = dir.path().join("out");
    fs::create_dir(&in_dir).unwrap();
    fs::copy(fixture_path("simple.gpx"), in_dir.join("monday.gpx")).unwrap();
    fs::copy(fixture_path("with_hr.gpx"), in_dir.join("tuesday.gpx")).unwrap();
    fs::create_dir(in_dir.join("nested")).unwrap();
    fs::copy(
        fixture_path("simple.gpx"),
        in_dir.join("nested").join("skip.gpx"),
    )
    .unwrap();

    let simplify_out = gpx_cli_cmd()
        .args([
            "--json",
            "batch",
            "--in-dir",
            in_dir.to_str().unwrap(),
            "--out-dir",
            out_dir.to_str().unwrap(),
            "--",
            "simplify",
            "--max-points",
            "12",
        ])
        .assert()
        .success()
        .get_output()
        .stdout
        .clone();
    let simplify_json: Value = serde_json::from_slice(&simplify_out).unwrap();
    assert_eq!(simplify_json["ok"], true);
    assert_eq!(simplify_json["data"]["ok"], 2);
    assert_eq!(simplify_json["data"]["failed"], 0);
    assert!(out_dir.join("monday.gpx").exists());
    assert!(out_dir.join("tuesday.gpx").exists());
    assert!(!out_dir.join("skip.gpx").exists());

    let mixed_in = dir.path().join("mixed");
    let mixed_out = dir.path().join("mixed-out");
    fs::create_dir(&mixed_in).unwrap();
    fs::copy(fixture_path("simple.gpx"), mixed_in.join("good.gpx")).unwrap();
    fs::write(mixed_in.join("bad.gpx"), b"\xff\xfe\x00\x00").unwrap();
    let mixed_res = gpx_cli_cmd()
        .args([
            "--json",
            "batch",
            "--in-dir",
            mixed_in.to_str().unwrap(),
            "--out-dir",
            mixed_out.to_str().unwrap(),
            "--",
            "reverse",
        ])
        .assert()
        .code(exit_code::GENERAL)
        .get_output()
        .clone();
    assert!(
        mixed_res.stdout.is_empty(),
        "failed batch must not write a success envelope to stdout: {}",
        String::from_utf8_lossy(&mixed_res.stdout)
    );
    let mixed_json: Value = serde_json::from_slice(&mixed_res.stderr).unwrap();
    assert_eq!(mixed_json["ok"], false);
    assert_eq!(mixed_json["data"]["ok"], 1);
    assert_eq!(mixed_json["data"]["failed"], 1);
    assert!(mixed_out.join("good.gpx").exists());
    assert!(!mixed_out.join("bad.gpx").exists());
    assert_eq!(mixed_json["data"]["failures"][0]["code"], "invalid_input");

    let pipe_out = dir.path().join("pipe-out");
    let spec_path = dir.path().join("clean.json");
    let spec_text = serde_json::to_string_pretty(&serde_json::json!({
        "input": "unused-input.gpx",
        "output": "unused-output.gpx",
        "steps": [
            { "op": "simplify", "max_points": 10 },
            { "op": "metadata", "name": "Batched" }
        ]
    }))
    .unwrap();
    fs::write(&spec_path, &spec_text).unwrap();
    gpx_cli_cmd()
        .args([
            "--json",
            "batch",
            "--in-dir",
            in_dir.to_str().unwrap(),
            "--out-dir",
            pipe_out.to_str().unwrap(),
            "--",
            "pipeline",
            "--spec",
            spec_path.to_str().unwrap(),
        ])
        .assert()
        .success();
    assert_eq!(fs::read_to_string(&spec_path).unwrap(), spec_text);
    let piped = fs::read_to_string(pipe_out.join("monday.gpx")).unwrap();
    assert!(piped.contains("<name>Batched</name>"));
    assert!(pipe_out.join("tuesday.gpx").exists());

    let geo_out = dir.path().join("geo-out");
    gpx_cli_cmd()
        .args([
            "--json",
            "batch",
            "--in-dir",
            in_dir.to_str().unwrap(),
            "--out-dir",
            geo_out.to_str().unwrap(),
            "--",
            "export",
            "--output-format",
            "geojson",
            "--no-hr",
        ])
        .assert()
        .success();
    let geojson: Value =
        serde_json::from_slice(&fs::read(geo_out.join("tuesday.geojson")).unwrap()).unwrap();
    assert_eq!(geojson["type"], "FeatureCollection");
    assert!(geojson["features"][0]["properties"].get("hr").is_none());
    assert!(!geo_out.join("tuesday.gpx").exists());
}

/// Same `--in-dir` and `--out-dir` must fail before overwriting source GPX.
#[test]
fn test_e2e_batch_rejects_same_in_and_out_dir() {
    let dir = tempfile::tempdir().unwrap();
    let same = dir.path().join("same");
    fs::create_dir(&same).unwrap();
    fs::copy(fixture_path("simple.gpx"), same.join("a.gpx")).unwrap();
    let original = fs::read(same.join("a.gpx")).unwrap();

    gpx_cli_cmd()
        .args([
            "--json",
            "batch",
            "--in-dir",
            same.to_str().unwrap(),
            "--out-dir",
            same.to_str().unwrap(),
            "--",
            "reverse",
        ])
        .assert()
        .code(exit_code::INVALID_INPUT);
    assert_eq!(fs::read(same.join("a.gpx")).unwrap(), original);
}

/// Non-UTF-8 `.gpx` names and broken `.gpx` symlinks must be recorded as failures.
#[cfg(unix)]
#[test]
fn test_e2e_batch_records_non_utf8_names_and_broken_symlinks() {
    use std::ffi::OsStr;
    use std::os::unix::ffi::OsStrExt;

    let dir = tempfile::tempdir().unwrap();
    let in_dir = dir.path().join("week");
    let out_dir = dir.path().join("out");
    fs::create_dir(&in_dir).unwrap();
    fs::copy(fixture_path("simple.gpx"), in_dir.join("ok.gpx")).unwrap();
    fs::write(in_dir.join(OsStr::from_bytes(b"\xff.gpx")), b"<gpx/>").unwrap();
    std::os::unix::fs::symlink("gone.gpx", in_dir.join("missing.gpx")).unwrap();

    let output = gpx_cli_cmd()
        .args([
            "--json",
            "batch",
            "--in-dir",
            in_dir.to_str().unwrap(),
            "--out-dir",
            out_dir.to_str().unwrap(),
            "--",
            "reverse",
        ])
        .assert()
        .code(exit_code::GENERAL)
        .get_output()
        .clone();
    assert!(output.stdout.is_empty());
    let json: Value = serde_json::from_slice(&output.stderr).unwrap();
    assert_eq!(json["ok"], false);
    assert_eq!(json["data"]["ok"], 1);
    assert_eq!(json["data"]["failed"], 2);
    assert!(out_dir.join("ok.gpx").exists());
}

/// Hyphen-leading `--in-dir` / `--out-dir` must still be parsed as paths.
#[test]
fn test_e2e_batch_hyphen_leading_in_and_out_dirs() {
    let dir = tempfile::tempdir().unwrap();
    let in_dir = dir.path().join("-week");
    fs::create_dir(&in_dir).unwrap();
    fs::copy(fixture_path("simple.gpx"), in_dir.join("ride.gpx")).unwrap();

    gpx_cli_cmd()
        .current_dir(dir.path())
        .args([
            "--json",
            "batch",
            "--in-dir",
            "-week",
            "--out-dir",
            "-out",
            "--",
            "simplify",
            "--max-points",
            "12",
        ])
        .assert()
        .success();
    assert!(dir.path().join("-out").join("ride.gpx").exists());
}

/// A `.gpx` whose root is not GPX must fail instead of exporting an empty file.
#[test]
fn test_e2e_non_gpx_root_is_rejected_by_export_and_batch() {
    let dir = tempfile::tempdir().unwrap();
    let html_gpx = dir.path().join("page.gpx");
    fs::write(
        &html_gpx,
        "<!DOCTYPE html><html><head><title>page</title></head><body><p>not gpx</p></body></html>",
    )
    .unwrap();
    let empty_gpx = dir.path().join("empty.gpx");
    fs::write(&empty_gpx, r#"<gpx version="1.1"></gpx>"#).unwrap();

    let geojson_out = dir.path().join("page.geojson");
    let geojson_err = gpx_cli_cmd()
        .args([
            "--json",
            "export",
            html_gpx.to_str().unwrap(),
            "--output-format",
            "geojson",
            "-o",
            geojson_out.to_str().unwrap(),
        ])
        .assert()
        .code(exit_code::INVALID_INPUT)
        .get_output()
        .stderr
        .clone();
    let geojson_json: Value = serde_json::from_slice(&geojson_err).unwrap();
    assert_eq!(geojson_json["ok"], false);
    assert_eq!(geojson_json["error"]["code"], "invalid_input");
    assert!(!geojson_out.exists());

    let gpx_out = dir.path().join("page.out.gpx");
    gpx_cli_cmd()
        .args([
            "export",
            html_gpx.to_str().unwrap(),
            "-o",
            gpx_out.to_str().unwrap(),
        ])
        .assert()
        .code(exit_code::INVALID_INPUT);
    assert!(!gpx_out.exists());

    gpx_cli_cmd()
        .args([
            "export",
            empty_gpx.to_str().unwrap(),
            "--output-format",
            "geojson",
            "-o",
            "-",
        ])
        .assert()
        .success();

    let in_dir = dir.path().join("in");
    let out_dir = dir.path().join("out");
    fs::create_dir(&in_dir).unwrap();
    fs::copy(fixture_path("simple.gpx"), in_dir.join("good.gpx")).unwrap();
    fs::copy(&html_gpx, in_dir.join("page.gpx")).unwrap();
    let batch_out = gpx_cli_cmd()
        .args([
            "--json",
            "batch",
            "--in-dir",
            in_dir.to_str().unwrap(),
            "--out-dir",
            out_dir.to_str().unwrap(),
            "--",
            "export",
            "--output-format",
            "geojson",
        ])
        .assert()
        .code(exit_code::GENERAL)
        .get_output()
        .clone();
    assert!(
        batch_out.stdout.is_empty(),
        "failed batch must not write a success envelope to stdout: {}",
        String::from_utf8_lossy(&batch_out.stdout)
    );
    let batch_json: Value = serde_json::from_slice(&batch_out.stderr).unwrap();
    assert_eq!(batch_json["ok"], false);
    assert_eq!(batch_json["data"]["ok"], 1);
    assert_eq!(batch_json["data"]["failed"], 1);
    assert!(out_dir.join("good.geojson").exists());
    assert!(!out_dir.join("page.geojson").exists());
    assert_eq!(batch_json["data"]["failures"][0]["code"], "invalid_input");
}

const MIXED_CRS_GPX: &str = r#"<?xml version="1.0" encoding="UTF-8"?>
<gpx version="1.1" creator="crs-e2e">
  <wpt lat="39.90923" lon="116.397428"><name>beijing</name></wpt>
  <wpt lat="22.5281800" lon="114.1135146"><name>lowu</name></wpt>
  <trk><trkseg>
    <trkpt lat="39.90923" lon="116.397428"/>
    <trkpt lat="22.5281800" lon="114.1135146"/>
  </trkseg></trk>
</gpx>"#;

#[test]
fn test_e2e_crs_converts_mainland_and_leaves_hong_kong() {
    let dir = tempfile::tempdir().unwrap();
    let input = dir.path().join("mixed.gpx");
    let output = dir.path().join("out.gpx");
    fs::write(&input, MIXED_CRS_GPX).unwrap();

    gpx_cli_cmd()
        .args([
            "crs",
            input.to_str().unwrap(),
            "--from",
            "wgs84",
            "--to",
            "gcj02",
            "-o",
            output.to_str().unwrap(),
        ])
        .assert()
        .success();

    let xml = fs::read_to_string(&output).unwrap();
    assert!(
        xml.contains("lat=\"22.52818\"") || xml.contains("lat=\"22.5281800\""),
        "Hong Kong Lo Wu must stay unchanged: {xml}"
    );
    assert!(
        !xml.contains("lon=\"116.397428\""),
        "Beijing must move under WGS84 to GCJ-02: {xml}"
    );
}

#[test]
fn test_e2e_crs_converts_futian_and_gongbei_by_default() {
    let dir = tempfile::tempdir().unwrap();
    let input = dir.path().join("border.gpx");
    let output = dir.path().join("out.gpx");
    fs::write(
        &input,
        r#"<?xml version="1.0"?><gpx version="1.1" creator="t">
          <wpt lat="22.5408" lon="114.0514"><name>futian</name></wpt>
          <wpt lat="22.216" lon="113.549"><name>gongbei</name></wpt>
          <wpt lat="22.5281800" lon="114.1135146"><name>lowu</name></wpt>
          <trk><trkseg>
            <trkpt lat="22.5408" lon="114.0514"/>
            <trkpt lat="22.216" lon="113.549"/>
          </trkseg></trk>
        </gpx>"#,
    )
    .unwrap();

    gpx_cli_cmd()
        .args([
            "crs",
            input.to_str().unwrap(),
            "--from",
            "wgs84",
            "--to",
            "gcj02",
            "-o",
            output.to_str().unwrap(),
        ])
        .assert()
        .success();
    let xml = fs::read_to_string(&output).unwrap();
    assert!(
        !xml.contains("lon=\"114.0514\""),
        "Futian must convert by default: {xml}"
    );
    assert!(
        !xml.contains("lon=\"113.549\""),
        "Gongbei must convert by default: {xml}"
    );
    assert!(
        xml.contains("lat=\"22.52818\"") || xml.contains("lat=\"22.5281800\""),
        "Lo Wu must stay unchanged: {xml}"
    );
}

#[test]
fn test_e2e_crs_converts_luohu_huanggang_and_round_trips_border() {
    let dir = tempfile::tempdir().unwrap();
    let input = dir.path().join("border.gpx");
    let gcj = dir.path().join("gcj.gpx");
    let back = dir.path().join("back.gpx");
    fs::write(
        &input,
        r#"<?xml version="1.0"?><gpx version="1.1" creator="t">
          <trk><trkseg>
            <trkpt lat="22.5317" lon="114.1178"/>
            <trkpt lat="22.5200" lon="114.0750"/>
            <trkpt lat="22.5360" lon="114.1178"/>
            <trkpt lat="22.5370" lon="114.1178"/>
            <trkpt lat="22.2130" lon="113.5490"/>
            <trkpt lat="22.5281800" lon="114.1135146"/>
          </trkseg></trk>
        </gpx>"#,
    )
    .unwrap();

    gpx_cli_cmd()
        .args([
            "crs",
            input.to_str().unwrap(),
            "--from",
            "wgs84",
            "--to",
            "gcj02",
            "-o",
            gcj.to_str().unwrap(),
        ])
        .assert()
        .success();
    let gcj_xml = fs::read_to_string(&gcj).unwrap();
    assert!(
        !gcj_xml.contains("lat=\"22.5317\""),
        "Luohu must convert: {gcj_xml}"
    );
    assert!(
        !gcj_xml.contains("lat=\"22.5200\"") && !gcj_xml.contains("lat=\"22.52\""),
        "Huanggang must convert: {gcj_xml}"
    );
    assert!(
        gcj_xml.contains("lat=\"22.52818\"") || gcj_xml.contains("lat=\"22.5281800\""),
        "Lo Wu must stay unchanged: {gcj_xml}"
    );

    gpx_cli_cmd()
        .args([
            "crs",
            gcj.to_str().unwrap(),
            "--from",
            "gcj02",
            "--to",
            "wgs84",
            "-o",
            back.to_str().unwrap(),
        ])
        .assert()
        .success();
    let mut cats = gpx_engine::TrackpointCategories::default();
    let original = gpx_engine::parse(&fs::read(&input).unwrap(), &mut cats).unwrap();
    let restored = gpx_engine::parse(&fs::read(&back).unwrap(), &mut cats).unwrap();
    let orig_pts: Vec<_> = original.trk[0].trkseg[0].iter().collect();
    let back_pts: Vec<_> = restored.trk[0].trkseg[0].iter().collect();
    assert_eq!(orig_pts.len(), back_pts.len());
    for (a, b) in orig_pts.iter().zip(back_pts.iter()) {
        assert!(
            (a.coordinates.lat - b.coordinates.lat).abs() < 1e-7
                && (a.coordinates.lng - b.coordinates.lng).abs() < 1e-7,
            "round-trip ({}, {}) vs ({}, {})",
            a.coordinates.lat,
            a.coordinates.lng,
            b.coordinates.lat,
            b.coordinates.lng
        );
    }
}

#[test]
fn test_e2e_crs_requires_from() {
    gpx_cli_cmd()
        .args(["crs", "in.gpx", "--to", "wgs84"])
        .assert()
        .code(exit_code::INVALID_INPUT);
}

#[test]
fn test_e2e_batch_crs_keeps_original_names() {
    let dir = tempfile::tempdir().unwrap();
    let in_dir = dir.path().join("in");
    let out_dir = dir.path().join("out");
    fs::create_dir(&in_dir).unwrap();
    fs::write(in_dir.join("beijing.gpx"), MIXED_CRS_GPX).unwrap();

    gpx_cli_cmd()
        .args([
            "--json",
            "batch",
            "--in-dir",
            in_dir.to_str().unwrap(),
            "--out-dir",
            out_dir.to_str().unwrap(),
            "--",
            "crs",
            "--from",
            "wgs84",
            "--to",
            "gcj02",
        ])
        .assert()
        .success();
    assert!(out_dir.join("beijing.gpx").exists());
}

#[test]
fn test_e2e_crs_bd09_uses_mock_baidu() {
    use std::io::{Read, Write};
    use std::net::TcpListener;
    use std::thread;

    let listener = TcpListener::bind("127.0.0.1:0").unwrap();
    let addr = listener.local_addr().unwrap();
    thread::spawn(move || {
        let (mut stream, _) = listener.accept().unwrap();
        let mut buf = [0u8; 4096];
        let _ = stream.read(&mut buf);
        let body = r#"{"status":0,"result":[{"x":116.403632,"y":39.910125}]}"#;
        let response = format!(
            "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{body}",
            body.len()
        );
        let _ = stream.write_all(response.as_bytes());
    });

    let dir = tempfile::tempdir().unwrap();
    let input = dir.path().join("bd.gpx");
    let output = dir.path().join("wgs.gpx");
    fs::write(
        &input,
        r#"<?xml version="1.0"?><gpx version="1.1" creator="t"><trk><trkseg><trkpt lat="39.915" lon="116.404"/></trkseg></trk></gpx>"#,
    )
    .unwrap();

    gpx_cli_cmd()
        .env("GPX_CLI_BAIDU_AK", "test-ak")
        .env(
            "GPX_CLI_BAIDU_GEOCONV_URL",
            format!("http://{addr}/geoconv/v2/"),
        )
        .args([
            "crs",
            input.to_str().unwrap(),
            "--from",
            "bd09",
            "--to",
            "wgs84",
            "--force-mask",
            "-o",
            output.to_str().unwrap(),
        ])
        .assert()
        .success();
    let xml = fs::read_to_string(&output).unwrap();
    assert!(!xml.contains("lon=\"116.404\""));
}

#[test]
fn test_e2e_stats_and_waypoints_keep_missing_elevation_and_slice_bbox() {
    let dir = tempfile::tempdir().unwrap();
    let input = dir.path().join("ele.gpx");
    fs::write(
        &input,
        r#"<gpx version="1.1">
          <wpt lat="50.70" lon="4.40"><name>plain</name></wpt>
          <trk><trkseg>
            <trkpt lat="50.70" lon="4.40"/>
            <trkpt lat="50.71" lon="4.41"><ele>0</ele></trkpt>
            <trkpt lat="50.80" lon="4.50"><ele>10</ele></trkpt>
          </trkseg></trk>
        </gpx>"#,
    )
    .unwrap();

    let stats_out = gpx_cli_cmd()
        .args(["--json", "stats", input.to_str().unwrap(), "--points"])
        .assert()
        .success()
        .get_output()
        .stdout
        .clone();
    let stats: Value = serde_json::from_slice(&stats_out).unwrap();
    assert!(stats["data"]["points"][0]["ele"].is_null());
    assert_eq!(stats["data"]["points"][1]["ele"], 0.0);
    assert_eq!(stats["data"]["points"][2]["ele"], 10.0);

    let wpt_out = gpx_cli_cmd()
        .args(["--json", "waypoint", "list", input.to_str().unwrap()])
        .assert()
        .success()
        .get_output()
        .stdout
        .clone();
    let wpt: Value = serde_json::from_slice(&wpt_out).unwrap();
    assert!(wpt["data"]["waypoints"][0]["ele"].is_null());

    let full = gpx_cli_cmd()
        .args([
            "--json",
            "stats",
            fixture_path("simple.gpx").to_str().unwrap(),
        ])
        .assert()
        .success()
        .get_output()
        .stdout
        .clone();
    let sliced = gpx_cli_cmd()
        .args([
            "--json",
            "stats",
            fixture_path("simple.gpx").to_str().unwrap(),
            "--slice",
            "0..5",
        ])
        .assert()
        .success()
        .get_output()
        .stdout
        .clone();
    let full: Value = serde_json::from_slice(&full).unwrap();
    let sliced: Value = serde_json::from_slice(&sliced).unwrap();
    assert_ne!(full["data"]["bbox"], sliced["data"]["bbox"]);
}

#[test]
fn test_e2e_crop_without_track_keeps_other_tracks() {
    let dir = tempfile::tempdir().unwrap();
    let output = dir.path().join("cropped.gpx");
    gpx_cli_cmd()
        .args([
            "crop",
            fixture_path("with_tracks_and_segments.gpx")
                .to_str()
                .unwrap(),
            "--start",
            "0",
            "--end",
            "5",
            "-o",
            output.to_str().unwrap(),
        ])
        .assert()
        .success();
    let info_out = gpx_cli_cmd()
        .args(["--json", "info", output.to_str().unwrap()])
        .assert()
        .success()
        .get_output()
        .stdout
        .clone();
    let info: Value = serde_json::from_slice(&info_out).unwrap();
    assert_eq!(info["data"]["track_count"], 2);
    assert_eq!(info["data"]["tracks"][0]["point_count"], 6);
    assert_eq!(info["data"]["tracks"][1]["point_count"], 6);
}

#[test]
fn test_e2e_loop_start_rejects_open_track() {
    let dir = tempfile::tempdir().unwrap();
    let output = dir.path().join("open.gpx");
    gpx_cli_cmd()
        .args([
            "loop-start",
            fixture_path("simple.gpx").to_str().unwrap(),
            "--index",
            "10",
            "-o",
            output.to_str().unwrap(),
        ])
        .assert()
        .code(exit_code::INVALID_INPUT);
    assert!(!output.exists());
}

#[test]
fn test_e2e_rejects_invalid_missing_and_out_of_range_coordinates() {
    let dir = tempfile::tempdir().unwrap();
    let cases = [
        (
            "bad-number.gpx",
            r#"<gpx><trk><trkseg><trkpt lat="not-a-number" lon="also-bad"/></trkseg></trk></gpx>"#,
        ),
        (
            "missing-lat.gpx",
            r#"<gpx><trk><trkseg><trkpt lon="4.4"/></trkseg></trk></gpx>"#,
        ),
        (
            "out-of-range.gpx",
            r#"<gpx><trk><trkseg><trkpt lat="91" lon="200"/></trkseg></trk></gpx>"#,
        ),
    ];
    for (name, xml) in cases {
        let input = dir.path().join(name);
        fs::write(&input, xml).unwrap();
        gpx_cli_cmd()
            .args(["info", input.to_str().unwrap()])
            .assert()
            .code(exit_code::INVALID_INPUT);
        let output = dir.path().join(format!("out-{name}"));
        gpx_cli_cmd()
            .args([
                "export",
                input.to_str().unwrap(),
                "-o",
                output.to_str().unwrap(),
            ])
            .assert()
            .code(exit_code::INVALID_INPUT);
        assert!(!output.exists(), "export must not write {name}");
    }
}
