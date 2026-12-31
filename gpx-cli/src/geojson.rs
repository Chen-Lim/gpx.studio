//! Serialize a loaded GPX file to a GeoJSON `FeatureCollection`.
//!
//! Each track segment and each route with two or more points becomes a `LineString` Feature.
//! A one-point segment or route, and each waypoint, becomes a `Point` Feature. Coordinates are
//! `[lon, lat]`, or `[lon, lat, ele]` when every point of that geometry has a real elevation.
//! Property arrays are aligned with the coordinates: a field that is missing on every point is
//! omitted, and a missing value on one point is `null`. `distance_km` is the distance along that
//! Feature, starting at 0 on its first point.

use chrono::{DateTime, SecondsFormat};
use gpx_engine::api::{commands as gpx_cmd, queries};
use gpx_engine::{ExportOptions, FileId, SelectMode, Waypoint, WaypointId};
use serde_json::{Map, Value, json};
use uuid::Uuid;

use crate::commands::io::{GpxEngine, check_outcome};
use crate::types::{CliError, CliResult};

/// Serializes `file_id` from a loaded engine into GeoJSON UTF-8 bytes.
///
/// Selects the whole file first so the statistics buffers cover every track, route, and
/// waypoint. `options` uses the same stripping flags as GPX export.
pub fn export_geojson(
    engine: &mut GpxEngine,
    file_id: Uuid,
    options: ExportOptions,
) -> CliResult<Vec<u8>> {
    let select = gpx_cmd::select(engine, &[file_id], SelectMode::Replace);
    check_outcome(&select, "select file for GeoJSON export")?;

    let structure = engine
        .file_structure(&FileId(file_id))
        .ok_or_else(|| CliError::InvalidInput("file not found in engine".to_owned()))?
        .clone();

    let buffers = PointBuffers::read(engine);
    let mut features = Vec::new();
    let mut offset = 0usize;

    // Statistics buffers walk routes first, then tracks, matching `File::segments`.
    for route in &structure.routes {
        let len = route.segment.len;
        if len == 0 {
            continue;
        }
        features.push(line_feature(
            engine,
            "route",
            route.info.name.as_deref(),
            &buffers,
            offset,
            len,
            options,
        )?);
        offset += len;
    }
    for track in &structure.tracks {
        for segment in &track.segments {
            let len = segment.len;
            if len == 0 {
                continue;
            }
            features.push(line_feature(
                engine,
                "track",
                track.info.name.as_deref(),
                &buffers,
                offset,
                len,
                options,
            )?);
            offset += len;
        }
    }
    if offset != buffers.len {
        return Err(CliError::General(format!(
            "GeoJSON export: statistics cover {} point(s) but file structure lists {offset}",
            buffers.len
        )));
    }

    for node in &structure.waypoints {
        let Some(wpt) = engine.waypoint(&FileId(file_id), &WaypointId(node.id.0)) else {
            continue;
        };
        features.push(waypoint_feature(wpt, options));
    }

    let collection = json!({
        "type": "FeatureCollection",
        "features": features,
    });
    serde_json::to_vec(&collection)
        .map_err(|e| CliError::General(format!("failed to serialize GeoJSON: {e}")))
}

struct PointBuffers<'a> {
    len: usize,
    lng: &'a [f64],
    lat: &'a [f64],
    ele: &'a [f64],
    ele_present: &'a [bool],
    distance_km: &'a [f64],
    hr: Option<&'a [f64]>,
    cad: Option<&'a [f64]>,
    atemp: Option<&'a [f64]>,
    power: Option<&'a [f64]>,
}

impl<'a> PointBuffers<'a> {
    fn read(engine: &'a GpxEngine) -> Self {
        let lng = queries::lng(engine);
        Self {
            len: lng.len(),
            lng,
            lat: queries::lat(engine),
            ele: queries::ele(engine),
            ele_present: queries::ele_present(engine),
            distance_km: queries::total_distance(engine),
            hr: queries::hr(engine),
            cad: queries::cad(engine),
            atemp: queries::atemp(engine),
            power: queries::power(engine),
        }
    }
}

fn line_feature(
    engine: &GpxEngine,
    kind: &str,
    name: Option<&str>,
    buffers: &PointBuffers<'_>,
    start: usize,
    len: usize,
    options: ExportOptions,
) -> CliResult<Value> {
    let end = start + len;
    if end > buffers.len {
        return Err(CliError::General(
            "GeoJSON export: segment extends past the statistics buffers".to_owned(),
        ));
    }

    let all_ele = (start..end).all(|i| elevation_present(buffers, i));
    let mut positions = Vec::with_capacity(len);
    for i in start..end {
        positions.push(position(
            buffers.lng[i],
            buffers.lat[i],
            all_ele.then_some(buffers.ele[i]),
        ));
    }
    // GeoJSON LineString requires at least two positions; a single point is a Point.
    let geometry = if len == 1 {
        json!({
            "type": "Point",
            "coordinates": positions[0],
        })
    } else {
        json!({
            "type": "LineString",
            "coordinates": positions,
        })
    };

    let mut properties = Map::new();
    properties.insert("kind".to_owned(), json!(kind));
    if let Some(name) = name.filter(|n| !n.is_empty()) {
        properties.insert("name".to_owned(), json!(name));
    }

    // Statistics distances are cumulative over the whole selection; each Feature starts at 0.
    let origin = buffers.distance_km[start];
    insert_array(
        &mut properties,
        "distance_km",
        (start..end).map(|i| segment_distance(origin, buffers.distance_km[i])),
        true,
    );
    insert_array(
        &mut properties,
        "ele",
        (start..end).map(|i| {
            if elevation_present(buffers, i) {
                json!(buffers.ele[i])
            } else {
                Value::Null
            }
        }),
        false,
    );

    if options.time {
        insert_array(
            &mut properties,
            "time",
            (start..end).map(|i| {
                queries::selection_point(engine, i)
                    .and_then(|p| p.time)
                    .and_then(|ms| rfc3339_from_millis(ms as i64))
                    .map(Value::String)
                    .unwrap_or(Value::Null)
            }),
            false,
        );
    }
    if options.hr {
        insert_sensor_array(&mut properties, "hr", buffers.hr, start, end);
    }
    if options.cad {
        insert_sensor_array(&mut properties, "cad", buffers.cad, start, end);
    }
    if options.atemp {
        insert_sensor_array(&mut properties, "temp", buffers.atemp, start, end);
    }
    if options.power {
        insert_sensor_array(&mut properties, "power", buffers.power, start, end);
    }
    if options.osm {
        insert_osm_array(engine, &mut properties, "surface", start, end, |p| {
            p.surface
        });
        insert_osm_array(engine, &mut properties, "highway", start, end, |p| {
            p.highway
        });
        insert_osm_array(engine, &mut properties, "sac_scale", start, end, |p| {
            p.sac_scale
        });
        insert_osm_array(engine, &mut properties, "mtb_scale", start, end, |p| {
            p.mtb_scale
        });
    }

    Ok(json!({
        "type": "Feature",
        "properties": properties,
        "geometry": geometry,
    }))
}

fn elevation_present(buffers: &PointBuffers<'_>, index: usize) -> bool {
    buffers.ele_present.get(index).copied().unwrap_or(false) && buffers.ele[index].is_finite()
}

fn position(lon: f64, lat: f64, ele: Option<f64>) -> Value {
    match ele {
        Some(ele) => json!([lon, lat, ele]),
        None => json!([lon, lat]),
    }
}

fn finite_or_null(value: f64) -> Value {
    if value.is_finite() {
        json!(value)
    } else {
        Value::Null
    }
}

fn segment_distance(origin: f64, value: f64) -> Value {
    if origin.is_finite() && value.is_finite() {
        json!(value - origin)
    } else {
        finite_or_null(value)
    }
}

fn insert_sensor_array(
    properties: &mut Map<String, Value>,
    key: &str,
    buf: Option<&[f64]>,
    start: usize,
    end: usize,
) {
    let Some(buf) = buf else {
        return;
    };
    insert_array(
        properties,
        key,
        (start..end).map(|i| finite_or_null(buf[i])),
        false,
    );
}

fn insert_osm_array(
    engine: &GpxEngine,
    properties: &mut Map<String, Value>,
    key: &str,
    start: usize,
    end: usize,
    field: impl Fn(gpx_engine::api::dto::SelectionPoint) -> Option<String>,
) {
    insert_array(
        properties,
        key,
        (start..end).map(|i| {
            queries::selection_point(engine, i)
                .and_then(&field)
                .map(Value::String)
                .unwrap_or(Value::Null)
        }),
        false,
    );
}

fn insert_array(
    properties: &mut Map<String, Value>,
    key: &str,
    values: impl Iterator<Item = Value>,
    keep_if_all_null: bool,
) {
    let collected: Vec<Value> = values.collect();
    if keep_if_all_null || collected.iter().any(|v| !v.is_null()) {
        properties.insert(key.to_owned(), Value::Array(collected));
    }
}

fn waypoint_feature(wpt: &Waypoint, options: ExportOptions) -> Value {
    let ele = (wpt.has_ele && wpt.ele.is_finite()).then_some(wpt.ele);
    let mut properties = Map::new();
    properties.insert("kind".to_owned(), json!("waypoint"));
    if let Some(name) = wpt.name.as_deref().filter(|n| !n.is_empty()) {
        properties.insert("name".to_owned(), json!(name));
    }
    if let Some(ele) = ele {
        properties.insert("ele".to_owned(), json!([ele]));
    }
    if options.time
        && let Some(ms) = wpt.time
        && let Some(rfc) = rfc3339_from_millis(ms)
    {
        properties.insert("time".to_owned(), json!([rfc]));
    }
    json!({
        "type": "Feature",
        "properties": properties,
        "geometry": {
            "type": "Point",
            "coordinates": position(wpt.coordinates.lng, wpt.coordinates.lat, ele),
        }
    })
}

fn rfc3339_from_millis(ms: i64) -> Option<String> {
    DateTime::from_timestamp_millis(ms).map(|dt| dt.to_rfc3339_opts(SecondsFormat::Millis, true))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::commands::io::load_single_file;
    use std::path::PathBuf;

    fn fixture(name: &str) -> String {
        PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("../gpx-rs/data")
            .join(name)
            .display()
            .to_string()
    }

    fn export_fixture(name: &str, options: ExportOptions) -> Value {
        let (mut engine, file_id) = load_single_file(&fixture(name)).unwrap();
        let bytes = export_geojson(&mut engine, file_id, options).unwrap();
        serde_json::from_slice(&bytes).unwrap()
    }

    fn features(geojson: &Value) -> &[Value] {
        geojson["features"].as_array().unwrap()
    }

    #[test]
    fn test_simple_track_is_linestring_with_elevation() {
        let geojson = export_fixture("simple.gpx", ExportOptions::ALL);
        assert_eq!(geojson["type"], "FeatureCollection");
        let features = features(&geojson);
        assert_eq!(features.len(), 1);
        let feature = &features[0];
        assert_eq!(feature["properties"]["kind"], "track");
        assert_eq!(feature["properties"]["name"], "track name");
        assert_eq!(feature["geometry"]["type"], "LineString");
        let coords = feature["geometry"]["coordinates"].as_array().unwrap();
        assert!(coords.len() > 10);
        assert_eq!(coords[0].as_array().unwrap().len(), 3);
        let dist = feature["properties"]["distance_km"].as_array().unwrap();
        assert_eq!(dist.len(), coords.len());
        assert_eq!(dist[0], 0.0);
        assert!(feature["properties"].get("hr").is_none());
        assert!(feature["properties"].get("time").is_none());
    }

    #[test]
    fn test_tracks_and_segments_split_into_linestrings() {
        let geojson = export_fixture("with_tracks_and_segments.gpx", ExportOptions::ALL);
        let features = features(&geojson);
        assert_eq!(features.len(), 4);
        assert!(features.iter().all(|f| f["properties"]["kind"] == "track"));
        assert_eq!(features[0]["properties"]["name"], "track 1");
        assert_eq!(features[1]["properties"]["name"], "track 1");
        assert_eq!(features[2]["properties"]["name"], "track 2");
        assert_eq!(features[3]["properties"]["name"], "track 2");
        let first_len = features[0]["geometry"]["coordinates"]
            .as_array()
            .unwrap()
            .len();
        let second_len = features[1]["geometry"]["coordinates"]
            .as_array()
            .unwrap()
            .len();
        assert!(first_len > 1 && second_len > 1);
        let times = features[0]["properties"]["time"].as_array().unwrap();
        assert_eq!(times.len(), first_len);
        assert_eq!(times[0], "2023-12-31T23:00:00.000Z");
        for feature in features {
            let dist = feature["properties"]["distance_km"].as_array().unwrap();
            let coords = feature["geometry"]["coordinates"].as_array().unwrap();
            assert_eq!(dist.len(), coords.len());
            assert_eq!(dist[0], 0.0);
            let last = dist.last().unwrap().as_f64().unwrap();
            assert!(last > 0.0);
            for pair in dist.windows(2) {
                assert!(pair[1].as_f64().unwrap() + 1e-12 >= pair[0].as_f64().unwrap());
            }
        }
        // Later segments used to keep the whole-file cumulative start (0.3946, 0.9980, 1.5774).
        assert_eq!(features[1]["properties"]["distance_km"][0], 0.0);
        assert_eq!(features[2]["properties"]["distance_km"][0], 0.0);
        assert_eq!(features[3]["properties"]["distance_km"][0], 0.0);
    }

    #[test]
    fn test_route_then_track_distance_is_per_feature() {
        let gpx = br#"<?xml version="1.0" encoding="UTF-8"?>
<gpx version="1.1" creator="test" xmlns="http://www.topografix.com/GPX/1/1">
  <rte><name>first</name>
    <rtept lat="50.7900" lon="4.4000"><ele>10.0</ele></rtept>
    <rtept lat="50.7910" lon="4.4010"><ele>11.0</ele></rtept>
  </rte>
  <trk><name>second</name><trkseg>
    <trkpt lat="50.8000" lon="4.4100"><ele>12.0</ele></trkpt>
    <trkpt lat="50.8010" lon="4.4110"><ele>13.0</ele></trkpt>
  </trkseg></trk>
</gpx>
"#;
        let (mut engine, file_id) =
            crate::commands::io::load_single_file_from_bytes(gpx, "mixed").unwrap();
        let bytes = export_geojson(&mut engine, file_id, ExportOptions::ALL).unwrap();
        let geojson: Value = serde_json::from_slice(&bytes).unwrap();
        let features = features(&geojson);
        assert_eq!(features.len(), 2);
        assert_eq!(features[0]["properties"]["kind"], "route");
        assert_eq!(features[1]["properties"]["kind"], "track");
        assert_eq!(features[0]["properties"]["distance_km"][0], 0.0);
        assert_eq!(features[1]["properties"]["distance_km"][0], 0.0);
        let route_end = features[0]["properties"]["distance_km"]
            .as_array()
            .unwrap()
            .last()
            .unwrap()
            .as_f64()
            .unwrap();
        let track_end = features[1]["properties"]["distance_km"]
            .as_array()
            .unwrap()
            .last()
            .unwrap()
            .as_f64()
            .unwrap();
        assert!(route_end > 0.0);
        assert!(track_end > 0.0);
        // The track is not continuing from the route's end plus the gap between them.
        assert!(track_end < route_end + 1.0);
    }

    #[test]
    fn test_routes_and_waypoints() {
        let routes = export_fixture("with_routes.gpx", ExportOptions::ALL);
        let route_features = features(&routes);
        assert_eq!(route_features.len(), 2);
        assert!(
            route_features
                .iter()
                .all(|f| f["properties"]["kind"] == "route")
        );
        assert_eq!(route_features[0]["properties"]["name"], "route 1");
        assert_eq!(route_features[1]["properties"]["name"], "route 2");
        assert_eq!(route_features[0]["geometry"]["type"], "LineString");

        let wpt = export_fixture("with_waypoint.gpx", ExportOptions::ALL);
        let wpt_features = features(&wpt);
        assert_eq!(wpt_features.len(), 2);
        assert_eq!(wpt_features[0]["properties"]["kind"], "track");
        let point = &wpt_features[1];
        assert_eq!(point["properties"]["kind"], "waypoint");
        assert_eq!(point["properties"]["name"], "waypoint name");
        assert_eq!(point["geometry"]["type"], "Point");
        let coords = point["geometry"]["coordinates"].as_array().unwrap();
        assert_eq!(coords.len(), 3);
        assert!((coords[2].as_f64().unwrap() - 122.0).abs() < 1e-9);
        assert_eq!(point["properties"]["ele"][0], 122.0);
    }

    #[test]
    fn test_waypoint_missing_elevation_is_2d_and_omits_ele() {
        let gpx = br#"<?xml version="1.0" encoding="UTF-8"?>
<gpx version="1.1" creator="test" xmlns="http://www.topografix.com/GPX/1/1">
  <wpt lat="50.7900" lon="4.4000"><name>missing</name></wpt>
  <wpt lat="50.7901" lon="4.4001"><ele>0.0</ele><name>sea</name></wpt>
  <wpt lat="50.7902" lon="4.4002"><ele>12.5</ele><name>hill</name></wpt>
</gpx>
"#;
        let (mut engine, file_id) =
            crate::commands::io::load_single_file_from_bytes(gpx, "waypoints").unwrap();
        let bytes = export_geojson(&mut engine, file_id, ExportOptions::ALL).unwrap();
        let geojson: Value = serde_json::from_slice(&bytes).unwrap();
        let features = features(&geojson);
        assert_eq!(features.len(), 3);

        let missing = &features[0];
        assert_eq!(missing["properties"]["kind"], "waypoint");
        assert_eq!(missing["properties"]["name"], "missing");
        assert!(missing["properties"].get("ele").is_none());
        assert_eq!(
            missing["geometry"]["coordinates"].as_array().unwrap().len(),
            2
        );

        let sea = &features[1];
        assert_eq!(sea["properties"]["name"], "sea");
        assert_eq!(sea["properties"]["ele"][0], 0.0);
        let sea_coords = sea["geometry"]["coordinates"].as_array().unwrap();
        assert_eq!(sea_coords.len(), 3);
        assert_eq!(sea_coords[2], 0.0);

        let hill = &features[2];
        assert_eq!(hill["properties"]["ele"][0], 12.5);
        assert_eq!(hill["geometry"]["coordinates"].as_array().unwrap().len(), 3);
    }

    #[test]
    fn test_time_and_hr_properties_and_stripping() {
        let timed = export_fixture("with_time.gpx", ExportOptions::ALL);
        let time_feature = &features(&timed)[0];
        let times = time_feature["properties"]["time"].as_array().unwrap();
        assert_eq!(times[0], "2023-12-31T23:00:00.000Z");
        chrono::DateTime::parse_from_rfc3339(times[0].as_str().unwrap()).unwrap();

        let mut no_time = ExportOptions::ALL;
        no_time.time = false;
        let stripped_time = export_fixture("with_time.gpx", no_time);
        assert!(
            features(&stripped_time)[0]["properties"]
                .get("time")
                .is_none()
        );

        let hr = export_fixture("with_hr.gpx", ExportOptions::ALL);
        let hrs = features(&hr)[0]["properties"]["hr"].as_array().unwrap();
        assert_eq!(hrs[0], 150.0);

        let mut no_hr = ExportOptions::ALL;
        no_hr.hr = false;
        let stripped_hr = export_fixture("with_hr.gpx", no_hr);
        assert!(features(&stripped_hr)[0]["properties"].get("hr").is_none());
    }

    #[test]
    fn test_missing_elevation_uses_2d_coordinates_and_nulls() {
        let gpx = br#"<?xml version="1.0" encoding="UTF-8"?>
<gpx version="1.1" creator="test" xmlns="http://www.topografix.com/GPX/1/1">
  <trk><name>partial</name><trkseg>
    <trkpt lat="50.7900" lon="4.4000"><ele>10.0</ele></trkpt>
    <trkpt lat="50.7902" lon="4.4002"></trkpt>
    <trkpt lat="50.7904" lon="4.4004"><ele>0.0</ele></trkpt>
  </trkseg></trk>
</gpx>
"#;
        let (mut engine, file_id) =
            crate::commands::io::load_single_file_from_bytes(gpx, "partial").unwrap();
        let bytes = export_geojson(&mut engine, file_id, ExportOptions::ALL).unwrap();
        let geojson: Value = serde_json::from_slice(&bytes).unwrap();
        let feature = &features(&geojson)[0];
        let coords = feature["geometry"]["coordinates"].as_array().unwrap();
        assert_eq!(coords.len(), 3);
        assert_eq!(coords[0].as_array().unwrap().len(), 2);
        assert_eq!(coords[1].as_array().unwrap().len(), 2);
        assert_eq!(coords[2].as_array().unwrap().len(), 2);
        let ele = feature["properties"]["ele"].as_array().unwrap();
        assert_eq!(ele[0], 10.0);
        assert!(ele[1].is_null());
        assert_eq!(ele[2], 0.0);
    }

    #[test]
    fn test_osm_and_partial_sensor_nulls() {
        let surface = export_fixture("with_surface.gpx", ExportOptions::ALL);
        let surfaces = features(&surface)[0]["properties"]["surface"]
            .as_array()
            .unwrap();
        assert!(surfaces.iter().any(|v| v.as_str() == Some("asphalt")));

        let mut no_osm = ExportOptions::ALL;
        no_osm.osm = false;
        let stripped = export_fixture("with_surface.gpx", no_osm);
        assert!(
            features(&stripped)[0]["properties"]
                .get("surface")
                .is_none()
        );

        let highway = export_fixture("with_highway.gpx", ExportOptions::ALL);
        let hw = features(&highway)[0]["properties"]["highway"]
            .as_array()
            .unwrap();
        assert_eq!(hw[0], "residential");
        assert!(hw.iter().any(|v| v.is_null()));
    }

    fn assert_one_point_feature(feature: &Value, kind: &str) {
        assert_eq!(feature["properties"]["kind"], kind);
        assert_eq!(feature["geometry"]["type"], "Point");
        let coords = feature["geometry"]["coordinates"].as_array().unwrap();
        assert!(coords.len() == 2 || coords.len() == 3);
        assert!(coords[0].as_f64().is_some());
        assert!(coords[1].as_f64().is_some());
        let dist = feature["properties"]["distance_km"].as_array().unwrap();
        assert_eq!(dist.len(), 1);
        if let Some(ele) = feature["properties"].get("ele") {
            assert_eq!(ele.as_array().unwrap().len(), 1);
        }
        if let Some(time) = feature["properties"].get("time") {
            assert_eq!(time.as_array().unwrap().len(), 1);
        }
    }

    #[test]
    fn test_one_point_track_and_route_are_points() {
        let track = br#"<?xml version="1.0" encoding="UTF-8"?>
<gpx version="1.1" creator="test" xmlns="http://www.topografix.com/GPX/1/1">
  <trk><name>solo</name><trkseg>
    <trkpt lat="50.7900" lon="4.4000"><ele>12.0</ele><time>2023-12-31T23:00:00.000Z</time></trkpt>
  </trkseg></trk>
</gpx>
"#;
        let (mut engine, file_id) =
            crate::commands::io::load_single_file_from_bytes(track, "solo").unwrap();
        let bytes = export_geojson(&mut engine, file_id, ExportOptions::ALL).unwrap();
        let geojson: Value = serde_json::from_slice(&bytes).unwrap();
        let track_features = features(&geojson);
        assert_eq!(track_features.len(), 1);
        assert_one_point_feature(&track_features[0], "track");
        assert_eq!(track_features[0]["properties"]["name"], "solo");
        assert_eq!(track_features[0]["properties"]["ele"][0], 12.0);
        assert_eq!(
            track_features[0]["properties"]["time"][0],
            "2023-12-31T23:00:00.000Z"
        );
        assert_eq!(
            track_features[0]["geometry"]["coordinates"]
                .as_array()
                .unwrap()
                .len(),
            3
        );

        let route = br#"<?xml version="1.0" encoding="UTF-8"?>
<gpx version="1.1" creator="test" xmlns="http://www.topografix.com/GPX/1/1">
  <rte><name>solo-route</name>
    <rtept lat="46.5000" lon="6.6000"><ele>400.0</ele></rtept>
  </rte>
</gpx>
"#;
        let (mut engine, file_id) =
            crate::commands::io::load_single_file_from_bytes(route, "solo-route").unwrap();
        let bytes = export_geojson(&mut engine, file_id, ExportOptions::ALL).unwrap();
        let geojson: Value = serde_json::from_slice(&bytes).unwrap();
        let route_features = features(&geojson);
        assert_eq!(route_features.len(), 1);
        assert_one_point_feature(&route_features[0], "route");
        assert_eq!(route_features[0]["properties"]["name"], "solo-route");
    }

    #[test]
    fn test_crop_to_one_point_exports_point() {
        let (mut engine, file_id) = load_single_file(&fixture("simple.gpx")).unwrap();
        crate::commands::io::apply_selector(
            &mut engine,
            file_id,
            &crate::commands::io::SelectorArgs::default(),
        )
        .unwrap();
        crate::commands::edit::apply_crop(&mut engine, 0, 0).unwrap();
        let bytes = export_geojson(&mut engine, file_id, ExportOptions::ALL).unwrap();
        let geojson: Value = serde_json::from_slice(&bytes).unwrap();
        let cropped = features(&geojson);
        assert_eq!(cropped.len(), 1);
        assert_one_point_feature(&cropped[0], "track");
        assert_eq!(cropped[0]["geometry"]["type"], "Point");
    }
}
