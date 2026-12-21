//! Offline region pack management, Overpass OSM road downloader, and OSM PBF importer.
//!
//! Canonical on-disk layout per named region under `<config.regions_dir()>/<name>/`:
//! - `manifest.json` (`RegionManifest`)
//! - `dem.sqlite` (Terrarium DEM tiles with ETag / Last-Modified validators)
//! - `roads.bin` (compact `postcard`-serialized `RoadGraph`)

use std::collections::{HashMap, HashSet};
use std::fs;
use std::path::{Path, PathBuf};
use std::time::Duration;

use chrono::Utc;
use osmpbf::{Element, ElementReader};
use rayon::prelude::*;
use reqwest::StatusCode;
use reqwest::blocking::Client;
use reqwest::header::{ETAG, IF_MODIFIED_SINCE, IF_NONE_MATCH, LAST_MODIFIED};
use serde::{Deserialize, Serialize};
use uuid::Uuid;

use crate::config::Config;
use crate::dem::{DemTileStore, bbox_to_tiles, render_dem_url};
use crate::graph::{ROAD_GRAPH_VERSION, RoadEdge, RoadGraph, RoadNode, access, haversine_meters};
use crate::types::{BBox, CliError, CliResult, LatLon};

const MANIFEST_FILE: &str = "manifest.json";
const DEM_DB_FILE: &str = "dem.sqlite";
const ROADS_BIN_FILE: &str = "roads.bin";

/// Metadata manifest persisted per offline region (`manifest.json`).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct RegionManifest {
    pub name: String,
    pub bbox: BBox,
    pub has_dem: bool,
    pub has_graph: bool,
    pub dem_zoom: Option<u8>,
    pub created_at: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub updated_at: Option<String>,
    #[serde(default)]
    pub dem_tile_count: u64,
    #[serde(default)]
    pub graph_nodes: usize,
    #[serde(default)]
    pub graph_edges: usize,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub source: Option<String>,
    #[serde(default)]
    pub size_bytes: u64,
}

impl Default for RegionManifest {
    fn default() -> Self {
        Self {
            name: String::new(),
            bbox: BBox {
                west: 0.0,
                south: 0.0,
                east: 0.0,
                north: 0.0,
            },
            has_dem: false,
            has_graph: false,
            dem_zoom: None,
            created_at: String::new(),
            updated_at: None,
            dem_tile_count: 0,
            graph_nodes: 0,
            graph_edges: 0,
            source: None,
            size_bytes: 0,
        }
    }
}

/// Which data layers to include when fetching a region pack.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct RegionLayers {
    pub dem: bool,
    pub roads: bool,
}

impl Default for RegionLayers {
    fn default() -> Self {
        Self {
            dem: true,
            roads: true,
        }
    }
}

/// Detailed disk & metadata summary returned by [`region_info`].
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct RegionInfo {
    pub manifest: RegionManifest,
    pub path: PathBuf,
    pub dem_size_bytes: u64,
    pub roads_size_bytes: u64,
    pub total_size_bytes: u64,
}

/// Report returned per region by [`update_region`].
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct RegionUpdateReport {
    pub name: String,
    pub dem_tiles_checked: u64,
    pub dem_tiles_updated: u64,
    pub dem_tiles_unchanged: u64,
    pub roads_updated: bool,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub roads_skipped_reason: Option<String>,
    pub updated_at: String,
}

/// Integrity verification report returned by [`verify_region`].
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct RegionVerifyReport {
    pub name: String,
    pub valid: bool,
    pub manifest_ok: bool,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub dem_ok: Option<bool>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub dem_tile_count: Option<u64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub roads_ok: Option<bool>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub graph_version: Option<u32>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub graph_nodes: Option<usize>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub graph_edges: Option<usize>,
    pub errors: Vec<String>,
}

/// Validates a region name: non-empty, <= 128 chars, ASCII alphanumeric / `-` / `_` only.
/// Rejects path traversal (`..`, `/`, `\`, leading `.`, etc.).
pub fn validate_region_name(name: &str) -> CliResult<()> {
    if name.is_empty() {
        return Err(CliError::InvalidInput(
            "region name must not be empty".to_owned(),
        ));
    }
    if name.len() > 128 {
        return Err(CliError::InvalidInput(format!(
            "region name '{name}' exceeds 128 characters"
        )));
    }
    if !name
        .chars()
        .all(|c| c.is_ascii_alphanumeric() || c == '-' || c == '_')
    {
        return Err(CliError::InvalidInput(format!(
            "invalid region name '{name}': only ASCII letters, digits, '-' and '_' are allowed"
        )));
    }
    Ok(())
}

/// Lists installed offline regions under `regions_dir`, sorted by name.
pub fn list_regions(regions_dir: &Path) -> CliResult<Vec<RegionManifest>> {
    if !regions_dir.exists() {
        return Ok(Vec::new());
    }
    let mut regions = Vec::new();
    let entries = fs::read_dir(regions_dir).map_err(|e| {
        CliError::FileError(format!(
            "failed to read regions directory '{}': {e}",
            regions_dir.display()
        ))
    })?;

    for entry in entries {
        let entry = entry?;
        let path = entry.path();
        if !path.is_dir() {
            continue;
        }
        // Ignore staging temp directories (prefixed with '.')
        if let Some(fname) = path.file_name().and_then(|s| s.to_str())
            && fname.starts_with('.')
        {
            continue;
        }
        let manifest_path = path.join(MANIFEST_FILE);
        if !manifest_path.is_file() {
            continue;
        }
        let raw = fs::read_to_string(&manifest_path).map_err(|e| {
            CliError::FileError(format!(
                "failed to read manifest '{}': {e}",
                manifest_path.display()
            ))
        })?;
        let manifest: RegionManifest = serde_json::from_str(&raw).map_err(|e| {
            CliError::FileError(format!(
                "invalid manifest '{}': {e}",
                manifest_path.display()
            ))
        })?;
        regions.push(manifest);
    }

    regions.sort_by(|a, b| a.name.cmp(&b.name));
    Ok(regions)
}

/// Loads `manifest.json` for a named region under `regions_dir`.
pub fn load_region_manifest(regions_dir: &Path, name: &str) -> CliResult<RegionManifest> {
    validate_region_name(name)?;
    let manifest_path = regions_dir.join(name).join(MANIFEST_FILE);
    if !manifest_path.is_file() {
        return Err(CliError::OfflineDataMissing(format!(
            "region '{name}' not found under '{}'",
            regions_dir.display()
        )));
    }
    let raw = fs::read_to_string(&manifest_path).map_err(|e| {
        CliError::FileError(format!(
            "failed to read manifest '{}': {e}",
            manifest_path.display()
        ))
    })?;
    serde_json::from_str(&raw).map_err(|e| {
        CliError::FileError(format!(
            "invalid manifest '{}': {e}",
            manifest_path.display()
        ))
    })
}

/// Finds an installed region with a road graph covering `bbox` (checking `preferred` first)
/// and loads its `RoadGraph` from `roads.bin`.
pub fn find_covering_region_graph(
    regions_dir: &Path,
    bbox: &BBox,
    preferred: Option<&str>,
) -> CliResult<Option<(RegionManifest, RoadGraph)>> {
    if let Some(pref_name) = preferred {
        validate_region_name(pref_name)?;
        if let Ok(manifest) = load_region_manifest(regions_dir, pref_name)
            && manifest.has_graph
            && manifest.bbox.contains_bbox(bbox)
        {
            let roads_path = regions_dir.join(&manifest.name).join(ROADS_BIN_FILE);
            if roads_path.is_file() {
                let graph = RoadGraph::load_from_file(&roads_path)?;
                return Ok(Some((manifest, graph)));
            }
        }
    }

    let mut candidates: Vec<RegionManifest> = list_regions(regions_dir)?
        .into_iter()
        .filter(|m| m.has_graph && m.bbox.contains_bbox(bbox))
        .collect();

    // Prefer the tightest covering region (smallest bbox area), tie-breaking by name.
    candidates.sort_by(|a, b| {
        let area_a = (a.bbox.east - a.bbox.west) * (a.bbox.north - a.bbox.south);
        let area_b = (b.bbox.east - b.bbox.west) * (b.bbox.north - b.bbox.south);
        area_a.total_cmp(&area_b).then_with(|| a.name.cmp(&b.name))
    });

    for manifest in candidates {
        let roads_path = regions_dir.join(&manifest.name).join(ROADS_BIN_FILE);
        if roads_path.is_file() {
            let graph = RoadGraph::load_from_file(&roads_path)?;
            return Ok(Some((manifest, graph)));
        }
    }

    Ok(None)
}

/// Returns detailed size and manifest information for a named region.
pub fn region_info(regions_dir: &Path, name: &str) -> CliResult<RegionInfo> {
    let manifest = load_region_manifest(regions_dir, name)?;
    let path = regions_dir.join(name);
    let dem_size_bytes = file_len_or_zero(&path.join(DEM_DB_FILE));
    let roads_size_bytes = file_len_or_zero(&path.join(ROADS_BIN_FILE));
    let total_size_bytes = dir_size_bytes(&path);
    Ok(RegionInfo {
        manifest,
        path,
        dem_size_bytes,
        roads_size_bytes,
        total_size_bytes,
    })
}

/// Removes an installed region directory from `regions_dir`.
pub fn remove_region(regions_dir: &Path, name: &str) -> CliResult<()> {
    validate_region_name(name)?;
    let region_dir = regions_dir.join(name);
    if !region_dir.exists() {
        return Err(CliError::OfflineDataMissing(format!(
            "region '{name}' does not exist"
        )));
    }
    fs::remove_dir_all(&region_dir).map_err(|e| {
        CliError::FileError(format!(
            "failed to remove region '{}': {e}",
            region_dir.display()
        ))
    })?;
    Ok(())
}

/// Verifies a region's manifest, `dem.sqlite` integrity & tile count, and `roads.bin` deserialization.
pub fn verify_region(regions_dir: &Path, name: &str) -> CliResult<RegionVerifyReport> {
    validate_region_name(name)?;
    let region_dir = regions_dir.join(name);
    let mut errors = Vec::new();

    if !region_dir.is_dir() {
        return Ok(RegionVerifyReport {
            name: name.to_owned(),
            valid: false,
            manifest_ok: false,
            dem_ok: None,
            dem_tile_count: None,
            roads_ok: None,
            graph_version: None,
            graph_nodes: None,
            graph_edges: None,
            errors: vec![format!(
                "region directory '{}' does not exist",
                region_dir.display()
            )],
        });
    }

    let manifest = match load_region_manifest(regions_dir, name) {
        Ok(m) => m,
        Err(e) => {
            return Ok(RegionVerifyReport {
                name: name.to_owned(),
                valid: false,
                manifest_ok: false,
                dem_ok: None,
                dem_tile_count: None,
                roads_ok: None,
                graph_version: None,
                graph_nodes: None,
                graph_edges: None,
                errors: vec![e.to_string()],
            });
        }
    };

    let mut dem_ok = None;
    let mut dem_tile_count = None;
    if manifest.has_dem {
        let db_path = region_dir.join(DEM_DB_FILE);
        if !db_path.is_file() {
            dem_ok = Some(false);
            errors.push("manifest declares has_dem=true but dem.sqlite is missing".to_owned());
        } else {
            match DemTileStore::open_read_only(&db_path) {
                Ok(store) => {
                    let integrity = store.integrity_check().unwrap_or(false);
                    let count = store.tile_count();
                    match count {
                        Ok(c) => {
                            dem_tile_count = Some(c);
                            if !integrity {
                                dem_ok = Some(false);
                                errors.push("dem.sqlite failed PRAGMA integrity_check".to_owned());
                            } else if manifest.dem_tile_count > 0 && c != manifest.dem_tile_count {
                                dem_ok = Some(false);
                                errors.push(format!(
                                    "dem.sqlite tile count ({c}) does not match manifest ({})",
                                    manifest.dem_tile_count
                                ));
                            } else {
                                dem_ok = Some(true);
                            }
                        }
                        Err(e) => {
                            dem_ok = Some(false);
                            errors.push(format!("failed to count dem.sqlite tiles: {e}"));
                        }
                    }
                }
                Err(e) => {
                    dem_ok = Some(false);
                    errors.push(format!("failed to open dem.sqlite: {e}"));
                }
            }
        }
    }

    let mut roads_ok = None;
    let mut graph_version = None;
    let mut graph_nodes = None;
    let mut graph_edges = None;
    if manifest.has_graph {
        let roads_path = region_dir.join(ROADS_BIN_FILE);
        if !roads_path.is_file() {
            roads_ok = Some(false);
            errors.push("manifest declares has_graph=true but roads.bin is missing".to_owned());
        } else {
            match RoadGraph::load_from_file(&roads_path) {
                Ok(g) => {
                    graph_version = Some(g.version);
                    graph_nodes = Some(g.nodes.len());
                    graph_edges = Some(g.edges.len());
                    if g.version != ROAD_GRAPH_VERSION {
                        roads_ok = Some(false);
                        errors.push(format!(
                            "unexpected road graph version {} (expected {})",
                            g.version, ROAD_GRAPH_VERSION
                        ));
                    } else {
                        roads_ok = Some(true);
                    }
                }
                Err(e) => {
                    roads_ok = Some(false);
                    errors.push(format!("failed to load roads.bin: {e}"));
                }
            }
        }
    }

    Ok(RegionVerifyReport {
        name: manifest.name,
        valid: errors.is_empty(),
        manifest_ok: true,
        dem_ok,
        dem_tile_count,
        roads_ok,
        graph_version,
        graph_nodes,
        graph_edges,
        errors,
    })
}

// ---------------------------------------------------------------------------
// OSM Way Tag Parsing & Graph Builder (shared by Overpass & PBF)
// ---------------------------------------------------------------------------

#[derive(Debug, Clone)]
struct ParsedWayMeta {
    access_flags: u16,
    oneway: bool,
    reverse: bool,
    highway: Option<String>,
    surface: Option<String>,
    sac_scale: Option<String>,
    mtb_scale: Option<String>,
}

fn is_routable_highway(hw: &str) -> bool {
    !matches!(
        hw,
        "proposed"
            | "construction"
            | "abandoned"
            | "razed"
            | "elevator"
            | "platform"
            | "bus_stop"
            | "rest_area"
            | "services"
            | "raceway"
            | "corridor"
            | "street_lamp"
            | "crossing"
            | "give_way"
            | "stop"
            | "turning_circle"
    )
}

fn is_routable_waterway(ww: &str) -> bool {
    matches!(
        ww,
        "river" | "canal" | "stream" | "fairway" | "tidal_channel"
    )
}

fn is_routable_railway(rw: &str) -> bool {
    matches!(
        rw,
        "rail"
            | "light_rail"
            | "narrow_gauge"
            | "tram"
            | "subway"
            | "monorail"
            | "funicular"
            | "preserved"
    )
}

fn is_yes_like(v: &str) -> bool {
    matches!(
        v,
        "yes" | "designated" | "permissive" | "official" | "destination" | "use_sidepath"
    )
}

fn is_no_like(v: &str) -> bool {
    matches!(v, "no" | "dismount" | "prohibited" | "none")
}

/// Parses OSM way tags into routing metadata, returning `None` if the way is not routable.
fn parse_way_tags<'a, I>(tags: I) -> Option<ParsedWayMeta>
where
    I: IntoIterator<Item = (&'a str, &'a str)>,
{
    let mut highway: Option<&str> = None;
    let mut waterway: Option<&str> = None;
    let mut railway: Option<&str> = None;
    let mut surface: Option<&str> = None;
    let mut sac_scale: Option<&str> = None;
    let mut mtb_scale: Option<&str> = None;
    let mut oneway_tag: Option<&str> = None;
    let mut junction: Option<&str> = None;

    let mut general_access: Option<&str> = None;
    let mut foot_access: Option<&str> = None;
    let mut bike_access: Option<&str> = None;
    let mut vehicle_access: Option<&str> = None;
    let mut motor_access: Option<&str> = None;
    let mut motorcycle_access: Option<&str> = None;
    let mut boat_access: Option<&str> = None;

    for (k, v) in tags {
        match k {
            "highway" => highway = Some(v),
            "waterway" => waterway = Some(v),
            "railway" => railway = Some(v),
            "surface" => surface = Some(v),
            "sac_scale" => sac_scale = Some(v),
            "mtb:scale" | "mtb_scale" => mtb_scale = Some(v),
            "oneway" => oneway_tag = Some(v),
            "junction" => junction = Some(v),
            "access" => general_access = Some(v),
            "foot" => foot_access = Some(v),
            "bicycle" => bike_access = Some(v),
            "vehicle" => vehicle_access = Some(v),
            "motor_vehicle" => motor_access = Some(v),
            "motorcycle" => motorcycle_access = Some(v),
            "boat" | "canoe" | "kayak" => boat_access = Some(v),
            _ => {}
        }
    }

    let mut flags: u16 = 0;

    if let Some(hw) = highway
        && is_routable_highway(hw)
    {
        flags |= match hw {
            "motorway" | "motorway_link" | "trunk" | "trunk_link" => access::MOTOR,
            "primary" | "primary_link" | "secondary" | "secondary_link" | "tertiary"
            | "tertiary_link" | "unclassified" | "residential" | "living_street" | "service"
            | "road" | "track" => access::FOOT | access::BIKE | access::MOTOR,
            "cycleway" => access::BIKE,
            "footway" | "pedestrian" | "steps" => access::FOOT,
            "path" | "bridleway" => access::FOOT | access::BIKE,
            _ => access::FOOT | access::BIKE,
        };
    }

    if let Some(ww) = waterway
        && is_routable_waterway(ww)
    {
        flags |= access::WATER;
    }

    if let Some(rw) = railway
        && is_routable_railway(rw)
    {
        flags |= access::RAIL;
    }

    if flags == 0 {
        return None;
    }

    // General access overrides
    if let Some(acc) = general_access {
        match acc {
            "private" | "customers" | "delivery" | "agricultural" | "forestry" => {
                flags |= access::PRIVATE;
            }
            "no" => {
                flags |= access::PRIVATE;
            }
            _ => {}
        }
    }

    // Vehicle-level overrides
    if let Some(v) = vehicle_access {
        if is_no_like(v) {
            flags &= !(access::BIKE | access::MOTOR);
        } else if v == "private" {
            flags |= access::PRIVATE;
        }
    }

    // Mode-specific overrides
    if let Some(v) = foot_access {
        if is_yes_like(v) {
            flags |= access::FOOT;
        } else if is_no_like(v) {
            flags &= !access::FOOT;
        }
    }
    if let Some(v) = bike_access {
        if is_yes_like(v) {
            flags |= access::BIKE;
        } else if is_no_like(v) {
            flags &= !access::BIKE;
        }
    }
    if let Some(v) = motor_access.or(motorcycle_access) {
        if is_yes_like(v) {
            flags |= access::MOTOR;
        } else if is_no_like(v) {
            flags &= !access::MOTOR;
        }
    }
    if let Some(v) = boat_access {
        if is_yes_like(v) {
            flags |= access::WATER;
        } else if is_no_like(v) {
            flags &= !access::WATER;
        }
    }

    // Oneway determination
    let implied_oneway = matches!(highway, Some("motorway" | "motorway_link"))
        || matches!(junction, Some("roundabout" | "circular"));
    let (oneway, reverse) = match oneway_tag {
        Some("yes" | "true" | "1") => (true, false),
        Some("-1" | "reverse") => (true, true),
        Some("no" | "false" | "0") => (false, false),
        _ => (implied_oneway, false),
    };

    Some(ParsedWayMeta {
        access_flags: flags,
        oneway,
        reverse,
        highway: highway.map(str::to_owned),
        surface: surface.map(str::to_owned),
        sac_scale: sac_scale.map(str::to_owned),
        mtb_scale: mtb_scale.map(str::to_owned),
    })
}

struct GraphBuilder {
    graph: RoadGraph,
    node_map: HashMap<i64, u32>,
    string_map: HashMap<String, u16>,
}

impl GraphBuilder {
    fn new(bbox: BBox) -> Self {
        Self {
            graph: RoadGraph::new(bbox),
            node_map: HashMap::new(),
            string_map: HashMap::new(),
        }
    }

    fn intern(&mut self, value: Option<&str>) -> Option<u16> {
        let s = value?;
        if s.is_empty() {
            return None;
        }
        if let Some(&idx) = self.string_map.get(s) {
            return Some(idx);
        }
        let idx = u16::try_from(self.graph.strings.len()).ok()?;
        let owned = s.to_owned();
        self.graph.strings.push(owned.clone());
        self.string_map.insert(owned, idx);
        Some(idx)
    }

    fn get_or_insert_node(&mut self, osm_id: i64, lat: f64, lon: f64) -> Option<u32> {
        if let Some(&idx) = self.node_map.get(&osm_id) {
            return Some(idx);
        }
        let idx = u32::try_from(self.graph.nodes.len()).ok()?;
        self.graph.nodes.push(RoadNode {
            id: osm_id,
            lat,
            lon,
        });
        self.node_map.insert(osm_id, idx);
        Some(idx)
    }

    fn add_way(
        &mut self,
        meta: &ParsedWayMeta,
        node_ids: &[i64],
        node_coords: &HashMap<i64, (f64, f64)>,
    ) {
        if node_ids.len() < 2 {
            return;
        }
        let hw = self.intern(meta.highway.as_deref());
        let surf = self.intern(meta.surface.as_deref());
        let sac = self.intern(meta.sac_scale.as_deref());
        let mtb = self.intern(meta.mtb_scale.as_deref());

        let ordered: Vec<i64> = if meta.reverse {
            node_ids.iter().copied().rev().collect()
        } else {
            node_ids.to_vec()
        };

        for pair in ordered.windows(2) {
            let (id_a, id_b) = (pair[0], pair[1]);
            if id_a == id_b {
                continue;
            }
            let (Some(&(lat_a, lon_a)), Some(&(lat_b, lon_b))) =
                (node_coords.get(&id_a), node_coords.get(&id_b))
            else {
                continue;
            };
            let (Some(idx_a), Some(idx_b)) = (
                self.get_or_insert_node(id_a, lat_a, lon_a),
                self.get_or_insert_node(id_b, lat_b, lon_b),
            ) else {
                continue;
            };
            let length_m = haversine_meters(
                LatLon {
                    lat: lat_a,
                    lon: lon_a,
                },
                LatLon {
                    lat: lat_b,
                    lon: lon_b,
                },
            ) as f32;

            self.graph.edges.push(RoadEdge {
                from: idx_a,
                to: idx_b,
                length_m,
                oneway: meta.oneway,
                highway: hw,
                surface: surf,
                sac_scale: sac,
                mtb_scale: mtb,
                access_flags: meta.access_flags,
            });
        }
    }

    fn finish(self) -> RoadGraph {
        self.graph
    }
}

/// Parses an Overpass API JSON response into a compact [`RoadGraph`].
pub fn parse_overpass_json_to_graph(json: &serde_json::Value, bbox: BBox) -> CliResult<RoadGraph> {
    let elements = json
        .get("elements")
        .and_then(|v| v.as_array())
        .ok_or_else(|| {
            CliError::InvalidInput("Overpass JSON response missing 'elements' array".to_owned())
        })?;

    let mut node_coords: HashMap<i64, (f64, f64)> = HashMap::new();
    for el in elements {
        if el.get("type").and_then(|v| v.as_str()) == Some("node")
            && let (Some(id), Some(lat), Some(lon)) = (
                el.get("id").and_then(|v| v.as_i64()),
                el.get("lat").and_then(|v| v.as_f64()),
                el.get("lon").and_then(|v| v.as_f64()),
            )
        {
            node_coords.insert(id, (lat, lon));
        }
    }

    let mut builder = GraphBuilder::new(bbox);
    for el in elements {
        if el.get("type").and_then(|v| v.as_str()) != Some("way") {
            continue;
        }
        let Some(tags_obj) = el.get("tags").and_then(|v| v.as_object()) else {
            continue;
        };
        let tag_pairs: Vec<(&str, &str)> = tags_obj
            .iter()
            .filter_map(|(k, v)| v.as_str().map(|s| (k.as_str(), s)))
            .collect();
        let Some(meta) = parse_way_tags(tag_pairs) else {
            continue;
        };
        let Some(nodes_arr) = el.get("nodes").and_then(|v| v.as_array()) else {
            continue;
        };
        let node_ids: Vec<i64> = nodes_arr.iter().filter_map(|v| v.as_i64()).collect();
        builder.add_way(&meta, &node_ids, &node_coords);
    }

    Ok(builder.finish())
}

/// Downloads all routable OSM ways (`highway`, `waterway`, `railway`) in `bbox` from Overpass
/// and builds a [`RoadGraph`].
pub fn fetch_overpass_road_graph(config: &Config, bbox: &BBox) -> CliResult<RoadGraph> {
    let query = format!(
        "[out:json];(way[\"highway\"]({s},{w},{n},{e});way[\"waterway\"]({s},{w},{n},{e});way[\"railway\"]({s},{w},{n},{e}););(._;>;);out body;",
        s = bbox.south,
        w = bbox.west,
        n = bbox.north,
        e = bbox.east,
    );

    let client = build_http_client(config)?;
    let resp = client
        .post(&config.overpass_url)
        .form(&[("data", query.as_str())])
        .send()
        .map_err(|e| CliError::Network(format!("Overpass request failed: {e}")))?;

    if !resp.status().is_success() {
        return Err(CliError::Network(format!(
            "Overpass request failed with HTTP {}",
            resp.status()
        )));
    }

    let json: serde_json::Value = resp
        .json()
        .map_err(|e| CliError::Network(format!("failed to parse Overpass JSON: {e}")))?;

    parse_overpass_json_to_graph(&json, *bbox)
}

/// Imports a local `.osm.pbf` file into a compact [`RoadGraph`] using a 2-pass scan.
///
/// Pass 1 collects routable ways and referenced node IDs; Pass 2 collects coordinates of
/// referenced nodes (optionally clipped to `clip_bbox`); Pass 3 assembles the compact graph.
pub fn import_pbf_road_graph(pbf_path: &Path, clip_bbox: Option<BBox>) -> CliResult<RoadGraph> {
    if !pbf_path.is_file() {
        return Err(CliError::FileError(format!(
            "PBF file not found: '{}'",
            pbf_path.display()
        )));
    }

    // Pass 1: collect routable ways + referenced node IDs
    let mut ways: Vec<(ParsedWayMeta, Vec<i64>)> = Vec::new();
    let mut needed_nodes: HashSet<i64> = HashSet::new();

    let reader1 = ElementReader::from_path(pbf_path).map_err(|e| {
        CliError::FileError(format!("failed to open PBF '{}': {e}", pbf_path.display()))
    })?;
    reader1
        .for_each(|element| {
            if let Element::Way(way) = element
                && let Some(meta) = parse_way_tags(way.tags())
            {
                let refs: Vec<i64> = way.refs().collect();
                if refs.len() >= 2 {
                    for &nid in &refs {
                        needed_nodes.insert(nid);
                    }
                    ways.push((meta, refs));
                }
            }
        })
        .map_err(|e| {
            CliError::FileError(format!(
                "failed reading ways from PBF '{}': {e}",
                pbf_path.display()
            ))
        })?;

    // Pass 2: collect coordinates for referenced nodes
    let mut node_coords: HashMap<i64, (f64, f64)> = HashMap::with_capacity(needed_nodes.len());
    let reader2 = ElementReader::from_path(pbf_path).map_err(|e| {
        CliError::FileError(format!(
            "failed to reopen PBF '{}': {e}",
            pbf_path.display()
        ))
    })?;
    reader2
        .for_each(|element| match element {
            Element::Node(node) => {
                let id = node.id();
                if needed_nodes.contains(&id) {
                    let lat = node.lat();
                    let lon = node.lon();
                    if clip_bbox.is_none_or(|b| b.contains(LatLon { lat, lon })) {
                        node_coords.insert(id, (lat, lon));
                    }
                }
            }
            Element::DenseNode(node) => {
                let id = node.id();
                if needed_nodes.contains(&id) {
                    let lat = node.lat();
                    let lon = node.lon();
                    if clip_bbox.is_none_or(|b| b.contains(LatLon { lat, lon })) {
                        node_coords.insert(id, (lat, lon));
                    }
                }
            }
            _ => {}
        })
        .map_err(|e| {
            CliError::FileError(format!(
                "failed reading nodes from PBF '{}': {e}",
                pbf_path.display()
            ))
        })?;

    // Pass 3: build compact RoadGraph
    let placeholder_bbox = clip_bbox.unwrap_or(BBox {
        west: 0.0,
        south: 0.0,
        east: 0.0,
        north: 0.0,
    });
    let mut builder = GraphBuilder::new(placeholder_bbox);
    for (meta, refs) in &ways {
        builder.add_way(meta, refs, &node_coords);
    }
    let mut graph = builder.finish();

    if clip_bbox.is_none() {
        let pts: Vec<LatLon> = graph.nodes.iter().map(|n| n.lat_lon()).collect();
        if let Some(computed) = BBox::from_points(&pts) {
            graph.bbox = computed;
        }
    }

    Ok(graph)
}

// ---------------------------------------------------------------------------
// Region Fetch / Update / Import Operations
// ---------------------------------------------------------------------------

fn build_http_client(config: &Config) -> CliResult<Client> {
    Client::builder()
        .timeout(Duration::from_secs(config.http_timeout_secs))
        .user_agent(&config.user_agent)
        .build()
        .map_err(|e| CliError::Network(format!("failed to build HTTP client: {e}")))
}

fn fetch_dem_tiles_into_db(
    config: &Config,
    bbox: &BBox,
    zoom: u8,
    db_path: &Path,
) -> CliResult<u64> {
    let tiles = bbox_to_tiles(bbox, zoom);
    let client = build_http_client(config)?;
    let fetched_at = Utc::now().to_rfc3339();

    type FetchedTile = (
        u8,
        u32,
        u32,
        Vec<u8>,
        Option<String>,
        Option<String>,
        String,
    );
    let results: CliResult<Vec<FetchedTile>> = tiles
        .par_iter()
        .map(|&(x, y)| {
            let url = render_dem_url(&config.dem_url, zoom, x, y);
            let resp = client
                .get(&url)
                .send()
                .map_err(|e| CliError::Network(format!("failed to fetch DEM tile {url}: {e}")))?;
            if !resp.status().is_success() {
                return Err(CliError::Network(format!(
                    "DEM tile request failed with HTTP {} for {url}",
                    resp.status()
                )));
            }
            let etag = resp
                .headers()
                .get(ETAG)
                .and_then(|v| v.to_str().ok())
                .map(str::to_owned);
            let last_modified = resp
                .headers()
                .get(LAST_MODIFIED)
                .and_then(|v| v.to_str().ok())
                .map(str::to_owned);
            let bytes = resp
                .bytes()
                .map_err(|e| CliError::Network(format!("failed to read DEM tile {url}: {e}")))?
                .to_vec();
            Ok((zoom, x, y, bytes, etag, last_modified, fetched_at.clone()))
        })
        .collect();

    let fetched_tiles = results?;
    let mut store = DemTileStore::open(db_path)?;
    store.put_tiles_batch(&fetched_tiles)?;
    store.tile_count()
}

/// Fetches a new offline region pack atomically into `<config.regions_dir()>/<name>/`.
pub fn fetch_region(
    config: &Config,
    name: &str,
    bbox: BBox,
    layers: RegionLayers,
    zoom: Option<u8>,
) -> CliResult<RegionManifest> {
    validate_region_name(name)?;
    if !layers.dem && !layers.roads {
        return Err(CliError::InvalidInput(
            "at least one of --dem or --roads must be enabled".to_owned(),
        ));
    }

    let regions_dir = config.regions_dir();
    fs::create_dir_all(&regions_dir)?;

    let staging_dir = regions_dir.join(format!(".{name}.tmp-{}", Uuid::new_v4()));
    fs::create_dir_all(&staging_dir)?;

    let result = (|| -> CliResult<RegionManifest> {
        let mut dem_zoom = None;
        let mut dem_tile_count = 0u64;
        if layers.dem {
            let z = zoom.unwrap_or(config.dem_zoom);
            dem_zoom = Some(z);
            dem_tile_count =
                fetch_dem_tiles_into_db(config, &bbox, z, &staging_dir.join(DEM_DB_FILE))?;
        }

        let mut graph_nodes = 0usize;
        let mut graph_edges = 0usize;
        if layers.roads {
            let graph = fetch_overpass_road_graph(config, &bbox)?;
            graph_nodes = graph.nodes.len();
            graph_edges = graph.edges.len();
            graph.save_to_file(&staging_dir.join(ROADS_BIN_FILE))?;
        }

        let source = if layers.roads {
            Some("overpass".to_owned())
        } else {
            Some("dem_only".to_owned())
        };

        let mut manifest = RegionManifest {
            name: name.to_owned(),
            bbox,
            has_dem: layers.dem,
            has_graph: layers.roads,
            dem_zoom,
            created_at: Utc::now().to_rfc3339(),
            updated_at: None,
            dem_tile_count,
            graph_nodes,
            graph_edges,
            source,
            size_bytes: 0,
        };
        write_manifest_file(&staging_dir.join(MANIFEST_FILE), &manifest)?;
        manifest.size_bytes = dir_size_bytes(&staging_dir);
        write_manifest_file(&staging_dir.join(MANIFEST_FILE), &manifest)?;

        commit_staging_dir(&staging_dir, &regions_dir.join(name))?;
        Ok(manifest)
    })();

    if result.is_err() {
        let _ = fs::remove_dir_all(&staging_dir);
    }
    result
}

/// Manually refreshes one or all installed regions.
///
/// Uses `If-None-Match` / `If-Modified-Since` for DEM tiles unless `force == true`.
/// Refreshes Overpass-sourced road graphs; skips PBF-imported road graphs with an explanation.
pub fn update_region(
    config: &Config,
    name: Option<&str>,
    all: bool,
    force: bool,
) -> CliResult<Vec<RegionUpdateReport>> {
    let regions_dir = config.regions_dir();
    let targets: Vec<RegionManifest> = if all {
        list_regions(&regions_dir)?
    } else if let Some(n) = name {
        vec![load_region_manifest(&regions_dir, n)?]
    } else {
        return Err(CliError::InvalidInput(
            "specify a region name or pass --all".to_owned(),
        ));
    };

    let client = build_http_client(config)?;
    let mut reports = Vec::with_capacity(targets.len());

    for mut manifest in targets {
        let region_dir = regions_dir.join(&manifest.name);
        let mut dem_tiles_checked = 0u64;
        let mut dem_tiles_updated = 0u64;
        let mut dem_tiles_unchanged = 0u64;

        if manifest.has_dem {
            let z = manifest.dem_zoom.unwrap_or(config.dem_zoom);
            let tiles = bbox_to_tiles(&manifest.bbox, z);
            let db_path = region_dir.join(DEM_DB_FILE);
            let mut store = DemTileStore::open(&db_path)?;

            // Pre-read validators from SQLite before parallel HTTP requests.
            let tile_validators: Vec<(u32, u32, Option<String>, Option<String>)> = tiles
                .into_iter()
                .map(|(x, y)| {
                    let (etag, lm) = if force {
                        (None, None)
                    } else {
                        store
                            .get_tile_validators(z, x, y)
                            .ok()
                            .flatten()
                            .unwrap_or((None, None))
                    };
                    (x, y, etag, lm)
                })
                .collect();

            dem_tiles_checked = tile_validators.len() as u64;
            let now = Utc::now().to_rfc3339();

            enum TileOutcome {
                Unchanged,
                Updated(
                    u8,
                    u32,
                    u32,
                    Vec<u8>,
                    Option<String>,
                    Option<String>,
                    String,
                ),
            }

            let outcomes: CliResult<Vec<TileOutcome>> = tile_validators
                .par_iter()
                .map(|(x, y, etag, lm)| {
                    let url = render_dem_url(&config.dem_url, z, *x, *y);
                    let mut req = client.get(&url);
                    if !force {
                        if let Some(e) = etag {
                            req = req.header(IF_NONE_MATCH, e);
                        }
                        if let Some(m) = lm {
                            req = req.header(IF_MODIFIED_SINCE, m);
                        }
                    }
                    let resp = req.send().map_err(|e| {
                        CliError::Network(format!("failed to check DEM tile {url}: {e}"))
                    })?;
                    if resp.status() == StatusCode::NOT_MODIFIED {
                        return Ok(TileOutcome::Unchanged);
                    }
                    if !resp.status().is_success() {
                        return Err(CliError::Network(format!(
                            "DEM tile update failed with HTTP {} for {url}",
                            resp.status()
                        )));
                    }
                    let new_etag = resp
                        .headers()
                        .get(ETAG)
                        .and_then(|v| v.to_str().ok())
                        .map(str::to_owned);
                    let new_lm = resp
                        .headers()
                        .get(LAST_MODIFIED)
                        .and_then(|v| v.to_str().ok())
                        .map(str::to_owned);
                    let bytes = resp
                        .bytes()
                        .map_err(|e| {
                            CliError::Network(format!("failed to read DEM tile {url}: {e}"))
                        })?
                        .to_vec();
                    Ok(TileOutcome::Updated(
                        z,
                        *x,
                        *y,
                        bytes,
                        new_etag,
                        new_lm,
                        now.clone(),
                    ))
                })
                .collect();

            let mut to_write = Vec::new();
            for outcome in outcomes? {
                match outcome {
                    TileOutcome::Unchanged => dem_tiles_unchanged += 1,
                    TileOutcome::Updated(z, x, y, bytes, etag, lm, ts) => {
                        dem_tiles_updated += 1;
                        to_write.push((z, x, y, bytes, etag, lm, ts));
                    }
                }
            }
            if !to_write.is_empty() {
                store.put_tiles_batch(&to_write)?;
            }
            manifest.dem_tile_count = store.tile_count()?;
        }

        let mut roads_updated = false;
        let mut roads_skipped_reason = None;
        if manifest.has_graph {
            if manifest.source.as_deref() == Some("pbf") {
                roads_skipped_reason = Some(
                    "road graph was imported from a local PBF file; re-import to refresh"
                        .to_owned(),
                );
            } else {
                let graph = fetch_overpass_road_graph(config, &manifest.bbox)?;
                let tmp_roads = region_dir.join(format!(".{ROADS_BIN_FILE}.tmp"));
                graph.save_to_file(&tmp_roads)?;
                fs::rename(&tmp_roads, region_dir.join(ROADS_BIN_FILE))?;
                manifest.graph_nodes = graph.nodes.len();
                manifest.graph_edges = graph.edges.len();
                roads_updated = true;
            }
        }

        let updated_at = Utc::now().to_rfc3339();
        manifest.updated_at = Some(updated_at.clone());
        manifest.size_bytes = dir_size_bytes(&region_dir);
        let tmp_manifest = region_dir.join(format!(".{MANIFEST_FILE}.tmp"));
        write_manifest_file(&tmp_manifest, &manifest)?;
        fs::rename(&tmp_manifest, region_dir.join(MANIFEST_FILE))?;

        reports.push(RegionUpdateReport {
            name: manifest.name,
            dem_tiles_checked,
            dem_tiles_updated,
            dem_tiles_unchanged,
            roads_updated,
            roads_skipped_reason,
            updated_at,
        });
    }

    Ok(reports)
}

/// Imports a local `.osm.pbf` file into a named offline region, optionally also fetching DEM tiles.
pub fn import_region(
    config: &Config,
    name: &str,
    pbf_path: &Path,
    bbox: Option<BBox>,
    also_fetch_dem: bool,
    zoom: Option<u8>,
) -> CliResult<RegionManifest> {
    validate_region_name(name)?;
    let graph = import_pbf_road_graph(pbf_path, bbox)?;
    let region_bbox = bbox.unwrap_or(graph.bbox);

    let regions_dir = config.regions_dir();
    fs::create_dir_all(&regions_dir)?;

    let staging_dir = regions_dir.join(format!(".{name}.tmp-{}", Uuid::new_v4()));
    fs::create_dir_all(&staging_dir)?;

    let result = (|| -> CliResult<RegionManifest> {
        graph.save_to_file(&staging_dir.join(ROADS_BIN_FILE))?;

        let mut dem_zoom = None;
        let mut dem_tile_count = 0u64;
        if also_fetch_dem {
            let z = zoom.unwrap_or(config.dem_zoom);
            dem_zoom = Some(z);
            dem_tile_count =
                fetch_dem_tiles_into_db(config, &region_bbox, z, &staging_dir.join(DEM_DB_FILE))?;
        }

        let mut manifest = RegionManifest {
            name: name.to_owned(),
            bbox: region_bbox,
            has_dem: also_fetch_dem,
            has_graph: true,
            dem_zoom,
            created_at: Utc::now().to_rfc3339(),
            updated_at: None,
            dem_tile_count,
            graph_nodes: graph.nodes.len(),
            graph_edges: graph.edges.len(),
            source: Some("pbf".to_owned()),
            size_bytes: 0,
        };
        write_manifest_file(&staging_dir.join(MANIFEST_FILE), &manifest)?;
        manifest.size_bytes = dir_size_bytes(&staging_dir);
        write_manifest_file(&staging_dir.join(MANIFEST_FILE), &manifest)?;

        commit_staging_dir(&staging_dir, &regions_dir.join(name))?;
        Ok(manifest)
    })();

    if result.is_err() {
        let _ = fs::remove_dir_all(&staging_dir);
    }
    result
}

// ---------------------------------------------------------------------------
// Filesystem Helpers
// ---------------------------------------------------------------------------

fn write_manifest_file(path: &Path, manifest: &RegionManifest) -> CliResult<()> {
    let raw = serde_json::to_string_pretty(manifest)
        .map_err(|e| CliError::General(format!("failed to serialize manifest: {e}")))?;
    fs::write(path, raw).map_err(|e| {
        CliError::FileError(format!(
            "failed to write manifest '{}': {e}",
            path.display()
        ))
    })
}

fn commit_staging_dir(staging: &Path, target: &Path) -> CliResult<()> {
    if target.exists() {
        fs::remove_dir_all(target).map_err(|e| {
            CliError::FileError(format!(
                "failed to replace existing region '{}': {e}",
                target.display()
            ))
        })?;
    }
    fs::rename(staging, target).map_err(|e| {
        CliError::FileError(format!(
            "failed to commit region '{}': {e}",
            target.display()
        ))
    })
}

fn file_len_or_zero(path: &Path) -> u64 {
    fs::metadata(path).map(|m| m.len()).unwrap_or(0)
}

fn dir_size_bytes(dir: &Path) -> u64 {
    let Ok(entries) = fs::read_dir(dir) else {
        return 0;
    };
    let mut total = 0u64;
    for entry in entries.flatten() {
        let p = entry.path();
        if p.is_file() {
            total += file_len_or_zero(&p);
        }
    }
    total
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dem::DemTileStore;
    use crate::types::RoutingProfile;
    use serde_json::json;

    #[test]
    fn test_validate_region_name() {
        assert!(validate_region_name("alps-ch").is_ok());
        assert!(validate_region_name("region_01").is_ok());
        assert!(validate_region_name("A1").is_ok());

        assert!(validate_region_name("").is_err());
        assert!(validate_region_name("../etc").is_err());
        assert!(validate_region_name("a/b").is_err());
        assert!(validate_region_name("a\\b").is_err());
        assert!(validate_region_name(".hidden").is_err());
        assert!(validate_region_name("has space").is_err());
        assert!(validate_region_name(&"a".repeat(129)).is_err());
    }

    #[test]
    fn test_parse_overpass_json_to_graph_all_modes_and_tags() {
        let bbox = BBox::new(6.60, 46.50, 6.65, 46.55).unwrap();
        let overpass = json!({
            "elements": [
                { "type": "node", "id": 1, "lat": 46.5100, "lon": 6.6100 },
                { "type": "node", "id": 2, "lat": 46.5100, "lon": 6.6200 },
                { "type": "node", "id": 3, "lat": 46.5200, "lon": 6.6200 },
                { "type": "node", "id": 4, "lat": 46.5250, "lon": 6.6250 },
                { "type": "node", "id": 5, "lat": 46.5300, "lon": 6.6300 },
                { "type": "node", "id": 6, "lat": 46.5350, "lon": 6.6350 },
                // Residential bidirectional with surface
                {
                    "type": "way",
                    "id": 100,
                    "nodes": [1, 2],
                    "tags": {
                        "highway": "residential",
                        "surface": "asphalt"
                    }
                },
                // Private mountain trail with sac_scale and mtb:scale, reverse oneway
                {
                    "type": "way",
                    "id": 101,
                    "nodes": [2, 3],
                    "tags": {
                        "highway": "path",
                        "access": "private",
                        "sac_scale": "mountain_hiking",
                        "mtb:scale": "2",
                        "oneway": "-1",
                        "bicycle": "yes"
                    }
                },
                // Footway explicitly disallowing bikes
                {
                    "type": "way",
                    "id": 102,
                    "nodes": [3, 4],
                    "tags": {
                        "highway": "footway",
                        "bicycle": "no"
                    }
                },
                // Waterway river
                {
                    "type": "way",
                    "id": 103,
                    "nodes": [4, 5],
                    "tags": {
                        "waterway": "river"
                    }
                },
                // Railway rail
                {
                    "type": "way",
                    "id": 104,
                    "nodes": [5, 6],
                    "tags": {
                        "railway": "rail"
                    }
                },
                // Non-routable construction way (must be skipped)
                {
                    "type": "way",
                    "id": 105,
                    "nodes": [1, 6],
                    "tags": {
                        "highway": "construction"
                    }
                }
            ]
        });

        let g = parse_overpass_json_to_graph(&overpass, bbox).unwrap();
        assert_eq!(g.version, ROAD_GRAPH_VERSION);
        assert_eq!(g.nodes.len(), 6);
        assert_eq!(g.edges.len(), 5);

        // Edge 0: residential asphalt, bidirectional, foot|bike|motor
        let e0 = &g.edges[0];
        assert!(!e0.oneway);
        assert!(e0.length_m > 700.0 && e0.length_m < 850.0);
        assert_eq!(g.resolve_string(e0.highway), Some("residential"));
        assert_eq!(g.resolve_string(e0.surface), Some("asphalt"));
        assert!(g.edge_allows(e0, RoutingProfile::Foot, false));
        assert!(g.edge_allows(e0, RoutingProfile::Bike, false));
        assert!(g.edge_allows(e0, RoutingProfile::Motorcycle, false));

        // Edge 1: reverse oneway (3 -> 2), PRIVATE, sac_scale, mtb:scale
        let e1 = &g.edges[1];
        assert!(e1.oneway);
        assert_eq!(g.nodes[e1.from as usize].id, 3);
        assert_eq!(g.nodes[e1.to as usize].id, 2);
        assert_eq!(g.resolve_string(e1.sac_scale), Some("mountain_hiking"));
        assert_eq!(g.resolve_string(e1.mtb_scale), Some("2"));
        assert!(!g.edge_allows(e1, RoutingProfile::Foot, false));
        assert!(g.edge_allows(e1, RoutingProfile::Foot, true));
        assert!(g.edge_allows(e1, RoutingProfile::MountainBike, true));
        assert!(!g.edge_allows(e1, RoutingProfile::Motorcycle, true));

        // Edge 2: footway with bicycle=no
        let e2 = &g.edges[2];
        assert!(g.edge_allows(e2, RoutingProfile::Foot, false));
        assert!(!g.edge_allows(e2, RoutingProfile::Bike, false));

        // Edge 3: waterway river
        let e3 = &g.edges[3];
        assert!(g.edge_allows(e3, RoutingProfile::Water, false));
        assert!(!g.edge_allows(e3, RoutingProfile::Foot, false));

        // Edge 4: railway rail
        let e4 = &g.edges[4];
        assert!(g.edge_allows(e4, RoutingProfile::Railway, false));
        assert!(!g.edge_allows(e4, RoutingProfile::Bike, false));
    }

    #[test]
    fn test_region_crud_verify_and_covering_graph() {
        let dir = tempfile::tempdir().unwrap();
        let regions_dir = dir.path().join("regions");
        assert!(list_regions(&regions_dir).unwrap().is_empty());

        // Populate a valid region "lausanne"
        let rdir = regions_dir.join("lausanne");
        fs::create_dir_all(&rdir).unwrap();

        let bbox = BBox::new(6.50, 46.45, 6.75, 46.60).unwrap();
        let mut graph = RoadGraph::new(bbox);
        graph.nodes.push(RoadNode {
            id: 1,
            lat: 46.51,
            lon: 6.61,
        });
        graph.nodes.push(RoadNode {
            id: 2,
            lat: 46.52,
            lon: 6.62,
        });
        let hw_res = graph.intern_string("residential");
        graph.edges.push(RoadEdge {
            from: 0,
            to: 1,
            length_m: 1300.0,
            oneway: false,
            highway: hw_res,
            surface: None,
            sac_scale: None,
            mtb_scale: None,
            access_flags: access::FOOT | access::BIKE | access::MOTOR,
        });
        graph.save_to_file(&rdir.join(ROADS_BIN_FILE)).unwrap();

        let store = DemTileStore::open(&rdir.join(DEM_DB_FILE)).unwrap();
        store
            .put_tile(
                12,
                2123,
                1448,
                b"dummy-tile",
                None,
                None,
                "2026-01-01T00:00:00Z",
            )
            .unwrap();
        drop(store);

        let manifest = RegionManifest {
            name: "lausanne".to_owned(),
            bbox,
            has_dem: true,
            has_graph: true,
            dem_zoom: Some(12),
            created_at: "2026-01-01T00:00:00Z".to_owned(),
            updated_at: None,
            dem_tile_count: 1,
            graph_nodes: 2,
            graph_edges: 1,
            source: Some("overpass".to_owned()),
            size_bytes: 0,
        };
        write_manifest_file(&rdir.join(MANIFEST_FILE), &manifest).unwrap();

        // list_regions
        let listed = list_regions(&regions_dir).unwrap();
        assert_eq!(listed.len(), 1);
        assert_eq!(listed[0].name, "lausanne");

        // region_info
        let info = region_info(&regions_dir, "lausanne").unwrap();
        assert_eq!(info.manifest.name, "lausanne");
        assert!(info.dem_size_bytes > 0);
        assert!(info.roads_size_bytes > 0);
        assert!(info.total_size_bytes >= info.dem_size_bytes + info.roads_size_bytes);

        // verify_region (valid)
        let report = verify_region(&regions_dir, "lausanne").unwrap();
        assert!(report.valid, "errors: {:?}", report.errors);
        assert!(report.manifest_ok);
        assert_eq!(report.dem_ok, Some(true));
        assert_eq!(report.dem_tile_count, Some(1));
        assert_eq!(report.roads_ok, Some(true));
        assert_eq!(report.graph_nodes, Some(2));
        assert_eq!(report.graph_edges, Some(1));

        // find_covering_region_graph
        let inner = BBox::new(6.55, 46.48, 6.70, 46.55).unwrap();
        let found = find_covering_region_graph(&regions_dir, &inner, None).unwrap();
        assert!(found.is_some());
        let (found_manifest, found_graph) = found.unwrap();
        assert_eq!(found_manifest.name, "lausanne");
        assert_eq!(found_graph.edges.len(), 1);

        let outside = BBox::new(2.0, 48.0, 2.5, 49.0).unwrap();
        assert!(
            find_covering_region_graph(&regions_dir, &outside, None)
                .unwrap()
                .is_none()
        );

        // Corrupt roads.bin and verify_region detects it
        fs::write(rdir.join(ROADS_BIN_FILE), b"corrupt-bytes").unwrap();
        let bad_report = verify_region(&regions_dir, "lausanne").unwrap();
        assert!(!bad_report.valid);
        assert_eq!(bad_report.roads_ok, Some(false));

        // remove_region
        remove_region(&regions_dir, "lausanne").unwrap();
        assert!(list_regions(&regions_dir).unwrap().is_empty());
        assert!(remove_region(&regions_dir, "lausanne").is_err());

        // Path traversal rejected
        assert!(load_region_manifest(&regions_dir, "../escape").is_err());
        assert!(remove_region(&regions_dir, "../escape").is_err());
    }

    #[test]
    fn test_manifest_backwards_compat_deserialization() {
        let minimal = json!({
            "name": "legacy-pack",
            "bbox": { "west": 6.5, "south": 46.4, "east": 6.8, "north": 46.7 },
            "has_dem": true,
            "has_graph": false,
            "dem_zoom": 12,
            "created_at": "2026-01-01T00:00:00Z"
        });
        let m: RegionManifest = serde_json::from_value(minimal).unwrap();
        assert_eq!(m.name, "legacy-pack");
        assert!(m.has_dem);
        assert!(!m.has_graph);
        assert_eq!(m.dem_zoom, Some(12));
        assert_eq!(m.dem_tile_count, 0);
        assert_eq!(m.updated_at, None);
    }

    #[test]
    fn test_fetch_and_update_region_conditional_etag() {
        use std::io::{Read, Write};
        use std::net::TcpListener;
        use std::thread;

        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let addr = listener.local_addr().unwrap();

        // Expect 3 requests total: 1) fetch_region (200), 2) update force=false (304), 3) update force=true (200)
        let handle = thread::spawn(move || {
            for _ in 0..3 {
                if let Ok((mut stream, _)) = listener.accept() {
                    let mut buf = [0u8; 2048];
                    let n = stream.read(&mut buf).unwrap_or(0);
                    let req = String::from_utf8_lossy(&buf[..n]);
                    let has_inm = req.lines().any(|l| {
                        l.to_ascii_lowercase().starts_with("if-none-match:") && l.contains("\"v1\"")
                    });
                    if has_inm {
                        let resp = "HTTP/1.1 304 Not Modified\r\nETag: \"v1\"\r\nConnection: close\r\n\r\n";
                        let _ = stream.write_all(resp.as_bytes());
                    } else {
                        let body = b"fake-webp-bytes";
                        let resp = format!(
                            "HTTP/1.1 200 OK\r\nETag: \"v1\"\r\nContent-Length: {}\r\nConnection: close\r\n\r\n",
                            body.len()
                        );
                        let _ = stream.write_all(resp.as_bytes());
                        let _ = stream.write_all(body);
                    }
                }
            }
        });

        let dir = tempfile::tempdir().unwrap();
        let cfg = Config {
            data_dir: dir.path().to_path_buf(),
            dem_url: format!("http://{addr}/tiles/{{z}}/{{x}}/{{y}}.webp"),
            dem_zoom: 12,
            ..Default::default()
        };

        // Tiny bbox covering exactly 1 tile at zoom 12
        let bbox = BBox::new(6.632, 46.519, 6.633, 46.520).unwrap();
        let manifest = fetch_region(
            &cfg,
            "tiny-dem",
            bbox,
            RegionLayers {
                dem: true,
                roads: false,
            },
            Some(12),
        )
        .unwrap();
        assert_eq!(manifest.dem_tile_count, 1);
        assert!(manifest.has_dem);
        assert!(!manifest.has_graph);
        assert!(manifest.size_bytes > 0);

        // Conditional update: server returns 304 Not Modified
        let reports = update_region(&cfg, Some("tiny-dem"), false, false).unwrap();
        assert_eq!(reports.len(), 1);
        assert_eq!(reports[0].dem_tiles_checked, 1);
        assert_eq!(reports[0].dem_tiles_unchanged, 1);
        assert_eq!(reports[0].dem_tiles_updated, 0);

        // Forced update: ignores ETag and re-downloads tile
        let forced = update_region(&cfg, Some("tiny-dem"), false, true).unwrap();
        assert_eq!(forced[0].dem_tiles_checked, 1);
        assert_eq!(forced[0].dem_tiles_updated, 1);
        assert_eq!(forced[0].dem_tiles_unchanged, 0);

        handle.join().unwrap();

        let verify = verify_region(&cfg.regions_dir(), "tiny-dem").unwrap();
        assert!(verify.valid, "errors: {:?}", verify.errors);
        assert_eq!(verify.dem_tile_count, Some(1));
    }
}
