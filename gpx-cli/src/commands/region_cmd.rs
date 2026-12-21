//! `region` subcommand: manage named offline region packs (DEM SQLite + compact OSM RoadGraph).

use std::path::PathBuf;

use clap::{Args, Subcommand};
use serde::Serialize;

use crate::commands::io::{bbox_from_engine_bounds, load_single_file};
use crate::config::Config;
use crate::output::{OutputMode, print_result};
use crate::region::{
    RegionLayers, fetch_region, import_region, list_regions, region_info, remove_region,
    update_region, verify_region,
};
use crate::types::{BBox, CliError, CliResult, LatLon};

#[derive(Debug, Args)]
pub struct RegionArgs {
    #[command(subcommand)]
    pub action: RegionAction,
}

#[derive(Debug, Subcommand)]
pub enum RegionAction {
    /// Download and build a named offline region pack (DEM tiles and/or OSM road graph).
    Fetch {
        /// Region name (alphanumeric, `-`, `_`).
        name: String,

        /// Bounding box `west,south,east,north`.
        #[arg(long, conflicts_with_all = ["from_gpx", "center"])]
        bbox: Option<BBox>,

        /// Derive bounding box from a GPX file (optionally expanded by `--buffer`).
        #[arg(long, conflicts_with_all = ["bbox", "center"])]
        from_gpx: Option<String>,

        /// Buffer distance around `--from-gpx` bbox (e.g. `3km`, `500m`, default `1km`).
        #[arg(long)]
        buffer: Option<String>,

        /// Center coordinate `lat,lon` (must be paired with `--radius`).
        #[arg(long, requires = "radius", conflicts_with_all = ["bbox", "from_gpx"])]
        center: Option<LatLon>,

        /// Radius around `--center` (e.g. `10km`, `2500m`).
        #[arg(long, requires = "center")]
        radius: Option<String>,

        /// Comma-separated data layers to fetch (`dem`, `roads`, or `dem,roads`).
        #[arg(long, default_value = "dem,roads")]
        layers: String,

        /// DEM tile zoom level (defaults to `config.dem_zoom`, typically 12).
        #[arg(long)]
        zoom: Option<u8>,
    },

    /// Manually refresh one or all installed offline regions (uses HTTP ETag/Last-Modified).
    Update {
        /// Region name to update (omit when using `--all`).
        name: Option<String>,

        /// Update all installed regions.
        #[arg(long)]
        all: bool,

        /// Force re-download of all DEM tiles ignoring cached ETag/Last-Modified.
        #[arg(long)]
        force: bool,
    },

    /// Import an offline OSM `.osm.pbf` file into a named region (optionally fetching DEM tiles).
    Import {
        /// Region name (alphanumeric, `-`, `_`).
        name: String,

        /// Path to local `.osm.pbf` extract.
        #[arg(long)]
        pbf: PathBuf,

        /// Optional clip bounding box `west,south,east,north`.
        #[arg(long)]
        bbox: Option<BBox>,

        /// Also download DEM tiles for the imported region's bounding box.
        #[arg(long)]
        fetch_dem: bool,

        /// DEM tile zoom level (defaults to `config.dem_zoom`).
        #[arg(long)]
        zoom: Option<u8>,
    },

    /// List all installed offline regions.
    List,

    /// Show detailed metadata and disk usage for a region.
    Info {
        /// Region name.
        name: String,
    },

    /// Delete an installed offline region from disk.
    Remove {
        /// Region name.
        name: String,
    },

    /// Verify integrity of a region's manifest, SQLite DEM store, and `roads.bin` graph.
    Verify {
        /// Region name.
        name: String,
    },
}

/// Parses a human-readable distance string (`"3km"`, `"500m"`, `"1.5km"`, `"2000"`) into meters.
pub fn parse_distance_meters(raw: &str) -> CliResult<f64> {
    let s = raw.trim().to_ascii_lowercase();
    if s.is_empty() {
        return Err(CliError::InvalidInput("empty distance value".to_owned()));
    }
    let (num_str, mult) = if let Some(prefix) = s.strip_suffix("km") {
        (prefix.trim(), 1000.0)
    } else if let Some(prefix) = s.strip_suffix('m') {
        (prefix.trim(), 1.0)
    } else {
        (s.as_str(), 1.0)
    };
    let val: f64 = num_str
        .parse()
        .map_err(|_| CliError::InvalidInput(format!("invalid distance '{raw}'")))?;
    if !val.is_finite() || val < 0.0 {
        return Err(CliError::InvalidInput(format!(
            "distance must be a non-negative finite number, got '{raw}'"
        )));
    }
    Ok(val * mult)
}

fn parse_layers(raw: &str) -> CliResult<RegionLayers> {
    let mut dem = false;
    let mut roads = false;
    for token in raw.split(',').map(str::trim).filter(|s| !s.is_empty()) {
        match token.to_ascii_lowercase().as_str() {
            "dem" => dem = true,
            "roads" | "road" | "graph" | "osm" => roads = true,
            other => {
                return Err(CliError::InvalidInput(format!(
                    "unknown region layer '{other}' (expected 'dem' and/or 'roads')"
                )));
            }
        }
    }
    if !dem && !roads {
        return Err(CliError::InvalidInput(
            "at least one layer ('dem' or 'roads') must be selected".to_owned(),
        ));
    }
    Ok(RegionLayers { dem, roads })
}

#[derive(Serialize)]
struct RegionRemoveReport {
    removed: String,
}

pub fn run_region(args: RegionArgs, config: &Config, output: OutputMode) -> CliResult<()> {
    let regions_dir = config.regions_dir();
    match args.action {
        RegionAction::Fetch {
            name,
            bbox,
            from_gpx,
            buffer,
            center,
            radius,
            layers,
            zoom,
        } => {
            let resolved_bbox = if let Some(b) = bbox {
                b
            } else if let Some(gpx_path) = from_gpx {
                let (engine, _file_id) = load_single_file(&gpx_path)?;
                let b = bbox_from_engine_bounds(&engine.statistics().global.bounds).ok_or_else(
                    || CliError::InvalidInput("GPX file has no valid bounding box".to_owned()),
                )?;
                let buf_m = match buffer.as_deref() {
                    Some(raw) => parse_distance_meters(raw)?,
                    None => 1000.0,
                };
                b.expand_meters(buf_m)
            } else if let Some(c) = center {
                let rad_raw = radius.ok_or_else(|| {
                    CliError::InvalidInput("--center requires --radius".to_owned())
                })?;
                let rad_m = parse_distance_meters(&rad_raw)?;
                BBox::new(c.lon, c.lat, c.lon, c.lat)?.expand_meters(rad_m)
            } else {
                return Err(CliError::InvalidInput(
                    "region fetch requires one of --bbox, --from-gpx, or --center + --radius"
                        .to_owned(),
                ));
            };

            let parsed_layers = parse_layers(&layers)?;
            let manifest = fetch_region(config, &name, resolved_bbox, parsed_layers, zoom)?;
            print_result(output, &manifest, || {
                format!(
                    "region '{}' fetched: bbox={} dem={} ({} tiles) roads={} ({} nodes, {} edges)",
                    manifest.name,
                    manifest.bbox,
                    manifest.has_dem,
                    manifest.dem_tile_count,
                    manifest.has_graph,
                    manifest.graph_nodes,
                    manifest.graph_edges
                )
            })
        }
        RegionAction::Update { name, all, force } => {
            let reports = update_region(config, name.as_deref(), all, force)?;
            print_result(output, &reports, || {
                if reports.is_empty() {
                    "no regions updated".to_owned()
                } else {
                    reports
                        .iter()
                        .map(|r| {
                            format!(
                                "{}: dem updated {}/{} (unchanged {}), roads_updated={}",
                                r.name,
                                r.dem_tiles_updated,
                                r.dem_tiles_checked,
                                r.dem_tiles_unchanged,
                                r.roads_updated
                            )
                        })
                        .collect::<Vec<_>>()
                        .join("\n")
                }
            })
        }
        RegionAction::Import {
            name,
            pbf,
            bbox,
            fetch_dem,
            zoom,
        } => {
            let manifest = import_region(config, &name, &pbf, bbox, fetch_dem, zoom)?;
            print_result(output, &manifest, || {
                format!(
                    "region '{}' imported: bbox={} nodes={} edges={} dem={}",
                    manifest.name,
                    manifest.bbox,
                    manifest.graph_nodes,
                    manifest.graph_edges,
                    manifest.has_dem
                )
            })
        }
        RegionAction::List => {
            let regions = list_regions(&regions_dir)?;
            print_result(output, &regions, || {
                if regions.is_empty() {
                    "no offline regions installed".to_owned()
                } else {
                    regions
                        .iter()
                        .map(|r| {
                            format!(
                                "{}  bbox={}  dem={}  roads={}  size={} B",
                                r.name, r.bbox, r.has_dem, r.has_graph, r.size_bytes
                            )
                        })
                        .collect::<Vec<_>>()
                        .join("\n")
                }
            })
        }
        RegionAction::Info { name } => {
            let info = region_info(&regions_dir, &name)?;
            print_result(output, &info, || {
                format!(
                    "region: {}\npath: {}\nbbox: {}\ndem: {} ({} tiles, {} bytes)\nroads: {} ({} nodes, {} edges, {} bytes)\ntotal: {} bytes",
                    info.manifest.name,
                    info.path.display(),
                    info.manifest.bbox,
                    info.manifest.has_dem,
                    info.manifest.dem_tile_count,
                    info.dem_size_bytes,
                    info.manifest.has_graph,
                    info.manifest.graph_nodes,
                    info.manifest.graph_edges,
                    info.roads_size_bytes,
                    info.total_size_bytes
                )
            })
        }
        RegionAction::Remove { name } => {
            remove_region(&regions_dir, &name)?;
            let report = RegionRemoveReport {
                removed: name.clone(),
            };
            print_result(output, &report, || format!("removed region '{name}'"))
        }
        RegionAction::Verify { name } => {
            let report = verify_region(&regions_dir, &name)?;
            print_result(output, &report, || {
                format!(
                    "region '{}': valid={} manifest_ok={} dem_ok={:?} roads_ok={:?}",
                    report.name, report.valid, report.manifest_ok, report.dem_ok, report.roads_ok
                )
            })
        }
    }
}
