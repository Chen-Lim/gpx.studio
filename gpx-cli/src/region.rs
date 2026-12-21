//! Offline region pack management (manifest, OSM PBF -> RoadGraph, DEM MBTiles).
//!
//! Stub module — full implementation provided by Wave 2.

use std::path::Path;

use serde::{Deserialize, Serialize};

use crate::types::{BBox, CliResult};

/// Metadata manifest persisted per offline region (`manifest.json`).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct RegionManifest {
    pub name: String,
    pub bbox: BBox,
    pub has_dem: bool,
    pub has_graph: bool,
    pub dem_zoom: Option<u8>,
    pub created_at: String,
}

/// Lists installed offline regions under `regions_dir`.
pub fn list_regions(_regions_dir: &Path) -> CliResult<Vec<RegionManifest>> {
    Ok(Vec::new())
}
