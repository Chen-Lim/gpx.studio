//! Canonical shared types, coordinate conventions, and semantic CLI errors.

use std::collections::HashMap;
use std::fmt;
use std::str::FromStr;

use clap::ValueEnum;
use gpx_engine::LngLat;
use gpx_engine::api::dto::{RouteAttributes, RouteCategory};
use serde::{Deserialize, Serialize};
use serde_json::Value;
use thiserror::Error;

/// Semantic exit codes returned by `gpx-cli`.
pub mod exit_code {
    pub const OK: i32 = 0;
    pub const GENERAL: i32 = 1;
    pub const INVALID_INPUT: i32 = 2;
    pub const FILE_IO: i32 = 3;
    pub const OFFLINE_DATA_MISSING: i32 = 4;
    pub const NETWORK: i32 = 5;
    pub const ROUTING: i32 = 6;
}

/// Top-level CLI error with semantic exit codes.
#[derive(Debug, Error)]
pub enum CliError {
    #[error("{0}")]
    General(String),

    #[error("invalid input: {0}")]
    InvalidInput(String),

    #[error("I/O error: {0}")]
    Io(#[from] std::io::Error),

    #[error("file error: {0}")]
    FileError(String),

    #[error("offline data missing: {0}")]
    OfflineDataMissing(String),

    #[error("network error: {0}")]
    Network(String),

    #[error("routing/matching error: {0}")]
    Routing(String),

    /// A command finished with a structured failure payload (for example a batch
    /// that processed some files and then exited 1).
    #[error("{message}")]
    Failed { message: String, details: Value },
}

impl CliError {
    /// Returns the semantic process exit code for this error.
    pub fn exit_code(&self) -> i32 {
        match self {
            CliError::General(_) => exit_code::GENERAL,
            CliError::InvalidInput(_) => exit_code::INVALID_INPUT,
            CliError::Io(_) | CliError::FileError(_) => exit_code::FILE_IO,
            CliError::OfflineDataMissing(_) => exit_code::OFFLINE_DATA_MISSING,
            CliError::Network(_) => exit_code::NETWORK,
            CliError::Routing(_) => exit_code::ROUTING,
            CliError::Failed { .. } => exit_code::GENERAL,
        }
    }

    /// Returns a stable machine-readable error code string for JSON output.
    pub fn code(&self) -> &'static str {
        match self {
            CliError::General(_) => "general_error",
            CliError::InvalidInput(_) => "invalid_input",
            CliError::Io(_) | CliError::FileError(_) => "file_error",
            CliError::OfflineDataMissing(_) => "offline_data_missing",
            CliError::Network(_) => "network_error",
            CliError::Routing(_) => "routing_error",
            CliError::Failed { .. } => "general_error",
        }
    }

    /// Optional structured payload attached to a failed command.
    pub fn details(&self) -> Option<&Value> {
        match self {
            CliError::Failed { details, .. } => Some(details),
            _ => None,
        }
    }
}

pub type CliResult<T> = Result<T, CliError>;

/// Geographic point in WGS84 degrees (`lat`, `lon`).
///
/// JSON serialization uses named fields `{ "lat": ..., "lon": ... }`.
/// CLI string parsing (`FromStr`) expects `"lat,lon"`.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct LatLon {
    pub lat: f64,
    pub lon: f64,
}

impl LatLon {
    pub fn new(lat: f64, lon: f64) -> CliResult<Self> {
        if !lat.is_finite() || !(-90.0..=90.0).contains(&lat) {
            return Err(CliError::InvalidInput(format!(
                "latitude {lat} out of range [-90, 90]"
            )));
        }
        if !lon.is_finite() || !(-180.0..=180.0).contains(&lon) {
            return Err(CliError::InvalidInput(format!(
                "longitude {lon} out of range [-180, 180]"
            )));
        }
        Ok(Self { lat, lon })
    }

    /// Converts to `gpx_engine::LngLat` (note: `gpx-engine` uses `lng`, `lat`).
    pub fn to_lng_lat(self) -> LngLat {
        LngLat {
            lng: self.lon,
            lat: self.lat,
        }
    }

    /// Constructs from `gpx_engine::LngLat`.
    pub fn from_lng_lat(c: LngLat) -> Self {
        Self {
            lat: c.lat,
            lon: c.lng,
        }
    }
}

impl fmt::Display for LatLon {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{},{}", self.lat, self.lon)
    }
}

impl FromStr for LatLon {
    type Err = CliError;

    fn from_str(s: &str) -> Result<Self, Self::Err> {
        let mut parts = s.split(',');
        let lat_str = parts
            .next()
            .ok_or_else(|| CliError::InvalidInput(format!("expected 'lat,lon', got '{s}'")))?;
        let lon_str = parts
            .next()
            .ok_or_else(|| CliError::InvalidInput(format!("expected 'lat,lon', got '{s}'")))?;
        if parts.next().is_some() {
            return Err(CliError::InvalidInput(format!(
                "expected 'lat,lon' with 2 values, got '{s}'"
            )));
        }
        let lat: f64 = lat_str
            .trim()
            .parse()
            .map_err(|_| CliError::InvalidInput(format!("invalid latitude '{lat_str}'")))?;
        let lon: f64 = lon_str
            .trim()
            .parse()
            .map_err(|_| CliError::InvalidInput(format!("invalid longitude '{lon_str}'")))?;
        Self::new(lat, lon)
    }
}

/// Geographic bounding box in GIS/GDAL order (`west, south, east, north`).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct BBox {
    pub west: f64,
    pub south: f64,
    pub east: f64,
    pub north: f64,
}

impl BBox {
    pub fn new(west: f64, south: f64, east: f64, north: f64) -> CliResult<Self> {
        if !west.is_finite() || !(-180.0..=180.0).contains(&west) {
            return Err(CliError::InvalidInput(format!(
                "west {west} out of range [-180, 180]"
            )));
        }
        if !east.is_finite() || !(-180.0..=180.0).contains(&east) {
            return Err(CliError::InvalidInput(format!(
                "east {east} out of range [-180, 180]"
            )));
        }
        if !south.is_finite() || !(-90.0..=90.0).contains(&south) {
            return Err(CliError::InvalidInput(format!(
                "south {south} out of range [-90, 90]"
            )));
        }
        if !north.is_finite() || !(-90.0..=90.0).contains(&north) {
            return Err(CliError::InvalidInput(format!(
                "north {north} out of range [-90, 90]"
            )));
        }
        if west > east {
            return Err(CliError::InvalidInput(format!(
                "west ({west}) must be <= east ({east})"
            )));
        }
        if south > north {
            return Err(CliError::InvalidInput(format!(
                "south ({south}) must be <= north ({north})"
            )));
        }
        Ok(Self {
            west,
            south,
            east,
            north,
        })
    }

    pub fn contains(&self, p: LatLon) -> bool {
        p.lon >= self.west && p.lon <= self.east && p.lat >= self.south && p.lat <= self.north
    }

    pub fn contains_bbox(&self, other: &BBox) -> bool {
        self.west <= other.west
            && self.east >= other.east
            && self.south <= other.south
            && self.north >= other.north
    }

    pub fn intersects(&self, other: &BBox) -> bool {
        self.west <= other.east
            && self.east >= other.west
            && self.south <= other.north
            && self.north >= other.south
    }

    /// Expands this bounding box on all sides by approximately `meters`.
    pub fn expand_meters(&self, meters: f64) -> Self {
        let meters = meters.max(0.0);
        let mid_lat_rad = ((self.south + self.north) * 0.5).to_radians();
        let dlat = meters / 111_320.0;
        let dlon = meters / (111_320.0 * mid_lat_rad.cos().abs().max(0.01));
        Self {
            west: (self.west - dlon).max(-180.0),
            south: (self.south - dlat).max(-90.0),
            east: (self.east + dlon).min(180.0),
            north: (self.north + dlat).min(90.0),
        }
    }

    /// Computes the tightest bounding box enclosing `points`, or `None` if empty.
    pub fn from_points(points: &[LatLon]) -> Option<Self> {
        let first = points.first()?;
        let mut west = first.lon;
        let mut east = first.lon;
        let mut south = first.lat;
        let mut north = first.lat;
        for p in &points[1..] {
            if p.lon < west {
                west = p.lon;
            }
            if p.lon > east {
                east = p.lon;
            }
            if p.lat < south {
                south = p.lat;
            }
            if p.lat > north {
                north = p.lat;
            }
        }
        Some(Self {
            west,
            south,
            east,
            north,
        })
    }
}

impl fmt::Display for BBox {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "{},{},{},{}",
            self.west, self.south, self.east, self.north
        )
    }
}

impl FromStr for BBox {
    type Err = CliError;

    fn from_str(s: &str) -> Result<Self, Self::Err> {
        let parts: Vec<&str> = s.split(',').collect();
        if parts.len() != 4 {
            return Err(CliError::InvalidInput(format!(
                "expected 'west,south,east,north' (4 values), got '{s}'"
            )));
        }
        let parse = |raw: &str, name: &str| -> CliResult<f64> {
            raw.trim()
                .parse::<f64>()
                .map_err(|_| CliError::InvalidInput(format!("invalid {name} '{raw}'")))
        };
        let west = parse(parts[0], "west")?;
        let south = parse(parts[1], "south")?;
        let east = parse(parts[2], "east")?;
        let north = parse(parts[3], "north")?;
        Self::new(west, south, east, north)
    }
}

/// Supported routing / map-matching activity profiles.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default, ValueEnum, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum RoutingProfile {
    #[default]
    Foot,
    Bike,
    RacingBike,
    GravelBike,
    MountainBike,
    Motorcycle,
    Water,
    Railway,
}

impl RoutingProfile {
    /// GraphHopper profile name, if this profile is served by GraphHopper.
    pub fn graphhopper_profile(self) -> Option<&'static str> {
        match self {
            RoutingProfile::Foot => Some("foot"),
            RoutingProfile::Bike => Some("bike"),
            RoutingProfile::RacingBike => Some("racingbike"),
            RoutingProfile::GravelBike => Some("gravelbike"),
            RoutingProfile::MountainBike => Some("mtb"),
            RoutingProfile::Motorcycle => Some("motorbike"),
            RoutingProfile::Water | RoutingProfile::Railway => None,
        }
    }

    /// BRouter profile name, if this profile is served by BRouter.
    pub fn brouter_profile(self) -> Option<&'static str> {
        match self {
            RoutingProfile::Water => Some("river"),
            RoutingProfile::Railway => Some("rail"),
            _ => None,
        }
    }

    /// Whether online routing uses BRouter instead of GraphHopper.
    pub fn is_brouter(self) -> bool {
        self.brouter_profile().is_some()
    }

    /// Canonical snake_case identifier.
    pub fn as_str(self) -> &'static str {
        match self {
            RoutingProfile::Foot => "foot",
            RoutingProfile::Bike => "bike",
            RoutingProfile::RacingBike => "racing_bike",
            RoutingProfile::GravelBike => "gravel_bike",
            RoutingProfile::MountainBike => "mountain_bike",
            RoutingProfile::Motorcycle => "motorcycle",
            RoutingProfile::Water => "water",
            RoutingProfile::Railway => "railway",
        }
    }
}

/// Controls whether data (DEM tiles, road graphs, routing, matching) is sourced locally or online.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, ValueEnum, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum DataMode {
    #[default]
    Auto,
    Offline,
    Online,
}

/// Strategy for handling unmatched GPS gaps during map matching.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, ValueEnum, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum GapStrategy {
    #[default]
    Keep,
    Route,
    Strict,
}

/// OpenStreetMap road/trail attributes associated with a trackpoint or graph edge.
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct OsmAttributes {
    #[serde(skip_serializing_if = "Option::is_none")]
    pub surface: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub highway: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub sac_scale: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub mtb_scale: Option<String>,
}

/// A routed or map-matched polyline with per-point coordinates, elevations, and OSM attributes.
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct RoutedPath {
    pub lng: Vec<f64>,
    pub lat: Vec<f64>,
    pub ele: Vec<f64>,
    pub surface: Vec<Option<String>>,
    pub highway: Vec<Option<String>>,
    pub sac_scale: Vec<Option<String>>,
    pub mtb_scale: Vec<Option<String>>,
}

impl RoutedPath {
    pub fn len(&self) -> usize {
        self.lat.len()
    }

    pub fn is_empty(&self) -> bool {
        self.lat.is_empty()
    }

    /// Run-length encodes the per-point OSM attributes into `gpx-engine`'s `RouteAttributes` DTO.
    pub fn to_route_attributes(&self) -> RouteAttributes {
        RouteAttributes {
            surface: encode_route_category(&self.surface),
            highway: encode_route_category(&self.highway),
            sac_scale: encode_route_category(&self.sac_scale),
            mtb_scale: encode_route_category(&self.mtb_scale),
        }
    }
}

/// Encodes per-point optional category strings into run-length encoded `RouteCategory` intervals
/// matching `gpx-engine`'s convention (0 = unknown, `1 + index` into `names`).
pub fn encode_route_category(items: &[Option<String>]) -> RouteCategory {
    let mut names: Vec<String> = Vec::new();
    let mut name_to_code: HashMap<&str, u8> = HashMap::new();
    let mut starts: Vec<u32> = Vec::new();
    let mut values: Vec<u8> = Vec::new();

    for (idx, item) in items.iter().enumerate() {
        let code: u8 = match item.as_deref() {
            Some(s) if !s.is_empty() => {
                if let Some(&c) = name_to_code.get(s) {
                    c
                } else if names.len() < (u8::MAX as usize) {
                    names.push(s.to_owned());
                    let c = names.len() as u8; // 1-based
                    name_to_code.insert(s, c);
                    c
                } else {
                    0
                }
            }
            _ => 0,
        };

        if values.last().copied() != Some(code) {
            starts.push(idx as u32);
            values.push(code);
        }
    }

    if names.is_empty() {
        return RouteCategory::default();
    }

    RouteCategory {
        starts,
        values,
        names,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_latlon_parse_and_validate() {
        let p: LatLon = "46.5197, 6.6323".parse().unwrap();
        assert_eq!(p.lat, 46.5197);
        assert_eq!(p.lon, 6.6323);
        assert_eq!(p.to_string(), "46.5197,6.6323");

        assert!("91.0,0.0".parse::<LatLon>().is_err());
        assert!("0.0,181.0".parse::<LatLon>().is_err());
        assert!("46.5".parse::<LatLon>().is_err());
        assert!("46.5,6.6,1.0".parse::<LatLon>().is_err());
        assert!("nan,6.6".parse::<LatLon>().is_err());
    }

    #[test]
    fn test_bbox_parse_contains_and_expand() {
        let b: BBox = "6.5,46.4,6.8,46.7".parse().unwrap();
        assert!(b.contains(LatLon {
            lat: 46.5,
            lon: 6.6
        }));
        assert!(!b.contains(LatLon {
            lat: 47.0,
            lon: 6.6
        }));

        let inner = BBox::new(6.55, 46.45, 6.75, 46.65).unwrap();
        assert!(b.contains_bbox(&inner));
        assert!(!inner.contains_bbox(&b));

        let expanded = b.expand_meters(1000.0);
        assert!(expanded.contains_bbox(&b));
        assert!(expanded.north > b.north);
        assert!(expanded.west < b.west);

        assert!("7.0,46.0,6.0,47.0".parse::<BBox>().is_err());
        assert!("6.0,47.0,7.0,46.0".parse::<BBox>().is_err());
        assert!("6.0,46.0,7.0".parse::<BBox>().is_err());

        let pts = [
            LatLon {
                lat: 46.4,
                lon: 6.5,
            },
            LatLon {
                lat: 46.7,
                lon: 6.8,
            },
        ];
        assert_eq!(BBox::from_points(&pts), Some(b));
        assert_eq!(BBox::from_points(&[]), None);
    }

    #[test]
    fn test_routing_profile_mappings() {
        assert_eq!(RoutingProfile::Foot.graphhopper_profile(), Some("foot"));
        assert_eq!(
            RoutingProfile::MountainBike.graphhopper_profile(),
            Some("mtb")
        );
        assert_eq!(RoutingProfile::Water.brouter_profile(), Some("river"));
        assert_eq!(RoutingProfile::Railway.brouter_profile(), Some("rail"));
        assert!(RoutingProfile::Water.is_brouter());
        assert!(!RoutingProfile::Bike.is_brouter());
    }

    #[test]
    fn test_routed_path_to_route_attributes() {
        let path = RoutedPath {
            lng: vec![6.6, 6.61, 6.62, 6.63],
            lat: vec![46.5, 46.51, 46.52, 46.53],
            ele: vec![500.0, 510.0, 520.0, 530.0],
            surface: vec![
                Some("asphalt".into()),
                Some("asphalt".into()),
                None,
                Some("gravel".into()),
            ],
            highway: vec![None, None, None, None],
            sac_scale: vec![None; 4],
            mtb_scale: vec![None; 4],
        };
        let attrs = path.to_route_attributes();
        assert_eq!(attrs.surface.names, vec!["asphalt", "gravel"]);
        assert_eq!(attrs.surface.starts, vec![0, 2, 3]);
        assert_eq!(attrs.surface.values, vec![1, 0, 2]);
        assert!(attrs.highway.starts.is_empty());
        assert!(attrs.highway.values.is_empty());
        assert!(attrs.highway.names.is_empty());
    }
}
