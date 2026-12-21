//! Digital Elevation Model (DEM) provider interface (Terrarium WebP/PNG tiles, MBTiles, online cache).
//!
//! Stub module — full implementation provided by Wave 2.

use crate::types::{CliError, CliResult, LatLon};

/// Abstraction over elevation data sources (offline MBTiles, online tile cache, etc.).
pub trait DemProvider {
    /// Returns elevation in meters at `(lat, lon)`.
    fn elevation(&self, lat: f64, lon: f64) -> CliResult<f64>;

    /// Batch elevation lookup for a slice of coordinates.
    fn elevations(&self, coords: &[LatLon]) -> CliResult<Vec<f64>> {
        coords.iter().map(|c| self.elevation(c.lat, c.lon)).collect()
    }
}

/// Placeholder no-op provider until Wave 2 implements the full Terrarium DEM engine.
pub struct StubDemProvider;

impl DemProvider for StubDemProvider {
    fn elevation(&self, _lat: f64, _lon: f64) -> CliResult<f64> {
        Err(CliError::OfflineDataMissing(
            "DEM provider not yet implemented".to_owned(),
        ))
    }
}
