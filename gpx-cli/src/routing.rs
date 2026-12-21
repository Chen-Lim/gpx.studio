//! Online (GraphHopper / BRouter) and offline (local RoadGraph A*) routing.
//!
//! Stub module — full implementation provided by Wave 2.

use crate::config::Config;
use crate::types::{CliError, CliResult, DataMode, LatLon, RoutedPath, RoutingProfile};

/// Parameters for a point-to-point or multi-waypoint routing request.
#[derive(Debug, Clone)]
pub struct RouteRequest {
    pub waypoints: Vec<LatLon>,
    pub profile: RoutingProfile,
    pub mode: DataMode,
    pub allow_private: bool,
    pub region: Option<String>,
}

/// Computes a routed path between `req.waypoints`.
pub fn compute_route(_config: &Config, _req: &RouteRequest) -> CliResult<RoutedPath> {
    Err(CliError::Routing(
        "routing engine not yet implemented".to_owned(),
    ))
}
