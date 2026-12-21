//! HMM Viterbi map matching (offline RoadGraph & online Overpass corridor / remote API).
//!
//! Stub module — full implementation provided by Wave 2.

use serde::{Deserialize, Serialize};

use crate::config::Config;
use crate::types::{CliError, CliResult, DataMode, GapStrategy, LatLon, RoutedPath, RoutingProfile};

/// Options controlling map matching behavior.
#[derive(Debug, Clone)]
pub struct MatchOptions {
    pub profile: RoutingProfile,
    pub mode: DataMode,
    pub gap_strategy: GapStrategy,
    pub gps_accuracy_m: f64,
    pub search_radius_m: f64,
    pub allow_private: bool,
    pub region: Option<String>,
}

impl Default for MatchOptions {
    fn default() -> Self {
        Self {
            profile: RoutingProfile::Foot,
            mode: DataMode::Auto,
            gap_strategy: GapStrategy::Keep,
            gps_accuracy_m: 15.0,
            search_radius_m: 50.0,
            allow_private: false,
            region: None,
        }
    }
}

/// Diagnostic summary returned alongside a matched path.
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct MatchReport {
    pub input_points: usize,
    pub matched_points: usize,
    pub unmatched_points: usize,
    pub mean_error_m: f64,
}

/// Map-matches a sequence of GPS observations onto the road/trail network.
pub fn match_trace(
    _config: &Config,
    _points: &[LatLon],
    _options: &MatchOptions,
) -> CliResult<(RoutedPath, MatchReport)> {
    Err(CliError::Routing(
        "map matching engine not yet implemented".to_owned(),
    ))
}
