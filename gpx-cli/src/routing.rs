//! Dual-mode routing engine: offline pure-Rust A* on `RoadGraph`, online GraphHopper & BRouter
//! (exact parity with `gpx.studio`), and straight-line interpolation (`--no-routing`).

use std::cmp::Ordering;
use std::collections::BinaryHeap;
use std::fs;
use std::path::{Path, PathBuf};
use std::time::Duration;

use reqwest::blocking::Client;
use serde_json::{Value, json};

use crate::config::Config;
use crate::dem::DemProvider;
use crate::graph::{EdgeProjection, RoadGraph, haversine_meters};
use crate::region::RegionManifest;
use crate::types::{
    BBox, CliError, CliResult, DataMode, LatLon, OsmAttributes, RoutedPath, RoutingProfile,
};

/// Default maximum snapping radius (meters) when snapping waypoints to an offline `RoadGraph`.
pub const DEFAULT_SNAP_RADIUS_M: f64 = 500.0;

/// Default spacing (meters) for straight-line interpolation (`--no-routing`), matching `gpx.studio`.
pub const DEFAULT_STRAIGHT_LINE_STEP_M: f64 = 50.0;

/// Minimum coordinate separation (degrees) below which consecutive points are treated as identical.
const COORD_EPS_DEG: f64 = 1e-7;

/// Tolerance (degrees) for matching BRouter `messages` microdegree endpoints to GeoJSON coordinates.
const BROUTER_COORD_MATCH_DEG: f64 = 1e-5;

/// Parameters for a point-to-point or multi-waypoint routing request.
#[derive(Debug, Clone, Default)]
pub struct RouteRequest {
    pub waypoints: Vec<LatLon>,
    pub profile: RoutingProfile,
    pub mode: DataMode,
    pub allow_private: bool,
    pub region: Option<String>,
    pub no_routing: bool,
}

impl RouteRequest {
    /// Creates a new `RouteRequest` with default `Auto` mode and routing enabled.
    pub fn new(waypoints: Vec<LatLon>, profile: RoutingProfile) -> Self {
        Self {
            waypoints,
            profile,
            ..Self::default()
        }
    }
}

/// Computes a routed path between `req.waypoints` using the configured [`DataMode`].
///
/// - When `req.no_routing` is `true`, performs straight-line interpolation (50 m step, elevation `0.0`).
/// - In `Offline` or `Auto` mode, searches `config.regions_dir()` for a matching installed region
///   (`req.region` if specified, otherwise any region with `has_graph == true` whose bounding box
///   contains all waypoints) and runs local A* routing on `roads.bin`.
/// - In `Online` mode (or `Auto` fallback when no offline region matches), queries GraphHopper or
///   BRouter over HTTPS in memory without disk caching.
pub fn compute_route(config: &Config, req: &RouteRequest) -> CliResult<RoutedPath> {
    if req.waypoints.len() < 2 {
        return Err(CliError::InvalidInput(
            "at least 2 waypoints are required for routing".to_owned(),
        ));
    }

    if req.no_routing {
        return Ok(interpolate_straight_line(
            &req.waypoints,
            DEFAULT_STRAIGHT_LINE_STEP_M,
        ));
    }

    let waypoints_bbox = BBox::from_points(&req.waypoints)
        .ok_or_else(|| CliError::InvalidInput("waypoints list is empty".to_owned()))?;

    if matches!(req.mode, DataMode::Offline | DataMode::Auto) {
        let regions_dir = config.regions_dir();
        if let Some(roads_path) =
            find_offline_graph_path(&regions_dir, req.region.as_deref(), &waypoints_bbox)
        {
            let graph = RoadGraph::load_from_file(&roads_path)?;
            return route_on_graph(
                &graph,
                &req.waypoints,
                req.profile,
                req.allow_private,
                DEFAULT_SNAP_RADIUS_M,
            );
        }

        if req.mode == DataMode::Offline {
            let detail = match req.region.as_deref() {
                Some(name) => format!(
                    "offline region '{name}' with road graph not found in '{}'",
                    regions_dir.display()
                ),
                None => format!(
                    "no installed offline region with road graph covers bbox {waypoints_bbox} in '{}'",
                    regions_dir.display()
                ),
            };
            return Err(CliError::OfflineDataMissing(detail));
        }
    }

    route_online(config, &req.waypoints, req.profile, req.allow_private)
}

/// Locates an installed region's `roads.bin` under `regions_dir`.
fn find_offline_graph_path(
    regions_dir: &Path,
    region_name: Option<&str>,
    waypoints_bbox: &BBox,
) -> Option<PathBuf> {
    if let Some(name) = region_name {
        let dir = regions_dir.join(name);
        let manifest_path = dir.join("manifest.json");
        let roads_path = dir.join("roads.bin");
        if let Ok(raw) = fs::read_to_string(&manifest_path)
            && let Ok(manifest) = serde_json::from_str::<RegionManifest>(&raw)
            && manifest.has_graph
            && roads_path.is_file()
        {
            return Some(roads_path);
        }
        return None;
    }

    let entries = fs::read_dir(regions_dir).ok()?;
    let mut candidates: Vec<(f64, String, PathBuf)> = Vec::new();

    for entry in entries.flatten() {
        let dir = entry.path();
        if !dir.is_dir() {
            continue;
        }
        let manifest_path = dir.join("manifest.json");
        let roads_path = dir.join("roads.bin");
        if !roads_path.is_file() {
            continue;
        }
        let Ok(raw) = fs::read_to_string(&manifest_path) else {
            continue;
        };
        let Ok(manifest) = serde_json::from_str::<RegionManifest>(&raw) else {
            continue;
        };
        if manifest.has_graph && manifest.bbox.contains_bbox(waypoints_bbox) {
            let area = (manifest.bbox.east - manifest.bbox.west).max(0.0)
                * (manifest.bbox.north - manifest.bbox.south).max(0.0);
            candidates.push((area, manifest.name, roads_path));
        }
    }

    candidates.sort_by(|a, b| a.0.total_cmp(&b.0).then_with(|| a.1.cmp(&b.1)));
    candidates.into_iter().next().map(|(_, _, path)| path)
}

// ---------------------------------------------------------------------------
// Local Pure-Rust Offline A* Router
// ---------------------------------------------------------------------------

/// Lower bound on `RoadGraph::edge_cost` multiplier for admissible A* heuristic scaling.
fn min_cost_factor(profile: RoutingProfile) -> f64 {
    let factor = match profile {
        RoutingProfile::Foot => 0.9,
        RoutingProfile::Bike => 0.85,
        RoutingProfile::RacingBike => 0.95,
        RoutingProfile::GravelBike => 0.9025,
        RoutingProfile::MountainBike => 0.765,
        RoutingProfile::Motorcycle => 0.8,
        RoutingProfile::Water | RoutingProfile::Railway => 1.0,
    };
    // Small safety margin against f32 rounding in `edge.length_m`.
    factor * 0.999
}

#[derive(Debug, Clone, Copy)]
struct AStarState {
    node: u32,
    g: f64,
    f: f64,
}

impl PartialEq for AStarState {
    fn eq(&self, other: &Self) -> bool {
        self.f.to_bits() == other.f.to_bits() && self.node == other.node
    }
}

impl Eq for AStarState {}

impl Ord for AStarState {
    fn cmp(&self, other: &Self) -> Ordering {
        // Reverse order for min-heap behavior in BinaryHeap.
        other
            .f
            .total_cmp(&self.f)
            .then_with(|| other.g.total_cmp(&self.g))
            .then_with(|| other.node.cmp(&self.node))
    }
}

impl PartialOrd for AStarState {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

#[derive(Debug, Clone, Copy)]
enum GoalPredecessor {
    None,
    DirectSameEdge,
    FromNode(u32),
}

/// Routes a sequence of waypoints on a local [`RoadGraph`] using A* shortest-path search.
///
/// Each waypoint is snapped to the nearest allowed edge within `max_snap_radius_m` meters
/// (handling both exact node snaps and mid-edge projections). Returned elevations are initialized
/// to `0.0` for subsequent DEM calibration, and OSM edge attributes (`surface`, `highway`,
/// `sac_scale`, `mtb_scale`) are carried along every traversed segment.
pub fn route_on_graph(
    graph: &RoadGraph,
    waypoints: &[LatLon],
    profile: RoutingProfile,
    allow_private: bool,
    max_snap_radius_m: f64,
) -> CliResult<RoutedPath> {
    if waypoints.len() < 2 {
        return Err(CliError::InvalidInput(
            "at least 2 waypoints are required for routing".to_owned(),
        ));
    }
    if graph.nodes.is_empty() || graph.edges.is_empty() {
        return Err(CliError::Routing("road graph is empty".to_owned()));
    }

    let rtree = graph.build_spatial_index();
    let adj = graph.build_adjacency();

    let mut snaps: Vec<EdgeProjection> = Vec::with_capacity(waypoints.len());
    for (idx, &wp) in waypoints.iter().enumerate() {
        let candidates = graph.nearest_edges(&rtree, wp, max_snap_radius_m);
        let best = candidates.into_iter().find(|proj| {
            graph
                .edges
                .get(proj.edge_idx as usize)
                .is_some_and(|e| graph.edge_allows(e, profile, allow_private))
        });

        match best {
            Some(proj) => snaps.push(proj),
            None => {
                return Err(CliError::Routing(format!(
                    "cannot snap waypoint {idx} ({}, {}) to any allowed road within {max_snap_radius_m:.0}m for profile '{}'",
                    wp.lat,
                    wp.lon,
                    profile.as_str()
                )));
            }
        }
    }

    let mut result = RoutedPath::default();

    for leg_idx in 0..(snaps.len() - 1) {
        let leg = route_leg_astar(
            graph,
            &adj,
            snaps[leg_idx],
            snaps[leg_idx + 1],
            profile,
            allow_private,
            leg_idx,
        )?;
        append_leg(&mut result, &leg);
    }

    Ok(result)
}

/// Runs A* for a single leg between two edge projections.
fn route_leg_astar(
    graph: &RoadGraph,
    adj: &[Vec<u32>],
    start: EdgeProjection,
    end: EdgeProjection,
    profile: RoutingProfile,
    allow_private: bool,
    leg_idx: usize,
) -> CliResult<RoutedPath> {
    let n_nodes = graph.nodes.len();
    let goal_id = n_nodes as u32;
    let h_scale = min_cost_factor(profile);
    let heuristic = |node: u32| -> f64 {
        haversine_meters(graph.nodes[node as usize].lat_lon(), end.projected) * h_scale
    };

    let s_edge = &graph.edges[start.edge_idx as usize];
    let s_cost = graph
        .edge_cost(s_edge, profile, allow_private)
        .ok_or_else(|| CliError::Routing("start edge is not allowed for profile".to_owned()))?;

    let e_edge = &graph.edges[end.edge_idx as usize];
    let e_cost = graph
        .edge_cost(e_edge, profile, allow_private)
        .ok_or_else(|| CliError::Routing("end edge is not allowed for profile".to_owned()))?;

    let mut dist = vec![f64::INFINITY; n_nodes];
    let mut prev_node = vec![u32::MAX; n_nodes];
    let mut prev_edge = vec![u32::MAX; n_nodes];
    let mut goal_dist = f64::INFINITY;
    let mut goal_pred = GoalPredecessor::None;

    let mut heap = BinaryHeap::new();

    // Direct traversal on the same edge (if direction is permitted).
    if start.edge_idx == end.edge_idx && (end.t >= start.t || !s_edge.oneway) {
        let direct_cost = (end.t - start.t).abs() * s_cost;
        goal_dist = direct_cost;
        goal_pred = GoalPredecessor::DirectSameEdge;
        heap.push(AStarState {
            node: goal_id,
            g: direct_cost,
            f: direct_cost,
        });
    }

    // Seed initial graph nodes reachable from `start` along `s_edge`.
    let mut seed_node = |node: u32, cost: f64| {
        let idx = node as usize;
        if cost < dist[idx] {
            dist[idx] = cost;
            prev_node[idx] = u32::MAX;
            prev_edge[idx] = start.edge_idx;
            heap.push(AStarState {
                node,
                g: cost,
                f: cost + heuristic(node),
            });
        }
    };

    // Always allowed to proceed forward to `s_edge.to`.
    seed_node(s_edge.to, (1.0 - start.t).max(0.0) * s_cost);
    // Allowed to proceed backward to `s_edge.from` if bidirectional, or if snapped exactly at `from`.
    if !s_edge.oneway || start.t <= 1e-9 {
        seed_node(s_edge.from, start.t.max(0.0) * s_cost);
    }

    while let Some(state) = heap.pop() {
        if state.node == goal_id {
            if state.g <= goal_dist + 1e-12 {
                return Ok(reconstruct_leg(
                    graph, start, end, &prev_node, &prev_edge, goal_pred,
                ));
            }
            continue;
        }

        let u = state.node;
        if state.g > dist[u as usize] + 1e-12 {
            continue;
        }

        // Check if `u` can directly enter the target edge to reach `end.projected`.
        if u == e_edge.from {
            let cand = state.g + end.t.max(0.0) * e_cost;
            if cand < goal_dist {
                goal_dist = cand;
                goal_pred = GoalPredecessor::FromNode(u);
                heap.push(AStarState {
                    node: goal_id,
                    g: cand,
                    f: cand,
                });
            }
        }
        if u == e_edge.to && (!e_edge.oneway || end.t >= 1.0 - 1e-9) {
            let cand = state.g + (1.0 - end.t).max(0.0) * e_cost;
            if cand < goal_dist {
                goal_dist = cand;
                goal_pred = GoalPredecessor::FromNode(u);
                heap.push(AStarState {
                    node: goal_id,
                    g: cand,
                    f: cand,
                });
            }
        }

        // Relax outgoing graph edges from `u`.
        for &edge_idx in &adj[u as usize] {
            let edge = &graph.edges[edge_idx as usize];
            let Some(cost) = graph.edge_cost(edge, profile, allow_private) else {
                continue;
            };
            let v = edge.other_node(u);
            let next_g = state.g + cost;
            if next_g < dist[v as usize] {
                dist[v as usize] = next_g;
                prev_node[v as usize] = u;
                prev_edge[v as usize] = edge_idx;
                heap.push(AStarState {
                    node: v,
                    g: next_g,
                    f: next_g + heuristic(v),
                });
            }
        }
    }

    Err(CliError::Routing(format!(
        "no route found between waypoint {leg_idx} and waypoint {} for profile '{}'",
        leg_idx + 1,
        profile.as_str()
    )))
}

/// Reconstructs geometry and per-point OSM attributes for a completed A* leg.
fn reconstruct_leg(
    graph: &RoadGraph,
    start: EdgeProjection,
    end: EdgeProjection,
    prev_node: &[u32],
    prev_edge: &[u32],
    goal_pred: GoalPredecessor,
) -> RoutedPath {
    // Build a list of directed segments: (from_pt, to_pt, edge_attrs).
    let mut segments: Vec<(LatLon, LatLon, OsmAttributes)> = Vec::new();

    match goal_pred {
        GoalPredecessor::None => return RoutedPath::default(),
        GoalPredecessor::DirectSameEdge => {
            let attrs = graph.edge_attributes(&graph.edges[start.edge_idx as usize]);
            segments.push((start.projected, end.projected, attrs));
        }
        GoalPredecessor::FromNode(end_node) => {
            // Backtrack nodes and edges from `end_node` back to the seeded entry node.
            let mut chain_nodes: Vec<u32> = Vec::new();
            let mut chain_edges: Vec<u32> = Vec::new();
            let mut cur = end_node;
            while cur != u32::MAX {
                chain_nodes.push(cur);
                let p_node = prev_node[cur as usize];
                if p_node != u32::MAX {
                    chain_edges.push(prev_edge[cur as usize]);
                }
                cur = p_node;
            }
            chain_nodes.reverse();
            chain_edges.reverse();

            // Partial start segment from `start.projected` to `chain_nodes[0]`.
            let first_node_pt = graph.nodes[chain_nodes[0] as usize].lat_lon();
            if !coords_close(start.projected, first_node_pt) {
                let attrs = graph.edge_attributes(&graph.edges[start.edge_idx as usize]);
                segments.push((start.projected, first_node_pt, attrs));
            }

            // Full graph edges along the path.
            for (i, &edge_idx) in chain_edges.iter().enumerate() {
                let a = graph.nodes[chain_nodes[i] as usize].lat_lon();
                let b = graph.nodes[chain_nodes[i + 1] as usize].lat_lon();
                let attrs = graph.edge_attributes(&graph.edges[edge_idx as usize]);
                segments.push((a, b, attrs));
            }

            // Partial end segment from `end_node` to `end.projected`.
            let last_node_pt = graph.nodes[end_node as usize].lat_lon();
            if !coords_close(last_node_pt, end.projected) {
                let attrs = graph.edge_attributes(&graph.edges[end.edge_idx as usize]);
                segments.push((last_node_pt, end.projected, attrs));
            }

            // If start and end both snapped to the same node with zero movement.
            if segments.is_empty() {
                let attrs = graph.edge_attributes(&graph.edges[start.edge_idx as usize]);
                segments.push((start.projected, end.projected, attrs));
            }
        }
    }

    // Convert segments into per-point RoutedPath (point `i` gets outgoing segment `i`'s attributes;
    // the final point gets the last segment's attributes).
    let mut path = RoutedPath::default();
    for (from_pt, _to_pt, attrs) in &segments {
        push_point(&mut path, *from_pt, 0.0, attrs);
    }
    if let Some((_, last_pt, last_attrs)) = segments.last() {
        let should_push_end = path.is_empty()
            || !coords_close(
                LatLon {
                    lat: *path.lat.last().unwrap(),
                    lon: *path.lng.last().unwrap(),
                },
                *last_pt,
            );
        if should_push_end {
            push_point(&mut path, *last_pt, 0.0, last_attrs);
        }
    }

    path
}

fn coords_close(a: LatLon, b: LatLon) -> bool {
    (a.lat - b.lat).abs() < COORD_EPS_DEG && (a.lon - b.lon).abs() < COORD_EPS_DEG
}

fn push_point(path: &mut RoutedPath, pt: LatLon, ele: f64, attrs: &OsmAttributes) {
    path.lng.push(pt.lon);
    path.lat.push(pt.lat);
    path.ele.push(ele);
    path.surface.push(attrs.surface.clone());
    path.highway.push(attrs.highway.clone());
    path.sac_scale.push(attrs.sac_scale.clone());
    path.mtb_scale.push(attrs.mtb_scale.clone());
}

/// Appends `leg` onto `acc`, avoiding duplicate junction points between consecutive legs.
fn append_leg(acc: &mut RoutedPath, leg: &RoutedPath) {
    if leg.is_empty() {
        return;
    }

    let start_idx = if !acc.is_empty() {
        let last_acc = LatLon {
            lat: *acc.lat.last().unwrap(),
            lon: *acc.lng.last().unwrap(),
        };
        let first_leg = LatLon {
            lat: leg.lat[0],
            lon: leg.lng[0],
        };
        if coords_close(last_acc, first_leg) {
            // Update the shared junction point's attributes to the outgoing leg's first edge.
            if let Some(last) = acc.surface.last_mut() {
                *last = leg.surface[0].clone();
            }
            if let Some(last) = acc.highway.last_mut() {
                *last = leg.highway[0].clone();
            }
            if let Some(last) = acc.sac_scale.last_mut() {
                *last = leg.sac_scale[0].clone();
            }
            if let Some(last) = acc.mtb_scale.last_mut() {
                *last = leg.mtb_scale[0].clone();
            }
            1
        } else {
            0
        }
    } else {
        0
    };

    acc.lng.extend_from_slice(&leg.lng[start_idx..]);
    acc.lat.extend_from_slice(&leg.lat[start_idx..]);
    acc.ele.extend_from_slice(&leg.ele[start_idx..]);
    acc.surface.extend_from_slice(&leg.surface[start_idx..]);
    acc.highway.extend_from_slice(&leg.highway[start_idx..]);
    acc.sac_scale.extend_from_slice(&leg.sac_scale[start_idx..]);
    acc.mtb_scale.extend_from_slice(&leg.mtb_scale[start_idx..]);
}

// ---------------------------------------------------------------------------
// Online Remote Routing (GraphHopper & BRouter)
// ---------------------------------------------------------------------------

fn build_http_client(config: &Config) -> CliResult<Client> {
    Client::builder()
        .timeout(Duration::from_secs(config.http_timeout_secs))
        .user_agent(&config.user_agent)
        .build()
        .map_err(|e| CliError::Network(format!("failed to initialize HTTP client: {e}")))
}

fn route_online(
    config: &Config,
    waypoints: &[LatLon],
    profile: RoutingProfile,
    allow_private: bool,
) -> CliResult<RoutedPath> {
    if profile.is_brouter() {
        route_brouter(config, waypoints, profile)
    } else {
        route_graphhopper(config, waypoints, profile, allow_private)
    }
}

/// Builds the GraphHopper POST JSON body with exact `gpx.studio` parity.
pub fn build_graphhopper_request_body(
    waypoints: &[LatLon],
    profile: RoutingProfile,
    allow_private: bool,
) -> CliResult<Value> {
    let gh_profile = profile.graphhopper_profile().ok_or_else(|| {
        CliError::Routing(format!(
            "profile '{}' is not supported by GraphHopper",
            profile.as_str()
        ))
    })?;

    let points: Vec<[f64; 2]> = waypoints.iter().map(|w| [w.lon, w.lat]).collect();

    let custom_model = if allow_private {
        json!({})
    } else {
        let condition = match profile {
            RoutingProfile::Foot => "foot_road_access == PRIVATE",
            RoutingProfile::Bike
            | RoutingProfile::RacingBike
            | RoutingProfile::GravelBike
            | RoutingProfile::MountainBike => "bike_road_access == PRIVATE",
            RoutingProfile::Motorcycle => "road_access == PRIVATE",
            RoutingProfile::Water | RoutingProfile::Railway => unreachable!(),
        };
        json!({
            "priority": [
                {
                    "if": condition,
                    "multiply_by": "0.0"
                }
            ]
        })
    };

    Ok(json!({
        "points": points,
        "profile": gh_profile,
        "elevation": true,
        "points_encoded": false,
        "details": ["road_class", "surface", "hike_rating", "mtb_rating"],
        "custom_model": custom_model,
    }))
}

fn route_graphhopper(
    config: &Config,
    waypoints: &[LatLon],
    profile: RoutingProfile,
    allow_private: bool,
) -> CliResult<RoutedPath> {
    let client = build_http_client(config)?;
    let body = build_graphhopper_request_body(waypoints, profile, allow_private)?;

    let resp = client
        .post(&config.graphhopper_url)
        .json(&body)
        .send()
        .map_err(|e| CliError::Network(format!("GraphHopper request failed: {e}")))?;

    let status = resp.status();
    let text = resp
        .text()
        .map_err(|e| CliError::Network(format!("failed to read GraphHopper response: {e}")))?;

    let parsed: Result<Value, _> = serde_json::from_str(&text);
    if !status.is_success() {
        if let Ok(ref v) = parsed
            && let Some(msg) = v.get("message").and_then(Value::as_str)
        {
            return Err(map_graphhopper_error(msg));
        }
        return Err(CliError::Network(format!(
            "GraphHopper HTTP {}: {}",
            status.as_u16(),
            text.trim()
        )));
    }

    let json =
        parsed.map_err(|e| CliError::Routing(format!("invalid GraphHopper JSON response: {e}")))?;
    parse_graphhopper_response(&json)
}

/// Maps GraphHopper error messages to clear [`CliError::Routing`] diagnostics.
fn map_graphhopper_error(msg: &str) -> CliError {
    if msg.contains("Cannot find point") {
        CliError::Routing(format!(
            "waypoint could not be snapped to road network ({msg})"
        ))
    } else if msg.contains("PointDistanceExceededException") {
        CliError::Routing(format!(
            "waypoints are too far apart for online routing ({msg})"
        ))
    } else if msg.contains("ConnectionNotFoundException") {
        CliError::Routing(format!(
            "no route connection found between waypoints ({msg})"
        ))
    } else {
        CliError::Routing(format!("GraphHopper routing error: {msg}"))
    }
}

/// Parses a GraphHopper JSON response into a [`RoutedPath`], including elevation and OSM details.
pub fn parse_graphhopper_response(json: &Value) -> CliResult<RoutedPath> {
    if let Some(msg) = json.get("message").and_then(Value::as_str)
        && json
            .get("paths")
            .and_then(Value::as_array)
            .is_none_or(|a| a.is_empty())
    {
        return Err(map_graphhopper_error(msg));
    }

    let path0 = json
        .get("paths")
        .and_then(Value::as_array)
        .and_then(|a| a.first())
        .ok_or_else(|| CliError::Routing("GraphHopper response missing 'paths[0]'".to_owned()))?;

    let coords = path0
        .get("points")
        .and_then(|p| p.get("coordinates"))
        .and_then(Value::as_array)
        .ok_or_else(|| {
            CliError::Routing(
                "GraphHopper response missing 'paths[0].points.coordinates'".to_owned(),
            )
        })?;

    if coords.is_empty() {
        return Err(CliError::Routing(
            "GraphHopper returned empty coordinate list".to_owned(),
        ));
    }

    let n = coords.len();
    let mut lng = Vec::with_capacity(n);
    let mut lat = Vec::with_capacity(n);
    let mut ele = Vec::with_capacity(n);
    let mut prev_ele = 0.0_f64;

    for (idx, coord) in coords.iter().enumerate() {
        let arr = coord.as_array().ok_or_else(|| {
            CliError::Routing(format!(
                "GraphHopper coordinate at index {idx} is not an array"
            ))
        })?;
        if arr.len() < 2 {
            return Err(CliError::Routing(format!(
                "GraphHopper coordinate at index {idx} has fewer than 2 elements"
            )));
        }
        let lon_val = arr[0].as_f64().ok_or_else(|| {
            CliError::Routing(format!("invalid longitude at GraphHopper index {idx}"))
        })?;
        let lat_val = arr[1].as_f64().ok_or_else(|| {
            CliError::Routing(format!("invalid latitude at GraphHopper index {idx}"))
        })?;
        let ele_val = arr.get(2).and_then(Value::as_f64).unwrap_or(prev_ele);
        prev_ele = ele_val;

        lng.push(lon_val);
        lat.push(lat_val);
        ele.push(ele_val);
    }

    let mut surface = vec![None; n];
    let mut highway = vec![None; n];
    let mut sac_scale = vec![None; n];
    let mut mtb_scale = vec![None; n];

    if let Some(details) = path0.get("details").and_then(Value::as_object) {
        if let Some(ranges) = details.get("road_class").and_then(Value::as_array) {
            apply_gh_detail_ranges(ranges, &mut highway, |raw| {
                if raw == "missing" {
                    None
                } else {
                    Some(raw.to_owned())
                }
            });
        }

        if let Some(ranges) = details.get("surface").and_then(Value::as_array) {
            apply_gh_detail_ranges(ranges, &mut surface, |raw| {
                if raw == "missing" || raw == "other" {
                    None
                } else {
                    Some(raw.to_owned())
                }
            });
        }

        if let Some(ranges) = details.get("hike_rating").and_then(Value::as_array) {
            apply_gh_detail_ranges(ranges, &mut sac_scale, map_hike_rating_to_sac_scale);
        }

        if let Some(ranges) = details.get("mtb_rating").and_then(Value::as_array) {
            apply_gh_detail_ranges(ranges, &mut mtb_scale, map_mtb_rating_to_mtb_scale);
        }
    }

    Ok(RoutedPath {
        lng,
        lat,
        ele,
        surface,
        highway,
        sac_scale,
        mtb_scale,
    })
}

fn value_to_detail_str(v: &Value) -> Option<String> {
    if let Some(s) = v.as_str() {
        Some(s.to_owned())
    } else if let Some(i) = v.as_i64() {
        Some(i.to_string())
    } else {
        v.as_u64().map(|u| u.to_string())
    }
}

fn apply_gh_detail_ranges<F>(ranges: &[Value], target: &mut [Option<String>], mapper: F)
where
    F: Fn(&str) -> Option<String>,
{
    let n = target.len();
    for (idx, entry) in ranges.iter().enumerate() {
        let Some(arr) = entry.as_array() else {
            continue;
        };
        if arr.len() < 3 {
            continue;
        }
        let Some(from) = arr[0].as_u64().map(|v| v as usize) else {
            continue;
        };
        let Some(to) = arr[1].as_u64().map(|v| v as usize) else {
            continue;
        };
        let Some(raw_val) = value_to_detail_str(&arr[2]) else {
            continue;
        };
        let Some(mapped) = mapper(&raw_val) else {
            continue;
        };

        let is_last = idx + 1 == ranges.len();
        let start = from.min(n);
        let end = if is_last { (to + 1).min(n) } else { to.min(n) };
        for slot in &mut target[start..end] {
            *slot = Some(mapped.clone());
        }
    }
}

fn map_hike_rating_to_sac_scale(raw: &str) -> Option<String> {
    let mapped = match raw {
        "1" => "hiking",
        "2" => "mountain_hiking",
        "3" => "demanding_mountain_hiking",
        "4" => "alpine_hiking",
        "5" => "demanding_alpine_hiking",
        "6" => "difficult_alpine_hiking",
        _ => return None,
    };
    Some(mapped.to_owned())
}

fn map_mtb_rating_to_mtb_scale(raw: &str) -> Option<String> {
    let mapped = match raw {
        "1" => "0",
        "2" => "1",
        "3" => "2",
        "4" => "3",
        "5" => "4",
        "6" => "5",
        "7" => "6",
        _ => return None,
    };
    Some(mapped.to_owned())
}

/// Builds the BRouter GET URL with exact `gpx.studio` formatting.
pub fn build_brouter_url(
    base_url: &str,
    waypoints: &[LatLon],
    profile: RoutingProfile,
) -> CliResult<String> {
    let br_profile = profile.brouter_profile().ok_or_else(|| {
        CliError::Routing(format!(
            "profile '{}' is not supported by BRouter",
            profile.as_str()
        ))
    })?;

    let lonlats: String = waypoints
        .iter()
        .map(|w| format!("{:.8},{:.8}", w.lon, w.lat))
        .collect::<Vec<_>>()
        .join("|");

    Ok(format!(
        "{base_url}?lonlats={lonlats}&profile={br_profile}&format=geojson&alternativeidx=0"
    ))
}

fn route_brouter(
    config: &Config,
    waypoints: &[LatLon],
    profile: RoutingProfile,
) -> CliResult<RoutedPath> {
    let client = build_http_client(config)?;
    let url = build_brouter_url(&config.brouter_url, waypoints, profile)?;

    let resp = client
        .get(&url)
        .send()
        .map_err(|e| CliError::Network(format!("BRouter request failed: {e}")))?;

    let status = resp.status();
    let text = resp
        .text()
        .map_err(|e| CliError::Network(format!("failed to read BRouter response: {e}")))?;

    if !status.is_success() {
        let trimmed = text.trim();
        if status.is_client_error() || !trimmed.is_empty() {
            return Err(CliError::Routing(format!(
                "BRouter routing error (HTTP {}): {trimmed}",
                status.as_u16()
            )));
        }
        return Err(CliError::Network(format!(
            "BRouter HTTP {}",
            status.as_u16()
        )));
    }

    let json: Value = serde_json::from_str(&text)
        .map_err(|e| CliError::Routing(format!("invalid BRouter GeoJSON response: {e}")))?;
    parse_brouter_response(&json)
}

/// Parses a BRouter GeoJSON response into a [`RoutedPath`], including elevation and `messages`
/// `WayTags` (`surface`, `highway`, `sac_scale`, `mtb_scale`).
pub fn parse_brouter_response(geojson: &Value) -> CliResult<RoutedPath> {
    let feature = geojson
        .get("features")
        .and_then(Value::as_array)
        .and_then(|a| a.first())
        .ok_or_else(|| CliError::Routing("BRouter response missing 'features[0]'".to_owned()))?;

    let coords = feature
        .get("geometry")
        .and_then(|g| g.get("coordinates"))
        .and_then(Value::as_array)
        .ok_or_else(|| {
            CliError::Routing(
                "BRouter response missing 'features[0].geometry.coordinates'".to_owned(),
            )
        })?;

    if coords.is_empty() {
        return Err(CliError::Routing(
            "BRouter returned empty coordinate list".to_owned(),
        ));
    }

    let n = coords.len();
    let mut lng = Vec::with_capacity(n);
    let mut lat = Vec::with_capacity(n);
    let mut ele = Vec::with_capacity(n);
    let mut prev_ele = 0.0_f64;

    for (idx, coord) in coords.iter().enumerate() {
        let arr = coord.as_array().ok_or_else(|| {
            CliError::Routing(format!("BRouter coordinate at index {idx} is not an array"))
        })?;
        if arr.len() < 2 {
            return Err(CliError::Routing(format!(
                "BRouter coordinate at index {idx} has fewer than 2 elements"
            )));
        }
        let lon_val = arr[0].as_f64().ok_or_else(|| {
            CliError::Routing(format!("invalid longitude at BRouter index {idx}"))
        })?;
        let lat_val = arr[1]
            .as_f64()
            .ok_or_else(|| CliError::Routing(format!("invalid latitude at BRouter index {idx}")))?;
        let ele_val = arr.get(2).and_then(Value::as_f64).unwrap_or(prev_ele);
        prev_ele = ele_val;

        lng.push(lon_val);
        lat.push(lat_val);
        ele.push(ele_val);
    }

    let mut surface = vec![None; n];
    let mut highway = vec![None; n];
    let mut sac_scale = vec![None; n];
    let mut mtb_scale = vec![None; n];

    if let Some(messages) = feature
        .get("properties")
        .and_then(|p| p.get("messages"))
        .and_then(Value::as_array)
        && messages.len() >= 2
        && let Some(header) = messages[0].as_array()
    {
        let find_col = |name: &str| -> Option<usize> {
            header
                .iter()
                .position(|v| v.as_str().is_some_and(|s| s == name))
        };

        if let (Some(lon_col), Some(lat_col), Some(tags_col)) = (
            find_col("Longitude"),
            find_col("Latitude"),
            find_col("WayTags"),
        ) {
            let rows = &messages[1..];
            let mut cursor = 0usize;
            let mut last_attrs: Option<OsmAttributes> = None;

            for (row_idx, row_val) in rows.iter().enumerate() {
                let Some(row) = row_val.as_array() else {
                    continue;
                };
                let Some(mlon) = row.get(lon_col).and_then(parse_brouter_coord) else {
                    continue;
                };
                let Some(mlat) = row.get(lat_col).and_then(parse_brouter_coord) else {
                    continue;
                };
                let way_tags = row.get(tags_col).and_then(Value::as_str).unwrap_or("");
                let attrs = parse_brouter_way_tags(way_tags);

                let is_last = row_idx + 1 == rows.len();

                if let Some(rel_match) = (cursor..n).find(|&i| {
                    (lng[i] - mlon).abs() <= BROUTER_COORD_MATCH_DEG
                        && (lat[i] - mlat).abs() <= BROUTER_COORD_MATCH_DEG
                }) {
                    let end = if is_last {
                        (rel_match + 1).min(n)
                    } else {
                        rel_match
                    };
                    for i in cursor..end {
                        apply_attrs(
                            i,
                            &attrs,
                            &mut surface,
                            &mut highway,
                            &mut sac_scale,
                            &mut mtb_scale,
                        );
                    }
                    cursor = if is_last { end } else { rel_match };
                }

                last_attrs = Some(attrs);
            }

            if let Some(ref attrs) = last_attrs {
                for i in cursor..n {
                    apply_attrs(
                        i,
                        attrs,
                        &mut surface,
                        &mut highway,
                        &mut sac_scale,
                        &mut mtb_scale,
                    );
                }
            }
        }
    }

    Ok(RoutedPath {
        lng,
        lat,
        ele,
        surface,
        highway,
        sac_scale,
        mtb_scale,
    })
}

fn parse_brouter_coord(v: &Value) -> Option<f64> {
    if let Some(s) = v.as_str() {
        let trimmed = s.trim();
        let val: f64 = trimmed.parse().ok()?;
        if trimmed.contains('.') {
            Some(val)
        } else {
            Some(val / 1_000_000.0)
        }
    } else if let Some(i) = v.as_i64() {
        Some(i as f64 / 1_000_000.0)
    } else {
        v.as_f64()
    }
}

fn parse_brouter_way_tags(way_tags: &str) -> OsmAttributes {
    let mut attrs = OsmAttributes::default();
    for token in way_tags.split_whitespace() {
        let Some((raw_key, val)) = token.split_once('=') else {
            continue;
        };
        if val.is_empty() {
            continue;
        }
        let key = raw_key.replace(':', "_");
        match key.as_str() {
            "surface" => attrs.surface = Some(val.to_owned()),
            "highway" => attrs.highway = Some(val.to_owned()),
            "sac_scale" => attrs.sac_scale = Some(val.to_owned()),
            "mtb_scale" => attrs.mtb_scale = Some(val.to_owned()),
            _ => {}
        }
    }
    attrs
}

fn apply_attrs(
    idx: usize,
    attrs: &OsmAttributes,
    surface: &mut [Option<String>],
    highway: &mut [Option<String>],
    sac_scale: &mut [Option<String>],
    mtb_scale: &mut [Option<String>],
) {
    surface[idx] = attrs.surface.clone();
    highway[idx] = attrs.highway.clone();
    sac_scale[idx] = attrs.sac_scale.clone();
    mtb_scale[idx] = attrs.mtb_scale.clone();
}

// ---------------------------------------------------------------------------
// Straight-Line Interpolation (`--no-routing`)
// ---------------------------------------------------------------------------

/// Interpolates straight-line segments between `waypoints` at approximately `step_m` meters,
/// always preserving the final waypoint and initializing elevations to `0.0`.
pub fn interpolate_straight_line(waypoints: &[LatLon], step_m: f64) -> RoutedPath {
    if waypoints.is_empty() {
        return RoutedPath::default();
    }

    let empty = OsmAttributes::default();
    let mut path = RoutedPath::default();

    if waypoints.len() == 1 {
        push_point(&mut path, waypoints[0], 0.0, &empty);
        return path;
    }

    for pair in waypoints.windows(2) {
        let a = pair[0];
        let b = pair[1];
        let dist = haversine_meters(a, b);
        let steps = if step_m > 0.0 && dist > step_m {
            (dist / step_m).ceil() as usize
        } else {
            1
        };

        for k in 0..steps {
            let t = k as f64 / steps as f64;
            let pt = LatLon {
                lat: a.lat + t * (b.lat - a.lat),
                lon: a.lon + t * (b.lon - a.lon),
            };
            push_point(&mut path, pt, 0.0, &empty);
        }
    }

    push_point(&mut path, *waypoints.last().unwrap(), 0.0, &empty);
    path
}

/// Computes a straight-line interpolated path (`50 m` step) and optionally fills elevations
/// from `dem`.
pub fn route_straight_line(
    waypoints: &[LatLon],
    dem: Option<&dyn DemProvider>,
) -> CliResult<RoutedPath> {
    if waypoints.len() < 2 {
        return Err(CliError::InvalidInput(
            "at least 2 waypoints are required for straight-line routing".to_owned(),
        ));
    }

    let mut path = interpolate_straight_line(waypoints, DEFAULT_STRAIGHT_LINE_STEP_M);
    if let Some(provider) = dem {
        let coords: Vec<LatLon> = path
            .lat
            .iter()
            .zip(path.lng.iter())
            .map(|(&lat, &lon)| LatLon { lat, lon })
            .collect();
        path.ele = provider.elevations(&coords)?;
    }

    Ok(path)
}

// ---------------------------------------------------------------------------
// Unit Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;
    use crate::graph::{RoadEdge, RoadNode, access};

    /// Builds a synthetic road graph with multiple routes, profiles, and private segments:
    ///
    /// ```text
    /// 0 (46.500, 6.600) ---[e0: residential, asphalt, FOOT|BIKE|MOTOR]--- 1 (46.500, 6.610)
    ///   |                                                                    |
    ///   |[e1: path, dirt, sac=hiking, mtb=1, FOOT|BIKE]                      |[e2: primary, asphalt, FOOT|BIKE|MOTOR]
    ///   |                                                                    |
    /// 2 (46.510, 6.600) ---[e3: track, gravel, PRIVATE, FOOT|BIKE]------- 3 (46.510, 6.610)
    ///                                                                        |
    ///                                                                        |[e4: footway, FOOT]
    ///                                                                        |
    ///                                                                     4 (46.520, 6.610)
    ///
    /// Disconnected island:
    /// 5 (46.530, 6.630) ---[e5: residential, FOOT|BIKE|MOTOR]------------ 6 (46.530, 6.640)
    /// ```
    fn synthetic_graph() -> RoadGraph {
        let bbox = BBox::new(6.59, 46.49, 6.65, 46.54).unwrap();
        let mut g = RoadGraph::new(bbox);

        let hw_res = g.intern_string("residential");
        let hw_path = g.intern_string("path");
        let hw_primary = g.intern_string("primary");
        let hw_track = g.intern_string("track");
        let hw_footway = g.intern_string("footway");

        let surf_asphalt = g.intern_string("asphalt");
        let surf_dirt = g.intern_string("dirt");
        let surf_gravel = g.intern_string("gravel");

        let sac_hiking = g.intern_string("hiking");
        let mtb_1 = g.intern_string("1");

        let coords = [
            (46.500, 6.600), // 0
            (46.500, 6.610), // 1
            (46.510, 6.600), // 2
            (46.510, 6.610), // 3
            (46.520, 6.610), // 4
            (46.530, 6.630), // 5 (island)
            (46.530, 6.640), // 6 (island)
        ];
        for (i, &(lat, lon)) in coords.iter().enumerate() {
            g.nodes.push(RoadNode {
                id: (i + 1) as i64,
                lat,
                lon,
            });
        }

        let len = |a: usize, b: usize| {
            haversine_meters(g.nodes[a].lat_lon(), g.nodes[b].lat_lon()) as f32
        };

        // e0: 0 <-> 1
        g.edges.push(RoadEdge {
            from: 0,
            to: 1,
            length_m: len(0, 1),
            oneway: false,
            highway: hw_res,
            surface: surf_asphalt,
            sac_scale: None,
            mtb_scale: None,
            access_flags: access::FOOT | access::BIKE | access::MOTOR,
        });
        // e1: 0 <-> 2
        g.edges.push(RoadEdge {
            from: 0,
            to: 2,
            length_m: len(0, 2),
            oneway: false,
            highway: hw_path,
            surface: surf_dirt,
            sac_scale: sac_hiking,
            mtb_scale: mtb_1,
            access_flags: access::FOOT | access::BIKE,
        });
        // e2: 1 <-> 3
        g.edges.push(RoadEdge {
            from: 1,
            to: 3,
            length_m: len(1, 3),
            oneway: false,
            highway: hw_primary,
            surface: surf_asphalt,
            sac_scale: None,
            mtb_scale: None,
            access_flags: access::FOOT | access::BIKE | access::MOTOR,
        });
        // e3: 2 <-> 3 (PRIVATE)
        g.edges.push(RoadEdge {
            from: 2,
            to: 3,
            length_m: len(2, 3),
            oneway: false,
            highway: hw_track,
            surface: surf_gravel,
            sac_scale: None,
            mtb_scale: None,
            access_flags: access::FOOT | access::BIKE | access::PRIVATE,
        });
        // e4: 3 <-> 4 (FOOT only)
        g.edges.push(RoadEdge {
            from: 3,
            to: 4,
            length_m: len(3, 4),
            oneway: false,
            highway: hw_footway,
            surface: surf_dirt,
            sac_scale: None,
            mtb_scale: None,
            access_flags: access::FOOT,
        });
        // e5: 5 <-> 6 (disconnected island)
        g.edges.push(RoadEdge {
            from: 5,
            to: 6,
            length_m: len(5, 6),
            oneway: false,
            highway: hw_res,
            surface: surf_asphalt,
            sac_scale: None,
            mtb_scale: None,
            access_flags: access::FOOT | access::BIKE | access::MOTOR,
        });

        g
    }

    #[test]
    fn test_route_on_graph_multi_waypoint_and_attributes() {
        let g = synthetic_graph();
        let wps = vec![
            LatLon {
                lat: 46.500,
                lon: 6.600,
            }, // node 0
            LatLon {
                lat: 46.510,
                lon: 6.600,
            }, // node 2
            LatLon {
                lat: 46.510,
                lon: 6.610,
            }, // node 3
        ];

        // With allow_private = true, 0 -> 2 (e1: path/dirt/hiking/mtb=1) -> 3 (e3: track/gravel).
        let path = route_on_graph(&g, &wps, RoutingProfile::Foot, true, 100.0).unwrap();
        assert_eq!(path.len(), 3);
        assert_eq!(path.ele, vec![0.0, 0.0, 0.0]);
        assert_eq!(path.highway[0].as_deref(), Some("path"));
        assert_eq!(path.surface[0].as_deref(), Some("dirt"));
        assert_eq!(path.sac_scale[0].as_deref(), Some("hiking"));
        assert_eq!(path.mtb_scale[0].as_deref(), Some("1"));
        // Junction node 2 gets outgoing edge e3's attributes; no duplicate junction point.
        assert_eq!(path.highway[1].as_deref(), Some("track"));
        assert_eq!(path.surface[1].as_deref(), Some("gravel"));
        assert_eq!(path.highway[2].as_deref(), Some("track"));
    }

    #[test]
    fn test_route_on_graph_allow_private_filtering() {
        let g = synthetic_graph();
        let wps = vec![
            LatLon {
                lat: 46.510,
                lon: 6.600,
            }, // node 2
            LatLon {
                lat: 46.510,
                lon: 6.610,
            }, // node 3
        ];

        // With allow_private = false, cannot use e3 directly; must detour 2 -> 0 -> 1 -> 3.
        let public_path = route_on_graph(&g, &wps, RoutingProfile::Foot, false, 100.0).unwrap();
        assert_eq!(public_path.len(), 4);
        assert!(
            !public_path
                .highway
                .iter()
                .any(|h| h.as_deref() == Some("track"))
        );

        // With allow_private = true, uses direct private edge e3 (2 -> 3).
        let private_path = route_on_graph(&g, &wps, RoutingProfile::Foot, true, 100.0).unwrap();
        assert_eq!(private_path.len(), 2);
        assert_eq!(private_path.highway[0].as_deref(), Some("track"));
    }

    #[test]
    fn test_route_on_graph_profile_filtering() {
        let g = synthetic_graph();
        let wps_to_footway = vec![
            LatLon {
                lat: 46.500,
                lon: 6.600,
            }, // node 0
            LatLon {
                lat: 46.520,
                lon: 6.610,
            }, // node 4 (only reachable via FOOT-only e4)
        ];

        // Foot succeeds.
        assert!(route_on_graph(&g, &wps_to_footway, RoutingProfile::Foot, false, 100.0).is_ok());
        // Bike cannot snap to node 4 because e4 is FOOT-only.
        let err =
            route_on_graph(&g, &wps_to_footway, RoutingProfile::Bike, false, 100.0).unwrap_err();
        assert_eq!(err.code(), "routing_error");

        // Motorcycle from 0 to 3 must use e0 + e2 (residential + primary), never e1 (path) or e3 (track).
        let wps_moto = vec![
            LatLon {
                lat: 46.500,
                lon: 6.600,
            }, // node 0
            LatLon {
                lat: 46.510,
                lon: 6.610,
            }, // node 3
        ];
        let moto_path =
            route_on_graph(&g, &wps_moto, RoutingProfile::Motorcycle, true, 100.0).unwrap();
        assert_eq!(moto_path.len(), 3);
        assert_eq!(moto_path.highway[0].as_deref(), Some("residential"));
        assert_eq!(moto_path.highway[1].as_deref(), Some("primary"));
    }

    #[test]
    fn test_route_on_graph_mid_edge_projection_snapping() {
        let g = synthetic_graph();
        // Snap mid-way along e0 (46.500, 6.605) and mid-way along e2 (46.505, 6.610).
        let wps = vec![
            LatLon {
                lat: 46.5001,
                lon: 6.6050,
            },
            LatLon {
                lat: 46.5050,
                lon: 6.6101,
            },
        ];

        let path = route_on_graph(&g, &wps, RoutingProfile::Bike, false, 200.0).unwrap();
        // Expect: projected start on e0 -> node 1 -> projected end on e2.
        assert_eq!(path.len(), 3);
        assert!((path.lat[0] - 46.500).abs() < 1e-4);
        assert!((path.lng[0] - 6.605).abs() < 1e-4);
        assert!((path.lat[1] - 46.500).abs() < 1e-6);
        assert!((path.lng[1] - 6.610).abs() < 1e-6);
        assert!((path.lat[2] - 46.505).abs() < 1e-4);
        assert!((path.lng[2] - 6.610).abs() < 1e-4);

        // Same-edge mid-edge snap: two points on e0.
        let same_edge_wps = vec![
            LatLon {
                lat: 46.5001,
                lon: 6.6020,
            },
            LatLon {
                lat: 46.5001,
                lon: 6.6080,
            },
        ];
        let direct =
            route_on_graph(&g, &same_edge_wps, RoutingProfile::Bike, false, 200.0).unwrap();
        assert_eq!(direct.len(), 2);
        assert_eq!(direct.highway[0].as_deref(), Some("residential"));
        assert_eq!(direct.surface[0].as_deref(), Some("asphalt"));
    }

    #[test]
    fn test_route_on_graph_disconnected_error() {
        let g = synthetic_graph();
        let wps = vec![
            LatLon {
                lat: 46.500,
                lon: 6.600,
            }, // main component
            LatLon {
                lat: 46.530,
                lon: 6.630,
            }, // disconnected island
        ];
        let err = route_on_graph(&g, &wps, RoutingProfile::Foot, true, 100.0).unwrap_err();
        assert_eq!(err.code(), "routing_error");
        assert!(err.to_string().contains("no route found"));
    }

    #[test]
    fn test_parse_graphhopper_response_full_details_and_errors() {
        let json = json!({
            "paths": [
                {
                    "points": {
                        "type": "LineString",
                        "coordinates": [
                            [6.600, 46.500, 500.0],
                            [6.601, 46.501, 510.0],
                            [6.602, 46.502],
                            [6.603, 46.503, 530.0]
                        ]
                    },
                    "details": {
                        "road_class": [
                            [0, 2, "residential"],
                            [2, 3, "path"]
                        ],
                        "surface": [
                            [0, 1, "asphalt"],
                            [1, 2, "other"],
                            [2, 3, "missing"]
                        ],
                        "hike_rating": [
                            [0, 1, "missing"],
                            [1, 2, 2],
                            [2, 3, "6"]
                        ],
                        "mtb_rating": [
                            [0, 2, "1"],
                            [2, 3, 7]
                        ]
                    }
                }
            ]
        });

        let path = parse_graphhopper_response(&json).unwrap();
        assert_eq!(path.len(), 4);
        // Elevation carries forward when missing on point 2.
        assert_eq!(path.ele, vec![500.0, 510.0, 510.0, 530.0]);

        // road_class -> highway (last range includes `to` = 3).
        assert_eq!(
            path.highway,
            vec![
                Some("residential".into()),
                Some("residential".into()),
                Some("path".into()),
                Some("path".into()),
            ]
        );

        // surface ignores "other" and "missing".
        assert_eq!(path.surface, vec![Some("asphalt".into()), None, None, None]);

        // hike_rating -> sac_scale ("2" -> "mountain_hiking", "6" -> "difficult_alpine_hiking").
        assert_eq!(
            path.sac_scale,
            vec![
                None,
                Some("mountain_hiking".into()),
                Some("difficult_alpine_hiking".into()),
                Some("difficult_alpine_hiking".into()),
            ]
        );

        // mtb_rating -> mtb_scale ("1" -> "0", "7" -> "6").
        assert_eq!(
            path.mtb_scale,
            vec![
                Some("0".into()),
                Some("0".into()),
                Some("6".into()),
                Some("6".into()),
            ]
        );

        // Error mapping tests.
        let err_find = parse_graphhopper_response(&json!({
            "message": "Cannot find point 0: 46.5,6.6"
        }))
        .unwrap_err();
        assert_eq!(err_find.code(), "routing_error");
        assert!(err_find.to_string().contains("snapped"));

        let err_dist = parse_graphhopper_response(&json!({
            "message": "PointDistanceExceededException: too far"
        }))
        .unwrap_err();
        assert_eq!(err_dist.code(), "routing_error");
        assert!(err_dist.to_string().contains("too far apart"));

        let err_conn = parse_graphhopper_response(&json!({
            "message": "ConnectionNotFoundException"
        }))
        .unwrap_err();
        assert_eq!(err_conn.code(), "routing_error");
        assert!(err_conn.to_string().contains("no route connection"));
    }

    #[test]
    fn test_build_graphhopper_request_body_private_rules() {
        let wps = vec![
            LatLon {
                lat: 46.5,
                lon: 6.6,
            },
            LatLon {
                lat: 46.6,
                lon: 6.7,
            },
        ];

        let bike_pub =
            build_graphhopper_request_body(&wps, RoutingProfile::MountainBike, false).unwrap();
        assert_eq!(bike_pub["profile"], "mtb");
        assert_eq!(
            bike_pub["custom_model"]["priority"][0]["if"],
            "bike_road_access == PRIVATE"
        );

        let foot_pub = build_graphhopper_request_body(&wps, RoutingProfile::Foot, false).unwrap();
        assert_eq!(
            foot_pub["custom_model"]["priority"][0]["if"],
            "foot_road_access == PRIVATE"
        );

        let moto_pub =
            build_graphhopper_request_body(&wps, RoutingProfile::Motorcycle, false).unwrap();
        assert_eq!(moto_pub["profile"], "motorbike");
        assert_eq!(
            moto_pub["custom_model"]["priority"][0]["if"],
            "road_access == PRIVATE"
        );

        let allow_priv = build_graphhopper_request_body(&wps, RoutingProfile::Bike, true).unwrap();
        assert_eq!(allow_priv["custom_model"], json!({}));
    }

    #[test]
    fn test_parse_brouter_response_geojson_and_way_tags() {
        let geojson = json!({
            "type": "FeatureCollection",
            "features": [
                {
                    "type": "Feature",
                    "properties": {
                        "messages": [
                            ["Longitude", "Latitude", "Elevation", "Distance", "WayTags"],
                            ["6602000", "46502000", "510", "250", "highway=track surface=gravel mtb:scale=2"],
                            ["6603000", "46503000", "520", "150", "highway=path surface=dirt sac_scale=alpine_hiking"]
                        ]
                    },
                    "geometry": {
                        "type": "LineString",
                        "coordinates": [
                            [6.600, 46.500, 500.0],
                            [6.601, 46.501, 505.0],
                            [6.602, 46.502, 510.0],
                            [6.603, 46.503, 520.0]
                        ]
                    }
                }
            ]
        });

        let path = parse_brouter_response(&geojson).unwrap();
        assert_eq!(path.len(), 4);
        assert_eq!(path.ele, vec![500.0, 505.0, 510.0, 520.0]);
        assert_eq!(
            path.highway,
            vec![
                Some("track".into()),
                Some("track".into()),
                Some("path".into()),
                Some("path".into()),
            ]
        );
        assert_eq!(
            path.surface,
            vec![
                Some("gravel".into()),
                Some("gravel".into()),
                Some("dirt".into()),
                Some("dirt".into()),
            ]
        );
        assert_eq!(
            path.mtb_scale,
            vec![Some("2".into()), Some("2".into()), None, None]
        );
        assert_eq!(
            path.sac_scale,
            vec![
                None,
                None,
                Some("alpine_hiking".into()),
                Some("alpine_hiking".into()),
            ]
        );
    }

    #[test]
    fn test_interpolate_straight_line_and_dem() {
        let a = LatLon {
            lat: 46.5000,
            lon: 6.6000,
        };
        let b = LatLon {
            lat: 46.5020,
            lon: 6.6000,
        }; // ~222 m north
        let path = interpolate_straight_line(&[a, b], 50.0);

        // ~222 m / 50 m -> ceil = 5 steps -> 6 points including final endpoint.
        assert_eq!(path.len(), 6);
        assert_eq!(path.lat[0], a.lat);
        assert_eq!(path.lng[0], a.lon);
        assert_eq!(*path.lat.last().unwrap(), b.lat);
        assert_eq!(*path.lng.last().unwrap(), b.lon);
        assert!(path.ele.iter().all(|&e| e == 0.0));

        // Every consecutive segment should be <= 50 m.
        for i in 0..(path.len() - 1) {
            let d = haversine_meters(
                LatLon {
                    lat: path.lat[i],
                    lon: path.lng[i],
                },
                LatLon {
                    lat: path.lat[i + 1],
                    lon: path.lng[i + 1],
                },
            );
            assert!(d <= 50.01, "segment {i} distance {d} exceeded 50m");
        }

        // Verify route_straight_line fills elevations from a DemProvider.
        struct ConstDem(f64);
        impl DemProvider for ConstDem {
            fn elevation(&self, _lat: f64, _lon: f64) -> CliResult<f64> {
                Ok(self.0)
            }
        }
        let with_dem = route_straight_line(&[a, b], Some(&ConstDem(1234.5))).unwrap();
        assert_eq!(with_dem.len(), 6);
        assert!(with_dem.ele.iter().all(|&e| (e - 1234.5).abs() < 1e-9));
    }

    #[test]
    fn test_compute_route_offline_region_and_missing_error() {
        let dir = tempfile::tempdir().unwrap();
        let cfg = Config {
            data_dir: dir.path().to_path_buf(),
            ..Default::default()
        };

        let wps = vec![
            LatLon {
                lat: 46.500,
                lon: 6.600,
            },
            LatLon {
                lat: 46.510,
                lon: 6.610,
            },
        ];

        // 1. No region installed -> OfflineDataMissing.
        let req_missing = RouteRequest {
            waypoints: wps.clone(),
            profile: RoutingProfile::Bike,
            mode: DataMode::Offline,
            allow_private: false,
            region: None,
            no_routing: false,
        };
        let err = compute_route(&cfg, &req_missing).unwrap_err();
        assert_eq!(err.code(), "offline_data_missing");

        // 2. Install synthetic region into `<data_dir>/regions/test-alps/`.
        let region_dir = cfg.regions_dir().join("test-alps");
        fs::create_dir_all(&region_dir).unwrap();
        let g = synthetic_graph();
        g.save_to_file(&region_dir.join("roads.bin")).unwrap();
        let manifest = json!({
            "name": "test-alps",
            "bbox": g.bbox,
            "has_dem": false,
            "has_graph": true,
            "dem_zoom": null,
            "created_at": "2026-12-21T00:00:00Z"
        });
        fs::write(
            region_dir.join("manifest.json"),
            serde_json::to_string_pretty(&manifest).unwrap(),
        )
        .unwrap();

        // Auto-discovered by bbox.
        let path = compute_route(&cfg, &req_missing).unwrap();
        assert_eq!(path.len(), 3);

        // Explicitly named region.
        let req_named = RouteRequest {
            region: Some("test-alps".to_owned()),
            ..req_missing.clone()
        };
        let path_named = compute_route(&cfg, &req_named).unwrap();
        assert_eq!(path_named.len(), 3);

        // Named region that doesn't exist -> OfflineDataMissing.
        let req_bad_name = RouteRequest {
            region: Some("nonexistent".to_owned()),
            ..req_missing
        };
        let err_bad = compute_route(&cfg, &req_bad_name).unwrap_err();
        assert_eq!(err_bad.code(), "offline_data_missing");

        // Straight-line mode via `no_routing: true` works even without any region.
        let req_straight = RouteRequest {
            waypoints: wps,
            profile: RoutingProfile::Foot,
            mode: DataMode::Offline,
            allow_private: false,
            region: Some("nonexistent".to_owned()),
            no_routing: true,
        };
        let straight = compute_route(&cfg, &req_straight).unwrap();
        assert!(straight.len() > 2);
    }

    #[test]
    fn test_build_brouter_url_formatting() {
        let wps = vec![
            LatLon {
                lat: 46.5197,
                lon: 6.6323,
            },
            LatLon {
                lat: 46.5250,
                lon: 6.6400,
            },
        ];
        let water_url =
            build_brouter_url("https://brouter.de/brouter", &wps, RoutingProfile::Water).unwrap();
        assert_eq!(
            water_url,
            "https://brouter.de/brouter?lonlats=6.63230000,46.51970000|6.64000000,46.52500000&profile=river&format=geojson&alternativeidx=0"
        );

        let rail_url =
            build_brouter_url("https://brouter.de/brouter", &wps, RoutingProfile::Railway).unwrap();
        assert!(rail_url.contains("&profile=rail&format=geojson&alternativeidx=0"));
    }

    #[test]
    fn test_route_on_graph_oneway_enforcement() {
        let bbox = BBox::new(6.59, 46.49, 6.62, 46.52).unwrap();
        let mut g = RoadGraph::new(bbox);
        let hw = g.intern_string("residential");
        g.nodes.push(RoadNode {
            id: 1,
            lat: 46.500,
            lon: 6.600,
        });
        g.nodes.push(RoadNode {
            id: 2,
            lat: 46.500,
            lon: 6.610,
        });
        let len = haversine_meters(g.nodes[0].lat_lon(), g.nodes[1].lat_lon()) as f32;
        g.edges.push(RoadEdge {
            from: 0,
            to: 1,
            length_m: len,
            oneway: true,
            highway: hw,
            surface: None,
            sac_scale: None,
            mtb_scale: None,
            access_flags: access::BIKE,
        });

        // Forward 0 -> 1 succeeds.
        let fwd = route_on_graph(
            &g,
            &[
                LatLon {
                    lat: 46.500,
                    lon: 6.602,
                },
                LatLon {
                    lat: 46.500,
                    lon: 6.608,
                },
            ],
            RoutingProfile::Bike,
            false,
            100.0,
        );
        assert!(fwd.is_ok());

        // Backward 1 -> 0 on oneway edge fails.
        let bwd = route_on_graph(
            &g,
            &[
                LatLon {
                    lat: 46.500,
                    lon: 6.608,
                },
                LatLon {
                    lat: 46.500,
                    lon: 6.602,
                },
            ],
            RoutingProfile::Bike,
            false,
            100.0,
        );
        assert!(bwd.is_err());
    }
}
