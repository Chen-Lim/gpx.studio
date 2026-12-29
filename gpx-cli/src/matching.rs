//! HMM (Viterbi) GPS trace map matching on `RoadGraph` (offline region packs,
//! online in-memory Overpass corridor, or remote map-matching API).

use std::cmp::Ordering;
use std::collections::{BinaryHeap, HashMap, HashSet};
use std::fs;
use std::path::Path;
use std::time::Duration;

use reqwest::blocking::Client;
use serde::{Deserialize, Serialize};

use crate::config::Config;
use crate::graph::{
    EdgeProjection, RoadEdge, RoadGraph, RoadNode, access, haversine_meters,
    project_point_on_segment,
};
use crate::region::RegionManifest;
use crate::types::{
    BBox, CliError, CliResult, DataMode, GapStrategy, LatLon, OsmAttributes, RoutedPath,
    RoutingProfile,
};

/// Maximum number of nearest road candidates considered per GPS observation.
const MAX_CANDIDATES: usize = 8;

/// Exponential transition parameter `beta` (meters) in Newson & Krumm (2009),
/// tuned for hiking / cycling GPS traces.
const TRANSITION_BETA_M: f64 = 25.0;

/// Small backward jitter tolerance (meters) allowed on oneway edges to avoid
/// spurious Viterbi breaks from stationary GPS drift.
const ONEWAY_JITTER_TOLERANCE_M: f64 = 10.0;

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

/// A contiguous range of input observations that could not be snapped to the road network.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct UnmatchedSegment {
    pub start_index: usize,
    pub end_index: usize,
    pub point_count: usize,
    pub reason: String,
}

/// Diagnostic summary returned alongside a matched path.
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct MatchReport {
    pub input_points: usize,
    pub matched_points: usize,
    pub unmatched_points: usize,
    pub matched_ratio: f64,
    pub mean_error_m: f64,
    pub max_error_m: f64,
    pub unmatched_segments: Vec<UnmatchedSegment>,
    pub data_source: String,
}

/// A single GPS trace observation with optional elevation, timestamp, and watch sensor channels.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct TracePoint {
    pub lat: f64,
    pub lon: f64,
    pub ele: Option<f64>,
    pub time_ms: Option<i64>,
    pub hr: Option<f64>,
    pub cad: Option<f64>,
    pub atemp: Option<f64>,
    pub power: Option<f64>,
}

impl TracePoint {
    /// Creates a `TracePoint` from a `LatLon` with no elevation, timestamp, or sensor channels.
    pub fn from_lat_lon(p: LatLon) -> Self {
        Self {
            lat: p.lat,
            lon: p.lon,
            ..Self::default()
        }
    }

    /// Returns the geographic coordinate of this observation.
    pub fn lat_lon(&self) -> LatLon {
        LatLon {
            lat: self.lat,
            lon: self.lon,
        }
    }
}

/// Map-matched polyline with projected timestamps, watch sensor channels, and diagnostics.
#[derive(Debug, Clone)]
pub struct MatchedTrace {
    pub path: RoutedPath,
    pub time_ms: Vec<Option<i64>>,
    pub hr: Vec<Option<f64>>,
    pub cad: Vec<Option<f64>>,
    pub atemp: Vec<Option<f64>>,
    pub power: Vec<Option<f64>>,
    pub report: MatchReport,
}

/// Map-matches a sequence of GPS coordinates onto the road/trail network.
pub fn match_trace(
    config: &Config,
    points: &[LatLon],
    options: &MatchOptions,
) -> CliResult<(RoutedPath, MatchReport)> {
    let trace_points: Vec<TracePoint> = points
        .iter()
        .copied()
        .map(TracePoint::from_lat_lon)
        .collect();
    let matched = match_trace_with_sensors(config, &trace_points, options)?;
    Ok((matched.path, matched.report))
}

/// Map-matches a sequence of sensor-bearing GPS observations onto the road/trail network,
/// resolving offline region packs or falling back to online Overpass / remote match API
/// according to `options.mode`.
pub fn match_trace_with_sensors(
    config: &Config,
    points: &[TracePoint],
    options: &MatchOptions,
) -> CliResult<MatchedTrace> {
    if points.is_empty() {
        return Ok(MatchedTrace {
            path: RoutedPath::default(),
            time_ms: Vec::new(),
            hr: Vec::new(),
            cad: Vec::new(),
            atemp: Vec::new(),
            power: Vec::new(),
            report: MatchReport::default(),
        });
    }

    let lat_lons: Vec<LatLon> = points.iter().map(TracePoint::lat_lon).collect();
    let trace_bbox = BBox::from_points(&lat_lons)
        .ok_or_else(|| CliError::InvalidInput("empty trace".to_owned()))?;

    // 1. Offline or Auto: try local installed region pack first.
    if matches!(options.mode, DataMode::Offline | DataMode::Auto) {
        if let Some((region_name, graph)) = load_local_region_graph(
            &config.regions_dir(),
            &trace_bbox,
            options.region.as_deref(),
        )? {
            let mut result = match_on_graph(&graph, points, options)?;
            result.report.data_source = format!("local_region:{region_name}");
            return Ok(result);
        }

        if options.mode == DataMode::Offline {
            let reason = if let Some(ref name) = options.region {
                format!(
                    "offline region '{name}' with road graph not found under '{}'",
                    config.regions_dir().display()
                )
            } else {
                format!(
                    "no installed offline region covering bbox ({trace_bbox}) with road graph found under '{}'",
                    config.regions_dir().display()
                )
            };
            return Err(CliError::OfflineDataMissing(reason));
        }
    }

    // 2. Online fallback (Auto miss or Online): STRICT NO DISK CACHE.
    if let Some(ref remote_url) = config.remote_match_url {
        return match_via_remote_api(config, remote_url, points, options);
    }

    let corridor_bbox = trace_bbox.expand_meters(options.search_radius_m.max(200.0));
    let graph = fetch_overpass_graph_in_memory(config, corridor_bbox, options.profile)?;
    let mut result = match_on_graph(&graph, points, options)?;
    result.report.data_source = "online_overpass".to_owned();
    Ok(result)
}

/// Runs the pure-Rust Newson & Krumm (2009) HMM (Viterbi) map-matching engine on `graph`.
pub fn match_on_graph(
    graph: &RoadGraph,
    points: &[TracePoint],
    options: &MatchOptions,
) -> CliResult<MatchedTrace> {
    let n = points.len();
    if n == 0 {
        return Ok(MatchedTrace {
            path: RoutedPath::default(),
            time_ms: Vec::new(),
            hr: Vec::new(),
            cad: Vec::new(),
            atemp: Vec::new(),
            power: Vec::new(),
            report: MatchReport {
                data_source: "in_memory_graph".to_owned(),
                ..MatchReport::default()
            },
        });
    }

    let sigma_z = options.gps_accuracy_m.max(1.0);
    let search_radius = options.search_radius_m.max(1.0);
    let rtree = graph.build_spatial_index();
    let adj = graph.build_adjacency();

    // Step 1: Candidate generation per observation (top K allowed edges within search_radius).
    let mut all_candidates: Vec<Vec<EdgeProjection>> = Vec::with_capacity(n);
    for pt in points {
        let obs = pt.lat_lon();
        let mut cands: Vec<EdgeProjection> = graph
            .nearest_edges(&rtree, obs, search_radius)
            .into_iter()
            .filter(|proj| {
                graph
                    .edges
                    .get(proj.edge_idx as usize)
                    .is_some_and(|e| graph.edge_allows(e, options.profile, options.allow_private))
            })
            .take(MAX_CANDIDATES)
            .collect();
        cands.sort_by(|a, b| a.distance_m.total_cmp(&b.distance_m));
        all_candidates.push(cands);
    }

    // Step 2: Viterbi decoding with break detection.
    // We partition the trace into matched sub-sequences separated by gaps/breaks.
    struct MatchedSubseq {
        /// Pairs of `(observation_index, winning_candidate)`.
        states: Vec<(usize, EdgeProjection)>,
    }

    let mut subseqs: Vec<MatchedSubseq> = Vec::new();
    let mut active_obs_indices: Vec<usize> = Vec::new();
    let mut active_scores: Vec<f64> = Vec::new();
    let mut active_backptrs: Vec<Vec<Option<usize>>> = Vec::new();

    let flush_active = |active_obs_indices: &mut Vec<usize>,
                        active_scores: &mut Vec<f64>,
                        active_backptrs: &mut Vec<Vec<Option<usize>>>,
                        all_candidates: &[Vec<EdgeProjection>],
                        subseqs: &mut Vec<MatchedSubseq>| {
        if active_obs_indices.is_empty() {
            return;
        }
        let best_last = active_scores
            .iter()
            .enumerate()
            .max_by(|(_, a), (_, b)| a.total_cmp(b))
            .map(|(idx, _)| idx)
            .unwrap_or(0);

        let len = active_obs_indices.len();
        let mut chosen_cand_idx = vec![0usize; len];
        chosen_cand_idx[len - 1] = best_last;
        for step in (1..len).rev() {
            chosen_cand_idx[step - 1] = active_backptrs[step][chosen_cand_idx[step]].unwrap_or(0);
        }

        let states: Vec<(usize, EdgeProjection)> = active_obs_indices
            .iter()
            .zip(chosen_cand_idx.iter())
            .map(|(&obs_idx, &cand_idx)| (obs_idx, all_candidates[obs_idx][cand_idx]))
            .collect();

        subseqs.push(MatchedSubseq { states });
        active_obs_indices.clear();
        active_scores.clear();
        active_backptrs.clear();
    };

    for t in 0..n {
        let cands_t = &all_candidates[t];
        if cands_t.is_empty() {
            if options.gap_strategy == GapStrategy::Strict {
                return Err(CliError::Routing(format!(
                    "map-matching break at point {t} ({:.6}, {:.6}): no candidate road within {:.1}m",
                    points[t].lat, points[t].lon, search_radius
                )));
            }
            flush_active(
                &mut active_obs_indices,
                &mut active_scores,
                &mut active_backptrs,
                &all_candidates,
                &mut subseqs,
            );
            continue;
        }

        if active_obs_indices.is_empty() {
            // Start a new Viterbi sub-sequence.
            let mut init_scores: Vec<f64> = cands_t
                .iter()
                .map(|c| emission_log_prob(c.distance_m, sigma_z))
                .collect();
            normalize_log_scores(&mut init_scores);
            active_obs_indices.push(t);
            active_scores = init_scores;
            active_backptrs.push(vec![None; cands_t.len()]);
            continue;
        }

        // Transition from previous observation `prev_t` to `t`.
        let prev_t = *active_obs_indices.last().unwrap();
        let cands_prev = &all_candidates[prev_t];
        let d_gc = haversine_meters(points[prev_t].lat_lon(), points[t].lat_lon());
        let max_route_dist = (d_gc * 4.0 + 300.0 + 2.0 * search_radius).max(1000.0);

        // Precompute target entry nodes for early Dijkstra termination.
        let target_nodes = collect_entry_nodes(graph, cands_t);

        let mut next_scores = vec![f64::NEG_INFINITY; cands_t.len()];
        let mut backptrs: Vec<Option<usize>> = vec![None; cands_t.len()];

        for (i, prev_cand) in cands_prev.iter().enumerate() {
            let prev_score = active_scores[i];
            if !prev_score.is_finite() {
                continue;
            }

            // Lazily run one-to-many Dijkstra from `prev_cand` only if needed for cross-edge targets.
            let mut dijkstra_dists: Option<HashMap<u32, f64>> = None;

            for (j, curr_cand) in cands_t.iter().enumerate() {
                let route_dist = candidate_transition_distance(
                    graph,
                    &adj,
                    *prev_cand,
                    *curr_cand,
                    max_route_dist,
                    options.profile,
                    options.allow_private,
                    &target_nodes,
                    &mut dijkstra_dists,
                );

                if let Some(d_route) = route_dist {
                    let trans_lp = transition_log_prob(d_route, d_gc);
                    let emit_lp = emission_log_prob(curr_cand.distance_m, sigma_z);
                    let total = prev_score + trans_lp + emit_lp;
                    if total > next_scores[j] {
                        next_scores[j] = total;
                        backptrs[j] = Some(i);
                    }
                }
            }
        }

        let any_reachable = next_scores.iter().any(|s| s.is_finite());
        if any_reachable {
            normalize_log_scores(&mut next_scores);
            active_obs_indices.push(t);
            active_scores = next_scores;
            active_backptrs.push(backptrs);
        } else {
            // Viterbi transition break: no candidate at `t` reachable from `prev_t`.
            if options.gap_strategy == GapStrategy::Strict {
                return Err(CliError::Routing(format!(
                    "map-matching break at point {t} ({:.6}, {:.6}): disconnected from previous matched point {prev_t}",
                    points[t].lat, points[t].lon
                )));
            }
            flush_active(
                &mut active_obs_indices,
                &mut active_scores,
                &mut active_backptrs,
                &all_candidates,
                &mut subseqs,
            );
            let mut init_scores: Vec<f64> = cands_t
                .iter()
                .map(|c| emission_log_prob(c.distance_m, sigma_z))
                .collect();
            normalize_log_scores(&mut init_scores);
            active_obs_indices.push(t);
            active_scores = init_scores;
            active_backptrs.push(vec![None; cands_t.len()]);
        }
    }

    flush_active(
        &mut active_obs_indices,
        &mut active_scores,
        &mut active_backptrs,
        &all_candidates,
        &mut subseqs,
    );

    // Step 3: Geometry reconstruction, gap handling, sensor interpolation, and diagnostics.
    let mut builder = MatchedTraceBuilder::new();
    let mut unmatched_segments: Vec<UnmatchedSegment> = Vec::new();
    let mut matched_points = 0usize;
    let mut sum_error_m = 0.0f64;
    let mut max_error_m = 0.0f64;

    // Collect error stats across all matched states.
    for sub in &subseqs {
        for &(_, cand) in &sub.states {
            matched_points += 1;
            sum_error_m += cand.distance_m;
            if cand.distance_m > max_error_m {
                max_error_m = cand.distance_m;
            }
        }
    }

    let unmatched_points = n.saturating_sub(matched_points);

    if subseqs.is_empty() {
        // Entire trace was unmatched (only possible when GapStrategy != Strict).
        for pt in points {
            builder.push_raw_point(pt);
        }
        unmatched_segments.push(UnmatchedSegment {
            start_index: 0,
            end_index: n - 1,
            point_count: n,
            reason: "no candidate road within search radius".to_owned(),
        });
    } else {
        // Leading unmatched points before first matched sub-sequence.
        let first_matched_idx = subseqs[0].states[0].0;
        if first_matched_idx > 0 {
            for pt in &points[0..first_matched_idx] {
                builder.push_raw_point(pt);
            }
            unmatched_segments.push(UnmatchedSegment {
                start_index: 0,
                end_index: first_matched_idx - 1,
                point_count: first_matched_idx,
                reason: "no candidate road within search radius".to_owned(),
            });
        }

        for (sub_idx, sub) in subseqs.iter().enumerate() {
            // Emit this matched sub-sequence.
            let (start_obs, start_cand) = sub.states[0];
            let start_attrs = graph.edge_attributes(&graph.edges[start_cand.edge_idx as usize]);
            if builder.is_empty()
                || !same_location(builder.last_lat_lon().unwrap(), start_cand.projected, 1e-7)
            {
                builder.push_trace_point(start_cand.projected, &points[start_obs], start_attrs);
            }

            for pair in sub.states.windows(2) {
                let (idx_a, cand_a) = pair[0];
                let (idx_b, cand_b) = pair[1];
                let d_gc = haversine_meters(points[idx_a].lat_lon(), points[idx_b].lat_lon());
                let budget = (d_gc * 4.0 + 300.0 + 2.0 * search_radius).max(1000.0);

                let verts = reconstruct_path_between(
                    graph,
                    &adj,
                    cand_a,
                    cand_b,
                    budget,
                    options.profile,
                    options.allow_private,
                )
                .unwrap_or_else(|| {
                    vec![
                        GeometryVertex {
                            point: cand_a.projected,
                            attrs: graph.edge_attributes(&graph.edges[cand_a.edge_idx as usize]),
                        },
                        GeometryVertex {
                            point: cand_b.projected,
                            attrs: graph.edge_attributes(&graph.edges[cand_b.edge_idx as usize]),
                        },
                    ]
                });

                emit_interpolated_segment(
                    &mut builder,
                    &verts,
                    &points[idx_a],
                    &points[idx_b],
                    true,
                );
            }

            // Handle gap between this sub-sequence and the next sub-sequence (if any).
            if let Some(next_sub) = subseqs.get(sub_idx + 1) {
                let (last_idx, last_cand) = *sub.states.last().unwrap();
                let (next_idx, next_cand) = next_sub.states[0];
                let gap_start = last_idx + 1;
                let has_unmatched_obs = gap_start < next_idx;
                let gap_end = next_idx.saturating_sub(1);

                let mut bridged = false;
                if options.gap_strategy == GapStrategy::Route {
                    let d_gc =
                        haversine_meters(points[last_idx].lat_lon(), points[next_idx].lat_lon());
                    let large_budget = (d_gc * 10.0 + 5_000.0).max(20_000.0);
                    if let Some(bridge_verts) = reconstruct_path_between(
                        graph,
                        &adj,
                        last_cand,
                        next_cand,
                        large_budget,
                        options.profile,
                        options.allow_private,
                    ) {
                        emit_interpolated_segment(
                            &mut builder,
                            &bridge_verts,
                            &points[last_idx],
                            &points[next_idx],
                            true,
                        );
                        bridged = true;
                    }
                }

                if !bridged {
                    if has_unmatched_obs {
                        for pt in &points[gap_start..=gap_end] {
                            builder.push_raw_point(pt);
                        }
                        unmatched_segments.push(UnmatchedSegment {
                            start_index: gap_start,
                            end_index: gap_end,
                            point_count: gap_end - gap_start + 1,
                            reason: "no candidate road within search radius".to_owned(),
                        });
                    } else {
                        // Transition break between adjacent matched observations `last_idx` and `next_idx`.
                        unmatched_segments.push(UnmatchedSegment {
                            start_index: last_idx,
                            end_index: next_idx,
                            point_count: 0,
                            reason: "disconnected road network between consecutive observations"
                                .to_owned(),
                        });
                    }
                }
            }
        }

        // Trailing unmatched points after last matched sub-sequence.
        let last_matched_idx = subseqs.last().unwrap().states.last().unwrap().0;
        if last_matched_idx + 1 < n {
            let gap_start = last_matched_idx + 1;
            for pt in &points[gap_start..n] {
                builder.push_raw_point(pt);
            }
            unmatched_segments.push(UnmatchedSegment {
                start_index: gap_start,
                end_index: n - 1,
                point_count: n - gap_start,
                reason: "no candidate road within search radius".to_owned(),
            });
        }
    }

    let report = MatchReport {
        input_points: n,
        matched_points,
        unmatched_points,
        matched_ratio: matched_points as f64 / n as f64,
        mean_error_m: if matched_points > 0 {
            sum_error_m / matched_points as f64
        } else {
            0.0
        },
        max_error_m,
        unmatched_segments,
        data_source: "in_memory_graph".to_owned(),
    };

    Ok(builder.finish(report))
}

// ============================================================================
// HMM Math & Bounded Dijkstra Helpers
// ============================================================================

#[inline]
fn emission_log_prob(distance_m: f64, sigma_z: f64) -> f64 {
    let ratio = distance_m / sigma_z;
    -0.5 * ratio * ratio
}

#[inline]
fn transition_log_prob(route_dist_m: f64, gc_dist_m: f64) -> f64 {
    -((route_dist_m - gc_dist_m).abs() / TRANSITION_BETA_M)
}

fn normalize_log_scores(scores: &mut [f64]) {
    let max_val = scores
        .iter()
        .copied()
        .filter(|v| v.is_finite())
        .fold(f64::NEG_INFINITY, f64::max);
    if max_val.is_finite() {
        for s in scores.iter_mut() {
            if s.is_finite() {
                *s -= max_val;
            }
        }
    }
}

#[inline]
fn edge_length_m(graph: &RoadGraph, edge: &RoadEdge) -> f64 {
    if edge.length_m > 0.0 && edge.length_m.is_finite() {
        edge.length_m as f64
    } else {
        let a = graph.nodes[edge.from as usize].lat_lon();
        let b = graph.nodes[edge.to as usize].lat_lon();
        haversine_meters(a, b)
    }
}

#[inline]
fn same_location(a: LatLon, b: LatLon, eps_deg: f64) -> bool {
    (a.lat - b.lat).abs() <= eps_deg && (a.lon - b.lon).abs() <= eps_deg
}

fn collect_entry_nodes(graph: &RoadGraph, cands: &[EdgeProjection]) -> HashSet<u32> {
    let mut nodes = HashSet::with_capacity(cands.len() * 2);
    for c in cands {
        if let Some(edge) = graph.edges.get(c.edge_idx as usize) {
            nodes.insert(edge.from);
            if !edge.oneway {
                nodes.insert(edge.to);
            }
        }
    }
    nodes
}

#[derive(Debug, Clone, Copy)]
struct HeapState {
    cost: f64,
    node: u32,
}

impl PartialEq for HeapState {
    fn eq(&self, other: &Self) -> bool {
        self.node == other.node && self.cost.to_bits() == other.cost.to_bits()
    }
}

impl Eq for HeapState {}

impl Ord for HeapState {
    fn cmp(&self, other: &Self) -> Ordering {
        other
            .cost
            .total_cmp(&self.cost)
            .then_with(|| self.node.cmp(&other.node))
    }
}

impl PartialOrd for HeapState {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

/// Runs bounded Dijkstra from a candidate's exit node(s) until `max_dist` or until
/// all `target_nodes` have been settled.
fn bounded_dijkstra_from_candidate(
    graph: &RoadGraph,
    adj: &[Vec<u32>],
    source: EdgeProjection,
    max_dist: f64,
    profile: RoutingProfile,
    allow_private: bool,
    target_nodes: &HashSet<u32>,
) -> HashMap<u32, f64> {
    let edge = &graph.edges[source.edge_idx as usize];
    let len = edge_length_m(graph, edge);

    let mut dist: HashMap<u32, f64> = HashMap::new();
    let mut heap: BinaryHeap<HeapState> = BinaryHeap::new();

    let to_cost = (1.0 - source.t) * len;
    if to_cost <= max_dist {
        dist.insert(edge.to, to_cost);
        heap.push(HeapState {
            cost: to_cost,
            node: edge.to,
        });
    }

    if !edge.oneway {
        let from_cost = source.t * len;
        if from_cost <= max_dist {
            let replace = dist.get(&edge.from).is_none_or(|&d| from_cost < d);
            if replace {
                dist.insert(edge.from, from_cost);
                heap.push(HeapState {
                    cost: from_cost,
                    node: edge.from,
                });
            }
        }
    }

    let mut remaining_targets = target_nodes.len();
    let mut settled_targets: HashSet<u32> = HashSet::new();

    while let Some(HeapState { cost, node }) = heap.pop() {
        if cost > max_dist {
            break;
        }
        if let Some(&best) = dist.get(&node)
            && cost > best + 1e-9
        {
            continue;
        }

        if target_nodes.contains(&node) && settled_targets.insert(node) {
            remaining_targets = remaining_targets.saturating_sub(1);
            if remaining_targets == 0 {
                break;
            }
        }

        if let Some(out_edges) = adj.get(node as usize) {
            for &edge_idx in out_edges {
                let e = &graph.edges[edge_idx as usize];
                if !graph.edge_allows(e, profile, allow_private) {
                    continue;
                }
                let next_node = e.other_node(node);
                let next_cost = cost + edge_length_m(graph, e);
                if next_cost > max_dist {
                    continue;
                }
                if dist.get(&next_node).is_none_or(|&d| next_cost < d) {
                    dist.insert(next_node, next_cost);
                    heap.push(HeapState {
                        cost: next_cost,
                        node: next_node,
                    });
                }
            }
        }
    }

    dist
}

/// Computes the shortest-path route distance between two candidate projections,
/// handling same-edge fast paths cleanly and lazily caching one-to-many Dijkstra results.
#[allow(clippy::too_many_arguments)]
fn candidate_transition_distance(
    graph: &RoadGraph,
    adj: &[Vec<u32>],
    src: EdgeProjection,
    dst: EdgeProjection,
    max_dist: f64,
    profile: RoutingProfile,
    allow_private: bool,
    target_nodes: &HashSet<u32>,
    cached_dists: &mut Option<HashMap<u32, f64>>,
) -> Option<f64> {
    // Fast path: same edge.
    if src.edge_idx == dst.edge_idx {
        let edge = &graph.edges[src.edge_idx as usize];
        let len = edge_length_m(graph, edge);
        if dst.t >= src.t {
            let d = (dst.t - src.t) * len;
            return (d <= max_dist).then_some(d);
        }
        if !edge.oneway {
            let d = (src.t - dst.t) * len;
            return (d <= max_dist).then_some(d);
        }
        // Oneway edge with backward movement: allow tiny stationary GPS jitter with mild penalty,
        // or check if a legal loop around the graph is shorter.
        let back_d = (src.t - dst.t) * len;
        let jitter_opt = (back_d <= ONEWAY_JITTER_TOLERANCE_M).then_some(back_d * 2.0);
        let dists = cached_dists.get_or_insert_with(|| {
            bounded_dijkstra_from_candidate(
                graph,
                adj,
                src,
                max_dist,
                profile,
                allow_private,
                target_nodes,
            )
        });
        let loop_opt = dists
            .get(&edge.from)
            .map(|&d| d + dst.t * len)
            .filter(|&d| d <= max_dist);
        return match (jitter_opt, loop_opt) {
            (Some(a), Some(b)) => Some(a.min(b)),
            (Some(a), None) => Some(a),
            (None, Some(b)) => Some(b),
            (None, None) => None,
        };
    }

    // Cross-edge transition via cached one-to-many Dijkstra.
    let dists = cached_dists.get_or_insert_with(|| {
        bounded_dijkstra_from_candidate(
            graph,
            adj,
            src,
            max_dist,
            profile,
            allow_private,
            target_nodes,
        )
    });

    let dst_edge = &graph.edges[dst.edge_idx as usize];
    let dst_len = edge_length_m(graph, dst_edge);

    let mut best: Option<f64> = None;
    if let Some(&d_from) = dists.get(&dst_edge.from) {
        let total = d_from + dst.t * dst_len;
        if total <= max_dist {
            best = Some(total);
        }
    }
    if !dst_edge.oneway
        && let Some(&d_to) = dists.get(&dst_edge.to)
    {
        let total = d_to + (1.0 - dst.t) * dst_len;
        if total <= max_dist && best.is_none_or(|b| total < b) {
            best = Some(total);
        }
    }

    best
}

// ============================================================================
// Geometry Reconstruction & Sensor Interpolation
// ============================================================================

#[derive(Debug, Clone)]
struct GeometryVertex {
    point: LatLon,
    attrs: OsmAttributes,
}

/// Reconstructs the exact sequence of graph vertices and OSM attributes along the
/// shortest legal path from `src` to `dst`.
fn reconstruct_path_between(
    graph: &RoadGraph,
    adj: &[Vec<u32>],
    src: EdgeProjection,
    dst: EdgeProjection,
    max_dist: f64,
    profile: RoutingProfile,
    allow_private: bool,
) -> Option<Vec<GeometryVertex>> {
    let src_edge = &graph.edges[src.edge_idx as usize];
    let dst_edge = &graph.edges[dst.edge_idx as usize];
    let src_attrs = graph.edge_attributes(src_edge);
    let dst_attrs = graph.edge_attributes(dst_edge);

    // Same-edge direct movement.
    if src.edge_idx == dst.edge_idx {
        let len = edge_length_m(graph, src_edge);
        if dst.t >= src.t || !src_edge.oneway {
            return Some(vec![
                GeometryVertex {
                    point: src.projected,
                    attrs: src_attrs.clone(),
                },
                GeometryVertex {
                    point: dst.projected,
                    attrs: src_attrs,
                },
            ]);
        }
        let back_d = (src.t - dst.t) * len;
        if back_d <= ONEWAY_JITTER_TOLERANCE_M {
            return Some(vec![
                GeometryVertex {
                    point: src.projected,
                    attrs: src_attrs.clone(),
                },
                GeometryVertex {
                    point: dst.projected,
                    attrs: src_attrs,
                },
            ]);
        }
    }

    // Dijkstra with predecessor tracking to reconstruct intermediate graph nodes.
    let src_len = edge_length_m(graph, src_edge);
    let dst_len = edge_length_m(graph, dst_edge);

    let mut dist: HashMap<u32, f64> = HashMap::new();
    let mut prev: HashMap<u32, (u32, u32)> = HashMap::new();
    let mut heap: BinaryHeap<HeapState> = BinaryHeap::new();

    let to_cost = (1.0 - src.t) * src_len;
    if to_cost <= max_dist {
        dist.insert(src_edge.to, to_cost);
        heap.push(HeapState {
            cost: to_cost,
            node: src_edge.to,
        });
    }
    if !src_edge.oneway {
        let from_cost = src.t * src_len;
        if from_cost <= max_dist && dist.get(&src_edge.from).is_none_or(|&d| from_cost < d) {
            dist.insert(src_edge.from, from_cost);
            heap.push(HeapState {
                cost: from_cost,
                node: src_edge.from,
            });
        }
    }

    let mut targets = HashSet::new();
    targets.insert(dst_edge.from);
    if !dst_edge.oneway {
        targets.insert(dst_edge.to);
    }
    let mut settled_targets = HashSet::new();

    while let Some(HeapState { cost, node }) = heap.pop() {
        if cost > max_dist {
            break;
        }
        if let Some(&best) = dist.get(&node)
            && cost > best + 1e-9
        {
            continue;
        }
        if targets.contains(&node) {
            settled_targets.insert(node);
            if settled_targets.len() == targets.len() {
                break;
            }
        }
        if let Some(out_edges) = adj.get(node as usize) {
            for &edge_idx in out_edges {
                let e = &graph.edges[edge_idx as usize];
                if !graph.edge_allows(e, profile, allow_private) {
                    continue;
                }
                let next_node = e.other_node(node);
                let next_cost = cost + edge_length_m(graph, e);
                if next_cost > max_dist {
                    continue;
                }
                if dist.get(&next_node).is_none_or(|&d| next_cost < d) {
                    dist.insert(next_node, next_cost);
                    prev.insert(next_node, (node, edge_idx));
                    heap.push(HeapState {
                        cost: next_cost,
                        node: next_node,
                    });
                }
            }
        }
    }

    // Choose best entry node into `dst_edge`.
    let mut best_entry: Option<(u32, f64)> = None;
    if let Some(&d_from) = dist.get(&dst_edge.from) {
        let total = d_from + dst.t * dst_len;
        if total <= max_dist {
            best_entry = Some((dst_edge.from, total));
        }
    }
    if !dst_edge.oneway
        && let Some(&d_to) = dist.get(&dst_edge.to)
    {
        let total = d_to + (1.0 - dst.t) * dst_len;
        if total <= max_dist && best_entry.is_none_or(|(_, b)| total < b) {
            best_entry = Some((dst_edge.to, total));
        }
    }

    let (entry_node, _) = best_entry?;

    // Backtrack intermediate edges from `entry_node` back to the seeded exit node.
    let mut mid_steps: Vec<(u32, u32)> = Vec::new(); // (node_reached, edge_idx)
    let mut cur = entry_node;
    while let Some(&(parent, edge_idx)) = prev.get(&cur) {
        mid_steps.push((cur, edge_idx));
        cur = parent;
    }
    let exit_node = cur;
    mid_steps.reverse();

    // Assemble geometry vertices with segment-start OSM attributes.
    let mut verts: Vec<GeometryVertex> = Vec::with_capacity(mid_steps.len() + 3);
    verts.push(GeometryVertex {
        point: src.projected,
        attrs: src_attrs,
    });

    let exit_ll = graph.nodes[exit_node as usize].lat_lon();
    let exit_outgoing_attrs = if let Some(&(_, first_mid_edge)) = mid_steps.first() {
        graph.edge_attributes(&graph.edges[first_mid_edge as usize])
    } else {
        dst_attrs.clone()
    };
    if !same_location(src.projected, exit_ll, 1e-7) {
        verts.push(GeometryVertex {
            point: exit_ll,
            attrs: exit_outgoing_attrs,
        });
    } else {
        verts[0].attrs = exit_outgoing_attrs;
    }

    for (idx, &(node_id, _)) in mid_steps.iter().enumerate() {
        let ll = graph.nodes[node_id as usize].lat_lon();
        let next_attrs = if let Some(&(_, next_edge)) = mid_steps.get(idx + 1) {
            graph.edge_attributes(&graph.edges[next_edge as usize])
        } else {
            dst_attrs.clone()
        };
        if !same_location(verts.last().unwrap().point, ll, 1e-7) {
            verts.push(GeometryVertex {
                point: ll,
                attrs: next_attrs,
            });
        }
    }

    if !same_location(verts.last().unwrap().point, dst.projected, 1e-7) || verts.len() == 1 {
        verts.push(GeometryVertex {
            point: dst.projected,
            attrs: dst_attrs,
        });
    } else {
        verts.last_mut().unwrap().attrs = dst_attrs;
    }

    Some(verts)
}

/// Builder keeping `RoutedPath` vectors and sensor vectors strictly aligned.
struct MatchedTraceBuilder {
    path: RoutedPath,
    time_ms: Vec<Option<i64>>,
    hr: Vec<Option<f64>>,
    cad: Vec<Option<f64>>,
    atemp: Vec<Option<f64>>,
    power: Vec<Option<f64>>,
}

impl MatchedTraceBuilder {
    fn new() -> Self {
        Self {
            path: RoutedPath::default(),
            time_ms: Vec::new(),
            hr: Vec::new(),
            cad: Vec::new(),
            atemp: Vec::new(),
            power: Vec::new(),
        }
    }

    fn is_empty(&self) -> bool {
        self.path.is_empty()
    }

    fn last_lat_lon(&self) -> Option<LatLon> {
        let len = self.path.len();
        if len == 0 {
            None
        } else {
            Some(LatLon {
                lat: self.path.lat[len - 1],
                lon: self.path.lng[len - 1],
            })
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn push(
        &mut self,
        point: LatLon,
        ele: f64,
        attrs: OsmAttributes,
        time_ms: Option<i64>,
        hr: Option<f64>,
        cad: Option<f64>,
        atemp: Option<f64>,
        power: Option<f64>,
    ) {
        self.path.lng.push(point.lon);
        self.path.lat.push(point.lat);
        self.path.ele.push(ele);
        self.path.surface.push(attrs.surface);
        self.path.highway.push(attrs.highway);
        self.path.sac_scale.push(attrs.sac_scale);
        self.path.mtb_scale.push(attrs.mtb_scale);
        self.time_ms.push(time_ms);
        self.hr.push(hr);
        self.cad.push(cad);
        self.atemp.push(atemp);
        self.power.push(power);
    }

    fn push_trace_point(&mut self, point: LatLon, obs: &TracePoint, attrs: OsmAttributes) {
        self.push(
            point,
            obs.ele.unwrap_or(f64::NAN),
            attrs,
            obs.time_ms,
            obs.hr,
            obs.cad,
            obs.atemp,
            obs.power,
        );
    }

    fn push_raw_point(&mut self, obs: &TracePoint) {
        self.push_trace_point(obs.lat_lon(), obs, OsmAttributes::default());
    }

    fn finish(self, report: MatchReport) -> MatchedTrace {
        MatchedTrace {
            path: self.path,
            time_ms: self.time_ms,
            hr: self.hr,
            cad: self.cad,
            atemp: self.atemp,
            power: self.power,
            report,
        }
    }
}

/// Emits vertices `verts` between `obs_a` and `obs_b`, proportionally interpolating
/// elevation, timestamp, and watch sensor channels by cumulative arc-length `s / total_s`.
fn emit_interpolated_segment(
    builder: &mut MatchedTraceBuilder,
    verts: &[GeometryVertex],
    obs_a: &TracePoint,
    obs_b: &TracePoint,
    skip_first: bool,
) {
    if verts.is_empty() {
        return;
    }

    let m = verts.len();
    let mut cum_dist = vec![0.0f64; m];
    for k in 1..m {
        cum_dist[k] = cum_dist[k - 1] + haversine_meters(verts[k - 1].point, verts[k].point);
    }
    let total_s = cum_dist[m - 1];

    let start_k = if skip_first && !builder.is_empty() {
        1
    } else {
        0
    };

    for k in start_k..m {
        let is_first = k == 0;
        let is_last = k == m - 1;
        let frac = if is_first {
            0.0
        } else if is_last {
            1.0
        } else if total_s > 1e-9 {
            (cum_dist[k] / total_s).clamp(0.0, 1.0)
        } else {
            k as f64 / (m - 1) as f64
        };

        let ele = interp_opt_f64(obs_a.ele, obs_b.ele, frac, is_first, is_last).unwrap_or(f64::NAN);
        let time_ms = interp_opt_i64(obs_a.time_ms, obs_b.time_ms, frac, is_first, is_last);
        let hr = interp_opt_f64(obs_a.hr, obs_b.hr, frac, is_first, is_last);
        let cad = interp_opt_f64(obs_a.cad, obs_b.cad, frac, is_first, is_last);
        let atemp = interp_opt_f64(obs_a.atemp, obs_b.atemp, frac, is_first, is_last);
        let power = interp_opt_f64(obs_a.power, obs_b.power, frac, is_first, is_last);

        builder.push(
            verts[k].point,
            ele,
            verts[k].attrs.clone(),
            time_ms,
            hr,
            cad,
            atemp,
            power,
        );
    }
}

#[inline]
fn interp_opt_f64(
    a: Option<f64>,
    b: Option<f64>,
    frac: f64,
    is_first: bool,
    is_last: bool,
) -> Option<f64> {
    if is_first {
        return a;
    }
    if is_last {
        return b;
    }
    match (a, b) {
        (Some(va), Some(vb)) => Some(va + frac * (vb - va)),
        _ => None,
    }
}

#[inline]
fn interp_opt_i64(
    a: Option<i64>,
    b: Option<i64>,
    frac: f64,
    is_first: bool,
    is_last: bool,
) -> Option<i64> {
    if is_first {
        return a;
    }
    if is_last {
        return b;
    }
    match (a, b) {
        (Some(va), Some(vb)) => Some((va as f64 + frac * (vb - va) as f64).round() as i64),
        _ => None,
    }
}

// ============================================================================
// Offline Region Discovery
// ============================================================================

/// Looks up an installed offline region pack under `regions_dir` and loads its `roads.bin`.
fn load_local_region_graph(
    regions_dir: &Path,
    trace_bbox: &BBox,
    explicit_region: Option<&str>,
) -> CliResult<Option<(String, RoadGraph)>> {
    if !regions_dir.is_dir() {
        return Ok(None);
    }

    if let Some(name) = explicit_region {
        let region_dir = regions_dir.join(name);
        let manifest_path = region_dir.join("manifest.json");
        let graph_path = region_dir.join("roads.bin");
        if manifest_path.is_file() && graph_path.is_file() {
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
            if manifest.has_graph {
                let graph = RoadGraph::load_from_file(&graph_path)?;
                return Ok(Some((manifest.name, graph)));
            }
        }
        return Ok(None);
    }

    let mut candidates: Vec<(String, std::path::PathBuf)> = Vec::new();
    let entries = fs::read_dir(regions_dir)?;
    for entry in entries.flatten() {
        let dir = entry.path();
        if !dir.is_dir() {
            continue;
        }
        let manifest_path = dir.join("manifest.json");
        let graph_path = dir.join("roads.bin");
        if !manifest_path.is_file() || !graph_path.is_file() {
            continue;
        }
        let Ok(raw) = fs::read_to_string(&manifest_path) else {
            continue;
        };
        let Ok(manifest) = serde_json::from_str::<RegionManifest>(&raw) else {
            continue;
        };
        if manifest.has_graph && manifest.bbox.contains_bbox(trace_bbox) {
            candidates.push((manifest.name, graph_path));
        }
    }

    candidates.sort_by(|a, b| a.0.cmp(&b.0));
    if let Some((name, graph_path)) = candidates.into_iter().next() {
        let graph = RoadGraph::load_from_file(&graph_path)?;
        return Ok(Some((name, graph)));
    }

    Ok(None)
}

// ============================================================================
// Online Overpass In-Memory Graph Fetching (STRICT NO DISK CACHE)
// ============================================================================

#[derive(Debug, Deserialize)]
struct OverpassResponse {
    #[serde(default)]
    elements: Vec<OverpassElement>,
}

#[derive(Debug, Deserialize)]
#[serde(tag = "type", rename_all = "lowercase")]
enum OverpassElement {
    Node {
        id: i64,
        lat: f64,
        lon: f64,
    },
    Way {
        #[allow(dead_code)]
        id: i64,
        #[serde(default)]
        nodes: Vec<i64>,
        #[serde(default)]
        tags: HashMap<String, String>,
    },
    #[serde(other)]
    Other,
}

fn fetch_overpass_graph_in_memory(
    config: &Config,
    bbox: BBox,
    profile: RoutingProfile,
) -> CliResult<RoadGraph> {
    let way_filter = match profile {
        RoutingProfile::Water => "way[\"waterway\"]",
        RoutingProfile::Railway => "way[\"railway\"]",
        _ => "way[\"highway\"]",
    };

    let query = format!(
        "[out:json][timeout:25];({way_filter}({:.6},{:.6},{:.6},{:.6}););(._;>;);out body;",
        bbox.south, bbox.west, bbox.north, bbox.east
    );

    let client = Client::builder()
        .timeout(Duration::from_secs(config.http_timeout_secs))
        .user_agent(&config.user_agent)
        .build()
        .map_err(|e| CliError::Network(format!("failed to build HTTP client: {e}")))?;

    let resp = client
        .post(&config.overpass_url)
        .form(&[("data", query.as_str())])
        .send()
        .map_err(|e| CliError::Network(format!("Overpass request failed: {e}")))?;

    if !resp.status().is_success() {
        return Err(CliError::Network(format!(
            "Overpass returned HTTP {}",
            resp.status()
        )));
    }

    let body: OverpassResponse = resp
        .json()
        .map_err(|e| CliError::Network(format!("invalid Overpass JSON response: {e}")))?;

    Ok(build_graph_from_overpass(bbox, body))
}

fn build_graph_from_overpass(bbox: BBox, resp: OverpassResponse) -> RoadGraph {
    let mut graph = RoadGraph::new(bbox);
    let mut node_map: HashMap<i64, u32> = HashMap::new();
    let mut string_map: HashMap<String, u16> = HashMap::new();

    let mut ways: Vec<(Vec<i64>, HashMap<String, String>)> = Vec::new();

    for elem in resp.elements {
        match elem {
            OverpassElement::Node { id, lat, lon } => {
                if let std::collections::hash_map::Entry::Vacant(e) = node_map.entry(id) {
                    let idx = graph.nodes.len() as u32;
                    graph.nodes.push(RoadNode { id, lat, lon });
                    e.insert(idx);
                }
            }
            OverpassElement::Way { nodes, tags, .. } => {
                if nodes.len() >= 2 {
                    ways.push((nodes, tags));
                }
            }
            OverpassElement::Other => {}
        }
    }

    let mut intern = |graph: &mut RoadGraph, val: Option<&String>| -> Option<u16> {
        let s = val?.trim();
        if s.is_empty() {
            return None;
        }
        if let Some(&idx) = string_map.get(s) {
            return Some(idx);
        }
        let idx = u16::try_from(graph.strings.len()).ok()?;
        graph.strings.push(s.to_owned());
        string_map.insert(s.to_owned(), idx);
        Some(idx)
    };

    for (way_nodes, tags) in ways {
        let access_flags = osm_tags_to_access_flags(&tags);
        if access_flags == 0 {
            continue;
        }

        let oneway_tag = tags.get("oneway").map(String::as_str);
        let reverse_oneway = oneway_tag == Some("-1");
        let oneway = matches!(oneway_tag, Some("yes" | "1" | "true"))
            || reverse_oneway
            || matches!(
                tags.get("highway").map(String::as_str),
                Some("motorway" | "motorway_link")
            )
            || tags.get("junction").map(String::as_str) == Some("roundabout");

        let highway = intern(&mut graph, tags.get("highway"));
        let surface = intern(&mut graph, tags.get("surface"));
        let sac_scale = intern(&mut graph, tags.get("sac_scale"));
        let mtb_scale = intern(&mut graph, tags.get("mtb:scale"));

        for pair in way_nodes.windows(2) {
            let (Some(&u), Some(&v)) = (node_map.get(&pair[0]), node_map.get(&pair[1])) else {
                continue;
            };
            if u == v {
                continue;
            }
            let (from, to) = if reverse_oneway { (v, u) } else { (u, v) };
            let len = haversine_meters(
                graph.nodes[from as usize].lat_lon(),
                graph.nodes[to as usize].lat_lon(),
            ) as f32;

            graph.edges.push(RoadEdge {
                from,
                to,
                length_m: len,
                oneway,
                highway,
                surface,
                sac_scale,
                mtb_scale,
                access_flags,
            });
        }
    }

    graph
}

fn osm_tags_to_access_flags(tags: &HashMap<String, String>) -> u16 {
    let mut flags = 0u16;

    if tags.contains_key("waterway") {
        flags |= access::WATER;
    }
    if tags.contains_key("railway") {
        flags |= access::RAIL;
    }

    if let Some(hw) = tags.get("highway").map(String::as_str) {
        match hw {
            "motorway" | "motorway_link" => {
                flags |= access::MOTOR;
            }
            "trunk" | "trunk_link" => {
                flags |= access::MOTOR;
            }
            "primary" | "primary_link" | "secondary" | "secondary_link" | "tertiary"
            | "tertiary_link" | "unclassified" | "residential" | "living_street" | "service"
            | "road" | "track" => {
                flags |= access::FOOT | access::BIKE | access::MOTOR;
            }
            "cycleway" => {
                flags |= access::BIKE | access::FOOT;
            }
            "path" | "bridleway" => {
                flags |= access::FOOT | access::BIKE;
            }
            "footway" | "pedestrian" | "steps" => {
                flags |= access::FOOT;
            }
            _ => {
                flags |= access::FOOT;
            }
        }
    }

    // Explicit tag overrides.
    match tags.get("foot").map(String::as_str) {
        Some("no" | "private") => flags &= !access::FOOT,
        Some("yes" | "designated" | "permissive") => flags |= access::FOOT,
        _ => {}
    }
    match tags.get("bicycle").map(String::as_str) {
        Some("no" | "private") => flags &= !access::BIKE,
        Some("yes" | "designated" | "permissive") => flags |= access::BIKE,
        _ => {}
    }
    if matches!(
        tags.get("motor_vehicle")
            .or_else(|| tags.get("vehicle"))
            .map(String::as_str),
        Some("no" | "private")
    ) {
        flags &= !access::MOTOR;
    }
    if matches!(
        tags.get("access").map(String::as_str),
        Some("private" | "no")
    ) {
        flags |= access::PRIVATE;
    }

    flags
}

// ============================================================================
// Remote Map-Matching API Fallback (Valhalla / GraphHopper)
// ============================================================================

fn match_via_remote_api(
    config: &Config,
    remote_url: &str,
    points: &[TracePoint],
    options: &MatchOptions,
) -> CliResult<MatchedTrace> {
    let client = Client::builder()
        .timeout(Duration::from_secs(config.http_timeout_secs))
        .user_agent(&config.user_agent)
        .build()
        .map_err(|e| CliError::Network(format!("failed to build HTTP client: {e}")))?;

    let is_valhalla = remote_url.contains("trace_route") || remote_url.contains("valhalla");

    let json: serde_json::Value = if is_valhalla {
        let costing = match options.profile {
            RoutingProfile::Foot => "pedestrian",
            RoutingProfile::Bike
            | RoutingProfile::RacingBike
            | RoutingProfile::GravelBike
            | RoutingProfile::MountainBike => "bicycle",
            RoutingProfile::Motorcycle => "motorcycle",
            RoutingProfile::Water | RoutingProfile::Railway => "pedestrian",
        };
        let shape: Vec<serde_json::Value> = points
            .iter()
            .map(|p| {
                let mut obj = serde_json::json!({ "lat": p.lat, "lon": p.lon });
                if let Some(t) = p.time_ms {
                    obj["time"] = serde_json::json!(t / 1000);
                }
                obj
            })
            .collect();
        let payload = serde_json::json!({
            "shape": shape,
            "costing": costing,
            "shape_match": "map_snap",
            "trace_options": {
                "gps_accuracy": options.gps_accuracy_m,
                "search_radius": options.search_radius_m,
            }
        });
        let resp = client
            .post(remote_url)
            .json(&payload)
            .send()
            .map_err(|e| CliError::Network(format!("remote match API request failed: {e}")))?;
        if !resp.status().is_success() {
            return Err(CliError::Network(format!(
                "remote match API returned HTTP {}",
                resp.status()
            )));
        }
        resp.json()
            .map_err(|e| CliError::Network(format!("invalid remote match API JSON: {e}")))?
    } else {
        // GraphHopper /match style: POST GPX body with profile query parameter.
        let mut gpx = String::from(
            r#"<?xml version="1.0" encoding="UTF-8"?><gpx version="1.1"><trk><trkseg>"#,
        );
        for p in points {
            gpx.push_str(&format!(
                r#"<trkpt lat="{}" lon="{}"></trkpt>"#,
                p.lat, p.lon
            ));
        }
        gpx.push_str("</trkseg></trk></gpx>");

        let profile = options.profile.graphhopper_profile().unwrap_or("foot");
        let resp = client
            .post(remote_url)
            .query(&[
                ("profile", profile),
                ("points_encoded", "false"),
                ("gps_accuracy", &options.gps_accuracy_m.to_string()),
            ])
            .header("Content-Type", "application/gpx+xml")
            .body(gpx)
            .send()
            .map_err(|e| CliError::Network(format!("remote match API request failed: {e}")))?;
        if !resp.status().is_success() {
            return Err(CliError::Network(format!(
                "remote match API returned HTTP {}",
                resp.status()
            )));
        }
        resp.json()
            .map_err(|e| CliError::Network(format!("invalid remote match API JSON: {e}")))?
    };

    let matched_coords = extract_remote_matched_coords(&json)?;
    if matched_coords.is_empty() {
        return Err(CliError::Routing(
            "remote match API returned an empty geometry".to_owned(),
        ));
    }

    // Build RoutedPath and project input timestamps/sensors onto matched polyline.
    let mut builder = MatchedTraceBuilder::new();
    let m = matched_coords.len();
    let mut cum_dist = vec![0.0f64; m];
    for k in 1..m {
        cum_dist[k] = cum_dist[k - 1] + haversine_meters(matched_coords[k - 1], matched_coords[k]);
    }
    let total_len = cum_dist[m - 1];

    // Map each input observation onto nearest segment of the matched polyline to compute errors.
    let mut sum_err = 0.0f64;
    let mut max_err = 0.0f64;
    for pt in points {
        let obs = pt.lat_lon();
        let mut best_d = f64::INFINITY;
        for seg in matched_coords.windows(2) {
            let (_, _, d) = project_point_on_segment(obs, seg[0], seg[1]);
            if d < best_d {
                best_d = d;
            }
        }
        if m == 1 {
            best_d = haversine_meters(obs, matched_coords[0]);
        }
        sum_err += best_d;
        if best_d > max_err {
            max_err = best_d;
        }
    }

    let first_obs = &points[0];
    let last_obs = &points[points.len() - 1];
    for (k, &coord) in matched_coords.iter().enumerate() {
        let is_first = k == 0;
        let is_last = k == m - 1;
        let frac = if total_len > 1e-9 {
            (cum_dist[k] / total_len).clamp(0.0, 1.0)
        } else if m > 1 {
            k as f64 / (m - 1) as f64
        } else {
            0.0
        };
        builder.push(
            coord,
            interp_opt_f64(first_obs.ele, last_obs.ele, frac, is_first, is_last)
                .unwrap_or(f64::NAN),
            OsmAttributes::default(),
            interp_opt_i64(first_obs.time_ms, last_obs.time_ms, frac, is_first, is_last),
            interp_opt_f64(first_obs.hr, last_obs.hr, frac, is_first, is_last),
            interp_opt_f64(first_obs.cad, last_obs.cad, frac, is_first, is_last),
            interp_opt_f64(first_obs.atemp, last_obs.atemp, frac, is_first, is_last),
            interp_opt_f64(first_obs.power, last_obs.power, frac, is_first, is_last),
        );
    }

    let n = points.len();
    let report = MatchReport {
        input_points: n,
        matched_points: n,
        unmatched_points: 0,
        matched_ratio: 1.0,
        mean_error_m: sum_err / n as f64,
        max_error_m: max_err,
        unmatched_segments: Vec::new(),
        data_source: "remote_match_api".to_owned(),
    };

    Ok(builder.finish(report))
}

fn extract_remote_matched_coords(json: &serde_json::Value) -> CliResult<Vec<LatLon>> {
    // 1. Valhalla `/trace_route`: `trip.legs[].shape` (polyline6).
    if let Some(legs) = json
        .get("trip")
        .and_then(|t| t.get("legs"))
        .and_then(|l| l.as_array())
    {
        let mut coords = Vec::new();
        for leg in legs {
            if let Some(shape) = leg.get("shape").and_then(|s| s.as_str()) {
                let decoded = decode_polyline(shape, 1e6);
                for pt in decoded {
                    if coords
                        .last()
                        .is_none_or(|&prev| !same_location(prev, pt, 1e-7))
                    {
                        coords.push(pt);
                    }
                }
            }
        }
        if !coords.is_empty() {
            return Ok(coords);
        }
    }

    // 2. GraphHopper `/match`: `paths[0].points.coordinates` (GeoJSON [lon, lat, ele?])
    //    or encoded polyline5 string `paths[0].points`.
    if let Some(path0) = json
        .get("paths")
        .and_then(|p| p.as_array())
        .and_then(|arr| arr.first())
        && let Some(pts) = path0.get("points")
    {
        if let Some(coords_arr) = pts.get("coordinates").and_then(|c| c.as_array()) {
            let mut coords = Vec::with_capacity(coords_arr.len());
            for item in coords_arr {
                if let Some(a) = item.as_array()
                    && a.len() >= 2
                    && let (Some(lon), Some(lat)) = (a[0].as_f64(), a[1].as_f64())
                {
                    coords.push(LatLon { lat, lon });
                }
            }
            if !coords.is_empty() {
                return Ok(coords);
            }
        } else if let Some(encoded) = pts.as_str() {
            let coords = decode_polyline(encoded, 1e5);
            if !coords.is_empty() {
                return Ok(coords);
            }
        }
    }

    Err(CliError::Network(
        "unrecognized remote map-matching API response format".to_owned(),
    ))
}

fn decode_polyline(encoded: &str, precision: f64) -> Vec<LatLon> {
    let bytes = encoded.as_bytes();
    let mut index = 0usize;
    let mut lat: i64 = 0;
    let mut lon: i64 = 0;
    let mut out = Vec::new();

    while index < bytes.len() {
        let mut shift = 0;
        let mut result: i64 = 0;
        loop {
            if index >= bytes.len() {
                return out;
            }
            let b = (bytes[index] as i64) - 63;
            index += 1;
            result |= (b & 0x1f) << shift;
            shift += 5;
            if b < 0x20 {
                break;
            }
        }
        let dlat = if (result & 1) != 0 {
            !(result >> 1)
        } else {
            result >> 1
        };
        lat += dlat;

        shift = 0;
        result = 0;
        loop {
            if index >= bytes.len() {
                return out;
            }
            let b = (bytes[index] as i64) - 63;
            index += 1;
            result |= (b & 0x1f) << shift;
            shift += 5;
            if b < 0x20 {
                break;
            }
        }
        let dlon = if (result & 1) != 0 {
            !(result >> 1)
        } else {
            result >> 1
        };
        lon += dlon;

        out.push(LatLon {
            lat: lat as f64 / precision,
            lon: lon as f64 / precision,
        });
    }

    out
}

// ============================================================================
// Unit Tests
// ============================================================================

#[cfg(test)]
mod tests {
    use super::*;

    /// Builds a forked L-shaped trail network around (46.51, 6.61):
    ///
    /// - Node 0 (46.5100, 6.6100) -> Node 1 (46.5100, 6.6140) [main path, ~306m east, path/dirt/T2]
    /// - Node 1 (46.5100, 6.6140) -> Node 2 (46.5130, 6.6140) [north branch, ~334m north, path/gravel/T3]
    /// - Node 1 (46.5100, 6.6140) -> Node 3 (46.5100, 6.6180) [east branch, ~306m east, track/asphalt]
    /// - Node 4 (46.5105, 6.6100) -> Node 5 (46.5105, 6.6140) [parallel bike-only lane ~55m north]
    fn forked_trail_graph() -> RoadGraph {
        let bbox = BBox::new(6.60, 46.50, 6.63, 46.53).unwrap();
        let mut g = RoadGraph::new(bbox);

        let hw_path = g.intern_string("path");
        let hw_track = g.intern_string("track");
        let hw_cycleway = g.intern_string("cycleway");
        let surf_dirt = g.intern_string("dirt");
        let surf_gravel = g.intern_string("gravel");
        let surf_asphalt = g.intern_string("asphalt");
        let sac_t2 = g.intern_string("mountain_hiking");
        let sac_t3 = g.intern_string("demanding_mountain_hiking");

        let coords = [
            (1, 46.5100, 6.6100), // 0
            (2, 46.5100, 6.6140), // 1 (fork junction)
            (3, 46.5130, 6.6140), // 2 (north branch)
            (4, 46.5100, 6.6180), // 3 (east branch)
            (5, 46.5105, 6.6100), // 4 (parallel bike-only start)
            (6, 46.5105, 6.6140), // 5 (parallel bike-only end)
        ];
        for (id, lat, lon) in coords {
            g.nodes.push(RoadNode { id, lat, lon });
        }

        let mut add_edge = |from: u32,
                            to: u32,
                            highway: Option<u16>,
                            surface: Option<u16>,
                            sac_scale: Option<u16>,
                            access_flags: u16| {
            let len = haversine_meters(
                g.nodes[from as usize].lat_lon(),
                g.nodes[to as usize].lat_lon(),
            ) as f32;
            g.edges.push(RoadEdge {
                from,
                to,
                length_m: len,
                oneway: false,
                highway,
                surface,
                sac_scale,
                mtb_scale: None,
                access_flags,
            });
        };

        // Edge 0: 0 <-> 1 (main foot+bike trail)
        add_edge(
            0,
            1,
            hw_path,
            surf_dirt,
            sac_t2,
            access::FOOT | access::BIKE,
        );
        // Edge 1: 1 <-> 2 (north foot trail, private=false)
        add_edge(1, 2, hw_path, surf_gravel, sac_t3, access::FOOT);
        // Edge 2: 1 <-> 3 (east track, foot+bike, private)
        add_edge(
            1,
            3,
            hw_track,
            surf_asphalt,
            None,
            access::FOOT | access::BIKE | access::PRIVATE,
        );
        // Edge 3: 4 <-> 5 (parallel bike-only lane)
        add_edge(4, 5, hw_cycleway, surf_asphalt, None, access::BIKE);

        g
    }

    #[test]
    fn test_hmm_snaps_noisy_watch_trace_around_l_fork() {
        let g = forked_trail_graph();

        // Noisy GPS observations walking east along edge 0 (lat ~ 46.5100) then turning north
        // along edge 1 (lon ~ 6.6140), with ±15–22m perpendicular jitter (~0.00015-0.00020 deg).
        let trace = vec![
            TracePoint {
                lat: 46.51015,
                lon: 6.6105,
                ele: Some(500.0),
                time_ms: Some(0),
                ..Default::default()
            },
            TracePoint {
                lat: 46.50985,
                lon: 6.6115,
                ele: Some(505.0),
                time_ms: Some(60_000),
                ..Default::default()
            },
            TracePoint {
                lat: 46.51018,
                lon: 6.6125,
                ele: Some(510.0),
                time_ms: Some(120_000),
                ..Default::default()
            },
            TracePoint {
                lat: 46.50982,
                lon: 6.6135,
                ele: Some(515.0),
                time_ms: Some(180_000),
                ..Default::default()
            },
            // Turn north along edge 1:
            TracePoint {
                lat: 46.5106,
                lon: 6.61420,
                ele: Some(530.0),
                time_ms: Some(240_000),
                ..Default::default()
            },
            TracePoint {
                lat: 46.5114,
                lon: 6.61380,
                ele: Some(550.0),
                time_ms: Some(300_000),
                ..Default::default()
            },
            TracePoint {
                lat: 46.5122,
                lon: 6.61418,
                ele: Some(570.0),
                time_ms: Some(360_000),
                ..Default::default()
            },
            TracePoint {
                lat: 46.5128,
                lon: 6.61385,
                ele: Some(585.0),
                time_ms: Some(420_000),
                ..Default::default()
            },
        ];

        let opts = MatchOptions {
            profile: RoutingProfile::Foot,
            gps_accuracy_m: 15.0,
            search_radius_m: 60.0,
            ..MatchOptions::default()
        };

        let matched = match_on_graph(&g, &trace, &opts).unwrap();
        assert_eq!(matched.report.input_points, 8);
        assert_eq!(matched.report.matched_points, 8);
        assert_eq!(matched.report.unmatched_points, 0);
        assert!((matched.report.matched_ratio - 1.0).abs() < 1e-9);
        assert!(matched.report.unmatched_segments.is_empty());
        // Perpendicular jitter is ~15–22m, so mean error should be in [10, 25]m.
        assert!(
            matched.report.mean_error_m > 10.0 && matched.report.mean_error_m < 25.0,
            "unexpected mean_error_m: {}",
            matched.report.mean_error_m
        );
        assert!(matched.report.max_error_m >= matched.report.mean_error_m);

        // Verify snapped geometry includes the corner junction node (46.5100, 6.6140).
        let has_corner = matched
            .path
            .lat
            .iter()
            .zip(matched.path.lng.iter())
            .any(|(&lat, &lon)| (lat - 46.5100).abs() < 1e-6 && (lon - 6.6140).abs() < 1e-6);
        assert!(
            has_corner,
            "expected L-corner junction node in matched path"
        );

        // Verify OSM attributes from both edges are attached.
        assert!(
            matched
                .path
                .highway
                .iter()
                .any(|h| h.as_deref() == Some("path"))
        );
        assert!(
            matched
                .path
                .surface
                .iter()
                .any(|s| s.as_deref() == Some("dirt"))
        );
        assert!(
            matched
                .path
                .surface
                .iter()
                .any(|s| s.as_deref() == Some("gravel"))
        );
        assert!(
            matched
                .path
                .sac_scale
                .iter()
                .any(|s| s.as_deref() == Some("mountain_hiking"))
        );
        assert!(
            matched
                .path
                .sac_scale
                .iter()
                .any(|s| s.as_deref() == Some("demanding_mountain_hiking"))
        );
    }

    #[test]
    fn test_gap_strategy_keep_vs_strict_on_off_trail_middle() {
        let g = forked_trail_graph();

        // Start on edge 0, detour ~300m south off-trail for 2 points, then rejoin edge 1.
        let trace = vec![
            TracePoint {
                lat: 46.51005,
                lon: 6.6110,
                time_ms: Some(1_000),
                hr: Some(130.0),
                ..Default::default()
            },
            TracePoint {
                lat: 46.51005,
                lon: 6.6125,
                time_ms: Some(2_000),
                hr: Some(135.0),
                ..Default::default()
            },
            // Off-trail gap (>250m south of edge 0):
            TracePoint {
                lat: 46.5070,
                lon: 6.6130,
                time_ms: Some(3_000),
                hr: Some(155.0),
                cad: Some(85.0),
                ..Default::default()
            },
            TracePoint {
                lat: 46.5070,
                lon: 6.6145,
                time_ms: Some(4_000),
                hr: Some(160.0),
                cad: Some(88.0),
                ..Default::default()
            },
            // Back on north branch (edge 1):
            TracePoint {
                lat: 46.5115,
                lon: 6.61405,
                time_ms: Some(5_000),
                hr: Some(145.0),
                ..Default::default()
            },
            TracePoint {
                lat: 46.5125,
                lon: 6.61405,
                time_ms: Some(6_000),
                hr: Some(140.0),
                ..Default::default()
            },
        ];

        // 1. GapStrategy::Keep preserves unmatched middle points verbatim and reports them.
        let keep_opts = MatchOptions {
            profile: RoutingProfile::Foot,
            gap_strategy: GapStrategy::Keep,
            search_radius_m: 40.0,
            ..MatchOptions::default()
        };
        let kept = match_on_graph(&g, &trace, &keep_opts).unwrap();
        assert_eq!(kept.report.input_points, 6);
        assert_eq!(kept.report.matched_points, 4);
        assert_eq!(kept.report.unmatched_points, 2);
        assert!((kept.report.matched_ratio - (4.0 / 6.0)).abs() < 1e-9);
        assert_eq!(kept.report.unmatched_segments.len(), 1);
        assert_eq!(kept.report.unmatched_segments[0].start_index, 2);
        assert_eq!(kept.report.unmatched_segments[0].end_index, 3);
        assert_eq!(kept.report.unmatched_segments[0].point_count, 2);

        // Verify raw off-trail point (46.5070, 6.6130) is preserved verbatim with HR=155 & None OSM attrs.
        let off_idx = kept
            .path
            .lat
            .iter()
            .position(|&lat| (lat - 46.5070).abs() < 1e-9)
            .expect("off-trail point should be preserved verbatim");
        assert_eq!(kept.hr[off_idx], Some(155.0));
        assert_eq!(kept.cad[off_idx], Some(85.0));
        assert_eq!(kept.time_ms[off_idx], Some(3_000));
        assert_eq!(kept.path.highway[off_idx], None);

        // 2. GapStrategy::Strict returns CliError::Routing on the gap.
        let strict_opts = MatchOptions {
            gap_strategy: GapStrategy::Strict,
            ..keep_opts.clone()
        };
        let err = match_on_graph(&g, &trace, &strict_opts).unwrap_err();
        assert_eq!(err.exit_code(), crate::types::exit_code::ROUTING);

        // 3. GapStrategy::Route bridges the gap along the road network (through node 1).
        let route_opts = MatchOptions {
            gap_strategy: GapStrategy::Route,
            ..keep_opts
        };
        let routed = match_on_graph(&g, &trace, &route_opts).unwrap();
        assert!(routed.report.unmatched_segments.is_empty());
        assert!(
            !routed
                .path
                .lat
                .iter()
                .any(|&lat| (lat - 46.5070).abs() < 1e-6),
            "GapStrategy::Route should bridge along road instead of keeping off-trail points"
        );
    }

    #[test]
    fn test_sensor_and_timestamp_proportional_interpolation_across_corner() {
        let g = forked_trail_graph();

        // Two observations straddling the L-corner at node 1 (46.5100, 6.6140):
        // Point A is ~153m west of corner (midpoint of edge 0),
        // Point B is ~167m north of corner (midpoint of edge 1).
        let trace = vec![
            TracePoint {
                lat: 46.5100,
                lon: 6.6120,
                ele: Some(500.0),
                time_ms: Some(100_000),
                hr: Some(120.0),
                cad: Some(80.0),
                atemp: Some(18.0),
                power: Some(200.0),
            },
            TracePoint {
                lat: 46.5115,
                lon: 6.6140,
                ele: Some(600.0),
                time_ms: Some(200_000),
                hr: Some(160.0),
                cad: Some(90.0),
                atemp: Some(16.0),
                power: Some(300.0),
            },
        ];

        let opts = MatchOptions {
            profile: RoutingProfile::Foot,
            search_radius_m: 30.0,
            ..MatchOptions::default()
        };

        let matched = match_on_graph(&g, &trace, &opts).unwrap();
        // Path should have 3 vertices: [A, corner(node 1), B].
        assert_eq!(matched.path.len(), 3);
        assert_eq!(matched.time_ms.len(), 3);
        assert_eq!(matched.hr.len(), 3);
        assert_eq!(matched.cad.len(), 3);
        assert_eq!(matched.atemp.len(), 3);
        assert_eq!(matched.power.len(), 3);

        // Compute expected arc-length fraction at corner.
        let d1 = haversine_meters(
            LatLon {
                lat: 46.5100,
                lon: 6.6120,
            },
            LatLon {
                lat: 46.5100,
                lon: 6.6140,
            },
        );
        let d2 = haversine_meters(
            LatLon {
                lat: 46.5100,
                lon: 6.6140,
            },
            LatLon {
                lat: 46.5115,
                lon: 6.6140,
            },
        );
        let frac = d1 / (d1 + d2);

        assert_eq!(matched.time_ms[0], Some(100_000));
        assert_eq!(matched.time_ms[2], Some(200_000));
        let expected_mid_time = (100_000.0 + frac * 100_000.0).round() as i64;
        assert!((matched.time_ms[1].unwrap() - expected_mid_time).abs() <= 1);

        assert!((matched.hr[1].unwrap() - (120.0 + frac * 40.0)).abs() < 1e-6);
        assert!((matched.cad[1].unwrap() - (80.0 + frac * 10.0)).abs() < 1e-6);
        assert!((matched.atemp[1].unwrap() - (18.0 - frac * 2.0)).abs() < 1e-6);
        assert!((matched.power[1].unwrap() - (200.0 + frac * 100.0)).abs() < 1e-6);
        assert!((matched.path.ele[1] - (500.0 + frac * 100.0)).abs() < 1e-6);
    }

    #[test]
    fn test_profile_and_allow_private_filtering() {
        let g = forked_trail_graph();

        // 1. Points directly on the parallel bike-only lane (lat 46.5105, edge 3).
        let bike_lane_trace = vec![
            TracePoint::from_lat_lon(LatLon {
                lat: 46.5105,
                lon: 6.6110,
            }),
            TracePoint::from_lat_lon(LatLon {
                lat: 46.5105,
                lon: 6.6130,
            }),
        ];

        // With search_radius 30m: Bike matches edge 3 ("cycleway"), Foot cannot match edge 3!
        let bike_opts = MatchOptions {
            profile: RoutingProfile::Bike,
            search_radius_m: 30.0,
            ..MatchOptions::default()
        };
        let bike_res = match_on_graph(&g, &bike_lane_trace, &bike_opts).unwrap();
        assert_eq!(bike_res.report.matched_points, 2);
        assert_eq!(bike_res.path.highway[0].as_deref(), Some("cycleway"));

        let foot_opts = MatchOptions {
            profile: RoutingProfile::Foot,
            search_radius_m: 30.0,
            ..MatchOptions::default()
        };
        let foot_res = match_on_graph(&g, &bike_lane_trace, &foot_opts).unwrap();
        assert_eq!(foot_res.report.matched_points, 0);
        assert_eq!(foot_res.report.unmatched_points, 2);

        // 2. Points on the private east track (edge 2: 1 <-> 3, lat 46.5100, lon 6.615..6.617).
        let private_trace = vec![
            TracePoint::from_lat_lon(LatLon {
                lat: 46.5100,
                lon: 6.6155,
            }),
            TracePoint::from_lat_lon(LatLon {
                lat: 46.5100,
                lon: 6.6170,
            }),
        ];

        let no_private = MatchOptions {
            profile: RoutingProfile::Foot,
            allow_private: false,
            search_radius_m: 30.0,
            ..MatchOptions::default()
        };
        let res_denied = match_on_graph(&g, &private_trace, &no_private).unwrap();
        assert_eq!(res_denied.report.matched_points, 0);

        let with_private = MatchOptions {
            allow_private: true,
            ..no_private
        };
        let res_allowed = match_on_graph(&g, &private_trace, &with_private).unwrap();
        assert_eq!(res_allowed.report.matched_points, 2);
        assert_eq!(res_allowed.path.highway[0].as_deref(), Some("track"));
    }

    #[test]
    fn test_offline_missing_region_and_local_region_loading() {
        let dir = tempfile::tempdir().unwrap();
        let cfg = Config {
            data_dir: dir.path().to_path_buf(),
            ..Config::default()
        };

        let pts = vec![
            LatLon {
                lat: 46.5100,
                lon: 6.6110,
            },
            LatLon {
                lat: 46.5100,
                lon: 6.6130,
            },
        ];
        let offline_opts = MatchOptions {
            mode: DataMode::Offline,
            ..MatchOptions::default()
        };

        // Missing region -> CliError::OfflineDataMissing.
        let err = match_trace(&cfg, &pts, &offline_opts).unwrap_err();
        assert_eq!(
            err.exit_code(),
            crate::types::exit_code::OFFLINE_DATA_MISSING
        );

        // Now install a canonical local region pack under `<regions_dir>/alps-test/`.
        let region_dir = cfg.regions_dir().join("alps-test");
        fs::create_dir_all(&region_dir).unwrap();
        let g = forked_trail_graph();
        let manifest = RegionManifest {
            name: "alps-test".to_owned(),
            bbox: g.bbox,
            has_dem: false,
            has_graph: true,
            dem_zoom: None,
            created_at: "2026-01-01T00:00:00Z".to_owned(),
            updated_at: None,
            dem_tile_count: 0,
            graph_nodes: g.nodes.len(),
            graph_edges: g.edges.len(),
            source: Some("test".to_owned()),
            size_bytes: 0,
        };
        fs::write(
            region_dir.join("manifest.json"),
            serde_json::to_string_pretty(&manifest).unwrap(),
        )
        .unwrap();
        g.save_to_file(&region_dir.join("roads.bin")).unwrap();

        let (path, report) = match_trace(&cfg, &pts, &offline_opts).unwrap();
        assert_eq!(report.data_source, "local_region:alps-test");
        assert_eq!(report.matched_points, 2);
        assert!(!path.is_empty());

        // Explicit region lookup also works.
        let named_opts = MatchOptions {
            region: Some("alps-test".to_owned()),
            ..offline_opts
        };
        let (_, named_report) = match_trace(&cfg, &pts, &named_opts).unwrap();
        assert_eq!(named_report.data_source, "local_region:alps-test");
    }

    #[test]
    fn test_overpass_json_to_in_memory_graph() {
        let raw = r#"{
            "elements": [
                { "type": "node", "id": 10, "lat": 46.5100, "lon": 6.6100 },
                { "type": "node", "id": 11, "lat": 46.5100, "lon": 6.6120 },
                {
                    "type": "way",
                    "id": 100,
                    "nodes": [10, 11],
                    "tags": {
                        "highway": "path",
                        "surface": "gravel",
                        "sac_scale": "hiking"
                    }
                }
            ]
        }"#;
        let parsed: OverpassResponse = serde_json::from_str(raw).unwrap();
        let bbox = BBox::new(6.60, 46.50, 6.62, 46.52).unwrap();
        let g = build_graph_from_overpass(bbox, parsed);
        assert_eq!(g.nodes.len(), 2);
        assert_eq!(g.edges.len(), 1);
        let attrs = g.edge_attributes(&g.edges[0]);
        assert_eq!(attrs.highway.as_deref(), Some("path"));
        assert_eq!(attrs.surface.as_deref(), Some("gravel"));
        assert_eq!(attrs.sac_scale.as_deref(), Some("hiking"));
        assert!(g.edge_allows(&g.edges[0], RoutingProfile::Foot, false));
    }

    #[test]
    fn test_empty_and_single_point_traces() {
        let g = forked_trail_graph();
        let opts = MatchOptions::default();

        let empty = match_on_graph(&g, &[], &opts).unwrap();
        assert!(empty.path.is_empty());
        assert_eq!(empty.report.input_points, 0);
        assert_eq!(empty.report.matched_ratio, 0.0);

        let single = vec![TracePoint {
            lat: 46.5101,
            lon: 6.6120,
            ele: Some(520.0),
            time_ms: Some(42_000),
            hr: Some(128.0),
            ..Default::default()
        }];
        let res = match_on_graph(&g, &single, &opts).unwrap();
        assert_eq!(res.path.len(), 1);
        assert_eq!(res.report.matched_points, 1);
        assert!((res.report.matched_ratio - 1.0).abs() < 1e-9);
        assert_eq!(res.time_ms[0], Some(42_000));
        assert_eq!(res.hr[0], Some(128.0));
        assert_eq!(res.path.highway[0].as_deref(), Some("path"));
    }

    #[test]
    fn test_remote_api_response_parsers() {
        // GraphHopper GeoJSON response
        let gh_json = serde_json::json!({
            "paths": [{
                "points": {
                    "type": "LineString",
                    "coordinates": [[6.610, 46.510], [6.614, 46.510]]
                }
            }]
        });
        let gh_coords = extract_remote_matched_coords(&gh_json).unwrap();
        assert_eq!(gh_coords.len(), 2);
        assert!((gh_coords[0].lat - 46.510).abs() < 1e-6);
        assert!((gh_coords[1].lon - 6.614).abs() < 1e-6);

        // Polyline5 decode check (classic Google Encoded Polyline example: "_p~iF~ps|U_ulLnnqC")
        let decoded = decode_polyline("_p~iF~ps|U_ulLnnqC", 1e5);
        assert_eq!(decoded.len(), 2);
        assert!((decoded[0].lat - 38.5).abs() < 1e-4);
        assert!((decoded[0].lon - (-120.2)).abs() < 1e-4);
        assert!((decoded[1].lat - 40.7).abs() < 1e-4);
        assert!((decoded[1].lon - (-120.95)).abs() < 1e-4);
    }
}
