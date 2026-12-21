//! Compact binary OSM road graph model, spatial index, profile cost model, and geometry helpers.

use std::fs;
use std::path::Path;

use rstar::{AABB, PointDistance, RTree, RTreeObject};
use serde::{Deserialize, Serialize};

use crate::types::{BBox, CliError, CliResult, LatLon, OsmAttributes, RoutingProfile};

/// Current binary format version for `RoadGraph`.
pub const ROAD_GRAPH_VERSION: u32 = 1;

/// Mean Earth radius in meters (WGS84 / IUGG).
const EARTH_RADIUS_M: f64 = 6_371_008.8;

/// Access permission bitflags on [`RoadEdge::access_flags`].
pub mod access {
    pub const PRIVATE: u16 = 1 << 0;
    pub const FOOT: u16 = 1 << 1;
    pub const BIKE: u16 = 1 << 2;
    pub const MOTOR: u16 = 1 << 3;
    pub const WATER: u16 = 1 << 4;
    pub const RAIL: u16 = 1 << 5;
}

/// A node in the road graph.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct RoadNode {
    pub id: i64,
    pub lat: f64,
    pub lon: f64,
}

impl RoadNode {
    pub fn lat_lon(self) -> LatLon {
        LatLon {
            lat: self.lat,
            lon: self.lon,
        }
    }
}

/// A directed (or bidirectional when `!oneway`) edge in the road graph.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct RoadEdge {
    pub from: u32,
    pub to: u32,
    pub length_m: f32,
    pub oneway: bool,
    pub highway: Option<u16>,
    pub surface: Option<u16>,
    pub sac_scale: Option<u16>,
    pub mtb_scale: Option<u16>,
    pub access_flags: u16,
}

impl RoadEdge {
    /// Given one endpoint node index, returns the other endpoint node index.
    #[inline]
    pub fn other_node(&self, node: u32) -> u32 {
        if self.from == node {
            self.to
        } else {
            self.from
        }
    }
}

/// Compact serializable OSM road graph shared by `region`, `routing`, and `matching`.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct RoadGraph {
    pub version: u32,
    pub bbox: BBox,
    pub nodes: Vec<RoadNode>,
    pub edges: Vec<RoadEdge>,
    /// Interned OSM attribute strings referenced by `u16` indices on [`RoadEdge`].
    pub strings: Vec<String>,
}

/// An edge entry stored inside an `rstar::RTree` for fast spatial queries.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct IndexedEdge {
    pub edge_idx: u32,
    pub from: LatLon,
    pub to: LatLon,
}

impl RTreeObject for IndexedEdge {
    type Envelope = AABB<[f64; 2]>;

    fn envelope(&self) -> Self::Envelope {
        let min_lon = self.from.lon.min(self.to.lon);
        let max_lon = self.from.lon.max(self.to.lon);
        let min_lat = self.from.lat.min(self.to.lat);
        let max_lat = self.from.lat.max(self.to.lat);
        AABB::from_corners([min_lon, min_lat], [max_lon, max_lat])
    }
}

impl PointDistance for IndexedEdge {
    fn distance_2(&self, point: &[f64; 2]) -> f64 {
        // Squared Euclidean distance in degree space (monotone locally; exact meter filtering
        // is performed with haversine after candidate retrieval).
        let (px, py) = (point[0], point[1]);
        let (ax, ay) = (self.from.lon, self.from.lat);
        let (bx, by) = (self.to.lon, self.to.lat);
        let dx = bx - ax;
        let dy = by - ay;
        let len2 = dx * dx + dy * dy;
        let t = if len2 > 0.0 {
            (((px - ax) * dx + (py - ay) * dy) / len2).clamp(0.0, 1.0)
        } else {
            0.0
        };
        let cx = ax + t * dx;
        let cy = ay + t * dy;
        let ex = px - cx;
        let ey = py - cy;
        ex * ex + ey * ey
    }
}

/// Result of projecting a geographic point onto a graph edge.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct EdgeProjection {
    pub edge_idx: u32,
    pub projected: LatLon,
    /// Normalized position along `from -> to` in `[0.0, 1.0]`.
    pub t: f64,
    /// Great-circle distance from the query point to `projected` in meters.
    pub distance_m: f64,
}

impl RoadGraph {
    /// Creates an empty `RoadGraph` for the given bounding box.
    pub fn new(bbox: BBox) -> Self {
        Self {
            version: ROAD_GRAPH_VERSION,
            bbox,
            nodes: Vec::new(),
            edges: Vec::new(),
            strings: Vec::new(),
        }
    }

    /// Resolves an interned string index, if present and in bounds.
    #[inline]
    pub fn resolve_string(&self, idx: Option<u16>) -> Option<&str> {
        idx.and_then(|i| self.strings.get(i as usize).map(String::as_str))
    }

    /// Interns a string into `self.strings` (linear scan; for bulk graph construction,
    /// builders may maintain their own `HashMap<String, u16>` and assign `graph.strings`).
    pub fn intern_string(&mut self, value: &str) -> Option<u16> {
        if let Some(pos) = self.strings.iter().position(|s| s == value) {
            return u16::try_from(pos).ok();
        }
        let idx = u16::try_from(self.strings.len()).ok()?;
        self.strings.push(value.to_owned());
        Some(idx)
    }

    /// Extracts resolved [`OsmAttributes`] for an edge.
    pub fn edge_attributes(&self, edge: &RoadEdge) -> OsmAttributes {
        OsmAttributes {
            surface: self.resolve_string(edge.surface).map(str::to_owned),
            highway: self.resolve_string(edge.highway).map(str::to_owned),
            sac_scale: self.resolve_string(edge.sac_scale).map(str::to_owned),
            mtb_scale: self.resolve_string(edge.mtb_scale).map(str::to_owned),
        }
    }

    /// Serializes this graph in compact binary `postcard` format to `path`.
    pub fn save_to_file(&self, path: &Path) -> CliResult<()> {
        if let Some(parent) = path.parent()
            && !parent.as_os_str().is_empty()
        {
            fs::create_dir_all(parent)?;
        }
        let bytes = postcard::to_stdvec(self)
            .map_err(|e| CliError::General(format!("failed to serialize road graph: {e}")))?;
        fs::write(path, bytes).map_err(|e| {
            CliError::FileError(format!(
                "failed to write road graph '{}': {e}",
                path.display()
            ))
        })?;
        Ok(())
    }

    /// Loads a `RoadGraph` from a `postcard` file on disk and validates its version.
    pub fn load_from_file(path: &Path) -> CliResult<Self> {
        let bytes = fs::read(path).map_err(|e| {
            CliError::FileError(format!(
                "failed to read road graph '{}': {e}",
                path.display()
            ))
        })?;
        let graph: RoadGraph = postcard::from_bytes(&bytes).map_err(|e| {
            CliError::FileError(format!("corrupt road graph '{}': {e}", path.display()))
        })?;
        if graph.version != ROAD_GRAPH_VERSION {
            return Err(CliError::FileError(format!(
                "unsupported road graph version {} (expected {})",
                graph.version, ROAD_GRAPH_VERSION
            )));
        }
        Ok(graph)
    }

    /// Builds adjacency lists mapping each node index to its outgoing edge indices.
    ///
    /// Bidirectional edges (`!edge.oneway`) are inserted into both `edge.from` and `edge.to`.
    /// When traversing from node `u` via `edge_idx`, use `edge.other_node(u)` to get `v`.
    pub fn build_adjacency(&self) -> Vec<Vec<u32>> {
        let mut adj: Vec<Vec<u32>> = vec![Vec::new(); self.nodes.len()];
        for (idx, edge) in self.edges.iter().enumerate() {
            let edge_idx = idx as u32;
            if let Some(list) = adj.get_mut(edge.from as usize) {
                list.push(edge_idx);
            }
            if !edge.oneway
                && let Some(list) = adj.get_mut(edge.to as usize)
            {
                list.push(edge_idx);
            }
        }
        adj
    }

    /// Builds an `rstar::RTree` spatial index over all edges for fast nearest-edge lookup.
    pub fn build_spatial_index(&self) -> RTree<IndexedEdge> {
        let items: Vec<IndexedEdge> = self
            .edges
            .iter()
            .enumerate()
            .filter_map(|(idx, edge)| {
                let from = self.nodes.get(edge.from as usize)?.lat_lon();
                let to = self.nodes.get(edge.to as usize)?.lat_lon();
                Some(IndexedEdge {
                    edge_idx: idx as u32,
                    from,
                    to,
                })
            })
            .collect();
        RTree::bulk_load(items)
    }

    /// Finds all edges within `radius_m` meters of `point`, sorted by ascending distance.
    pub fn nearest_edges(
        &self,
        rtree: &RTree<IndexedEdge>,
        point: LatLon,
        radius_m: f64,
    ) -> Vec<EdgeProjection> {
        let radius_m = radius_m.max(0.0);
        let dlat = radius_m / 111_320.0;
        let dlon = radius_m / (111_320.0 * point.lat.to_radians().cos().abs().max(0.01));
        let envelope = AABB::from_corners(
            [point.lon - dlon, point.lat - dlat],
            [point.lon + dlon, point.lat + dlat],
        );

        let mut results: Vec<EdgeProjection> = rtree
            .locate_in_envelope_intersecting(&envelope)
            .filter_map(|item| {
                let (projected, t, distance_m) =
                    project_point_on_segment(point, item.from, item.to);
                if distance_m <= radius_m {
                    Some(EdgeProjection {
                        edge_idx: item.edge_idx,
                        projected,
                        t,
                        distance_m,
                    })
                } else {
                    None
                }
            })
            .collect();

        results.sort_by(|a, b| a.distance_m.total_cmp(&b.distance_m));
        results
    }

    /// Checks whether `edge` is legally/physically traversable for `profile`.
    pub fn edge_allows(
        &self,
        edge: &RoadEdge,
        profile: RoutingProfile,
        allow_private: bool,
    ) -> bool {
        if !allow_private && (edge.access_flags & access::PRIVATE) != 0 {
            return false;
        }
        let required = match profile {
            RoutingProfile::Foot => access::FOOT,
            RoutingProfile::Bike
            | RoutingProfile::RacingBike
            | RoutingProfile::GravelBike
            | RoutingProfile::MountainBike => access::BIKE,
            RoutingProfile::Motorcycle => access::MOTOR,
            RoutingProfile::Water => access::WATER,
            RoutingProfile::Railway => access::RAIL,
        };
        (edge.access_flags & required) != 0
    }

    /// Computes traversal cost (weighted meters) for `edge` under `profile`, or `None` if disallowed.
    pub fn edge_cost(
        &self,
        edge: &RoadEdge,
        profile: RoutingProfile,
        allow_private: bool,
    ) -> Option<f64> {
        if !self.edge_allows(edge, profile, allow_private) {
            return None;
        }
        let len = (edge.length_m as f64).max(0.01);
        let highway = self.resolve_string(edge.highway).unwrap_or("");
        let surface = self.resolve_string(edge.surface).unwrap_or("");

        let factor = match profile {
            RoutingProfile::Foot => match highway {
                "path" | "footway" | "pedestrian" | "steps" | "bridleway" | "track" => 0.9,
                "living_street" | "residential" | "unclassified" | "service" => 1.0,
                "tertiary" | "tertiary_link" | "secondary" | "secondary_link" => 1.4,
                "primary" | "primary_link" | "trunk" | "trunk_link" => 2.5,
                _ => 1.1,
            },
            RoutingProfile::Bike => {
                let hw = match highway {
                    "cycleway" | "living_street" => 0.85,
                    "residential" | "unclassified" | "service" | "tertiary" | "tertiary_link" => {
                        1.0
                    }
                    "secondary" | "secondary_link" => 1.25,
                    "track" | "path" | "bridleway" => 1.2,
                    "primary" | "primary_link" => 1.8,
                    "footway" | "pedestrian" | "steps" => 2.5,
                    _ => 1.2,
                };
                let surf = match surface {
                    "asphalt" | "paved" | "concrete" => 1.0,
                    "compacted" | "fine_gravel" | "gravel" => 1.15,
                    "dirt" | "earth" | "grass" | "sand" | "mud" => 1.6,
                    _ => 1.05,
                };
                hw * surf
            }
            RoutingProfile::RacingBike => {
                let hw = match highway {
                    "cycleway" | "secondary" | "tertiary" | "unclassified" | "residential" => 1.0,
                    "primary" | "primary_link" => 1.35,
                    "living_street" | "service" => 1.15,
                    "track" | "path" | "bridleway" => 3.5,
                    "footway" | "pedestrian" | "steps" => 5.0,
                    _ => 1.3,
                };
                let surf = match surface {
                    "asphalt" | "paved" | "concrete" => 0.95,
                    "compacted" | "fine_gravel" => 1.8,
                    "gravel" | "unpaved" | "dirt" | "earth" | "cobblestone" | "sand" => 3.0,
                    _ => 1.1,
                };
                hw * surf
            }
            RoutingProfile::GravelBike => {
                let hw = match highway {
                    "track" | "cycleway" | "unclassified" | "tertiary" => 0.95,
                    "residential" | "living_street" | "service" | "path" | "bridleway" => 1.05,
                    "secondary" | "secondary_link" => 1.25,
                    "primary" | "primary_link" => 1.9,
                    "steps" => 4.0,
                    _ => 1.15,
                };
                let surf = match surface {
                    "gravel" | "fine_gravel" | "compacted" | "unpaved" => 0.95,
                    "asphalt" | "paved" | "concrete" => 1.05,
                    "dirt" | "earth" | "grass" => 1.2,
                    "sand" | "mud" => 1.8,
                    _ => 1.0,
                };
                hw * surf
            }
            RoutingProfile::MountainBike => {
                let hw = match highway {
                    "path" | "track" | "bridleway" => 0.85,
                    "cycleway" | "unclassified" | "residential" | "service" => 1.1,
                    "tertiary" | "secondary" => 1.5,
                    "primary" | "primary_link" => 2.5,
                    "steps" => 2.0,
                    _ => 1.2,
                };
                let surf = match surface {
                    "dirt" | "earth" | "gravel" | "unpaved" | "ground" | "rock" => 0.9,
                    "asphalt" | "paved" | "concrete" => 1.25,
                    _ => 1.0,
                };
                hw * surf
            }
            RoutingProfile::Motorcycle => match highway {
                "motorway" | "motorway_link" | "trunk" | "trunk_link" => 0.8,
                "primary" | "primary_link" | "secondary" | "secondary_link" => 0.9,
                "tertiary" | "tertiary_link" | "unclassified" | "residential" => 1.0,
                "living_street" | "service" => 1.4,
                "track" => 2.5,
                _ => 1.2,
            },
            RoutingProfile::Water | RoutingProfile::Railway => 1.0,
        };

        Some(len * factor)
    }
}

/// Great-circle distance in meters between two WGS84 points using the haversine formula.
pub fn haversine_meters(a: LatLon, b: LatLon) -> f64 {
    let lat1 = a.lat.to_radians();
    let lat2 = b.lat.to_radians();
    let dlat = lat2 - lat1;
    let dlon = (b.lon - a.lon).to_radians();

    let sin_dlat = (dlat * 0.5).sin();
    let sin_dlon = (dlon * 0.5).sin();
    let h = sin_dlat * sin_dlat + lat1.cos() * lat2.cos() * sin_dlon * sin_dlon;
    2.0 * EARTH_RADIUS_M * h.min(1.0).sqrt().asin()
}

/// Projects `p` onto the line segment `a -> b`.
///
/// Returns `(projected_point, t, distance_m)` where `t` is clamped to `[0.0, 1.0]`
/// and `distance_m` is the haversine distance from `p` to `projected_point`.
pub fn project_point_on_segment(p: LatLon, a: LatLon, b: LatLon) -> (LatLon, f64, f64) {
    let cos_lat = p.lat.to_radians().cos().abs().max(1e-6);
    let ax = (a.lon - p.lon) * cos_lat;
    let ay = a.lat - p.lat;
    let bx = (b.lon - p.lon) * cos_lat;
    let by = b.lat - p.lat;

    let dx = bx - ax;
    let dy = by - ay;
    let len2 = dx * dx + dy * dy;

    let t = if len2 > 0.0 {
        ((-ax * dx - ay * dy) / len2).clamp(0.0, 1.0)
    } else {
        0.0
    };

    let projected = LatLon {
        lat: a.lat + t * (b.lat - a.lat),
        lon: a.lon + t * (b.lon - a.lon),
    };
    let dist = haversine_meters(p, projected);
    (projected, t, dist)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample_graph() -> RoadGraph {
        let bbox = BBox::new(6.60, 46.50, 6.65, 46.55).unwrap();
        let mut g = RoadGraph::new(bbox);
        let hw_path = g.intern_string("path");
        let hw_res = g.intern_string("residential");
        let surf_asphalt = g.intern_string("asphalt");

        g.nodes.push(RoadNode {
            id: 1,
            lat: 46.5100,
            lon: 6.6100,
        });
        g.nodes.push(RoadNode {
            id: 2,
            lat: 46.5100,
            lon: 6.6200,
        });
        g.nodes.push(RoadNode {
            id: 3,
            lat: 46.5200,
            lon: 6.6200,
        });

        let len01 = haversine_meters(g.nodes[0].lat_lon(), g.nodes[1].lat_lon()) as f32;
        let len12 = haversine_meters(g.nodes[1].lat_lon(), g.nodes[2].lat_lon()) as f32;

        g.edges.push(RoadEdge {
            from: 0,
            to: 1,
            length_m: len01,
            oneway: false,
            highway: hw_res,
            surface: surf_asphalt,
            sac_scale: None,
            mtb_scale: None,
            access_flags: access::FOOT | access::BIKE | access::MOTOR,
        });
        g.edges.push(RoadEdge {
            from: 1,
            to: 2,
            length_m: len12,
            oneway: true,
            highway: hw_path,
            surface: None,
            sac_scale: None,
            mtb_scale: None,
            access_flags: access::FOOT | access::BIKE | access::PRIVATE,
        });
        g
    }

    #[test]
    fn test_road_graph_postcard_roundtrip() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("region.graph");
        let g = sample_graph();
        g.save_to_file(&path).unwrap();

        let loaded = RoadGraph::load_from_file(&path).unwrap();
        assert_eq!(loaded.version, ROAD_GRAPH_VERSION);
        assert_eq!(loaded.bbox, g.bbox);
        assert_eq!(loaded.nodes, g.nodes);
        assert_eq!(loaded.edges, g.edges);
        assert_eq!(loaded.strings, g.strings);
    }

    #[test]
    fn test_adjacency_and_permissions() {
        let g = sample_graph();
        let adj = g.build_adjacency();
        // Edge 0 is bidirectional (0 <-> 1); edge 1 is oneway (1 -> 2).
        assert_eq!(adj[0], vec![0]);
        assert_eq!(adj[1], vec![0, 1]);
        assert!(adj[2].is_empty());
        assert_eq!(g.edges[0].other_node(0), 1);
        assert_eq!(g.edges[0].other_node(1), 0);

        // Edge 1 has PRIVATE flag.
        assert!(!g.edge_allows(&g.edges[1], RoutingProfile::Foot, false));
        assert!(g.edge_allows(&g.edges[1], RoutingProfile::Foot, true));
        assert!(!g.edge_allows(&g.edges[1], RoutingProfile::Motorcycle, true));
        assert!(
            g.edge_cost(&g.edges[0], RoutingProfile::Bike, false)
                .is_some()
        );
        assert!(
            g.edge_cost(&g.edges[1], RoutingProfile::Foot, false)
                .is_none()
        );
    }

    #[test]
    fn test_spatial_index_and_projection() {
        let g = sample_graph();
        let rtree = g.build_spatial_index();

        // Point just north of midpoint of edge 0 (46.5100, 6.6150).
        let q = LatLon {
            lat: 46.5102,
            lon: 6.6150,
        };
        let hits = g.nearest_edges(&rtree, q, 100.0);
        assert_eq!(hits.len(), 1);
        assert_eq!(hits[0].edge_idx, 0);
        assert!((hits[0].t - 0.5).abs() < 1e-3);
        assert!(hits[0].distance_m > 15.0 && hits[0].distance_m < 30.0);

        // Haversine sanity: 1 degree of latitude is ~111.195 km.
        let d = haversine_meters(LatLon { lat: 0.0, lon: 0.0 }, LatLon { lat: 1.0, lon: 0.0 });
        assert!((d - 111_195.0).abs() < 200.0);
    }
}
