use std::collections::HashSet;
use std::rc::Rc;

use crate::{
    Apply, CommandError, ConversionMask, File, FileId, Selection, State, WaypointId,
    gcj02_to_wgs84, update_segments, wgs84_to_gcj02,
};

/// Local coordinate systems the engine can convert without a network service.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LocalCrs {
    Wgs84,
    Gcj02,
}

/// Converts selected trackpoints, route points and waypoints between WGS84 and GCJ-02.
///
/// Points the mask leaves out keep their coordinates. A selected file converts its routes,
/// tracks and waypoints. A selected route, track or segment converts only trackpoints.
/// Selected waypoints convert only those waypoints.
#[derive(Debug, Clone)]
pub struct TransformCrs {
    pub from: LocalCrs,
    pub to: LocalCrs,
    pub mask: ConversionMask,
}

impl TransformCrs {
    fn convert_point(&self, lng: f64, lat: f64) -> Option<(f64, f64)> {
        if self.from == self.to || !self.mask.should_convert(lng, lat) {
            return None;
        }
        let converted = match (self.from, self.to) {
            (LocalCrs::Wgs84, LocalCrs::Gcj02) => wgs84_to_gcj02(lng, lat),
            (LocalCrs::Gcj02, LocalCrs::Wgs84) => gcj02_to_wgs84(lng, lat),
            _ => return None,
        };
        if converted == (lng, lat) {
            None
        } else {
            Some(converted)
        }
    }
}

impl Apply for TransformCrs {
    fn apply(self, state: &mut State) -> Result<(), CommandError> {
        if self.from == self.to {
            return Err(CommandError::NothingToDo);
        }

        let locations = state
            .selection
            .segment_locations(state.files, &state.order.0);
        let waypoint_targets = waypoint_targets(state.selection);

        let point_count: usize = locations
            .iter()
            .map(|location| location.segment(state.files).len())
            .sum::<usize>()
            + waypoint_targets
                .iter()
                .map(|(file_id, ids)| match ids {
                    Some(ids) => ids.len(),
                    None => state.files[file_id].wpt.len(),
                })
                .sum::<usize>();
        if point_count == 0 {
            return Err(CommandError::NothingToDo);
        }

        if !locations.is_empty() {
            update_segments(state, &locations, |_, segment| {
                segment.update_all(|_, pt| {
                    if let Some((lng, lat)) =
                        self.convert_point(pt.coordinates.lng, pt.coordinates.lat)
                    {
                        pt.coordinates.lng = lng;
                        pt.coordinates.lat = lat;
                    }
                });
            });
        }

        for (file_id, ids) in waypoint_targets {
            rewrite_waypoints(state, file_id, ids.as_ref(), &self);
        }

        // A mask that skips every point is still a successful no-op: Hong Kong files must
        // round-trip unchanged rather than fail as "nothing to do".
        Ok(())
    }
}

fn waypoint_targets(selection: &Selection) -> Vec<(FileId, Option<HashSet<WaypointId>>)> {
    match selection {
        Selection::File { file_ids } => file_ids.iter().copied().map(|id| (id, None)).collect(),
        Selection::Waypoints { file_id } => vec![(*file_id, None)],
        Selection::Waypoint { file_id, wpt_ids } => vec![(*file_id, Some(wpt_ids.clone()))],
        _ => Vec::new(),
    }
}

fn rewrite_waypoints(
    state: &mut State,
    file_id: FileId,
    ids: Option<&HashSet<WaypointId>>,
    command: &TransformCrs,
) -> bool {
    let Some(current) = state.files.get(&file_id) else {
        return false;
    };
    let mut file: File = (**current).clone();
    let changed = file.wpt.edit(
        |wpt| ids.is_none_or(|ids| ids.contains(&wpt.id)),
        |wpts| {
            let mut edited = false;
            for wpt in wpts {
                if ids.is_some_and(|ids| !ids.contains(&wpt.id)) {
                    continue;
                }
                if let Some((lng, lat)) =
                    command.convert_point(wpt.coordinates.lng, wpt.coordinates.lat)
                {
                    wpt.coordinates.lng = lng;
                    wpt.coordinates.lat = lat;
                    edited = true;
                }
            }
            edited
        },
    );
    if changed {
        state.files.insert(file_id, Rc::new(file));
    }
    changed
}

#[cfg(test)]
mod tests {
    use std::collections::HashSet;

    use crate::{FileId, Load, Selection, engine::command::fixture::Fixture};

    use super::*;

    const MIXED_GPX: &str = r#"<?xml version="1.0" encoding="UTF-8"?>
<gpx version="1.1" creator="test">
  <wpt lat="39.90923" lon="116.397428"><name>beijing</name></wpt>
  <wpt lat="22.5281800" lon="114.1135146"><name>lowu</name></wpt>
  <trk><trkseg>
    <trkpt lat="39.90923" lon="116.397428"/>
    <trkpt lat="22.5281800" lon="114.1135146"/>
  </trkseg></trk>
</gpx>"#;

    fn loaded() -> (Fixture, FileId) {
        let mut fx = Fixture::default();
        Load {
            data: MIXED_GPX.as_bytes(),
            name: "mixed",
        }
        .apply(&mut fx.state())
        .unwrap();
        let id = fx.order.0[0];
        fx.selection = Selection::File {
            file_ids: HashSet::from([id]),
        };
        (fx, id)
    }

    #[test]
    fn file_selection_converts_beijing_and_leaves_hong_kong() {
        let (mut fx, id) = loaded();
        TransformCrs {
            from: LocalCrs::Wgs84,
            to: LocalCrs::Gcj02,
            mask: ConversionMask::mainland_default(),
        }
        .apply(&mut fx.state())
        .unwrap();

        let file = &fx.files[&id];
        let beijing = file.trk[0].trkseg[0][0].coordinates;
        let lowu = file.trk[0].trkseg[0][1].coordinates;
        assert_ne!((beijing.lng, beijing.lat), (116.397428, 39.90923));
        assert_eq!((lowu.lng, lowu.lat), (114.1135146, 22.5281800));

        let beijing_wpt = file
            .wpt
            .iter()
            .find(|w| w.name.as_deref() == Some("beijing"))
            .unwrap();
        let lowu_wpt = file
            .wpt
            .iter()
            .find(|w| w.name.as_deref() == Some("lowu"))
            .unwrap();
        assert_ne!(
            (beijing_wpt.coordinates.lng, beijing_wpt.coordinates.lat),
            (116.397428, 39.90923)
        );
        assert_eq!(
            (lowu_wpt.coordinates.lng, lowu_wpt.coordinates.lat),
            (114.1135146, 22.5281800)
        );
    }

    #[test]
    fn iterative_inverse_restores_beijing() {
        let (mut fx, id) = loaded();
        TransformCrs {
            from: LocalCrs::Wgs84,
            to: LocalCrs::Gcj02,
            mask: ConversionMask::mainland_default(),
        }
        .apply(&mut fx.state())
        .unwrap();
        TransformCrs {
            from: LocalCrs::Gcj02,
            to: LocalCrs::Wgs84,
            mask: ConversionMask::mainland_default(),
        }
        .apply(&mut fx.state())
        .unwrap();

        let pt = fx.files[&id].trk[0].trkseg[0][0].coordinates;
        assert!((pt.lng - 116.397428).abs() < 1e-8);
        assert!((pt.lat - 39.90923).abs() < 1e-8);
    }

    #[test]
    fn shenzhen_and_zhuhai_round_trip_without_mixed_coordinates() {
        const BORDER_GPX: &str = r#"<?xml version="1.0" encoding="UTF-8"?>
<gpx version="1.1" creator="test">
  <trk><trkseg>
    <trkpt lat="22.5360" lon="114.1178"/>
    <trkpt lat="22.5370" lon="114.1178"/>
    <trkpt lat="22.5317" lon="114.1178"/>
    <trkpt lat="22.5200" lon="114.0750"/>
    <trkpt lat="22.2130" lon="113.5490"/>
    <trkpt lat="22.5281800" lon="114.1135146"/>
  </trkseg></trk>
</gpx>"#;
        let mut fx = Fixture::default();
        Load {
            data: BORDER_GPX.as_bytes(),
            name: "border",
        }
        .apply(&mut fx.state())
        .unwrap();
        let id = fx.order.0[0];
        fx.selection = Selection::File {
            file_ids: HashSet::from([id]),
        };
        let before: Vec<(f64, f64)> = fx.files[&id].trk[0].trkseg[0]
            .iter()
            .map(|p| (p.coordinates.lng, p.coordinates.lat))
            .collect();

        TransformCrs {
            from: LocalCrs::Wgs84,
            to: LocalCrs::Gcj02,
            mask: ConversionMask::mainland_default(),
        }
        .apply(&mut fx.state())
        .unwrap();
        let after_fwd: Vec<(f64, f64)> = fx.files[&id].trk[0].trkseg[0]
            .iter()
            .map(|p| (p.coordinates.lng, p.coordinates.lat))
            .collect();
        for (i, (before, after)) in before.iter().zip(after_fwd.iter()).enumerate() {
            if i == 5 {
                assert_eq!(after, before, "Lo Wu must stay WGS84");
            } else {
                assert_ne!(after, before, "mainland point {i} must convert");
            }
        }

        TransformCrs {
            from: LocalCrs::Gcj02,
            to: LocalCrs::Wgs84,
            mask: ConversionMask::mainland_default(),
        }
        .apply(&mut fx.state())
        .unwrap();
        for (i, point) in fx.files[&id].trk[0].trkseg[0].iter().enumerate() {
            let (lng, lat) = before[i];
            assert!(
                (point.coordinates.lng - lng).abs() < 1e-8
                    && (point.coordinates.lat - lat).abs() < 1e-8,
                "point {i} round-trip ({}, {}) vs ({lng}, {lat})",
                point.coordinates.lng,
                point.coordinates.lat
            );
        }
    }

    #[test]
    fn track_selection_does_not_move_waypoints() {
        let (mut fx, id) = loaded();
        let trk_id = fx.files[&id].trk[0].id;
        fx.selection = Selection::Track {
            file_id: id,
            trk_ids: HashSet::from([trk_id]),
        };
        TransformCrs {
            from: LocalCrs::Wgs84,
            to: LocalCrs::Gcj02,
            mask: ConversionMask::mainland_default(),
        }
        .apply(&mut fx.state())
        .unwrap();

        let file = &fx.files[&id];
        assert_ne!(
            (
                file.trk[0].trkseg[0][0].coordinates.lng,
                file.trk[0].trkseg[0][0].coordinates.lat
            ),
            (116.397428, 39.90923)
        );
        let beijing_wpt = file
            .wpt
            .iter()
            .find(|w| w.name.as_deref() == Some("beijing"))
            .unwrap();
        assert_eq!(
            (beijing_wpt.coordinates.lng, beijing_wpt.coordinates.lat),
            (116.397428, 39.90923)
        );
    }
}
