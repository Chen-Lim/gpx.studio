use std::collections::HashSet;
use std::rc::Rc;

use crate::{Apply, CommandError, File, FileId, Selection, State, WaypointId, update_segments};

/// Overwrites selected coordinates, in statistics order for trackpoints, then selected waypoints.
///
/// Used when the new positions were computed outside the engine, for example by Baidu geoconv.
#[derive(Debug)]
pub struct ReplaceCoordinates<'a> {
    pub lng: &'a [f64],
    pub lat: &'a [f64],
}

impl Apply for ReplaceCoordinates<'_> {
    fn apply(self, state: &mut State) -> Result<(), CommandError> {
        if self.lng.len() != self.lat.len() {
            return Err(CommandError::InvalidData(format!(
                "{} longitudes for {} latitudes",
                self.lng.len(),
                self.lat.len()
            )));
        }

        let locations = state
            .selection
            .segment_locations(state.files, &state.order.0);
        let waypoint_targets = waypoint_targets(state.selection, &state.order.0);
        let track_count: usize = locations
            .iter()
            .map(|location| location.segment(state.files).len())
            .sum();
        let waypoint_count: usize = waypoint_targets
            .iter()
            .map(|(file_id, ids)| match ids {
                Some(ids) => ids.len(),
                None => state.files[file_id].wpt.len(),
            })
            .sum();
        let expected = track_count + waypoint_count;
        if expected == 0 {
            return Err(CommandError::NothingToDo);
        }
        if self.lng.len() != expected {
            return Err(CommandError::InvalidData(format!(
                "{} coordinates for {expected} selected points",
                self.lng.len()
            )));
        }

        let mut index = 0usize;
        if !locations.is_empty() {
            update_segments(state, &locations, |_, segment| {
                segment.update_all(|_, pt| {
                    pt.coordinates.lng = self.lng[index];
                    pt.coordinates.lat = self.lat[index];
                    index += 1;
                });
            });
        }

        for (file_id, ids) in waypoint_targets {
            index = write_waypoints(state, file_id, ids.as_ref(), self.lng, self.lat, index);
        }
        Ok(())
    }
}

fn waypoint_targets(
    selection: &Selection,
    order: &[FileId],
) -> Vec<(FileId, Option<HashSet<WaypointId>>)> {
    match selection {
        Selection::File { file_ids } => order
            .iter()
            .copied()
            .filter(|id| file_ids.contains(id))
            .map(|id| (id, None))
            .collect(),
        Selection::Waypoints { file_id } => vec![(*file_id, None)],
        Selection::Waypoint { file_id, wpt_ids } => vec![(*file_id, Some(wpt_ids.clone()))],
        _ => Vec::new(),
    }
}

fn write_waypoints(
    state: &mut State,
    file_id: FileId,
    ids: Option<&HashSet<WaypointId>>,
    lng: &[f64],
    lat: &[f64],
    mut index: usize,
) -> usize {
    let Some(current) = state.files.get(&file_id) else {
        return index;
    };
    let mut file: File = (**current).clone();
    file.wpt.edit(
        |wpt| ids.is_none_or(|ids| ids.contains(&wpt.id)),
        |wpts| {
            let mut edited = false;
            for wpt in wpts {
                if ids.is_some_and(|ids| !ids.contains(&wpt.id)) {
                    continue;
                }
                wpt.coordinates.lng = lng[index];
                wpt.coordinates.lat = lat[index];
                index += 1;
                edited = true;
            }
            edited
        },
    );
    state.files.insert(file_id, Rc::new(file));
    index
}

#[cfg(test)]
mod tests {
    use std::collections::HashSet;

    use crate::{FileId, Load, Selection, engine::command::fixture::Fixture};

    use super::*;

    #[test]
    fn replaces_track_and_waypoint_coordinates() {
        let mut fx = Fixture::default();
        Load {
            data: br#"<?xml version="1.0"?><gpx version="1.1" creator="t">
              <wpt lat="1" lon="2"/>
              <trk><trkseg><trkpt lat="3" lon="4"/></trkseg></trk>
            </gpx>"#,
            name: "t",
        }
        .apply(&mut fx.state())
        .unwrap();
        let id: FileId = fx.order.0[0];
        fx.selection = Selection::File {
            file_ids: HashSet::from([id]),
        };
        ReplaceCoordinates {
            lng: &[10.0, 20.0],
            lat: &[11.0, 21.0],
        }
        .apply(&mut fx.state())
        .unwrap();
        let file = &fx.files[&id];
        assert_eq!(
            (
                file.trk[0].trkseg[0][0].coordinates.lng,
                file.trk[0].trkseg[0][0].coordinates.lat
            ),
            (10.0, 11.0)
        );
        let wpt = file.wpt.iter().next().unwrap();
        assert_eq!((wpt.coordinates.lng, wpt.coordinates.lat), (20.0, 21.0));
    }
}
