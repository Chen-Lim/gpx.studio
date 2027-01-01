use std::rc::Rc;

use crate::{Apply, CommandError, State, Trackpoint};

use super::route::find_target;

/// Makes the trackpoint `index` of the selection (see `RoutingBuffer`) the start of its segment,
/// which must already be a closed loop: the first and last trackpoints share coordinates. The
/// points before `index` move to the end, and the new start is repeated as the last point.
///
/// If the segment has timestamps, the moved points keep their durations and start one second
/// after the point that now precedes them, so times stay increasing.
///
/// An open track is rejected instead of being closed. The first and last trackpoints are anchors
/// shown at every zoom level, as any end of a segment.
#[derive(Debug)]
pub struct ChangeLoopStart {
    pub index: u32,
}

fn segment_is_closed(segment: &crate::TrackSegment) -> bool {
    if segment.len() < 2 {
        return false;
    }
    let first = segment[0].coordinates;
    let last = segment[segment.len() - 1].coordinates;
    first.lat == last.lat && first.lng == last.lng
}

impl Apply for ChangeLoopStart {
    fn apply(self, state: &mut State) -> Result<(), CommandError> {
        let index = self.index as usize;
        let target = find_target(state, index, index)?.ok_or(CommandError::NothingToDo)?;
        let mut file = (*state.files[&target.location.file_id]).clone();
        let segment = file.segment_mut(target.location.index);
        let (start, len) = (target.start, segment.len());
        if start == 0 || start >= len {
            // it already is the start, or it is not a trackpoint
            return Err(CommandError::NothingToDo);
        }
        if !segment_is_closed(segment) {
            return Err(CommandError::InvalidData(
                "loop-start requires a closed loop whose first and last trackpoints share coordinates"
                    .into(),
            ));
        }
        if start + 1 == len {
            // the closing copy of the current start
            return Err(CommandError::NothingToDo);
        }

        let rotated = rotate_closed_loop(segment, start);
        segment.splice(0, len, rotated);
        segment.rev_id = Default::default();
        state.files.insert(target.location.file_id, Rc::new(file));
        Ok(())
    }
}

/// Rotates a closed loop so `start` becomes the first point, keeping the point count.
fn rotate_closed_loop(segment: &crate::TrackSegment, start: usize) -> Vec<Trackpoint> {
    let len = segment.len();
    let mut body: Vec<Trackpoint> = segment.iter().take(len - 1).cloned().collect();
    let mut wrapped: Vec<Trackpoint> = body.drain(..start).collect();
    if let Some(mut previous_new) = body.last().and_then(|point| point.time) {
        let original_times: Vec<Option<i64>> = wrapped.iter().map(|point| point.time).collect();
        if original_times.iter().all(Option::is_some) {
            previous_new += 1000;
            wrapped[0].time = Some(previous_new);
            for i in 1..wrapped.len() {
                previous_new += original_times[i].unwrap() - original_times[i - 1].unwrap();
                wrapped[i].time = Some(previous_new);
            }
        }
    }
    body.extend(wrapped);
    body[0].anchor = Some(0);
    let mut close = body[0].clone();
    if let Some(last) = body.last().and_then(|point| point.time) {
        close.time = Some(last + 1000);
    }
    close.anchor = Some(0);
    body.push(close);
    body
}

#[cfg(test)]
mod tests {
    use std::collections::HashSet;

    use crate::{
        FileId, Load, RoundTrip, Selection, TrackSegment, engine::command::fixture::Fixture,
    };

    use super::*;

    fn loaded(path: &str) -> (Fixture, FileId) {
        let mut fx = Fixture::default();
        let data = std::fs::read(path).unwrap();
        Load {
            data: &data,
            name: "file",
        }
        .apply(&mut fx.state())
        .unwrap();
        let id = fx.order.0[0];
        fx.selection = Selection::File {
            file_ids: HashSet::from([id]),
        };
        (fx, id)
    }

    fn first_segment(fx: &Fixture, id: FileId) -> TrackSegment {
        fx.files[&id].trk[0].trkseg[0].clone()
    }

    fn close_loop(fx: &mut Fixture) {
        RoundTrip.apply(&mut fx.state()).unwrap();
    }

    #[test]
    fn test_the_points_before_move_to_the_end_and_the_loop_closes_on_the_start() {
        let (mut fx, id) = loaded("data/simple.gpx");
        close_loop(&mut fx);
        let before = first_segment(&fx, id);
        let n = before.len();
        assert!(n > 10);
        assert_eq!(before[0].coordinates.lng, before[n - 1].coordinates.lng);

        ChangeLoopStart { index: 4 }.apply(&mut fx.state()).unwrap();
        let after = first_segment(&fx, id);
        // rotating a closed loop keeps the point count
        assert_eq!(after.len(), n);
        assert_ne!(after.rev_id, before.rev_id);
        let lng = |s: &TrackSegment, i: usize| s[i].coordinates.lng;
        let unique = n - 1;
        for i in 0..unique {
            assert_eq!(lng(&after, i), lng(&before, (i + 4) % unique), "{i}");
        }
        assert_eq!(lng(&after, n - 1), lng(&after, 0));
        // the start and the end of the new segment are anchors, whatever they were
        assert_eq!(after[0].anchor, Some(0));
        assert_eq!(after[n - 1].anchor, Some(0));
    }

    #[test]
    fn test_the_moved_part_is_shifted_after_the_last_point() {
        let (mut fx, id) = loaded("data/with_time.gpx");
        close_loop(&mut fx);
        let before = first_segment(&fx, id);
        let n = before.len();
        ChangeLoopStart { index: 30 }
            .apply(&mut fx.state())
            .unwrap();
        let after = first_segment(&fx, id);
        assert_eq!(after.len(), n);
        let times: Vec<_> = after.iter().map(|p| p.time.unwrap()).collect();
        assert!(times.windows(2).all(|w| w[0] < w[1]), "{times:?}");
        // the part that was after the index, except the old closing point, is untouched
        let kept = n - 1 - 30;
        for i in 0..kept {
            assert_eq!(after[i].time, before[30 + i].time);
        }
        // the wrapped points follow the new predecessor by a second, and keep their durations
        assert_eq!(after[kept].time, Some(before[n - 2].time.unwrap() + 1000));
        for i in 0..29 {
            assert_eq!(
                after[kept + i + 1].time.unwrap() - after[kept + i].time.unwrap(),
                before[i + 1].time.unwrap() - before[i].time.unwrap(),
                "{i}"
            );
        }
    }

    #[test]
    fn test_open_track_is_rejected() {
        let (mut fx, id) = loaded("data/simple.gpx");
        let before = fx.files[&id].clone();
        assert!(matches!(
            ChangeLoopStart { index: 10 }.apply(&mut fx.state()),
            Err(CommandError::InvalidData(_))
        ));
        assert!(Rc::ptr_eq(&fx.files[&id], &before));
        assert_eq!(first_segment(&fx, id).len(), 80);
    }

    #[test]
    fn test_nothing_to_do_on_the_start_or_out_of_the_trackpoints() {
        let (mut fx, id) = loaded("data/simple.gpx");
        let before = fx.files[&id].clone();
        assert_eq!(
            ChangeLoopStart { index: 0 }.apply(&mut fx.state()),
            Err(CommandError::NothingToDo)
        );
        let total = first_segment(&fx, id).len() as u32;
        assert!(matches!(
            ChangeLoopStart { index: total + 5 }.apply(&mut fx.state()),
            Err(CommandError::InvalidData(_))
        ));
        assert!(Rc::ptr_eq(&fx.files[&id], &before));
    }
}
