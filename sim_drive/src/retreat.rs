//! Retreat: when the car gets stuck (braked next to something, or the planner can't grow a tree from where it is),
//! back up along the way it came to a spot that is still clear, and plan again from there.
//!
//! The planner's tree throws away everything behind the car when it reroots, so we keep our own breadcrumbs: the
//! car's state every `spacing` metres along the track it actually drove. Those places were really occupied by the
//! car, so they were free; the retreat path is that track driven backwards.

use sst_planner::grid::DistanceField;
use sst_planner::params::VehicleParams;
use sst_planner::state::State;
use std::collections::VecDeque;

fn dist(a: &State, b: &State) -> f32 { ((a.x - b.x).powi(2) + (a.y - b.y).powi(2)).sqrt() }

pub struct Breadcrumbs {
    crumbs: VecDeque<State>,
    spacing: f32,
    max: usize,
}

impl Breadcrumbs {
    pub fn new(spacing: f32, max: usize) -> Self { Breadcrumbs { crumbs: VecDeque::new(), spacing, max } }

    pub fn len(&self) -> usize { self.crumbs.len() }
    pub fn is_empty(&self) -> bool { self.crumbs.is_empty() }

    /// Remember the car's state if it has moved at least `spacing` since the last breadcrumb.
    pub fn record(&mut self, car: &State) {
        if self.crumbs.back().is_none_or(|last| dist(last, car) >= self.spacing) {
            self.crumbs.push_back(*car);
            if self.crumbs.len() > self.max { self.crumbs.pop_front(); }
        }
    }

    /// A path from the car back along the breadcrumbs, driven in reverse at `speed`, to the first breadcrumb at least
    /// `back` metres of track away whose pose is clear on `sdf`. If a breadcrumb on the way is blocked (something new
    /// appeared), it stops at the last clear one, as long as that is at least half of `back`. Returns the path (dense:
    /// points every `spacing / 5`) and the target state, or None if there is nowhere clear to go.
    pub fn retreat_path(&self, car: &State, back: f32, sdf: &DistanceField, p: &VehicleParams, speed: f32) -> Option<(Vec<State>, State)> {
        let mut way = vec![*car];
        let mut travelled = 0.0;
        let mut target = None;
        for c in self.crumbs.iter().rev() {
            if dist(c, way.last().unwrap()) < 1e-3 { continue; }
            if sdf.pose_clear(p, c.x, c.y, c.heading).is_none() { break; }
            travelled += dist(c, way.last().unwrap());
            way.push(*c);
            if travelled >= back { target = Some(*c); break; }
        }
        let target = match target {
            Some(t) => t,
            None if travelled >= 0.5 * back => *way.last().unwrap(),
            None => return None,
        };
        // densify, reverse speed everywhere, steering as recorded (the same curve needs the same steering backwards)
        let step = (self.spacing / 5.0).max(1e-3);
        let mut path = vec![];
        for w in way.windows(2) {
            let (a, b) = (w[0], w[1]);
            let n = (dist(&a, &b) / step).ceil().max(1.0) as usize;
            let dh = (b.heading - a.heading).sin().atan2((b.heading - a.heading).cos());
            for k in 0..n {
                let t = k as f32 / n as f32;
                path.push(State { x: a.x + (b.x - a.x) * t, y: a.y + (b.y - a.y) * t, heading: a.heading + dh * t,
                                  speed: -speed, steering: a.steering + (b.steering - a.steering) * t });
            }
        }
        path.push(State { speed: -speed, ..target });
        Some((path, State { speed: 0.0, ..target }))
    }

    /// After backing up to `target`: forget the breadcrumbs we just drove back over.
    pub fn truncate_to(&mut self, target: &State) {
        while let Some(last) = self.crumbs.back() {
            if dist(last, target) < 1e-3 { break; }
            self.crumbs.pop_back();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use sst_planner::grid::{Grid, FREE, OCCUPIED};

    fn open() -> DistanceField {
        let mut g = Grid::new(400, 200, 0.05, 0.0, 0.0);
        g.cells.iter_mut().for_each(|c| *c = FREE);
        g.to_distance_field(OCCUPIED, 1.0, true)
    }

    fn p() -> VehicleParams { VehicleParams::minicar() }

    fn drive_straight(b: &mut Breadcrumbs, from: f32, to: f32) {
        let mut x = from;
        while x <= to { b.record(&State { x, y: 5.0, heading: 0.0, speed: 0.5, steering: 0.0 }); x += 0.01; }
    }

    #[test]
    fn records_only_every_spacing() {
        let mut b = Breadcrumbs::new(0.05, 1000);
        drive_straight(&mut b, 1.0, 2.0);
        assert!((15..=21).contains(&b.len()), "{} crumbs for 1 m at 5 cm (1 cm steps land a crumb every 5-6 cm)", b.len());
    }

    #[test]
    fn retreat_backs_up_along_the_track_in_reverse() {
        let mut b = Breadcrumbs::new(0.05, 1000);
        drive_straight(&mut b, 1.0, 3.0);
        let car = State { x: 3.0, y: 5.0, heading: 0.0, speed: 0.0, steering: 0.0 };
        let (path, target) = b.retreat_path(&car, 0.6, &open(), &p(), 0.25).expect("clear track behind");
        assert!((target.x - 2.4).abs() < 0.06, "target {} should be ~0.6 m back", target.x);
        assert!(path.iter().all(|s| s.speed < 0.0), "all reverse");
        assert!(path.windows(2).all(|w| w[1].x <= w[0].x + 1e-4), "moves backwards along x");
        b.truncate_to(&target);
        assert!(b.len() < 31 && b.len() > 20);
    }

    #[test]
    fn a_blocked_track_stops_the_retreat_early_or_cancels_it() {
        let mut b = Breadcrumbs::new(0.05, 1000);
        drive_straight(&mut b, 1.0, 3.0);
        // something appeared at x = 2.0 (behind the car, on its track)
        let mut g = Grid::new(400, 200, 0.05, 0.0, 0.0);
        g.cells.iter_mut().for_each(|c| *c = FREE);
        for r in 0..200 { for c in 38..42 { g.set(c, r, OCCUPIED); } }
        let sdf = g.to_distance_field(OCCUPIED, 1.0, true);
        let car = State { x: 3.0, y: 5.0, heading: 0.0, speed: 0.0, steering: 0.0 };
        match b.retreat_path(&car, 0.6, &sdf, &p(), 0.25) {
            Some((_, t)) => assert!(t.x > 2.0, "must stop before the new obstacle, got {}", t.x),
            None => {}
        }
        // asking for more than the clear stretch allows is refused
        assert!(b.retreat_path(&car, 3.0, &sdf, &p(), 0.25).is_none());
    }
}
