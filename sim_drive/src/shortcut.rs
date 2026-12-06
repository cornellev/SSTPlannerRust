//! Shortcuts: straighten the curvy bits of the path the car follows.
//!
//! SST's paths can loop or wiggle (a forward-only planner turning around, or random controls that happened to win).
//! Driving those curves exactly costs time and tracking accuracy. This finds stretches where the path is much longer
//! than the straight line between its ends (a "curvy" stretch) and replaces them with that straight line, when
//!   * every pose along the line is clear on the given distance field (with the car's footprint and margin), and
//!   * the line's direction is close to the path's heading at both ends (so the controller can join it and leave it
//!     again without a sharp corner; the MPC smooths the small kinks).
//! The first bit of path ahead of the car is left alone, so the reference the car is tracking now doesn't jump.

use sst_planner::grid::DistanceField;
use sst_planner::params::VehicleParams;
use sst_planner::state::State;

#[derive(Debug, Clone, Copy)]
pub struct ShortcutConfig {
    /// A stretch is curvy if its length along the path is more than this times the straight distance.
    pub min_ratio: f32,
    /// ...and at least this long (m).
    pub min_len: f32,
    /// Longest stretch to replace (m along the path).
    pub max_len: f32,
    /// Largest heading change allowed where the line joins the path (rad, at each end).
    pub max_join: f32,
    /// Leave this much path ahead of the car untouched (m).
    pub keep: f32,
    /// Only look this far ahead (m along the path), to bound the work per tick.
    pub horizon: f32,
}

impl Default for ShortcutConfig {
    fn default() -> Self {
        ShortcutConfig { min_ratio: 1.15, min_len: 3.0, max_len: 40.0, max_join: 0.35, keep: 1.0, horizon: 50.0 }
    }
}

fn wrap(a: f32) -> f32 { a.sin().atan2(a.cos()) }
fn dist(a: &State, b: &State) -> f32 { ((b.x - a.x).powi(2) + (b.y - a.y).powi(2)).sqrt() }

/// Is the straight line from `a` to `b` clear for the car (poses every 0.25 m, heading along the line)?
fn line_clear(a: &State, b: &State, sdf: &DistanceField, p: &VehicleParams) -> bool {
    let d = dist(a, b);
    let h = (b.y - a.y).atan2(b.x - a.x);
    let n = (d / 0.25).ceil().max(1.0) as usize;
    (0..=n).all(|k| {
        let f = k as f32 / n as f32;
        sdf.pose_clear(p, a.x + (b.x - a.x) * f, a.y + (b.y - a.y) * f, h).is_some()
    })
}

/// `path` with its curvy stretches (after `from` + cfg.keep) replaced by straight lines where that is safe.
/// Returns the new path and how many stretches were replaced. Points on a line are spaced like the original
/// (by distance), with steering 0 and the speed of the stretch's first point (the speed optimizer redoes speeds).
pub fn shortcut(path: &[State], from: usize, sdf: &DistanceField, p: &VehicleParams, cfg: &ShortcutConfig) -> (Vec<State>, usize) {
    let n = path.len();
    if n < 3 { return (path.to_vec(), 0); }
    // arc length from the start
    let mut s = vec![0.0f32; n];
    for i in 1..n { s[i] = s[i - 1] + dist(&path[i - 1], &path[i]); }
    // only forward driving: a stretch must not contain reversing
    let fwd = |i: usize, j: usize| path[i..=j].iter().all(|q| q.speed >= -0.02);
    let start = (from..n).find(|&i| s[i] - s[from.min(n - 1)] >= cfg.keep).unwrap_or(n);
    let end_s = s[from.min(n - 1)] + cfg.horizon;
    let spacing = (s[n - 1] / (n - 1) as f32).max(0.02);

    let mut out: Vec<State> = path[..start.min(n)].to_vec();
    let mut replaced = 0;
    let mut i = start;
    while i < n {
        out.push(path[i]);
        if s[i] > end_s { i += 1; continue; }
        // the farthest j that makes a good shortcut from i (try far ones first, a few points apart)
        let mut best = None;
        let mut j = (i + 2..n).take_while(|&j| s[j] - s[i] <= cfg.max_len).last().unwrap_or(i);
        while j > i + 1 {
            let along = s[j] - s[i];
            let chord = dist(&path[i], &path[j]);
            if along >= cfg.min_len && along > cfg.min_ratio * chord && chord > 0.5 {
                let h = (path[j].y - path[i].y).atan2(path[j].x - path[i].x);
                if wrap(h - path[i].heading).abs() <= cfg.max_join && wrap(path[j].heading - h).abs() <= cfg.max_join
                    && fwd(i, j) && line_clear(&path[i], &path[j], sdf, p) {
                    best = Some(j);
                    break;
                }
            }
            j = j.saturating_sub(3).max(i + 1);
            if j == i + 1 { break; }
        }
        match best {
            Some(j) => {
                let (a, b) = (path[i], path[j]);
                let h = (b.y - a.y).atan2(b.x - a.x);
                let m = (dist(&a, &b) / spacing).round().max(1.0) as usize;
                for k in 1..m {
                    let f = k as f32 / m as f32;
                    out.push(State { x: a.x + (b.x - a.x) * f, y: a.y + (b.y - a.y) * f, heading: h, speed: a.speed, steering: 0.0 });
                }
                replaced += 1;
                i = j; // path[j] is pushed at the top of the loop
            }
            None => i += 1,
        }
    }
    (out, replaced)
}

#[cfg(test)]
mod tests {
    use super::*;
    use sst_planner::grid::{Grid, FREE, OCCUPIED};

    fn open(block: Option<(f32, f32, f32, f32)>) -> DistanceField {
        let mut g = Grid::new(600, 400, 0.1, 0.0, 0.0);
        g.cells.iter_mut().for_each(|c| *c = FREE);
        if let Some((x0, y0, x1, y1)) = block {
            for r in (y0 / 0.1) as usize..(y1 / 0.1) as usize { for c in (x0 / 0.1) as usize..(x1 / 0.1) as usize { g.set(c, r, OCCUPIED); } }
        }
        g.to_distance_field(OCCUPIED, 3.0, true)
    }

    fn p() -> VehicleParams { crate::profile::big_car(5.0, 0.6).params }

    /// Straight along y = 20 from x = 5, a full loop of radius `r` at x = 20, then straight on to x = 45.
    fn looped(r: f32) -> Vec<State> {
        let mut v = vec![];
        let st = |x: f32, y: f32, h: f32| State { x, y, heading: h, speed: 3.0, steering: 0.0 };
        let mut x = 5.0;
        while x < 20.0 { v.push(st(x, 20.0, 0.0)); x += 0.25; }
        let n = (2.0 * std::f32::consts::PI * r / 0.25) as usize;
        for k in 0..n { // loop to the left, centre (20, 20 + r)
            let a = k as f32 / n as f32 * 2.0 * std::f32::consts::PI;
            v.push(st(20.0 + r * a.sin(), 20.0 + r - r * a.cos(), a));
        }
        while x < 45.0 { v.push(st(x, 20.0, 0.0)); x += 0.25; }
        v
    }

    fn total_turn(path: &[State]) -> f32 { path.windows(2).map(|w| wrap(w[1].heading - w[0].heading).abs()).sum() }

    #[test]
    fn a_loop_in_open_space_is_cut_out() {
        let path = looped(4.0);
        let (out, n) = shortcut(&path, 0, &open(None), &p(), &ShortcutConfig::default());
        assert!(n >= 1, "the loop should be replaced");
        assert!(total_turn(&out) < 1.0, "no loop left, total turning {:.2} rad", total_turn(&out));
        assert!((out.last().unwrap().x - 44.75).abs() < 0.3, "ends where the path ended");
    }

    #[test]
    fn a_straight_path_is_left_alone_and_obstacles_block_shortcuts() {
        let st: Vec<State> = (0..100).map(|i| State { x: 5.0 + i as f32 * 0.25, y: 20.0, heading: 0.0, speed: 3.0, steering: 0.0 }).collect();
        let (out, n) = shortcut(&st, 0, &open(None), &p(), &ShortcutConfig::default());
        assert_eq!((out.len(), n), (st.len(), 0));
        // a block on the straight line through the loop's entry/exit: the loop must stay
        let path = looped(4.0);
        let (_, n) = shortcut(&path, 0, &open(Some((16.0, 19.0, 26.0, 21.0))), &p(), &ShortcutConfig::default());
        assert_eq!(n, 0, "the straight line is blocked");
    }

    #[test]
    fn the_part_right_ahead_of_the_car_is_kept() {
        let path = looped(4.0);
        let cfg = ShortcutConfig { keep: 30.0, ..Default::default() };
        let (out, _) = shortcut(&path, 0, &open(None), &p(), &cfg);
        // the first 30 m (straight 15 m + half the loop) are unchanged
        let k = 100;
        assert!(out[..k].iter().zip(&path[..k]).all(|(a, b)| a.x == b.x && a.y == b.y));
    }
}
