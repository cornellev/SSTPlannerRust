//! Speed optimizer: the fastest speed at each point of a path that the car can still handle.
//!
//! SST's own speeds are whatever its random controls happened to be. This replaces them with the fastest
//! profile that respects, at every point:
//!   * the top speed (forward or reverse),
//!   * steering rate: where the plan swings the wheel, the car must go slowly enough for the wheel to keep up
//!     (|change in steering| / steer rate seconds per point, using SWING_SHARE of the rate),
//!   * cornering: v² * curvature <= max_lat_accel (curvature from the path's own steering angle),
//!   * safety: the car can stop inside the known-free part of the path ahead (`free_along_path`), counting the
//!     distance it covers before a command even takes effect (`lag` seconds): v*lag + v²/(2*brake) <= free,
//!   * a full stop at the end of the path and at every cusp (forward <-> reverse switch),
//!   * acceleration (forward pass) and braking (backward pass) limits between points.
//! So it speeds up wherever it can and slows down exactly as much as it has to.

use crate::grid::DistanceField;
use crate::params::VehicleParams;
use crate::state::State;

/// Share of the steering rate the speed optimizer plans with when the path swings the wheel (the rest is margin;
/// command lag itself is handled by delay compensation).
pub const SWING_SHARE: f32 = 0.9;

fn dist(a: &State, b: &State) -> f32 { ((a.x - b.x).powi(2) + (a.y - b.y).powi(2)).sqrt() }

/// Driving direction at each point (+1 forward, -1 reverse) from the path's speeds. Points that are standing
/// still take the direction of the next moving point (or the previous one at the end).
pub fn directions(path: &[State]) -> Vec<f32> {
    let n = path.len();
    let mut d = vec![0.0_f32; n];
    let mut next = 0.0;
    for i in (0..n).rev() {
        if path[i].speed > 0.02 { next = 1.0 } else if path[i].speed < -0.02 { next = -1.0 }
        d[i] = next;
    }
    let mut prev = 0.0;
    for x in d.iter_mut() { if *x == 0.0 { *x = prev; } else { prev = *x; } }
    d
}

/// Known-free distance along the path ahead of each point: how far the car can go along the path before
/// reaching a pose that is not clear on `sdf` (use the safety field, where unknown counts as an obstacle).
/// 0 at a blocked point and at the last point.
pub fn free_along_path(path: &[State], sdf: &DistanceField, p: &VehicleParams) -> Vec<f32> {
    let n = path.len();
    let mut free = vec![0.0_f32; n];
    for i in (0..n.saturating_sub(1)).rev() {
        free[i] = if sdf.pose_clear(p, path[i].x, path[i].y, path[i].heading).is_none() { 0.0 }
                  else { free[i + 1] + dist(&path[i], &path[i + 1]) };
    }
    free
}

/// Which limit sets the speed at a point (for diagnosing slow driving).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Limit { Top, Corner, Stop, Swing, Accel, Brake, Cusp }

/// For every point: the speed limit and which rule set it (same rules as `speed_profile`, before the
/// forward/backward passes; `Accel`/`Brake` mean a pass then lowered it further).
pub fn binding_limits(path: &[State], free_ahead: &[f32], p: &VehicleParams, brake: f32, v_start: f32, lag: f32) -> Vec<Limit> {
    let n = path.len();
    let dir = directions(path);
    let final_v = speed_profile(path, free_ahead, p, brake, v_start, lag);
    (0..n).map(|i| {
        if i + 1 == n || (i + 1 < n && dir[i] != dir[i + 1]) { return Limit::Cusp; }
        let top = if dir[i] < 0.0 { p.max_reverse } else { p.max_speed };
        let k = path[i].steering.tan() / p.wheelbase;
        let corner = if k.abs() > 1e-4 { (p.max_lat_accel / k.abs()).sqrt() } else { f32::INFINITY };
        let bl = brake * lag;
        let stop = (bl * bl + 2.0 * brake * free_ahead[i].max(0.0)).sqrt() - bl;
        let d = (path[i + 1].steering - path[i].steering).abs();
        let swing = if d > 1e-3 { dist(&path[i], &path[i + 1]) * SWING_SHARE * p.max_steer_rate / d } else { f32::INFINITY };
        let (mut best, mut lim) = (top, Limit::Top);
        for (v, l) in [(corner, Limit::Corner), (stop, Limit::Stop), (swing, Limit::Swing)] {
            if v < best { best = v; lim = l; }
        }
        if final_v[i].abs() + 1e-3 < best {
            // a pass lowered it: speeding up from the car's speed, or slowing down for something ahead
            let prev = if i > 0 { final_v[i - 1].abs() } else { v_start.abs() };
            if final_v[i].abs() >= prev { Limit::Accel } else { Limit::Brake }
        } else { lim }
    }).collect()
}

/// Signed speed for every point of `path`. `free_ahead` comes from `free_along_path`; `brake` is the
/// deceleration to plan with (use less than the car's maximum, so the safety check rarely has to step in);
/// `v_start` is the car's current speed, so the profile can't ask for more than the car can reach.
pub fn speed_profile(path: &[State], free_ahead: &[f32], p: &VehicleParams, brake: f32, v_start: f32, lag: f32) -> Vec<f32> {
    let n = path.len();
    if n == 0 { return vec![]; }
    let dir = directions(path);
    let mut v = vec![0.0_f32; n];
    // 1. limits at each point on its own
    for i in 0..n {
        let top = if dir[i] < 0.0 { p.max_reverse } else { p.max_speed };
        let k = path[i].steering.tan() / p.wheelbase;
        let corner = if k.abs() > 1e-4 { (p.max_lat_accel / k.abs()).sqrt() } else { f32::INFINITY };
        // largest v with v*lag + v²/(2*brake) <= free  (lag = 0 gives the usual sqrt(2*brake*free))
        let bl = brake * lag;
        let stop = (bl * bl + 2.0 * brake * free_ahead[i].max(0.0)).sqrt() - bl;
        // wheel swing to the next point: that takes |d steer| / rate seconds, so v <= ds / that time
        let swing = if i + 1 < n {
            let d = (path[i + 1].steering - path[i].steering).abs();
            if d > 1e-3 { dist(&path[i], &path[i + 1]) * SWING_SHARE * p.max_steer_rate / d } else { f32::INFINITY }
        } else { f32::INFINITY };
        v[i] = if dir[i] == 0.0 { 0.0 } else { top.min(corner).min(stop).min(swing) };
    }
    // stop at the end and at every cusp (the last point before the direction flips)
    v[n - 1] = 0.0;
    for i in 0..n - 1 { if dir[i] != dir[i + 1] { v[i] = 0.0; } }
    // 2. forward pass: speed can only grow by max_accel; start from the car's speed
    v[0] = v[0].min(v_start.abs());
    for i in 1..n {
        let reach = if dir[i] != dir[i - 1] { 0.0 } else { v[i - 1] };
        v[i] = v[i].min((reach * reach + 2.0 * p.max_accel * dist(&path[i - 1], &path[i])).sqrt());
    }
    // 3. backward pass: must be able to slow down for whatever comes next
    for i in (0..n - 1).rev() {
        if dir[i] != dir[i + 1] { continue; } // cusp point is already 0
        v[i] = v[i].min((v[i + 1] * v[i + 1] + 2.0 * brake * dist(&path[i], &path[i + 1])).sqrt());
    }
    v.iter().zip(&dir).map(|(s, d)| s * d).collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::grid::{Grid, FREE, OCCUPIED};

    fn p() -> VehicleParams { VehicleParams::default() } // 3 m/s top, 1.2 m/s² accel

    /// Straight path along +x every 0.1 m, all marked forward.
    fn straight(n: usize, speed: f32) -> Vec<State> {
        (0..n).map(|i| State { x: 2.0 + 0.1 * i as f32, y: 10.0, heading: 0.0, speed, steering: 0.0 }).collect()
    }

    fn open_sdf() -> DistanceField {
        let mut g = Grid::new(600, 400, 0.05, 0.0, 0.0);
        g.cells.iter_mut().for_each(|c| *c = FREE);
        g.to_distance_field(OCCUPIED, 2.0, true)
    }

    #[test]
    fn long_open_straight_reaches_top_speed_and_stops_at_the_end() {
        let path = straight(201, 0.5); // 20 m
        let free = free_along_path(&path, &open_sdf(), &p());
        let v = speed_profile(&path, &free, &p(), 2.0, 0.0, 0.0);
        let top = v.iter().cloned().fold(0.0, f32::max);
        assert!((top - p().max_speed).abs() < 1e-3, "top {top}: should speed up past SST's 0.5 m/s");
        assert_eq!(v[0], 0.0);
        assert_eq!(*v.last().unwrap(), 0.0);
        // never accelerates or brakes harder than allowed
        for i in 1..v.len() {
            let a = (v[i] * v[i] - v[i - 1] * v[i - 1]) / (2.0 * 0.1);
            assert!(a <= p().max_accel + 1e-3 && a >= -2.0 - 1e-3, "accel {a} at {i}");
        }
    }

    #[test]
    fn blocked_point_ahead_makes_it_stop_before_it() {
        let mut g = Grid::new(600, 400, 0.05, 0.0, 0.0);
        g.cells.iter_mut().for_each(|c| *c = FREE);
        for r in 0..400 { for c in 200..204 { g.set(c, r, OCCUPIED); } } // wall at x = 10 m
        let sdf = g.to_distance_field(OCCUPIED, 2.0, true);
        let path = straight(201, 0.5); // runs through the wall
        let free = free_along_path(&path, &sdf, &p());
        let v = speed_profile(&path, &free, &p(), 2.0, 0.0, 0.0);
        let first_blocked = (0..path.len()).find(|&i| free[i] == 0.0).unwrap();
        assert!(first_blocked < 200 && path[first_blocked].x < 10.0);
        assert_eq!(v[first_blocked], 0.0, "must be stopped by the first blocked pose");
        assert!(v[first_blocked / 2] > 0.5, "but still drive fast well before it");
    }

    #[test]
    fn tight_corner_is_slower_than_a_straight() {
        let mut path = straight(201, 0.5);
        for s in path.iter_mut().skip(90).take(20) { s.steering = 0.5; } // a 1.1 m radius bend in the middle
        let free = free_along_path(&path, &open_sdf(), &p());
        let v = speed_profile(&path, &free, &p(), 2.0, 0.0, 0.0);
        let k = 0.5_f32.tan() / p().wheelbase;
        assert!(v[100] <= (p().max_lat_accel / k).sqrt() + 1e-3, "corner speed {}", v[100]);
        assert!(v[100] < v[50]);
    }

    #[test]
    fn stops_at_a_cusp_and_reverses_slower() {
        let mut path = straight(101, 0.5);
        for s in path.iter_mut().skip(60) { s.speed = -0.5; }
        let free = free_along_path(&path, &open_sdf(), &p());
        let v = speed_profile(&path, &free, &p(), 2.0, 0.0, 0.0);
        assert_eq!(v[59], 0.0, "stopped at the cusp");
        assert!(v[30] > 0.0 && v[80] < 0.0);
        assert!(v[60..].iter().all(|s| s.abs() <= p().max_reverse + 1e-4));
    }

    #[test]
    fn fast_wheel_swings_force_a_slow_down() {
        let mut path = straight(201, 0.5);
        // the plan swings the wheel from +0.3 to -0.3 rad over 10 cm (points 100..101)
        for s in path.iter_mut().take(101) { s.steering = 0.3; }
        for s in path.iter_mut().skip(101) { s.steering = -0.3; }
        let free = free_along_path(&path, &open_sdf(), &p());
        let v = speed_profile(&path, &free, &p(), 2.0, 0.0, 0.0);
        let limit = 0.1 * SWING_SHARE * p().max_steer_rate / 0.6;
        assert!(v[100] <= limit + 1e-4, "speed at the swing {} > {limit}", v[100]);
    }

    #[test]
    fn lag_makes_it_slower_near_the_end_of_known_space() {
        let path = straight(201, 0.5);
        let free = free_along_path(&path, &open_sdf(), &p());
        let no_lag = speed_profile(&path, &free, &p(), 2.0, 0.0, 0.0);
        let lag = speed_profile(&path, &free, &p(), 2.0, 0.0, 0.3);
        let i = 190; // 1 m before the end
        assert!(lag[i] < no_lag[i], "with lag {} vs without {}", lag[i], no_lag[i]);
        // and it really satisfies v*lag + v²/2b <= free there
        assert!(lag[i] * 0.3 + lag[i] * lag[i] / 4.0 <= free[i] + 1e-3);
    }

    #[test]
    fn starts_from_the_cars_current_speed() {
        let path = straight(201, 0.5);
        let free = free_along_path(&path, &open_sdf(), &p());
        let v = speed_profile(&path, &free, &p(), 2.0, 1.0, 0.0);
        assert!((v[0] - 1.0).abs() < 1e-4);
    }
}
