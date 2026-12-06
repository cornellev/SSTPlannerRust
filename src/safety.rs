//! Safety check: before a command goes out, prove the car could still brake to a stop in space
//! the lidar has actually seen to be free.
//!
//! * `safety_grid` turns the costmap into the safety version: unknown (255) counts as an obstacle,
//!   except inside a disc around the car, where unknown counts as free (the car is sitting there,
//!   and the lidar usually can't see the ground right around it). Lethal cells stay lethal everywhere.
//! * `path_is_safe` walks the start of the planned path on that map: the body must stay clear every
//!   frame, and a stopping move (see `stops`) must exist at regular intervals.

use crate::grid::{DistanceField, Grid, FREE, OCCUPIED, UNKNOWN};
use crate::params::VehicleParams;
use crate::propogate::{step, Control};
use crate::state::State;
use crate::stops::find_stop;

/// How far the footprint reaches from the middle of the body, plus `extra` metres.
/// Default disc radius for `safety_grid` (with extra = 0.5 m that is 1.3 m for the default car).
pub fn car_disc_radius(p: &VehicleParams, extra: f32) -> f32 {
    let mid = p.body_centre_offset();
    let reach = p.footprint_offsets.iter().map(|o| (o - mid).abs()).fold(0.0_f32, f32::max);
    reach + p.footprint_radius + extra
}

/// Centre of the car's body (halfway between the first and last footprint circle) in world coordinates.
pub fn car_centre(car: &State, p: &VehicleParams) -> (f32, f32) {
    let (s, c) = car.heading.sin_cos();
    let off = p.body_centre_offset();
    (car.x + off * c, car.y + off * s)
}

/// Copy of `grid` for safety checks: unknown → obstacle, except unknown → free inside the disc
/// of `radius` metres around the car's centre. Lethal stays lethal everywhere.
pub fn safety_grid(grid: &Grid, car: &State, p: &VehicleParams, radius: f32) -> Grid {
    let mut cells = grid.cells.clone();
    let (cx, cy) = car_centre(car, p);
    let r2 = radius * radius;
    for row in 0..grid.height {
        let y = grid.origin_y + (row as f32 + 0.5) * grid.resolution;
        let dy2 = (y - cy) * (y - cy);
        let line = &mut cells[row * grid.width..(row + 1) * grid.width];
        for (col, cell) in line.iter_mut().enumerate() {
            if *cell != UNKNOWN { continue; }
            let x = grid.origin_x + (col as f32 + 0.5) * grid.resolution;
            *cell = if (x - cx) * (x - cx) + dy2 <= r2 { FREE } else { OCCUPIED };
        }
    }
    Grid { width: grid.width, height: grid.height, resolution: grid.resolution,
           origin_x: grid.origin_x, origin_y: grid.origin_y, cells }
}

/// Distance field for safety checks (see `safety_grid`). `cap` is the distance cap in metres.
pub fn safety_field(grid: &Grid, car: &State, p: &VehicleParams, radius: f32, cap: f32) -> DistanceField {
    safety_grid(grid, car, p, radius).to_distance_field(OCCUPIED, cap, true)
}

/// Is the first `horizon` seconds of the path safe on `sdf` (a safety field)?
/// The body must be clear every frame, and a stopping move must exist at the start,
/// every `every` seconds, and at the end of the checked part.
/// `controls` are the path's controls in order (`node.control` along `extract_path`).
pub fn path_is_safe(start: &State, controls: &[Control], sdf: &DistanceField, p: &VehicleParams,
                    horizon: f32, every: f32, brake: f32) -> bool {
    if find_stop(start, sdf, p, brake).is_none() { return false; }
    let (mut s, mut t, mut next_check) = (*start, 0.0_f32, every);
    for c in controls {
        for _ in 0..c.frames {
            s = step(&s, c.accel, c.steer_rate, p);
            t += p.plan_dt;
            if sdf.pose_clear(p, s.x, s.y, s.heading).is_none() { return false; }
            if t >= horizon - 1e-6 {
                return find_stop(&s, sdf, p, brake).is_some();
            }
            if t >= next_check - 1e-6 {
                if find_stop(&s, sdf, p, brake).is_none() { return false; }
                next_check += every;
            }
        }
    }
    // the path is shorter than the horizon: it has to end somewhere we can stop
    find_stop(&s, sdf, p, brake).is_some()
}

/// Where the car is after following `controls` for `t` seconds (or at the end of the path if it is shorter).
/// Use it to find the backup stop one control tick ahead.
pub fn advance(start: &State, controls: &[Control], t: f32, p: &VehicleParams) -> State {
    let mut s = *start;
    let mut time = 0.0_f32;
    for c in controls {
        for _ in 0..c.frames {
            if time >= t - 1e-6 { return s; }
            s = step(&s, c.accel, c.steer_rate, p);
            time += p.plan_dt;
        }
    }
    s
}

// ---------------------------------------------------------------------------------------------------------
// Node-based check with slow-down: check the planned path's tree nodes (not every frame), and if the plan
// isn't safe at its planned speed, try slower versions of it before giving up and braking.
// ---------------------------------------------------------------------------------------------------------

/// Speed scales tried by `safe_speed_factor`, fastest first.
pub const SPEED_FACTORS: [f32; 6] = [1.0, 0.75, 0.5, 0.35, 0.2, 0.1];

/// Smallest gap between the footprint circles and an obstacle (m, can be negative), or -inf off the map.
pub fn clearance(sdf: &DistanceField, p: &VehicleParams, s: &State) -> f32 {
    let (sn, cs) = s.heading.sin_cos();
    p.footprint_offsets.iter().map(|&o| match sdf.at(s.x + o * cs, s.y + o * sn) {
        Some(d) => d - p.footprint_radius,
        None => f32::NEG_INFINITY,
    }).fold(f32::INFINITY, f32::min)
}

/// Are the path's nodes safe if the car drives them at `factor` times the planned speed?
/// `nodes` are the tree nodes along the path after the root, `times` their planned times from the root.
/// Every node within `horizon` seconds (plus the first one past it) must have a clear body and a stopping move
/// from its (scaled) speed. A slower pass makes every stop shorter, which is what lets a slower plan pass.
pub fn nodes_safe(nodes: &[State], times: &[f32], sdf: &DistanceField, p: &VehicleParams,
                  horizon: f32, brake: f32, factor: f32) -> bool {
    for (s, &t) in nodes.iter().zip(times) {
        let scaled = State { speed: s.speed * factor, ..*s };
        if sdf.pose_clear(p, s.x, s.y, s.heading).is_none() { return false; }
        if find_stop(&scaled, sdf, p, brake).is_none() { return false; }
        if t >= horizon { break; } // checked the first node past the horizon too
    }
    true
}

/// How fast the car may follow the plan right now, as a fraction of the planned speed, or None = brake.
///
/// 1. The car must be able to stop from where it is now, at its current speed (nothing slower can fix that).
/// 2. Then the fastest of `SPEED_FACTORS` whose scaled nodes pass `nodes_safe` wins.
///
/// Recovery: a stopped car that is already inside the safety margin (it drifted close to something) may creep
/// at the slowest factor, but only along a plan whose nodes never get closer to obstacles than it is now and
/// end up further away. Without this a car that ends up a little too close can never move again.
pub fn safe_speed_factor(car: &State, nodes: &[State], times: &[f32], sdf: &DistanceField, p: &VehicleParams,
                         horizon: f32, brake: f32) -> Option<f32> {
    let slowest = *SPEED_FACTORS.last().unwrap();
    let stopped = car.speed.abs() < 0.05;
    let c0 = clearance(sdf, p, car);
    if stopped && c0 <= p.safety_margin {
        if c0 < 0.0 || nodes.is_empty() { return None; } // actually touching, or nowhere to go
        let mut last = c0;
        for (s, &t) in nodes.iter().zip(times) {
            last = clearance(sdf, p, s);
            if last < c0 - 0.005 { return None; }
            if t >= horizon { break; }
        }
        return if last > c0 + 0.005 { Some(slowest) } else { None };
    }
    find_stop(car, sdf, p, brake)?;
    SPEED_FACTORS.iter().copied().find(|&f| nodes_safe(nodes, times, sdf, p, horizon, brake, f))
}

/// Is the command itself safe? Drive towards (`speed`, `steer`) from `car` for `t` seconds within the car's
/// acceleration / braking / steering-rate limits, checking the body every 4 frames, and require a stopping move
/// at the end. This catches tracking error: the node check proves the plan is safe, this proves what the
/// car is about to do is.
pub fn command_safe(car: &State, speed: f32, steer: f32, t: f32, sdf: &DistanceField, p: &VehicleParams, brake: f32) -> bool {
    let mut s = *car;
    let n = (t / p.plan_dt).ceil() as usize;
    for k in 0..n {
        let accel = ((speed - s.speed) / p.plan_dt).clamp(-p.max_brake, p.max_accel);
        let rate = ((steer - s.steering) / p.plan_dt).clamp(-p.max_steer_rate, p.max_steer_rate);
        s = step(&s, accel, rate, p);
        if k % 4 == 3 && sdf.pose_clear(p, s.x, s.y, s.heading).is_none() { return false; }
    }
    find_stop(&s, sdf, p, brake).is_some()
}

/// A short creeping move that opens up the gap when the car is stuck too close to something.
/// Tries backing straight out, backing out steered either way, and creeping forward steered either way, each for
/// `t` seconds at `speed` (within the car's limits). A move counts only if the gap never shrinks along it (by more
/// than 5 mm, or not at all when the car is already within 1 cm) and ends at least 2 cm bigger than now; the one
/// that opens the gap most wins.
/// Returns (speed, steering) to command, or None if nothing helps.
pub fn escape_command(car: &State, sdf: &DistanceField, p: &VehicleParams, speed: f32, t: f32) -> Option<(f32, f32)> {
    let c0 = clearance(sdf, p, car);
    let m = p.max_steer;
    let options = [(-speed, 0.0), (-speed, m), (-speed, -m), (speed, m), (speed, -m), (speed, 0.0)];
    let mut best: Option<((f32, f32), f32)> = None;
    for &(v, steer) in &options {
        let mut s = *car;
        let mut worst = f32::INFINITY;
        let n = (t / p.plan_dt).ceil() as usize;
        for _ in 0..n {
            let accel = ((v - s.speed) / p.plan_dt).clamp(-p.max_brake, p.max_accel);
            let rate = ((steer - s.steering) / p.plan_dt).clamp(-p.max_steer_rate, p.max_steer_rate);
            s = step(&s, accel, rate, p);
            worst = worst.min(clearance(sdf, p, &s));
        }
        let end = clearance(sdf, p, &s);
        // when already (nearly) touching, the gap may not shrink at all; otherwise allow 5 mm of wobble
        let allowed = if c0 < 0.01 { c0 } else { c0 - 0.005 };
        if worst >= allowed && end >= c0 + 0.02 && best.map_or(true, |(_, b)| end > b) {
            best = Some(((v, steer), end));
        }
    }
    best.map(|(cmd, _)| cmd)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::stops::StopKind;

    fn p() -> VehicleParams { VehicleParams::default() }

    /// 30 m x 20 m at 0.05 m, filled with `v`.
    fn filled(v: u8) -> Grid {
        let mut g = Grid::new(600, 400, 0.05, 0.0, 0.0);
        g.cells.iter_mut().for_each(|c| *c = v);
        g
    }

    fn car(speed: f32) -> State { State { x: 5.0, y: 10.0, heading: 0.0, speed, steering: 0.0 } }

    fn cruise(frames: u32) -> Vec<Control> { vec![Control { accel: 0.0, steer_rate: 0.0, frames }] }

    #[test]
    fn disc_radius_covers_the_car() {
        let p = p();
        // default car: circles from 0.1 to 0.9 m, radius 0.4 -> reach 0.8 m from the centre (0.5 m)
        assert!((car_disc_radius(&p, 0.0) - 0.8).abs() < 1e-5);
        assert!((car_disc_radius(&p, 0.5) - 1.3).abs() < 1e-5);
    }

    #[test]
    fn unknown_becomes_obstacle_outside_the_disc_and_free_inside() {
        let g = filled(UNKNOWN);
        let s = car(0.0);
        let safe = safety_grid(&g, &s, &p(), 1.3);
        let (cx, cy) = car_centre(&s, &p());
        let (c, r) = g.world_to_cell(cx, cy).unwrap();
        assert_eq!(safe.get(c, r), FREE);
        let (c2, r2) = g.world_to_cell(cx + 2.0, cy).unwrap();
        assert_eq!(safe.get(c2, r2), OCCUPIED);
    }

    #[test]
    fn lethal_inside_the_disc_stays_lethal_and_free_stays_free() {
        let mut g = filled(UNKNOWN);
        let s = car(0.0);
        let (cx, cy) = car_centre(&s, &p());
        let (c, r) = g.world_to_cell(cx + 0.5, cy).unwrap();
        g.set(c, r, OCCUPIED);
        let (c2, r2) = g.world_to_cell(cx + 5.0, cy).unwrap();
        g.set(c2, r2, FREE);
        let safe = safety_grid(&g, &s, &p(), 1.3);
        assert_eq!(safe.get(c, r), OCCUPIED);
        assert_eq!(safe.get(c2, r2), FREE);
    }

    #[test]
    fn stopped_car_in_an_all_unknown_map_is_safe_thanks_to_the_disc() {
        let g = filled(UNKNOWN);
        let s = car(0.0);
        let sdf = safety_field(&g, &s, &p(), car_disc_radius(&p(), 0.5), 2.0);
        assert!(find_stop(&s, &sdf, &p(), 1.0).is_some());
    }

    #[test]
    fn moving_into_unknown_is_unsafe() {
        // all unknown except the disc: at 2 m/s the stop needs about 1 m more than the disc gives
        let g = filled(UNKNOWN);
        let s = car(2.0);
        let sdf = safety_field(&g, &s, &p(), car_disc_radius(&p(), 0.5), 2.0);
        assert!(!path_is_safe(&s, &cruise(80), &sdf, &p(), 1.0, 0.25, 0.8 * p().max_brake));
    }

    #[test]
    fn open_known_space_is_safe() {
        let g = filled(FREE);
        let s = car(2.0);
        let sdf = safety_field(&g, &s, &p(), 1.3, 2.0);
        assert!(path_is_safe(&s, &cruise(160), &sdf, &p(), 2.0, 0.25, 0.8 * p().max_brake));
    }

    #[test]
    fn wall_beyond_stopping_distance_is_safe_but_driving_at_it_is_not() {
        let mut g = filled(FREE);
        // wall at x = 12 m; the car is at x = 5 driving +x at 2 m/s
        for r in 0..g.height { for c in 240..250 { g.set(c, r, OCCUPIED); } }
        let s = car(2.0);
        let sdf = safety_field(&g, &s, &p(), 1.3, 2.0);
        let b = 0.8 * p().max_brake;
        assert!(path_is_safe(&s, &cruise(80), &sdf, &p(), 1.0, 0.25, b), "1 s at 2 m/s ends 5 m short of the wall");
        assert!(!path_is_safe(&s, &cruise(400), &sdf, &p(), 5.0, 0.25, b), "5 s at 2 m/s drives into the wall");
    }

    #[test]
    fn advance_moves_the_car_for_the_given_time() {
        let s = car(2.0);
        let a = advance(&s, &cruise(80), 0.5, &p());
        assert!((a.x - (s.x + 1.0)).abs() < 0.02, "0.5 s at 2 m/s is 1 m, got {}", a.x - s.x);
        // the backup stop from there exists in open space
        let sdf = filled(FREE).to_distance_field(OCCUPIED, 2.0, true);
        let st = find_stop(&a, &sdf, &p(), 0.8 * p().max_brake).unwrap();
        assert_eq!(st.kind, StopKind::Hold);
    }

    /// Nodes every 0.5 m along +x from x0, all at `speed`, 0.25 s apart.
    fn straight_nodes(x0: f32, n: usize, speed: f32) -> (Vec<State>, Vec<f32>) {
        let nodes = (1..=n).map(|i| State { x: x0 + 0.5 * i as f32, y: 10.0, heading: 0.0, speed, steering: 0.0 }).collect();
        let times = (1..=n).map(|i| 0.25 * i as f32).collect();
        (nodes, times)
    }

    #[test]
    fn open_space_runs_at_full_planned_speed() {
        let sdf = safety_field(&filled(FREE), &car(2.0), &p(), 1.3, 2.0);
        let (n, t) = straight_nodes(5.0, 6, 2.0);
        assert_eq!(safe_speed_factor(&car(2.0), &n, &t, &sdf, &p(), 1.0, 0.8 * p().max_brake), Some(1.0));
    }

    #[test]
    fn wall_ahead_makes_it_slow_down_instead_of_brake() {
        // wall at x = 9 m, nodes up to x = 7.5 m. At 3 m/s a stop needs ~2.3 m plus the car's 1.3 m reach,
        // so full speed fails; slower passes stop in time.
        let mut g = filled(FREE);
        for r in 0..g.height { for c in 180..190 { g.set(c, r, OCCUPIED); } }
        let sdf = safety_field(&g, &car(1.0), &p(), 1.3, 2.0);
        let mut p3 = p();
        p3.max_speed = 4.0;
        let (n, t) = straight_nodes(5.0, 5, 3.0); // last node at x = 7.5
        let f = safe_speed_factor(&car(1.0), &n, &t, &sdf, &p3, 2.0, 0.8 * p3.max_brake);
        assert!(matches!(f, Some(x) if x < 1.0 && x > 0.0), "factor {f:?}");
    }

    #[test]
    fn plan_into_a_wall_brakes() {
        let mut g = filled(FREE);
        for r in 0..g.height { for c in 150..160 { g.set(c, r, OCCUPIED); } } // wall at x = 7.5 m
        let sdf = safety_field(&g, &car(1.0), &p(), 1.3, 2.0);
        let (n, t) = straight_nodes(5.0, 6, 1.0); // nodes drive through x = 7.5
        assert_eq!(safe_speed_factor(&car(1.0), &n, &t, &sdf, &p(), 2.0, 0.8 * p().max_brake), None);
    }

    #[test]
    fn command_into_a_wall_is_unsafe_and_away_from_it_is_safe() {
        let mut g = filled(FREE);
        for r in 0..g.height { for c in 150..160 { g.set(c, r, OCCUPIED); } } // wall at x = 7.5 m
        let s = car(2.0);
        let sdf = safety_field(&g, &s, &p(), 1.3, 2.0);
        let b = 0.8 * p().max_brake;
        assert!(!command_safe(&s, 2.0, 0.0, 0.5, &sdf, &p(), b), "2 m/s at a wall 1.2 m past the car's nose");
        assert!(command_safe(&s, 0.3, 0.0, 0.5, &sdf, &p(), b), "slowing to 0.3 m/s leaves room to stop");
    }

    #[test]
    fn escape_backs_away_from_a_wall_right_in_front() {
        let mut g = filled(FREE);
        // wall just in front of the car's nose (nose circle at x = 5.9, radius 0.4 -> reaches 6.3)
        for r in 0..g.height { for c in 127..140 { g.set(c, r, OCCUPIED); } } // wall from x = 6.35
        let s = car(0.0);
        let sdf = safety_field(&g, &s, &p(), 1.3, 2.0);
        let (v, _) = escape_command(&s, &sdf, &p(), 0.3, 0.6).expect("backing out should open the gap");
        assert!(v < 0.0, "should reverse away from the wall, got {v}");
    }

    #[test]
    fn stopped_car_too_close_may_creep_away_but_not_closer() {
        let mut g = filled(FREE);
        // wall just behind the car's rear circle (rear circle at x = 5.1, radius 0.4): gap about 0.05 m
        for r in 0..g.height { for c in 0..94 { g.set(c, r, OCCUPIED); } } // wall up to x = 4.7
        let s = car(0.0);
        let mut pm = p();
        pm.safety_margin = 0.08; // the ~0.05 m gap is clearly inside this margin
        let sdf = safety_field(&g, &s, &pm, 1.3, 2.0);
        let c0 = clearance(&sdf, &pm, &s);
        assert!(c0 > 0.0 && c0 <= pm.safety_margin, "setup: clearance {c0}");
        let (away, ta) = straight_nodes(5.0, 4, 0.5);
        assert_eq!(safe_speed_factor(&s, &away, &ta, &sdf, &pm, 1.0, 0.8 * pm.max_brake), Some(0.1));
        let back: Vec<State> = (1..=4).map(|i| State { x: 5.0 - 0.01 * i as f32, y: 10.0, heading: 0.0, speed: -0.3, steering: 0.0 }).collect();
        assert_eq!(safe_speed_factor(&s, &back, &ta, &sdf, &pm, 1.0, 0.8 * pm.max_brake), None);
    }
}
