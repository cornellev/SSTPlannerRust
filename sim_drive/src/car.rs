//! Glue for the real car (`car_drive`), kept free of Zenoh/Protobuf so it can be unit tested:
//!   * the car's global costmap (nav2 values) → our planning grid, cropped to a window around the course
//!   * which part of the grid changed between two maps (for the planner's `invalidate`)
//!   * the driver's output → the path we publish (resampled to a few cm, with speeds and times)

use crate::driver::TickOut;
use sst_planner::blocked::BBox;
use sst_planner::grid::{Grid, FREE, OCCUPIED, UNKNOWN};
use sst_planner::params::VehicleParams;
use sst_planner::state::State;

/// nav2 cost → our cell. Only lethal (254) is an obstacle: our planner and safety check put the car's own
/// footprint and margins around obstacles, so nav2's inflation (1-253) would count the car's size twice.
/// Unknown (255) stays unknown (the planner treats it as free, the safety check as an obstacle).
pub fn cell_from_cost(c: u8) -> u8 {
    match c { 254 => OCCUPIED, 255 => UNKNOWN, _ => FREE }
}

/// The planning window: world rectangle (x0, y0, x1, y1).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Window { pub x0: f32, pub y0: f32, pub x1: f32, pub y1: f32 }

impl Window {
    /// The box around the car and the goal, grown by `margin` on every side.
    pub fn around(car: (f32, f32), goal: (f32, f32), margin: f32) -> Window {
        Window { x0: car.0.min(goal.0) - margin, y0: car.1.min(goal.1) - margin,
                 x1: car.0.max(goal.0) + margin, y1: car.1.max(goal.1) + margin }
    }
    pub fn contains(&self, x: f32, y: f32) -> bool { x >= self.x0 && x <= self.x1 && y >= self.y0 && y <= self.y1 }
}

/// The part of a row-major costmap (`size_x` x `size_y`, `res` m cells, origin at the lower-left corner) inside `win`,
/// as our grid (same cell size, cells aligned with the costmap's). Parts of the window outside the costmap are
/// unknown. None if the costmap is malformed.
pub fn crop(data: &[u8], size_x: usize, size_y: usize, res: f32, origin_x: f32, origin_y: f32, win: &Window) -> Option<Grid> {
    if size_x == 0 || size_y == 0 || data.len() != size_x * size_y || !(res > 0.0) { return None; }
    // first costmap column/row of the window (may be negative = left of / below the costmap)
    let c0 = ((win.x0 - origin_x) / res).floor() as i64;
    let r0 = ((win.y0 - origin_y) / res).floor() as i64;
    let w = (((win.x1 - win.x0) / res).ceil() as i64).max(1) as usize;
    let h = (((win.y1 - win.y0) / res).ceil() as i64).max(1) as usize;
    let mut g = Grid::new(w, h, res, origin_x + c0 as f32 * res, origin_y + r0 as f32 * res);
    for row in 0..h {
        let src_r = r0 + row as i64;
        if src_r < 0 || src_r >= size_y as i64 { continue; }
        for col in 0..w {
            let src_c = c0 + col as i64;
            if src_c < 0 || src_c >= size_x as i64 { continue; }
            g.cells[row * w + col] = cell_from_cost(data[src_r as usize * size_x + src_c as usize]);
        }
    }
    Some(g)
}

/// World box around every cell that differs between `old` and `new` (same size), or None if nothing changed.
/// If the sizes differ the whole new grid counts as changed.
pub fn changed_area(old: &Grid, new: &Grid) -> Option<BBox> {
    let whole = BBox { x0: new.origin_x, y0: new.origin_y,
                       x1: new.origin_x + new.width as f32 * new.resolution, y1: new.origin_y + new.height as f32 * new.resolution };
    if old.width != new.width || old.height != new.height || old.origin_x != new.origin_x || old.origin_y != new.origin_y {
        return Some(whole);
    }
    let (mut c0, mut r0, mut c1, mut r1) = (usize::MAX, usize::MAX, 0, 0);
    for row in 0..new.height {
        for col in 0..new.width {
            let i = row * new.width + col;
            if old.cells[i] != new.cells[i] {
                c0 = c0.min(col); c1 = c1.max(col); r0 = r0.min(row); r1 = r1.max(row);
            }
        }
    }
    if c0 == usize::MAX { return None; }
    let r = new.resolution;
    Some(BBox { x0: new.origin_x + c0 as f32 * r, y0: new.origin_y + r0 as f32 * r,
                x1: new.origin_x + (c1 + 1) as f32 * r, y1: new.origin_y + (r1 + 1) as f32 * r })
}

/// One point of the published path: rear-axle pose, speed, steering, and time from the first point.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PathPt { pub x: f32, pub y: f32, pub heading: f32, pub speed: f32, pub steering: f32, pub time_s: f32 }

fn wrap(a: f32) -> f32 { a.sin().atan2(a.cos()) }

/// `path` with extra points so neighbours are at most `spacing` apart (positions, heading, speed and steering
/// interpolated), and times from the first point (from distance and the average speed of each piece, counting at
/// least `min_speed` so a stop doesn't take forever).
pub fn resample(path: &[State], spacing: f32, min_speed: f32) -> Vec<PathPt> {
    let mut out: Vec<PathPt> = vec![];
    let push = |out: &mut Vec<PathPt>, s: State| {
        let t = match out.last() {
            None => 0.0,
            Some(p) => {
                let d = ((s.x - p.x).powi(2) + (s.y - p.y).powi(2)).sqrt();
                p.time_s + d / ((p.speed.abs() + s.speed.abs()) / 2.0).max(min_speed)
            }
        };
        out.push(PathPt { x: s.x, y: s.y, heading: wrap(s.heading), speed: s.speed, steering: s.steering, time_s: t });
    };
    for (i, s) in path.iter().enumerate() {
        if i > 0 {
            let a = path[i - 1];
            let d = ((s.x - a.x).powi(2) + (s.y - a.y).powi(2)).sqrt();
            let n = (d / spacing).ceil() as usize;
            let dh = wrap(s.heading - a.heading);
            for k in 1..n {
                let f = k as f32 / n as f32;
                push(&mut out, State { x: a.x + (s.x - a.x) * f, y: a.y + (s.y - a.y) * f, heading: a.heading + dh * f,
                                       speed: a.speed + (s.speed - a.speed) * f, steering: a.steering + (s.steering - a.steering) * f });
            }
        }
        push(&mut out, *s);
    }
    out
}

/// The car's own path for a short command (escape moves): drive `speed`/`steer` for `secs` from `car`.
pub fn command_path(car: &State, speed: f32, steer: f32, secs: f32, p: &VehicleParams) -> Vec<State> {
    // kinematic bicycle at constant speed and steering, in plan_dt steps
    let mut s = State { speed, steering: steer, ..*car };
    let mut out = vec![s];
    let n = (secs / p.plan_dt).ceil().max(1.0) as usize;
    for _ in 0..n {
        s.heading += speed * steer.tan() / p.wheelbase * p.plan_dt;
        s.x += speed * s.heading.cos() * p.plan_dt;
        s.y += speed * s.heading.sin() * p.plan_dt;
        out.push(s);
    }
    out
}

/// What to tell the car's controller this tick: the path to follow (from the car on) and why.
pub enum Mode { Follow, Replan, Stop, Done }

/// The path we publish for this tick, from the driver's decision:
///   * normal driving: the path ahead of the car (committed part + the planner's continuation), with the speed
///     optimizer's speeds scaled by the safety factor (a "slow" tick slows the whole path)
///   * braking: the same path with all speeds 0 (the controller brakes; the path keeps it pointed right)
///   * retreat: the backing-up path (negative speeds); escape: the short escape move
///   * at the goal: a single stopped point at the car
pub fn local_path(out: &TickOut, car: &State, p: &VehicleParams, spacing: f32) -> (Vec<PathPt>, Mode, String) {
    let stopped = |s: &State| State { speed: 0.0, steering: s.steering, ..*s };
    if out.reached {
        return (resample(&[stopped(car)], spacing, 0.2), Mode::Done, "goal reached".into());
    }
    if out.label == "escape" {
        return (resample(&command_path(car, out.speed, out.steer, 0.6, p), spacing, 0.2), Mode::Stop,
                "too close to an obstacle: creeping out".into());
    }
    // the part of the path from the point nearest the car on
    let from_car = |path: &[State]| -> Vec<State> {
        let j = (0..path.len()).min_by(|&a, &b| {
            let da = (path[a].x - car.x).powi(2) + (path[a].y - car.y).powi(2);
            let db = (path[b].x - car.x).powi(2) + (path[b].y - car.y).powi(2);
            da.total_cmp(&db)
        }).unwrap_or(0);
        path[j.min(path.len())..].to_vec()
    };
    if out.label == "retreat" {
        return (resample(&from_car(&out.path), spacing, 0.2), Mode::Stop, "stuck: backing up along our track to replan".into());
    }
    if out.path.len() < 2 {
        return (resample(&[stopped(car)], spacing, 0.2), Mode::Stop, "planning: no path yet".into());
    }
    let mut path = from_car(&out.path);
    let (mode, msg) = match out.label {
        "brake" => {
            for s in path.iter_mut() { s.speed = 0.0; }
            (Mode::Stop, "safety check: braking (path ahead not proven clear)".to_string())
        }
        _ => {
            let f = out.safety_factor;
            for s in path.iter_mut() { s.speed *= f; }
            if !out.plan.to_goal { (Mode::Replan, "no route to the goal yet: driving slowly towards the frontier".into()) }
            else if out.label == "slow" { (Mode::Follow, format!("following; safety check slowed to {:.0}%", 100.0 * f)) }
            else { (Mode::Follow, "following".into()) }
        }
    };
    (resample(&path, spacing, 0.2), mode, msg)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn costs_map_to_cells() {
        assert_eq!(cell_from_cost(0), FREE);
        assert_eq!(cell_from_cost(253), FREE); // inflation: the planner adds its own footprint
        assert_eq!(cell_from_cost(254), OCCUPIED);
        assert_eq!(cell_from_cost(255), UNKNOWN);
    }

    #[test]
    fn crop_keeps_cells_in_place_and_pads_with_unknown() {
        // 10 x 10 costmap, 1 m cells, origin (-5, -5); a lethal cell at world (2.5, -1.5) = col 7, row 3
        let mut data = vec![0u8; 100];
        data[3 * 10 + 7] = 254;
        let win = Window { x0: 0.0, y0: -3.0, x1: 8.0, y1: 1.0 }; // sticks out past the right edge (x 5..8)
        let g = crop(&data, 10, 10, 1.0, -5.0, -5.0, &win).unwrap();
        assert_eq!((g.width, g.height), (8, 4));
        assert_eq!((g.origin_x, g.origin_y), (0.0, -3.0));
        let (c, r) = g.world_to_cell(2.5, -1.5).unwrap();
        assert_eq!(g.get(c, r), OCCUPIED);
        assert_eq!(g.get(0, 0), FREE);
        let (c, r) = g.world_to_cell(6.5, 0.5).unwrap(); // outside the costmap
        assert_eq!(g.get(c, r), UNKNOWN);
        assert!(crop(&data[..50], 10, 10, 1.0, 0.0, 0.0, &win).is_none());
    }

    #[test]
    fn changed_area_is_the_box_around_changes() {
        let a = Grid::new(20, 10, 0.5, 1.0, 2.0);
        let mut b = Grid::new(20, 10, 0.5, 1.0, 2.0);
        assert!(changed_area(&a, &b).is_none());
        b.set(3, 4, OCCUPIED);
        b.set(5, 2, FREE);
        let bb = changed_area(&a, &b).unwrap();
        assert_eq!((bb.x0, bb.y0, bb.x1, bb.y1), (1.0 + 1.5, 2.0 + 1.0, 1.0 + 3.0, 2.0 + 2.5));
    }

    #[test]
    fn resample_spaces_points_and_counts_time() {
        let path = [State { x: 0.0, y: 0.0, heading: 0.0, speed: 2.0, steering: 0.0 },
                    State { x: 1.0, y: 0.0, heading: 0.0, speed: 2.0, steering: 0.0 }];
        let r = resample(&path, 0.1, 0.2);
        assert_eq!(r.len(), 11);
        assert!(r.windows(2).all(|w| (w[1].x - w[0].x - 0.1).abs() < 1e-4));
        assert!((r.last().unwrap().time_s - 0.5).abs() < 1e-3, "1 m at 2 m/s = 0.5 s");
    }

    #[test]
    fn command_path_moves_the_car() {
        let p = VehicleParams::big_car();
        let car = State { x: 0.0, y: 0.0, heading: 0.0, speed: 0.0, steering: 0.0 };
        let path = command_path(&car, -0.5, 0.0, 0.6, &p);
        let end = path.last().unwrap();
        assert!(end.x < -0.2 && end.x > -0.4, "0.6 s at -0.5 m/s, got {}", end.x);
        assert!(path.iter().all(|s| s.speed == -0.5));
    }
}
