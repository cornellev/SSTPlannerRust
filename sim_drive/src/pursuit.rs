//! Path tracking on the planner's (densified) path, with the speed taken from the plan.
//!
//! Steering = the plan's own steering angle (feed-forward: an SST path is already drivable by this car, so
//! copying its steering reproduces the curve instead of cutting corners like pure pursuit) plus a correction
//! for the car's sideways offset `e` and heading error from the nearest path point:
//!   desired heading error  = -dir * atan(k_e * e / (|v| + 0.2))      (point back towards the path)
//!   steer = plan steering + dir * k_psi * (desired heading error - heading error)
//! `dir` is +1 forwards and -1 in reverse; the sign flip is what makes the same law work backwards.
//! Speed: the fastest planned speed between the car and the lookahead point (so a path that starts at
//! rest still gets the car moving), capped so the car can stop at the end of the path or at a cusp
//! (where the plan switches between forward and reverse).

use sst_planner::state::State;

#[derive(Debug, Clone, Copy)]
pub struct Pursuit {
    pub wheelbase: f32,
    pub max_steer: f32,
    /// Speed look-ahead: the planned speed is the fastest one within max(min_lookahead, lookahead_time * |speed|).
    pub min_lookahead: f32,
    pub lookahead_time: f32,
    /// Deceleration used to plan stopping at the path end / cusps (m/s²).
    pub brake: f32,
    /// A cusp counts as reached when the car is this close to it.
    pub cusp_tol: f32,
    /// Correction gains: sideways offset (1/s) and heading error (rad of steering per rad).
    pub k_e: f32,
    pub k_psi: f32,
    /// Feed-forward look-ahead time: use the plan's steering this far ahead (covers steering-rate lag).
    pub lead_time: f32,
}

fn dist(a: &State, b: &State) -> f32 { ((a.x - b.x).powi(2) + (a.y - b.y).powi(2)).sqrt() }

impl Pursuit {
    /// (speed m/s, steering rad) to follow `path` from `car`. Stops if the path is too short.
    ///
    /// The path (which starts at the planner's root, next to the car) is split into segments at its cusps.
    /// The car follows the first segment until it is within `cusp_tol` of that segment's end, then the next.
    /// Choosing the direction this way (and not from the nearest path point) stops the car from flipping
    /// between forward and reverse every tick when it sits near a cusp.
    /// Which part of the path to follow now: (segment start, segment end, direction +1/-1, nearest point index).
    /// The path (which starts at the planner's root, next to the car) is split into segments at its cusps.
    /// The car follows the first segment until it is within `cusp_tol` of that segment's end, then the next.
    /// Choosing the direction this way (and not from the nearest path point) stops the car from flipping
    /// between forward and reverse every tick when it sits near a cusp. None if the path doesn't move.
    pub fn segment(&self, car: &State, path: &[State]) -> Option<(usize, usize, f32, usize)> {
        if path.len() < 2 { return None; }
        let dir_of = |v: f32| if v > 0.02 { 1.0 } else if v < -0.02 { -1.0 } else { 0.0 };
        let mut segs: Vec<(usize, usize, f32)> = vec![]; // (start, end inclusive, direction)
        let mut start = 0;
        let mut dir = 0.0;
        for i in 0..path.len() {
            let d = dir_of(path[i].speed);
            if d == 0.0 { continue; }
            if dir == 0.0 { dir = d; }
            else if d != dir { segs.push((start, i - 1, dir)); start = i - 1; dir = d; }
        }
        if dir == 0.0 { return None; }
        segs.push((start, path.len() - 1, dir));
        // Segments shorter than cusp_tol (tiny forward/reverse wiggles SST sometimes leaves) are skipped,
        // or their stop point traps the car.
        let seg_len = |sg: &(usize, usize, f32)| -> f32 { (sg.0..sg.1).map(|i| dist(&path[i], &path[i + 1])).sum() };
        let mut active = segs[segs.len() - 1];
        for sg in &segs[..segs.len() - 1] {
            if seg_len(sg) < self.cusp_tol { continue; }
            if dist(car, &path[sg.1]) > self.cusp_tol { active = *sg; break; }
        }
        let (s0, s1, dir) = active;
        let j = (s0..=s1).min_by(|&a, &b| dist(car, &path[a]).total_cmp(&dist(car, &path[b]))).unwrap();
        Some((s0, s1, dir, j))
    }

    /// (speed m/s, steering rad) to follow `path` from `car`. Stops if the path is too short.
    pub fn command(&self, car: &State, path: &[State]) -> (f32, f32) {
        let dir_of = |v: f32| if v > 0.02 { 1.0 } else if v < -0.02 { -1.0 } else { 0.0 };
        let Some((_s0, s1, dir, j)) = self.segment(car, path) else { return (0.0, car.steering) };
        let ld = self.min_lookahead.max(self.lookahead_time * car.speed.abs());
        let k = (j..=s1).find(|&i| dist(car, &path[i]) >= ld).unwrap_or(s1);

        // feed-forward: the plan's steering a little ahead of the nearest point
        let lead_dist = (self.lead_time * car.speed.abs()).max(0.03);
        let mut lead = j;
        let mut acc = 0.0;
        while lead < s1 && acc < lead_dist { acc += dist(&path[lead], &path[lead + 1]); lead += 1; }
        let ff = path[lead].steering;
        // feedback: sideways offset (+ = car left of the path) and heading error at the nearest point
        let (ps, pc) = path[j].heading.sin_cos();
        let e = -(car.x - path[j].x) * ps + (car.y - path[j].y) * pc;
        let dpsi = car.heading - path[j].heading;
        let epsi = dpsi.sin().atan2(dpsi.cos());
        let epsi_des = -dir * (self.k_e * e / (car.speed.abs() + 0.2)).atan();
        let steer = (ff + dir * self.k_psi * (epsi_des - epsi)).clamp(-self.max_steer, self.max_steer);

        let planned = path[j..=k].iter().filter(|s| dir_of(s.speed) == dir).map(|s| s.speed.abs()).fold(0.0_f32, f32::max);
        let remaining: f32 = (j..s1).map(|i| dist(&path[i], &path[i + 1])).sum::<f32>();
        // creep at least a little towards a cusp/end that is still more than cusp_tol away, so it gets reached
        let cap = (2.0 * self.brake * remaining).sqrt().max(if dist(car, &path[s1]) > self.cusp_tol { 0.1 } else { 0.0 });
        (dir * planned.min(cap), steer)
    }

    /// Classic pure pursuit steering (forward driving only, else None): aim at the first path point at least
    /// `lookahead` metres from the car (on the current segment), and steer along the circle through it:
    ///   steer = atan(2 * wheelbase * sin(alpha) / distance)
    /// where alpha is the angle between the car's heading and the line to that point. No feed-forward, no
    /// prediction: just "drive towards a point a bit ahead on the path".
    pub fn pure_pursuit(&self, car: &State, path: &[State], lookahead: f32) -> Option<f32> {
        let (_s0, s1, dir, j) = self.segment(car, path)?;
        if dir < 0.0 { return None; }
        let k = (j..=s1).find(|&i| dist(car, &path[i]) >= lookahead).unwrap_or(s1);
        let d = dist(car, &path[k]);
        if d < 0.05 { return Some(car.steering); }
        let alpha = (path[k].y - car.y).atan2(path[k].x - car.x) - car.heading;
        let alpha = alpha.sin().atan2(alpha.cos());
        Some((2.0 * self.wheelbase * alpha.sin() / d).atan().clamp(-self.max_steer, self.max_steer))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn p() -> Pursuit { Pursuit { wheelbase: 0.19, max_steer: 0.35, min_lookahead: 0.25, lookahead_time: 0.6, brake: 4.0, cusp_tol: 0.1, k_e: 2.0, k_psi: 1.5, lead_time: 0.15 } }

    fn line(n: usize, y: f32, v: f32) -> Vec<State> {
        (0..n).map(|i| State { x: i as f32 * 0.05, y, heading: 0.0, speed: v, steering: 0.0 }).collect()
    }

    fn car(x: f32, y: f32, v: f32) -> State { State { x, y, heading: 0.0, speed: v, steering: 0.0 } }

    #[test]
    fn on_a_straight_path_it_drives_straight_at_the_planned_speed() {
        let (v, s) = p().command(&car(0.0, 0.0, 0.5), &line(100, 0.0, 0.8));
        assert!((v - 0.8).abs() < 1e-3);
        assert!(s.abs() < 1e-3);
    }

    #[test]
    fn path_to_the_left_steers_left() {
        let (_, s) = p().command(&car(0.0, 0.0, 0.5), &line(100, 0.2, 0.8));
        assert!(s > 0.05, "steer {s}");
        let (_, s) = p().command(&car(0.0, 0.0, 0.5), &line(100, -0.2, 0.8));
        assert!(s < -0.05);
    }

    #[test]
    fn slows_down_to_stop_at_the_end() {
        let path = line(10, 0.0, 0.8); // only 0.45 m long
        let (v, _) = p().command(&car(0.4, 0.0, 0.8), &path);
        assert!(v < 0.8 && v >= 0.0, "speed {v}");
    }

    #[test]
    fn a_path_starting_at_rest_still_gets_the_car_moving() {
        let mut path = line(100, 0.0, 0.8);
        path[0].speed = 0.0;
        path[1].speed = 0.1;
        let (v, _) = p().command(&car(0.0, 0.0, 0.0), &path);
        assert!(v > 0.5, "speed {v}");
    }

    #[test]
    fn reversing_path_gives_negative_speed_and_correct_steering() {
        // path behind the car, offset to the car's left; driving backwards towards it
        let path: Vec<State> = (0..100).map(|i| State { x: -(i as f32) * 0.05, y: 0.2, heading: 0.0, speed: -0.5, steering: 0.0 }).collect();
        let (v, s) = p().command(&car(0.0, 0.0, -0.3), &path);
        assert!(v < 0.0);
        // to move the rear axle left while reversing, steer left (tan(steer) = k L and k > 0 for a target at +y)
        assert!(s > 0.0, "steer {s}");
    }

    #[test]
    fn slows_down_approaching_a_cusp() {
        let mut path = line(20, 0.0, 0.8);
        for (k, s) in path.iter_mut().skip(12).enumerate() { s.speed = -0.5; s.x = 0.55 - 0.05 * (k as f32 + 1.0); }
        let gentle = Pursuit { brake: 1.0, ..p() };
        // 0.11 m before the cusp (just outside cusp_tol): still forward, but slower than the planned 0.8
        let (v, _) = gentle.command(&car(0.44, 0.0, 0.5), &path);
        assert!(v > 0.0 && v < 0.8, "should be slowing for the cusp, got {v}");
    }

    #[test]
    fn at_a_cusp_it_switches_to_the_next_segment_and_stays_there() {
        let mut path = line(20, 0.0, 0.8);
        for s in path.iter_mut().skip(12) { s.speed = -0.5; } // forward to x = 0.55, then reverse back over it
        // reversed part goes back towards x = 0 (reuse the same xs backwards)
        for (k, s) in path.iter_mut().skip(12).enumerate() { s.x = 0.55 - 0.05 * (k as f32 + 1.0); }
        // car just past/at the cusp, on either side: always reverse
        for x in [0.50, 0.53, 0.56, 0.58] {
            let (v, _) = p().command(&car(x, 0.0, 0.0), &path);
            assert!(v < 0.0, "car at x={x} should reverse, got {v}");
        }
        // car well before the cusp: forward
        let (v, _) = p().command(&car(0.2, 0.0, 0.5), &path);
        assert!(v > 0.0);
    }

    #[test]
    fn a_tiny_reverse_wiggle_at_the_start_is_skipped() {
        // root, a 1 cm reverse wiggle, then a long forward run (what SST left in the stuck sim run)
        let mut path = vec![
            State { x: 0.0, y: 0.0, heading: 0.0, speed: 0.0, steering: 0.0 },
            State { x: -0.01, y: 0.0, heading: 0.0, speed: -0.16, steering: 0.0 },
            State { x: -0.012, y: 0.0, heading: 0.0, speed: 0.0, steering: 0.0 },
        ];
        path.extend(line(60, 0.0, 0.8).into_iter().skip(1));
        let (v, _) = p().command(&car(-0.1, 0.05, 0.0), &path);
        assert!(v > 0.05, "should drive forward along the path, got {v}");
    }

    #[test]
    fn on_a_curved_path_it_copies_the_plans_steering() {
        // a constant-steering arc, densified like the planner does: the car sitting on it should steer the same
        let p0 = sst_planner::params::VehicleParams::minicar();
        let mut s = State { x: 0.0, y: 0.0, heading: 0.0, speed: 0.8, steering: 0.25 };
        let mut path = vec![s];
        for _ in 0..60 { for _ in 0..4 { s = sst_planner::propogate::step(&s, 0.0, 0.0, &p0); } path.push(s); }
        let on = path[10];
        let (_, steer) = Pursuit { wheelbase: p0.wheelbase, ..p() }.command(&State { steering: 0.25, ..on }, &path);
        assert!((steer - 0.25).abs() < 0.03, "steer {steer}, plan 0.25");
    }

    #[test]
    fn pure_pursuit_steers_towards_the_path_and_straight_on_it() {
        let path = line(200, 0.0, 1.0);
        assert!(p().pure_pursuit(&car(1.0, 0.0, 1.0), &path, 1.0).unwrap().abs() < 1e-3);
        assert!(p().pure_pursuit(&car(1.0, 0.3, 1.0), &path, 1.0).unwrap() < -0.05, "path to the right: steer right");
        assert!(p().pure_pursuit(&car(1.0, -0.3, 1.0), &path, 1.0).unwrap() > 0.05);
        assert!(p().pure_pursuit(&car(1.0, 0.0, -1.0), &line(200, 0.0, -1.0), 1.0).is_none(), "reverse: not handled");
    }

    #[test]
    fn empty_path_stops() {
        assert_eq!(p().command(&car(0.0, 0.0, 1.0), &[]).0, 0.0);
    }
}
