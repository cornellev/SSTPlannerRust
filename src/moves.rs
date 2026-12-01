//! Moves library: extra "blooming" moves SST can try on top of its random controls.
//!
//! Every move takes the state of the node SST picked and returns a `Chain`:
//!   * `pre`  - edges that must become ordinary tree nodes first (e.g. "straighten the wheel", the first parts of a lane change),
//!   * `last` - the final edge. Give THIS one to SST's normal witness filter (`try_add`) like a random edge.
//! A move returns `None` when it does not apply or would collide, and SST then just does a plain random control.
//! Pick which move to try with `MoveWeights` + `pick` (weights are probabilities, they should add up to at most 1).

use rand::{Rng, RngExt};
use crate::dynamics::max_steer_at_speed;
use crate::grid::DistanceField;
use crate::params::VehicleParams;
use crate::propogate::{propagate, Control, Edge};
use crate::state::State;

pub struct Chain {
    pub pre: Vec<(Control, Edge)>,
    pub last: (Control, Edge),
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Move { Forward, Brake, Arc, LaneChange, KTurn }

/// Probability per iteration of trying each move. Everything left over is a plain random control. Default = all off.
#[derive(Debug, Clone, Copy)]
pub struct MoveWeights { pub forward: f32, pub brake: f32, pub arc: f32, pub lane_change: f32, pub k_turn: f32 }
impl Default for MoveWeights {
    fn default() -> Self { MoveWeights { forward: 0.0, brake: 0.0, arc: 0.0, lane_change: 0.0, k_turn: 0.0 } }
}

/// One roll decides which move (if any) to try this iteration.
pub fn pick<R: Rng>(w: &MoveWeights, rng: &mut R) -> Option<Move> {
    let mut roll = rng.random::<f32>();
    for (p, m) in [(w.forward, Move::Forward), (w.brake, Move::Brake), (w.arc, Move::Arc), (w.lane_change, Move::LaneChange), (w.k_turn, Move::KTurn)] {
        if roll < p { return Some(m); }
        roll -= p;
    }
    None
}

/// Metres the car can drive straight ahead from `s` (checked every 0.5 m) before the footprint would hit something.
pub fn free_space_ahead(s: &State, sdf: &DistanceField, p: &VehicleParams, max: f32) -> f32 {
    let (sn, cs) = s.heading.sin_cos();
    let mut d = 0.0;
    while d + 0.5 <= max {
        let nd = d + 0.5;
        if sdf.pose_clear(p, s.x + nd * cs, s.y + nd * sn, s.heading).is_none() { break; }
        d = nd;
    }
    d
}

/// Control that moves the steering angle to `target` at the maximum steering rate (None if it is already there).
fn steer_to(start: &State, target: f32, p: &VehicleParams) -> Option<Control> {
    let diff = target - start.steering;
    if diff.abs() < 0.02 { return None; }
    let n = ((diff.abs() / (p.max_steer_rate * p.plan_dt)).ceil() as u32).max(1);
    Some(Control { accel: 0.0, steer_rate: diff / (n as f32 * p.plan_dt), frames: n })
}

// ---------------------------------------------------------------------------------------------------------------------------------
// 1. FORWARD: straighten the wheel, then drive a random 20-100% of the free space ahead, ending slowly enough to stop in what is left.
// ---------------------------------------------------------------------------------------------------------------------------------
pub fn forward<R: Rng>(start: &State, sdf: &DistanceField, p: &VehicleParams, min_free: f32, rng: &mut R) -> Option<Chain> {
    if start.speed < -0.05 { return None; }
    let mut pre = vec![];
    let mut base = *start;
    if let Some(c1) = steer_to(start, 0.0, p) {
        let e1 = propagate(start, &c1, sdf, p)?;
        base = e1.end; pre.push((c1, e1));
    }
    let free = free_space_ahead(&base, sdf, p, 40.0) - 1.0;                       // keep 1 m spare
    if free < min_free { return None; }
    let d = free * rng.random_range(0.2_f32..1.0);
    let left = free - d + 1.0;
    let v_top = p.max_speed.min((2.0 * 0.8 * p.max_brake * left).sqrt());          // must be able to stop inside what is left
    if v_top < 0.5 { return None; }
    let v0 = base.speed.max(0.0);
    let v_end = rng.random_range(0.5 * v_top..=v_top).max(0.5);
    let n = (((2.0 * d / (v0 + v_end)) / p.plan_dt).ceil() as u32).max(1);
    let c2 = Control { accel: (v_end - v0) / (n as f32 * p.plan_dt), steer_rate: 0.0, frames: n };
    let e2 = propagate(&base, &c2, sdf, p)?;
    Some(Chain { pre, last: (c2, e2) })
}

// ---------------------------------------------------------------------------------------------------------------------------------
// 2. BRAKE: slow to a standstill with the wheel held. Gives SST cheap "stopped here" nodes (stop signs, waiting, safe-stop states).
// ---------------------------------------------------------------------------------------------------------------------------------
pub fn brake_to_stop(start: &State, sdf: &DistanceField, p: &VehicleParams) -> Option<Chain> {
    if start.speed.abs() < 0.3 { return None; }
    let a = 0.8 * p.max_brake;
    let n = ((start.speed.abs() / a / p.plan_dt).ceil() as u32).max(1);
    let c = Control { accel: -start.speed / (n as f32 * p.plan_dt), steer_rate: 0.0, frames: n };
    let e = propagate(start, &c, sdf, p)?;
    Some(Chain { pre: vec![], last: (c, e) })
}

// ---------------------------------------------------------------------------------------------------------------------------------
// 3. ARC: turn the wheel to a random angle, then hold it for 3-15 m at a steady speed. Random controls are short, so long gentle curves are rare.
// ---------------------------------------------------------------------------------------------------------------------------------
pub fn hold_arc<R: Rng>(start: &State, sdf: &DistanceField, p: &VehicleParams, rng: &mut R) -> Option<Chain> {
    if start.speed < -0.05 { return None; }
    let v = rng.random_range(0.5_f32..=(0.6 * p.max_speed).max(0.6));
    let lim = max_steer_at_speed(v, p);
    let target = rng.random_range(-0.7_f32..0.7) * lim;
    let mut pre = vec![];
    let mut base = *start;
    if let Some(c1) = steer_to(start, target, p) {
        let e1 = propagate(start, &c1, sdf, p)?;
        base = e1.end; pre.push((c1, e1));
    }
    let d = rng.random_range(3.0_f32..15.0);
    let v0 = base.speed.max(0.0);
    let n = (((2.0 * d / (v0 + v)) / p.plan_dt).ceil() as u32).max(1);
    let c2 = Control { accel: (v - v0) / (n as f32 * p.plan_dt), steer_rate: 0.0, frames: n };
    let e2 = propagate(&base, &c2, sdf, p)?;
    Some(Chain { pre, last: (c2, e2) })
}

// ---------------------------------------------------------------------------------------------------------------------------------
// 4. LANE CHANGE: to the NEXT lane only, along a smooth sideways curve of 10-30 m (pure-pursuit steering, simulated in 0.1 s pieces).
//    Lanes run along +x; `lane_centres` are the y of each lane centre, sorted. The car has to start near a lane centre pointing roughly along +x.
// ---------------------------------------------------------------------------------------------------------------------------------
pub fn lane_change<R: Rng>(start: &State, sdf: &DistanceField, p: &VehicleParams, lane_centres: &[f32], rng: &mut R) -> Option<Chain> {
    if lane_centres.len() < 2 || start.speed < -0.05 || start.heading.abs() > 0.35 { return None; }
    let (li, dist) = lane_centres.iter().enumerate().map(|(i, c)| (i, (start.y - c).abs())).min_by(|a, b| a.1.partial_cmp(&b.1).unwrap())?;
    if dist > 0.7 { return None; }
    let ti = if rng.random::<bool>() { li + 1 } else { li.wrapping_sub(1) };
    if ti >= lane_centres.len() { return None; }
    let y_end = lane_centres[ti];
    let len = rng.random_range(10.0_f32..30.0);
    let v_t = rng.random_range(1.5_f32..=p.max_speed.max(1.6));
    let frames = 8u32; let tc = frames as f32 * p.plan_dt;
    let mut s = *start;
    let mut chain: Vec<(Control, Edge)> = vec![];
    let mut done = false;
    for _ in 0..500 {
        let ld = (1.2 * s.speed.abs()).max(3.0);
        let xl = s.x + ld;
        let pl = ((xl - start.x) / len).clamp(0.0, 1.0);
        let yl = start.y + (y_end - start.y) * pl * pl * (3.0 - 2.0 * pl);        // smoothstep sideways profile
        let alpha = (yl - s.y).atan2(xl - s.x) - s.heading;
        let dist_l = ((xl - s.x).powi(2) + (yl - s.y).powi(2)).sqrt().max(0.5);
        let delta = (2.0 * p.wheelbase * alpha.sin() / dist_l).atan();
        let lim = max_steer_at_speed(s.speed, p);
        let steer_rate = ((delta.clamp(-lim, lim) - s.steering) / tc).clamp(-p.max_steer_rate, p.max_steer_rate);
        let accel = ((v_t - s.speed) / tc).clamp(-1.0, 0.9 * p.max_accel);
        let c = Control { accel, steer_rate, frames };
        let e = propagate(&s, &c, sdf, p)?;
        s = e.end; chain.push((c, e));
        if s.x - start.x >= len && (s.y - y_end).abs() < 0.12 && s.heading.abs() < 0.03 && s.steering.abs() < 0.04 { done = true; break; }
    }
    if !done || chain.len() < 2 { return None; }
    let last = chain.pop().unwrap();
    Some(Chain { pre: chain, last })
}

// ---------------------------------------------------------------------------------------------------------------------------------
// 5. K-TURN: for a (nearly) stopped car. Back up with the wheel turned one way, then drive forward with it turned the other way.
// ---------------------------------------------------------------------------------------------------------------------------------
pub fn k_turn<R: Rng>(start: &State, sdf: &DistanceField, p: &VehicleParams, rng: &mut R) -> Option<Chain> {
    if start.speed.abs() > 0.3 { return None; }
    let lim = max_steer_at_speed(1.0, p);
    let steer = rng.random_range(0.5_f32..1.0) * lim * if rng.random::<bool>() { 1.0 } else { -1.0 };
    let t_rev = rng.random_range(1.0_f32..2.5);
    let mut pre = vec![];
    let mut cur = *start;
    if let Some(c0) = steer_to(&cur, steer, p) {
        let e0 = propagate(&cur, &c0, sdf, p)?; cur = e0.end; pre.push((c0, e0));
    }
    let v_r = -(0.8_f32.min(p.max_reverse));
    let n1 = ((t_rev / p.plan_dt) as u32).max(1);
    let c1 = Control { accel: (v_r - cur.speed) / (n1 as f32 * p.plan_dt), steer_rate: 0.0, frames: n1 };
    let e1 = propagate(&cur, &c1, sdf, p)?; cur = e1.end; pre.push((c1, e1));
    if let Some(c2) = steer_to(&cur, -steer, p) {
        let e2 = propagate(&cur, &c2, sdf, p)?; cur = e2.end; pre.push((c2, e2));
    }
    let n3 = (((1.0 + t_rev) / p.plan_dt) as u32).max(1);
    let c3 = Control { accel: (0.8 - cur.speed) / (n3 as f32 * p.plan_dt), steer_rate: 0.0, frames: n3 };
    let e3 = propagate(&cur, &c3, sdf, p)?;
    Some(Chain { pre, last: (c3, e3) })
}

/// Run one move. `lane_centres` is only used by the lane change (pass an empty slice if you have no lanes).
pub fn run<R: Rng>(m: Move, start: &State, sdf: &DistanceField, p: &VehicleParams, lane_centres: &[f32], min_free: f32, rng: &mut R) -> Option<Chain> {
    match m {
        Move::Forward => forward(start, sdf, p, min_free, rng),
        Move::Brake => brake_to_stop(start, sdf, p),
        Move::Arc => hold_arc(start, sdf, p, rng),
        Move::LaneChange => lane_change(start, sdf, p, lane_centres, rng),
        Move::KTurn => k_turn(start, sdf, p, rng),
    }
}
