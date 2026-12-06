//! Each move takes the state SST picked and returns a `Chain`:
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
pub enum Move { Forward, Brake, Arc, LaneChange, KTurn, /// one of the LIBRARY_SIZE moves of the move library (see `library_move`)
    Library(usize) }

/// Probability per iteration of trying each move. Everything left over is a plain random control. Default = all off.
/// `library` = probability of trying one of the 30 library moves (chosen uniformly).
#[derive(Debug, Clone, Copy)]
pub struct MoveWeights { pub forward: f32, pub brake: f32, pub arc: f32, pub lane_change: f32, pub k_turn: f32, pub library: f32 }
impl Default for MoveWeights {
    fn default() -> Self { MoveWeights { forward: 0.0, brake: 0.0, arc: 0.0, lane_change: 0.0, k_turn: 0.0, library: 0.0 } }
}

/// One roll decides which move (if any) to try this iteration.
pub fn pick<R: Rng>(w: &MoveWeights, rng: &mut R) -> Option<Move> {
    let mut roll = rng.random::<f32>();
    for (p, m) in [(w.forward, Move::Forward), (w.brake, Move::Brake), (w.arc, Move::Arc), (w.lane_change, Move::LaneChange), (w.k_turn, Move::KTurn)] {
        if roll < p { return Some(m); }
        roll -= p;
    }
    if roll < w.library { return Some(Move::Library(rng.random_range(0..LIBRARY_SIZE))); }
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
// =================================================================================================================
// THE MOVE LIBRARY: 30 structured, forward-only moves. Each is a short sequence of the car's own controls (0.25 s
// slices that steer towards a target angle and speed within the car's limits), run through `propagate`, so collision
// checks and limits apply exactly as for random controls. Speeds: keep the current speed, or pick up to 40% of top
// speed from rest; steering is a share of what the car may steer at that speed (lateral-acceleration limit).
//    0       straight into the free space ahead (`forward`)
//    1..=16  arcs: 25/50/75/100% of the allowed steering, left/right, held 1 s or 2.5 s
//   17..=20  lane-shift S-curves: 1 or 2 car widths, left/right, ending parallel to the start heading
//   21..=26  heading turns: 30/60/90 deg, left/right, then straighten
//   27..=29  speed: accelerate straight, slow to half speed, brake to a stop
// =================================================================================================================

pub const LIBRARY_SIZE: usize = 30;

/// Cruising speed for a library move: the current speed, or 40% of top speed if slower than that.
fn cruise(start: &State, p: &VehicleParams) -> f32 { start.speed.max(0.4 * p.max_speed).min(p.max_speed) }

/// Build controls in 0.25 s slices: each slice heads for the (speed, steering) that `target` asks for at the current
/// state and time, within acceleration/braking/steering-rate limits. Stops when `target` returns None or after `max_t`.
fn drive<F: FnMut(&State, f32) -> Option<(f32, f32)>>(start: &State, max_t: f32, p: &VehicleParams, mut target: F) -> Vec<Control> {
    let frames = ((0.25 / p.plan_dt).round() as u32).max(1);
    let dt = frames as f32 * p.plan_dt;
    let mut s = *start;
    let mut t = 0.0;
    let mut out = vec![];
    while t < max_t {
        let Some((v, steer)) = target(&s, t) else { break };
        let accel = ((v - s.speed) / dt).clamp(-p.max_brake, p.max_accel);
        let rate = ((steer - s.steering) / dt).clamp(-p.max_steer_rate, p.max_steer_rate);
        let c = Control { accel, steer_rate: rate, frames };
        for _ in 0..frames { s = crate::propogate::step(&s, c.accel, c.steer_rate, p); }
        out.push(c);
        t += dt;
    }
    out
}

/// Run a list of controls through `propagate` (collision-checked); all but the last become `pre` edges.
fn chain_from(start: &State, controls: &[Control], sdf: &DistanceField, p: &VehicleParams) -> Option<Chain> {
    let mut cur = *start;
    let mut edges = vec![];
    for c in controls {
        let e = propagate(&cur, c, sdf, p)?;
        cur = e.end;
        edges.push((*c, e));
    }
    let last = edges.pop()?;
    Some(Chain { pre: edges, last })
}

/// Heading change from `a` to `b`, wrapped to (-pi, pi].
fn dh(a: f32, b: f32) -> f32 { let d = b - a; d.sin().atan2(d.cos()) }

/// Library move `i` (0..LIBRARY_SIZE) from `start`, or None if it collides or doesn't apply.
pub fn library_move<R: Rng>(i: usize, start: &State, sdf: &DistanceField, p: &VehicleParams, min_free: f32, rng: &mut R) -> Option<Chain> {
    let v = cruise(start, p);
    let controls = match i {
        0 => return forward(start, sdf, p, min_free, rng),
        1..=16 => {
            let k = i - 1;
            let frac = [0.25, 0.5, 0.75, 1.0][k % 4];
            let side = if (k / 4) % 2 == 0 { 1.0 } else { -1.0 };
            let hold = if k < 8 { 1.0 } else { 2.5 };
            let steer = side * frac * max_steer_at_speed(v, p);
            drive(start, hold, p, |_, _| Some((v, steer)))
        }
        17..=20 => {
            // S-curve onto a line parallel to the start heading, `offset` to the side: steer at a point `ld` ahead on
            // that line (pure pursuit in the start frame) until on the line and parallel, then straighten
            let k = i - 17;
            let side = if k < 2 { 1.0 } else { -1.0 };
            let offset = side * [1.0, 2.0][k % 2] * 2.0 * p.footprint_radius;
            let (sn, cs) = start.heading.sin_cos();
            // a longer look-ahead for bigger shifts keeps the rate-limited steering from overshooting and oscillating
            let ld = (3.0 * p.wheelbase).max(1.5 * v) + 1.5 * offset.abs();
            let mut settled = false;
            drive(start, 8.0, p, |s, _| {
                if settled { return None; }
                let (dx, dy) = (s.x - start.x, s.y - start.y);
                let (lx, ly) = (cs * dx + sn * dy, -sn * dx + cs * dy);       // car in the start frame
                let rel = dh(start.heading, s.heading);
                if (ly - offset).abs() < 0.05 * offset.abs() && rel.abs() < 0.05 { settled = true; return Some((v, 0.0)); }
                let (tx, ty) = (lx + ld, offset);                              // target on the line, ld ahead
                let (ex, ey) = (tx - lx, ty - ly);
                let (rs, rc) = rel.sin_cos();
                let cy = -rs * ex + rc * ey;                                   // target's sideways offset in the car frame
                let lim = max_steer_at_speed(v, p);
                Some((v, (2.0 * p.wheelbase * cy / (ld * ld)).atan().clamp(-lim, lim)))
            })
        }
        21..=26 => {
            let k = i - 21;
            let side = if k < 3 { 1.0 } else { -1.0 };
            let turn = [30.0_f32, 60.0, 90.0][k % 3].to_radians();
            let steer = side * 0.8 * max_steer_at_speed(v, p);
            drive(start, 8.0, p, |s, _| {
                // start straightening early: while the wheel unwinds (|steer| / rate seconds) the car keeps turning,
                // on average at half its current heading rate
                let unwind = v * s.steering.abs().tan() / p.wheelbase * (s.steering.abs() / p.max_steer_rate) / 2.0;
                let done = side * dh(start.heading, s.heading) >= turn - unwind;
                if done && s.steering.abs() < 0.02 { return None; }
                Some((v, if done { 0.0 } else { steer }))
            })
        }
        27 => drive(start, 2.0, p, |_, _| Some((p.max_speed, 0.0))),
        28 => {
            if start.speed < 0.2 { return None; }
            let half = 0.5 * start.speed;
            drive(start, 1.5, p, |_, _| Some((half, 0.0)))
        }
        29 => return brake_to_stop(start, sdf, p),
        _ => return None,
    };
    chain_from(start, &controls, sdf, p)
}

pub fn run<R: Rng>(m: Move, start: &State, sdf: &DistanceField, p: &VehicleParams, lane_centres: &[f32], min_free: f32, rng: &mut R) -> Option<Chain> {
    match m {
        Move::Library(i) => library_move(i, start, sdf, p, min_free, rng),
        Move::Forward => forward(start, sdf, p, min_free, rng),
        Move::Brake => brake_to_stop(start, sdf, p),
        Move::Arc => hold_arc(start, sdf, p, rng),
        Move::LaneChange => lane_change(start, sdf, p, lane_centres, rng),
        Move::KTurn => k_turn(start, sdf, p, rng),
    }
}
