//! Exact connection to a goal POSE with a few stops (Reeds-Shepp paths, executed stop-and-steer).
use std::f64::consts::PI;
use crate::grid::DistanceField;
use crate::params::VehicleParams;
use crate::propogate::{propagate, Control, Edge};
use crate::state::State;

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Kind { Left, Right, Straight }

/// One constant-curvature piece. `len` is in units of the turning radius (arcs: radians swept),
/// negative = driving in reverse.
#[derive(Debug, Clone, Copy)]
pub struct Segment { pub kind: Kind, pub len: f64 }

fn m(x: f64) -> f64 { let v = x.rem_euclid(2.0 * PI); if v > PI { v - 2.0 * PI } else { v } }
fn polar(x: f64, y: f64) -> (f64, f64) { (x.hypot(y), y.atan2(x)) }

fn sls(x: f64, y: f64, phi: f64) -> Option<Vec<f64>> {
    let phi = m(phi);
    if phi > 0.0 && phi < PI * 0.99 && y != 0.0 {
        let xd = -y / phi.tan() + x;
        let t = xd - (phi / 2.0).tan();
        let v = (if y > 0.0 { 1.0 } else { -1.0 }) * ((x - xd).powi(2) + y * y).sqrt() - (phi / 2.0).tan();
        return Some(vec![t, phi, v]);
    }
    None
}
fn lsl(x: f64, y: f64, phi: f64) -> Option<Vec<f64>> {
    let (u, t) = polar(x - phi.sin(), y - 1.0 + phi.cos());
    if t >= 0.0 { let v = m(phi - t); if v >= 0.0 { return Some(vec![t, u, v]); } }
    None
}
fn lsr(x: f64, y: f64, phi: f64) -> Option<Vec<f64>> {
    let (u1, t1) = polar(x + phi.sin(), y - 1.0 - phi.cos());
    let u1sq = u1 * u1;
    if u1sq >= 4.0 {
        let u = (u1sq - 4.0).sqrt();
        let theta = 2.0_f64.atan2(u);
        let t = m(t1 + theta);
        let v = m(t - phi);
        if t >= 0.0 && v >= 0.0 { return Some(vec![t, u, v]); }
    }
    None
}
fn lrl(x: f64, y: f64, phi: f64) -> Option<Vec<f64>> {
    let (u1, theta) = polar(x - phi.sin(), y - 1.0 + phi.cos());
    if u1 <= 4.0 {
        let u = -2.0 * (0.25 * u1).asin();
        let t = m(theta + 0.5 * u + PI);
        let v = m(phi - t + u);
        if t >= 0.0 && u <= 0.0 { return Some(vec![t, u, v]); }
    }
    None
}
fn tau_omega(u: f64, v: f64, xi: f64, eta: f64, phi: f64) -> (f64, f64) {
    let delta = m(u - v);
    let a = u.sin() - delta.sin();
    let b = u.cos() - delta.cos() - 1.0;
    let t1 = (eta * a - xi * b).atan2(xi * a + eta * b);
    let t2 = 2.0 * (delta.cos() - v.cos() - u.cos()) + 3.0;
    let tau = if t2 < 0.0 { m(t1 + PI) } else { m(t1) };
    (tau, m(tau - u + v - phi))
}
fn lrlr_n(x: f64, y: f64, phi: f64) -> Option<Vec<f64>> {
    let (xi, eta) = (x + phi.sin(), y - 1.0 - phi.cos());
    let rho = 0.25 * (2.0 + (xi * xi + eta * eta).sqrt());
    if rho <= 1.0 {
        let u = rho.acos();
        let (t, v) = tau_omega(u, -u, xi, eta, phi);
        if t >= 0.0 && v <= 0.0 { return Some(vec![t, u, -u, v]); }
    }
    None
}
fn lrlr_p(x: f64, y: f64, phi: f64) -> Option<Vec<f64>> {
    let (xi, eta) = (x + phi.sin(), y - 1.0 - phi.cos());
    let rho = (20.0 - xi * xi - eta * eta) / 16.0;
    if (0.0..=1.0).contains(&rho) {
        let u = -rho.acos();
        if u >= -0.5 * PI {
            let (t, v) = tau_omega(u, u, xi, eta, phi);
            if t >= 0.0 && v >= 0.0 { return Some(vec![t, u, u, v]); }
        }
    }
    None
}
fn lrsl(x: f64, y: f64, phi: f64) -> Option<Vec<f64>> {
    let (rho, theta) = polar(x - phi.sin(), y - 1.0 + phi.cos());
    if rho >= 2.0 {
        let r = (rho * rho - 4.0).sqrt();
        let u = 2.0 - r;
        let t = m(theta + r.atan2(-2.0));
        let v = m(phi - 0.5 * PI - t);
        if t >= 0.0 && u <= 0.0 && v <= 0.0 { return Some(vec![t, -0.5 * PI, u, v]); }
    }
    None
}
fn lrsr(x: f64, y: f64, phi: f64) -> Option<Vec<f64>> {
    let (xi, eta) = (x + phi.sin(), y - 1.0 - phi.cos());
    let (rho, theta) = polar(-eta, xi);
    if rho >= 2.0 {
        let t = theta;
        let u = 2.0 - rho;
        let v = m(t + 0.5 * PI - phi);
        if t >= 0.0 && u <= 0.0 && v <= 0.0 { return Some(vec![t, -0.5 * PI, u, v]); }
    }
    None
}

fn swap(k: Kind) -> Kind { match k { Kind::Left => Kind::Right, Kind::Right => Kind::Left, Kind::Straight => Kind::Straight } }

type Base = fn(f64, f64, f64) -> Option<Vec<f64>>;

/// Apply the four symmetries (and optionally "backwards") of one base word.
fn add(out: &mut Vec<Vec<Segment>>, base: Base, kinds: &[Kind], x: f64, y: f64, phi: f64, backwards: bool) {
    let (px, py) = if backwards { (x * phi.cos() + y * phi.sin(), x * phi.sin() - y * phi.cos()) } else { (x, y) };
    let tries: [(f64, f64, f64, f64, bool); 4] = [
        (px, py, phi, 1.0, false),      // identity
        (-px, py, -phi, -1.0, false),   // time flip: lengths negate
        (px, -py, -phi, 1.0, true),     // reflect: left <-> right
        (-px, -py, phi, -1.0, true),    // both
    ];
    for (qx, qy, qphi, sign, reflect) in tries {
        if let Some(lens) = base(qx, qy, qphi) {
            let mut segs: Vec<Segment> = lens.iter().zip(kinds).map(|(&l, &k)| Segment { kind: if reflect { swap(k) } else { k }, len: sign * l }).collect();
            if backwards { segs.reverse(); }
            out.push(segs);
        }
    }
}

/// Pose reached from (0,0,0) after the segments, unit turning radius.
pub fn endpoint(segs: &[Segment]) -> (f64, f64, f64) {
    let (mut x, mut y, mut h) = (0.0_f64, 0.0_f64, 0.0_f64);
    for s in segs {
        match s.kind {
            Kind::Straight => { x += s.len * h.cos(); y += s.len * h.sin(); }
            Kind::Left | Kind::Right => {
                let k = if s.kind == Kind::Left { 1.0 } else { -1.0 };
                let nh = h + k * s.len;
                x += (nh.sin() - h.sin()) / k;
                y -= (nh.cos() - h.cos()) / k;
                h = nh;
            }
        }
    }
    (x, y, h)
}

/// All valid words reaching (x, y, phi) in unit-radius coordinates, shortest first.
/// Returns (paths, number of candidates rejected by the numerical check).
pub fn reeds_shepp(x: f64, y: f64, phi: f64) -> (Vec<Vec<Segment>>, usize) {
    use Kind::*;
    let mut raw = vec![];
    for backwards in [false, true] {
        add(&mut raw, sls, &[Straight, Left, Straight], x, y, phi, backwards);
        add(&mut raw, lsl, &[Left, Straight, Left], x, y, phi, backwards);
        add(&mut raw, lsr, &[Left, Straight, Right], x, y, phi, backwards);
        add(&mut raw, lrl, &[Left, Right, Left], x, y, phi, backwards);
        add(&mut raw, lrlr_n, &[Left, Right, Left, Right], x, y, phi, backwards);
        add(&mut raw, lrlr_p, &[Left, Right, Left, Right], x, y, phi, backwards);
        add(&mut raw, lrsl, &[Left, Right, Straight, Left], x, y, phi, backwards);
        add(&mut raw, lrsr, &[Left, Right, Straight, Right], x, y, phi, backwards);
    }
    let mut good = vec![]; let mut rejected = 0;
    for mut p in raw {
        p.retain(|s| s.len.abs() > 1e-6);
        let (ex, ey, eh) = endpoint(&p);
        if (ex - x).abs() < 1e-3 && (ey - y).abs() < 1e-3 && m(eh - phi).abs() < 1e-3 { good.push(p); } else { rejected += 1; }
    }
    good.sort_by(|a, b| total(a).partial_cmp(&total(b)).unwrap());
    (good, rejected)
}

pub fn total(p: &[Segment]) -> f64 { p.iter().map(|s| s.len.abs()).sum() }

// ---------------------------------------------------------------- execution with the real vehicle model

fn push_stop(ctrls: &mut Vec<Control>, speed: f32, p: &VehicleParams) {
    // brake a moving vehicle to rest, steering held
    if speed.abs() < 0.01 { return; }
    let a = p.max_accel * 0.8;
    let n = ((speed.abs() / (a * p.plan_dt)).ceil() as u32).max(1);
    ctrls.push(Control { accel: -speed / (n as f32 * p.plan_dt), steer_rate: 0.0, frames: n });
}

/// Controls that drive the segments one after another, stopping and steering in place between them.
pub fn segments_to_controls(start_steering: f32, segs: &[Segment], p: &VehicleParams, cruise: f32) -> Vec<Control> {
    let dt = p.plan_dt as f64;
    let radius = (p.wheelbase / p.max_steer.tan()) as f64;
    let acc = (p.max_accel * 0.8) as f64;
    let mut out = vec![];
    let mut steer = start_steering as f64;
    for s in segs {
        let target = match s.kind { Kind::Left => p.max_steer as f64, Kind::Right => -(p.max_steer as f64), Kind::Straight => 0.0 };
        let d = target - steer;
        if d.abs() > 1e-4 {
            let n = (d.abs() / (p.max_steer_rate as f64 * dt)).ceil().max(1.0);
            out.push(Control { accel: 0.0, steer_rate: (d / (n * dt)) as f32, frames: n as u32 });
            steer = target;
        }
        let dist = s.len.abs() * radius;
        let dir = s.len.signum();
        let vmax = cruise as f64;
        let n_ramp_full = (vmax / (acc * dt)).ceil();
        let (n1, n2) = if dist < vmax * n_ramp_full * dt {
            // triangular profile: ramp up for n1 frames, ramp down for n1 frames
            (((dist / acc).sqrt() / dt).ceil().max(1.0), 0.0)
        } else {
            (n_ramp_full, ((dist - vmax * n_ramp_full * dt) / (vmax * dt)).round())
        };
        let v = dist / ((n1 + n2) * dt);          // exact distance: v * (n1 + n2) * dt
        let a = v / (n1 * dt);
        out.push(Control { accel: (dir * a) as f32, steer_rate: 0.0, frames: n1 as u32 });
        if n2 > 0.0 { out.push(Control { accel: 0.0, steer_rate: 0.0, frames: n2 as u32 }); }
        out.push(Control { accel: (-dir * a) as f32, steer_rate: 0.0, frames: n1 as u32 });
    }
    out
}

pub struct GoalPose { pub x: f32, pub y: f32, pub heading: f32, pub pos_tol: f32, pub heading_tol: f32, pub speed_tol: f32 }

fn wrap(a: f32) -> f32 { (a + std::f32::consts::PI).rem_euclid(2.0 * std::f32::consts::PI) - std::f32::consts::PI }

pub fn reaches(s: &State, g: &GoalPose) -> bool {
    ((s.x - g.x).powi(2) + (s.y - g.y).powi(2)).sqrt() <= g.pos_tol && wrap(s.heading - g.heading).abs() <= g.heading_tol && s.speed.abs() <= g.speed_tol
}

/// Try to connect `from` to the goal pose: brake to rest, then at most `max_stops` stops in between.
/// Returns the chain of (control, resulting edge) if some word is collision free and ends inside the tolerances.
pub fn connect(from: &State, goal: &GoalPose, sdf: &DistanceField, p: &VehicleParams, max_stops: usize, tries: usize, cruise: f32) -> Option<Vec<(Control, Edge)>> {
    let mut chain: Vec<(Control, Edge)> = vec![];
    let mut cur = *from;
    let mut stop = vec![];
    push_stop(&mut stop, from.speed, p);
    for c in stop { let e = propagate(&cur, &c, sdf, p)?; cur = e.end; chain.push((c, e)); }

    let radius = (p.wheelbase / p.max_steer.tan()) as f64;
    let (dx, dy) = ((goal.x - cur.x) as f64, (goal.y - cur.y) as f64);
    let (c0, s0) = ((cur.heading as f64).cos(), (cur.heading as f64).sin());
    let (x, y) = ((c0 * dx + s0 * dy) / radius, (-s0 * dx + c0 * dy) / radius);
    let phi = m((goal.heading - cur.heading) as f64);
    let (paths, _) = reeds_shepp(x, y, phi);
    for path in paths.iter().filter(|w| w.len() <= max_stops + 1).take(tries) {
        let ctrls = segments_to_controls(cur.steering, path, p, cruise);
        let mut s = cur;
        let mut part = vec![];
        let mut ok = true;
        for c in ctrls { match propagate(&s, &c, sdf, p) { Some(e) => { s = e.end; part.push((c, e)); } None => { ok = false; break; } } }
        if ok && reaches(&s, goal) {
            chain.extend(part);
            return Some(chain);
        }
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::grid::{Grid, FREE, OCCUPIED};

    #[test]
    fn every_returned_word_really_reaches_the_target() {
        // deterministic pseudo-random poses
        let mut seed = 12345u64;
        let mut rnd = || { seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407); ((seed >> 33) as f64) / (1u64 << 31) as f64 };
        let (mut total_rejected, mut with_path, mut n) = (0, 0, 0);
        for _ in 0..3000 {
            let (x, y, phi) = (rnd() * 12.0 - 6.0, rnd() * 12.0 - 6.0, rnd() * 2.0 * PI - PI);
            let (paths, rej) = reeds_shepp(x, y, phi);
            total_rejected += rej; n += 1;
            if !paths.is_empty() { with_path += 1; }
            for p in &paths {
                let (ex, ey, eh) = endpoint(p);
                assert!((ex - x).abs() < 1e-3 && (ey - y).abs() < 1e-3 && m(eh - phi).abs() < 1e-3);
            }
        }
        println!("poses with a path of <= 4 segments: {with_path}/{n}; candidates rejected by the check: {total_rejected}");
        assert!(with_path as f64 / n as f64 > 0.9, "too few poses solved: {with_path}/{n}");
        assert!(total_rejected == 0, "{total_rejected} formula outputs were wrong");
    }

    #[test]
    fn straight_ahead_is_one_straight_segment() {
        let (paths, _) = reeds_shepp(2.0, 0.0, 0.0);
        let best = &paths[0];
        assert!((total(best) - 2.0).abs() < 1e-6, "best length {}", total(best));
    }

    #[test]
    fn straight_behind_is_a_reverse_straight() {
        let (paths, _) = reeds_shepp(-2.0, 0.0, 0.0);
        let best = &paths[0];
        assert!((total(best) - 2.0).abs() < 1e-6);
        assert!(best.iter().all(|s| s.len <= 0.0));
    }

    #[test]
    fn connect_reaches_a_pose_on_an_open_map() {
        let mut g = Grid::new(200, 200, 0.1, 0.0, 0.0);
        for r in 0..200 { for c in 0..200 { g.set(c, r, FREE); } }
        let sdf = g.to_distance_field(OCCUPIED, 2.0, true);
        let p = VehicleParams::default();
        let from = State { x: 6.0, y: 8.0, heading: 0.0, speed: 0.0, steering: 0.0 };
        let goal = GoalPose { x: 10.0, y: 6.0, heading: 0.3, pos_tol: 0.1, heading_tol: 0.05, speed_tol: 0.1 };
        let chain = connect(&from, &goal, &sdf, &p, 3, 8, 0.8).expect("no connection on an open map");
        let end = chain.last().unwrap().1.end;
        assert!(reaches(&end, &goal), "ended at ({:.2}, {:.2}) heading {:.3} speed {:.3}", end.x, end.y, end.heading, end.speed);
    }
}
