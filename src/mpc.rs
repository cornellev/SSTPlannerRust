//! A small, plain MPC for steering along a planned path. Speed comes from somewhere else (the speed optimizer).
//!
//! IDEA
//! ----
//! Look `steps` x `dt` seconds ahead along the path. Describe how far the car is off the path with 3 numbers:
//!     e     sideways offset (m, + = car is left of the path)
//!     psi   heading error   (rad, car heading - path heading)
//!     d     steering error  (rad, car steering - path steering)
//! and pick the steering-rate corrections w_0 .. w_{N-1} (rad/s, on top of what the plan does) that keep these
//! small over the whole look-ahead, without steering wildly. Send only the first one, then do it all again next tick.
//!
//! MODEL (bicycle model, linearised around the path; works forwards and backwards because v is signed)
//!     e_{k+1}   = e_k   + dt * v_k * psi_k
//!     psi_{k+1} = psi_k + dt * (v_k / L) / cos²(plan steering_k) * d_k
//!     d_{k+1}   = d_k   + dt * w_k
//! Written as matrices: x_{k+1} = A_k x_k + B w_k  with x = [e, psi, d].
//!
//! COST
//!     sum over k of  q_lat*e² + q_head*psi² + q_steer*d²  (at every predicted step)  +  r_rate * w_k²
//! Every predicted state is a linear function of the w's: x_k = Phi_k x_0 + G_k w. Putting that into the cost gives
//! a quadratic in w, so the best w solves one linear system:  (sum G'QG + r I) w = -(sum G'Q Phi x_0).
//! No constraints: the result is clamped to the steering limit afterwards. Simple on purpose; a QP solver with
//! hard limits can replace `solve` later without changing anything else.

use crate::params::VehicleParams;
use crate::state::State;

#[derive(Debug, Clone, Copy)]
pub struct MpcConfig {
    /// Number of look-ahead steps and their length (s). 15 x 0.1 = 1.5 s.
    pub steps: usize,
    pub dt: f32,
    /// Weights: sideways offset, heading error, steering error, steering-rate correction.
    pub q_lat: f32,
    pub q_head: f32,
    pub q_steer: f32,
    pub r_rate: f32,
}

impl Default for MpcConfig {
    fn default() -> Self {
        MpcConfig { steps: 15, dt: 0.1, q_lat: 20.0, q_head: 2.0, q_steer: 0.1, r_rate: 0.05 }
    }
}

fn dist(a: &State, b: &State) -> f32 { ((a.x - b.x).powi(2) + (a.y - b.y).powi(2)).sqrt() }

/// The reference: where the car should be now and after every step. `path` is a dense path (points a few cm
/// apart, with planned speeds); `start` is the index of the path point nearest the car. Each step moves along the
/// path by |planned speed| * dt (at least `min_speed` * dt, so a path that starts at rest still moves forward).
/// Stays at the last point once the path runs out.
pub fn reference(path: &[State], start: usize, steps: usize, dt: f32, min_speed: f32) -> Vec<State> {
    let mut out = Vec::with_capacity(steps + 1);
    let mut i = start.min(path.len() - 1);
    out.push(path[i]);
    for _ in 0..steps {
        let travel = path[i].speed.abs().max(min_speed) * dt;
        let mut moved = 0.0;
        while i + 1 < path.len() && moved < travel {
            moved += dist(&path[i], &path[i + 1]);
            i += 1;
        }
        out.push(path[i]);
    }
    out
}

/// (sideways offset, heading error) of `car` relative to reference point `r`. Offset is + when the car is left of it.
pub fn errors(car: &State, r: &State) -> (f32, f32) {
    let (s, c) = r.heading.sin_cos();
    let e = -(car.x - r.x) * s + (car.y - r.y) * c;
    let d = car.heading - r.heading;
    (e, d.sin().atan2(d.cos()))
}

/// Solve the n x n system M w = b by Gaussian elimination with partial pivoting (M is small and well conditioned).
fn solve(mut m: Vec<Vec<f32>>, mut b: Vec<f32>) -> Vec<f32> {
    let n = b.len();
    for col in 0..n {
        let piv = (col..n).max_by(|&a, &c| m[a][col].abs().total_cmp(&m[c][col].abs())).unwrap();
        m.swap(col, piv);
        b.swap(col, piv);
        for row in col + 1..n {
            let f = m[row][col] / m[col][col];
            for k in col..n { m[row][k] -= f * m[col][k]; }
            b[row] -= f * b[col];
        }
    }
    let mut w = vec![0.0; n];
    for row in (0..n).rev() {
        let s: f32 = (row + 1..n).map(|k| m[row][k] * w[k]).sum();
        w[row] = (b[row] - s) / m[row][row];
    }
    w
}

/// Steering angle to command for `car` following `refs` (from `reference`; refs[0] is where the car is now).
/// Returns the steering the car should have one step from now: the plan's steering there plus the MPC's correction.
pub fn steer(car: &State, refs: &[State], p: &VehicleParams, c: &MpcConfig) -> f32 {
    let n = refs.len() - 1;
    if n == 0 { return car.steering; }
    let (e0, psi0) = errors(car, &refs[0]);
    let x0 = [e0, psi0, car.steering - refs[0].steering];
    let q = [c.q_lat, c.q_head, c.q_steer];

    // The predicted state after k steps is  x_k = Phi x0 + G w.  We store both by columns:
    //   phi[j] = column j of Phi (effect of x0[j]),  g[j] = column j of G (effect of w_j).
    // Each step multiplies every column by A_k, and w_k enters through B = [0, 0, dt].
    let mut phi = [[1.0_f32, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
    let mut g = vec![[0.0_f32; 3]; n];
    let mut h = vec![vec![0.0_f32; n]; n]; // sum of G'QG
    let mut f = vec![0.0_f32; n];          // sum of G'Q (Phi x0)
    for k in 0..n {
        // keep the model steerable even where the plan is (nearly) stopped
        let dir = if refs[k].speed < -0.02 { -1.0 } else { 1.0 };
        let v = if refs[k].speed.abs() < 0.1 { 0.1 * dir } else { refs[k].speed };
        let a01 = c.dt * v;                                                  // e   gains dt*v*psi
        let a12 = c.dt * v / p.wheelbase / refs[k].steering.cos().powi(2);   // psi gains dt*v/L/cos²*d
        let times_a = |x: [f32; 3]| [x[0] + a01 * x[1], x[1] + a12 * x[2], x[2]];
        for col in phi.iter_mut() { *col = times_a(*col); }
        for col in g.iter_mut().take(k) { *col = times_a(*col); }
        g[k] = [0.0, 0.0, c.dt];
        // where the car would be with no corrections at all (the free response Phi x0)
        let fr = [0, 1, 2].map(|r| phi[0][r] * x0[0] + phi[1][r] * x0[1] + phi[2][r] * x0[2]);
        // add  G'QG  and  G'Q (Phi x0)  for this step
        for a in 0..=k {
            for b in 0..=k {
                h[a][b] += (0..3).map(|r| g[a][r] * q[r] * g[b][r]).sum::<f32>();
            }
            f[a] += (0..3).map(|r| g[a][r] * q[r] * fr[r]).sum::<f32>();
        }
    }
    for (a, row) in h.iter_mut().enumerate() { row[a] += c.r_rate; }
    let w = solve(h, f.iter().map(|x| -x).collect());
    // steering one step from now = plan's steering there + (current steering error + dt * first correction)
    (refs[1].steering + x0[2] + c.dt * w[0]).clamp(-p.max_steer, p.max_steer)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::propogate::step;

    fn p() -> VehicleParams { VehicleParams::minicar() }

    /// A dense path made by driving the car model with constant steering (an arc), points every 4 frames.
    fn arc(steering: f32, speed: f32, n: usize) -> Vec<State> {
        let p = p();
        let mut s = State { x: 0.0, y: 0.0, heading: 0.0, speed, steering };
        let mut out = vec![s];
        for _ in 0..n { for _ in 0..4 { s = step(&s, 0.0, 0.0, &p); } out.push(s); }
        out
    }

    #[test]
    fn solve_matches_a_known_answer() {
        let m = vec![vec![4.0, 1.0], vec![1.0, 3.0]];
        let w = solve(m, vec![1.0, 2.0]);
        assert!((w[0] - 1.0 / 11.0).abs() < 1e-5 && (w[1] - 7.0 / 11.0).abs() < 1e-5);
    }

    #[test]
    fn on_the_path_it_just_copies_the_plans_steering() {
        let path = arc(0.2, 0.8, 200);
        let refs = reference(&path, 20, 15, 0.1, 0.1);
        let s = steer(&path[20], &refs, &p(), &MpcConfig::default());
        assert!((s - 0.2).abs() < 1e-3, "steer {s}");
    }

    #[test]
    fn left_of_a_straight_path_it_steers_right_and_right_of_it_steers_left() {
        let path = arc(0.0, 0.8, 200);
        let refs = reference(&path, 20, 15, 0.1, 0.1);
        let on = path[20];
        let left = State { y: on.y + 0.1, ..on };
        let right = State { y: on.y - 0.1, ..on };
        assert!(steer(&left, &refs, &p(), &MpcConfig::default()) < -0.01);
        assert!(steer(&right, &refs, &p(), &MpcConfig::default()) > 0.01);
    }

    #[test]
    fn reversing_left_of_the_path_also_steers_back_towards_it() {
        // straight path driven backwards (speed < 0) along -x; car 10 cm to the left (+y)
        let path: Vec<State> = (0..200).map(|i| State { x: -0.05 * i as f32, y: 0.0, heading: 0.0, speed: -0.5, steering: 0.0 }).collect();
        let refs = reference(&path, 10, 15, 0.1, 0.1);
        let car = State { y: 0.1, speed: -0.5, ..path[10] };
        // simulate the closed loop for 2 s with the real car model: the offset must shrink
        let pp = p();
        let mut s = car;
        for _ in 0..20 {
            let j = (0..path.len()).min_by(|&a, &b| dist(&s, &path[a]).total_cmp(&dist(&s, &path[b]))).unwrap();
            let r = reference(&path, j, 15, 0.1, 0.1);
            let target = steer(&s, &r, &pp, &MpcConfig::default());
            for _ in 0..8 {
                let rate = ((target - s.steering) / pp.plan_dt).clamp(-pp.max_steer_rate, pp.max_steer_rate);
                s = step(&s, 0.0, rate, &pp);
            }
        }
        assert!(s.y.abs() < 0.05, "offset after 2 s reversing: {:.3} m (started at 0.1)", s.y);
    }

    #[test]
    fn closed_loop_forward_converges_onto_a_curve() {
        let path = arc(0.25, 0.8, 300);
        let pp = p();
        let mut s = State { y: path[0].y + 0.15, ..path[0] };
        for _ in 0..30 {
            let j = (0..path.len()).min_by(|&a, &b| dist(&s, &path[a]).total_cmp(&dist(&s, &path[b]))).unwrap();
            let r = reference(&path, j, 15, 0.1, 0.1);
            let target = steer(&s, &r, &pp, &MpcConfig::default());
            for _ in 0..8 {
                let rate = ((target - s.steering) / pp.plan_dt).clamp(-pp.max_steer_rate, pp.max_steer_rate);
                s = step(&s, 0.0, rate, &pp);
            }
        }
        let j = (0..path.len()).min_by(|&a, &b| dist(&s, &path[a]).total_cmp(&dist(&s, &path[b]))).unwrap();
        assert!(dist(&s, &path[j]) < 0.03, "still {:.3} m off the curve after 3 s", dist(&s, &path[j]));
    }
}
