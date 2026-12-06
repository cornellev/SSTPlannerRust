//! A stand-in for ev-sim + the onboarding launcher, for testing sim_drive without the browser.
//!
//! * Opens a Zenoh router on tcp/127.0.0.1:7447 (what `npm run dev` provides).
//! * Publishes `run_info` (goal, minicar spec, course grid, lease) as a heartbeat, like the launcher.
//! * Simulates the minicar (kinematic bicycle with the manifest's speed/accel/decel/steer limits),
//!   publishes `state` and a 2D `lidar` scan (180 beams, 20 m) at 10 Hz of simulation time.
//! * Applies `command`s that carry the right lease and haven't expired; otherwise the car brakes.
//! * Writes the run to a CSV and reports goal / collision / timeout.
//!
//! Usage: cargo run --release --example fake_sim -- <run id> <trace.csv> [layout]
//!   layout: cones (default) | none | minicar (the real onboarding course) | courses/<name>.json (from tools/make_course.py)

use cev_onboarding::shared::protocol::{self, pb};
use cev_onboarding::shared::transport::{receive, Transport};
use std::io::Write;
use std::time::{Duration, Instant};
use zenoh::Wait;

/// The simulated car and its 2D lidar.
#[derive(Clone, Copy)]
struct Car {
    wheelbase: f64, length: f64, width: f64,
    rear_axle_x: f64, // rear axle in the body frame
    sensor_x: f64,    // lidar ahead of the rear axle
    max_speed: f64, max_accel: f64, max_decel: f64, max_steer: f64, max_steer_rate: f64,
    lidar_beams: usize, lidar_range: f64, ray_step: f64,
}

/// The onboarding minicar (its vehicle manifest), 2D lidar 180 beams / 20 m.
const MINICAR: Car = Car { wheelbase: 0.18688, length: 0.297, width: 0.206, rear_axle_x: -0.093454, sensor_x: 0.093454,
    max_speed: 1.0, max_accel: 3.0, max_decel: 5.0, max_steer: 0.349066, max_steer_rate: 1.0471976,
    lidar_beams: 180, lidar_range: 20.0, ray_step: 0.01 };
/// The sim's built-in big car (its vehicle manifest), 2D lidar 360 beams / 30 m at the body centre.
const BIG_CAR: Car = Car { wheelbase: 1.2446, length: 2.6924, width: 1.2446, rear_axle_x: -0.75, sensor_x: 0.75,
    max_speed: 20.0, max_accel: 3.5, max_decel: 6.0, max_steer: 1.5393804, max_steer_rate: 1.5,
    lidar_beams: 360, lidar_range: 30.0, ray_step: 0.03 };
const ORIGIN: (f64, f64) = (-3.6, -3.0);
const SIZE: (f64, f64) = (7.0, 6.4);
const GOAL: (f64, f64) = (-3.29, -2.45);
const START: (f64, f64, f64) = (2.733454, 2.89, std::f64::consts::PI);
const DT: f64 = 0.0125;

/// The world: obstacles drawn once into a 1 cm occupancy raster (so lidar rays and collision checks are a lookup,
/// even with hundreds of obstacles), outer walls at `bounds`, plus where the car starts and where the goal is.
struct World {
    raster: Vec<bool>,
    w: usize,
    h: usize,
    bounds: (f64, f64, f64, f64),
    start: (f64, f64, f64),
    goal: (f64, f64),
    tol: f64,
    count: usize,
    res: f64,
}

impl World {
    /// `obbs`: (centre x, centre y, half size x, half size y, rotation).
    fn new(obbs: &[(f64, f64, f64, f64, f64)], bounds: (f64, f64, f64, f64), start: (f64, f64, f64), goal: (f64, f64), tol: f64) -> Self {
        // 1 cm cells for small worlds; coarser for big ones so the raster stays a few million cells
        let area = (bounds.2 - bounds.0) * (bounds.3 - bounds.1);
        let res = if area > 2000.0 { 0.05 } else { 0.01 };
        let w = ((bounds.2 - bounds.0) / res).ceil() as usize;
        let h = ((bounds.3 - bounds.1) / res).ceil() as usize;
        let mut raster = vec![false; w * h];
        for &(cx, cy, hx, hy, rot) in obbs {
            let (sn, cs) = rot.sin_cos();
            let r = (hx * hx + hy * hy).sqrt();
            let c0 = (((cx - r - bounds.0) / res).floor().max(0.0)) as usize;
            let c1 = (((cx + r - bounds.0) / res).ceil() as usize).min(w);
            let r0 = (((cy - r - bounds.1) / res).floor().max(0.0)) as usize;
            let r1 = (((cy + r - bounds.1) / res).ceil() as usize).min(h);
            for row in r0..r1 {
                for col in c0..c1 {
                    let (px, py) = (bounds.0 + (col as f64 + 0.5) * res - cx, bounds.1 + (row as f64 + 0.5) * res - cy);
                    let (lx, ly) = (cs * px + sn * py, -sn * px + cs * py);
                    if lx.abs() <= hx && ly.abs() <= hy { raster[row * w + col] = true; }
                }
            }
        }
        World { raster, w, h, bounds, start, goal, tol, count: obbs.len(), res }
    }

    fn hit(&self, x: f64, y: f64) -> bool {
        let b = self.bounds;
        if x < b.0 || y < b.1 || x >= b.2 || y >= b.3 { return true; }
        let (col, row) = (((x - b.0) / self.res) as usize, ((y - b.1) / self.res) as usize);
        col >= self.w || row >= self.h || self.raster[row * self.w + col]
    }
}

/// Boxes (centre, size, rotation) from a JSON `boxes` list in the course format.
fn obbs_from_json(v: &serde_json::Value, skip_walls_longer_than: f64) -> Vec<(f64, f64, f64, f64, f64)> {
    v["boxes"].as_array().expect("boxes list").iter().filter_map(|b| {
        let f = |k: &str| b[k].as_f64();
        let (x, y, sx, sy, rot) = (f("x")?, f("y")?, f("sx")?, f("sy")?, f("rot").unwrap_or(0.0));
        if sx.max(sy) > skip_walls_longer_than { return None; }
        Some((x, y, sx / 2.0, sy / 2.0, rot))
    }).collect()
}

/// The real onboarding course: every small box from tools/minicar_env_obstacles.json, walls at ±4 m.
fn minicar_course() -> World {
    let text = std::fs::read_to_string("tools/minicar_env_obstacles.json").expect("run from sim_drive/");
    let v: serde_json::Value = serde_json::from_str(&text).expect("valid JSON");
    World::new(&obbs_from_json(&v, 1.0), (-3.95, -3.95, 3.95, 3.95), START, GOAL, 0.2)
}

/// Which car a course file is for ("car": "minicar" | "big-car").
fn course_car(path: &str) -> Car {
    let text = std::fs::read_to_string(path).unwrap_or_default();
    let v: serde_json::Value = serde_json::from_str(&text).unwrap_or_default();
    if v["car"].as_str() == Some("big-car") { BIG_CAR } else { MINICAR }
}

/// A course file made by tools/make_course.py.
fn course_file(path: &str) -> World {
    let text = std::fs::read_to_string(path).unwrap_or_else(|e| panic!("{path}: {e}"));
    let v: serde_json::Value = serde_json::from_str(&text).expect("valid JSON");
    let num = |k: &str, i: usize| v[k][i].as_f64().unwrap_or_else(|| panic!("{path}: {k}[{i}]"));
    World::new(&obbs_from_json(&v, f64::INFINITY),
               (num("bounds", 0), num("bounds", 1), num("bounds", 2), num("bounds", 3)),
               (num("start", 0), num("start", 1), num("start", 2)),
               (num("goal", 0), num("goal", 1)),
               v["goal_tolerance"].as_f64().unwrap_or(0.2))
}

fn main() -> Result<(), Box<dyn std::error::Error + Send + Sync>> {
    let args: Vec<String> = std::env::args().collect();
    let run = args.get(1).cloned().unwrap_or_else(|| "fake-run-1".into());
    let trace_path = args.get(2).cloned().unwrap_or_else(|| "fake_sim_trace.csv".into());
    let layout = args.get(3).cloned().unwrap_or_else(|| "cones".into());
    let bounds = (ORIGIN.0, ORIGIN.1, ORIGIN.0 + SIZE.0, ORIGIN.1 + SIZE.1);
    let aabb = |x0: f64, y0: f64, x1: f64, y1: f64| ((x0 + x1) / 2.0, (y0 + y1) / 2.0, (x1 - x0) / 2.0, (y1 - y0) / 2.0, 0.0);
    let boxes = match layout.as_str() {
        "none" => World::new(&[], bounds, START, GOAL, 0.2),
        "minicar" => minicar_course(),
        l if l.ends_with(".json") => course_file(l),
        // obstacles sitting on the straight line from start to goal, plus one off to the side
        _ => World::new(&[aabb(0.95, 1.25, 1.45, 1.75), aabb(-0.55, -0.05, -0.05, 0.45), aabb(-2.0, -1.3, -1.6, -0.9), aabb(0.6, -1.6, 1.0, -1.2)],
                        bounds, START, GOAL, 0.2),
    };
    let car = if layout.ends_with(".json") { course_car(&layout) } else { MINICAR };
    let (goal, start, tol) = (boxes.goal, boxes.start, boxes.tol);
    let b = boxes.bounds;
    // the launcher's course grid: the world bounds at 0.1 m (sim_drive maps this area plus a margin)
    let (gw, gh) = (((b.2 - b.0) / 0.1).ceil() as u32, ((b.3 - b.1) / 0.1).ceil() as u32);

    // the router the simulator would normally run
    // same endpoint the clients use (CEV_ZENOH_ENDPOINT), so this can run next to a real simulator on 7447
    let endpoint = std::env::var("CEV_ZENOH_ENDPOINT").unwrap_or_else(|_| "tcp/127.0.0.1:7447".into());
    let router_cfg = zenoh::Config::from_json5(&format!(r#"{{ mode: "router", listen: {{ endpoints: ["{endpoint}"] }},
        scouting: {{ multicast: {{ enabled: false }}, gossip: {{ enabled: false }} }} }}"#))?;
    let _router = zenoh::open(router_cfg).wait()?;
    std::thread::sleep(Duration::from_millis(300));
    let t = Transport::connect(&run)?;
    let commands = t.subscribe("command", 8)?;
    let lease = "fake-lease-1".to_string();

    let info = pb::RunInfo {
        header: Some(protocol::header(&run, 1, 0, "map")),
        schema_hash: protocol::fingerprint(),
        goal: Some(pb::Point2 { x: goal.0, y: goal.1 }),
        vehicle: Some(pb::VehicleSpec {
            wheelbase_m: car.wheelbase, length_m: car.length, width_m: car.width,
            rear_axle_in_base: Some(pb::Point2 { x: car.rear_axle_x, y: 0.0 }),
            sensor_in_vehicle: Some(pb::Pose2 { position: Some(pb::Point2 { x: car.sensor_x, y: 0.0 }), yaw_rad: 0.0 }),
            max_speed_mps: car.max_speed, max_steering_rad: car.max_steer, hardware_calibrated: false,
        }),
        grid: Some(pb::Grid {
            origin: Some(pb::Point2 { x: b.0, y: b.1 }), resolution_m: 0.1, width: gw, height: gh,
            weights: vec![0; (gw * gh) as usize],
        }),
        goal_tolerance_m: tol,
        timeout_s: 180.0,
        mode: "autonomous".into(),
        control_path: Some(pb::Path { points: vec![] }),
        control_lease_id: lease.clone(),
    };

    let mut trace = std::fs::File::create(&trace_path)?;
    writeln!(trace, "t,x,y,yaw,speed,steer,cmd_speed,cmd_steer")?;

    let (mut x, mut y, mut yaw) = start;
    let (mut v, mut steer) = (0.0_f64, 0.0_f64);
    let (mut cmd_v, mut cmd_s, mut cmd_deadline) = (0.0_f64, 0.0_f64, 0u64);
    // optional command lag (simulation time), like a slow browser: FAKE_LAG_MS=300
    let lag_ns: u64 = std::env::var("FAKE_LAG_MS").ok().and_then(|v| v.parse::<u64>().ok()).unwrap_or(0) * 1_000_000;
    let mut queued: std::collections::VecDeque<(u64, f64, f64, u64)> = Default::default();
    // optional extra random lag per command (0..FAKE_JITTER_MS), like a browser that is sometimes slow
    let jitter_ns: u64 = std::env::var("FAKE_JITTER_MS").ok().and_then(|v| v.parse::<u64>().ok()).unwrap_or(0) * 1_000_000;
    let mut rng_state: u64 = 0x9E3779B97F4A7C15;
    let (mut seq_state, mut seq_lidar) = (0u64, 0u64);
    let mut time_ns: u64 = 0;
    let wall = Instant::now();
    let mut last_info = Instant::now() - Duration::from_secs(1);
    let mut commands_seen = 0u64;
    let mut bad_lease = 0u64;
    println!("fake_sim: run {run}, layout {layout} ({} obstacles), waiting 5 s for sim_drive to connect...", boxes.count);
    let start_at = Instant::now() + Duration::from_secs(5);
    let result;
    loop {
        if last_info.elapsed() > Duration::from_millis(400) {
            t.publish("run_info", &info)?;
            last_info = Instant::now();
        }
        if Instant::now() < start_at { std::thread::sleep(Duration::from_millis(20)); continue; }

        while let Some(c) = receive::<pb::CommandUpdate>(&commands, Duration::ZERO)? {
            commands_seen += 1;
            if c.control_lease_id != lease { bad_lease += 1; continue; }
            let d = c.command.unwrap_or_default();
            rng_state = rng_state.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
            let extra = if jitter_ns > 0 { (rng_state >> 33) % jitter_ns } else { 0 };
            // a command older than 300 ms when it would apply is rejected, like ev-sim does (stale -> no command)
            let apply = (time_ns + lag_ns + extra).max(queued.back().map_or(0, |q| q.0));
            if apply > c.header.as_ref().map_or(0, |h| h.time_ns) + 300_000_000 { continue; }
            queued.push_back((apply, d.speed_mps.clamp(-car.max_speed, car.max_speed), d.steering_rad.clamp(-car.max_steer, car.max_steer), apply + 300_000_000));
        }
        while queued.front().is_some_and(|q| q.0 <= time_ns) {
            let (_, v_, s_, dl) = queued.pop_front().unwrap();
            cmd_v = v_; cmd_s = s_; cmd_deadline = dl;
        }
        // one 100 ms block of simulation
        for _ in 0..8 {
            let target_v = if time_ns <= cmd_deadline { cmd_v } else { 0.0 }; // stale command -> stop
            let dv = target_v - v;
            let lim = if dv * v < 0.0 || target_v == 0.0 { car.max_decel } else { car.max_accel };
            v += dv.clamp(-lim * DT, lim * DT);
            let target_s = if time_ns <= cmd_deadline { cmd_s } else { steer };
            steer += (target_s - steer).clamp(-car.max_steer_rate * DT, car.max_steer_rate * DT);
            yaw += v * steer.tan() / car.wheelbase * DT;
            x += v * yaw.cos() * DT;
            y += v * yaw.sin() * DT;
            time_ns += (DT * 1e9) as u64;
        }
        // collision: body rectangle corners and edge midpoints
        let (s, c) = yaw.sin_cos();
        let mut collided = false;
        let rear = -car.length / 2.0 - car.rear_axle_x; // body rear relative to the rear axle
        // a dense grid of body points, so the small 10 cm boxes can't slip between them
        for fx in (0..=6).map(|i| rear + car.length * i as f64 / 6.0) {
            for fy in (0..=4).map(|j| -car.width / 2.0 + car.width * j as f64 / 4.0) {
                if boxes.hit(x + fx * c - fy * s, y + fx * s + fy * c) { collided = true; }
            }
        }
        // state
        seq_state += 1;
        t.publish("state", &pb::StateUpdate {
            header: Some(protocol::header(&run, seq_state, time_ns, "map")),
            state: Some(pb::VehicleState { pose: Some(pb::Pose2 { position: Some(pb::Point2 { x, y }), yaw_rad: yaw }), speed_mps: v }),
        })?;
        // lidar: the car's beams in the sensor frame; no point when nothing is hit within range
        let (sx, sy) = (x + car.sensor_x * c, y + car.sensor_x * s);
        let mut points = vec![];
        let step_deg = 360.0 / car.lidar_beams as f64;
        for b in 0..car.lidar_beams {
            let a = (b as f64 * step_deg - 180.0).to_radians();
            let (wa_s, wa_c) = (yaw + a).sin_cos();
            let mut r = 0.05;
            while r < car.lidar_range {
                if boxes.hit(sx + r * wa_c, sy + r * wa_s) {
                    points.push(pb::Point2 { x: r * a.cos(), y: r * a.sin() });
                    break;
                }
                r += car.ray_step;
            }
        }
        seq_lidar += 1;
        t.publish("lidar", &pb::LidarUpdate {
            header: Some(protocol::header(&run, seq_lidar, time_ns, "front_lidar_frame")),
            scan: Some(pb::LidarScan { points, sensor_in_vehicle: Some(pb::Pose2 { position: Some(pb::Point2 { x: car.sensor_x, y: 0.0 }), yaw_rad: 0.0 }) }),
        })?;
        writeln!(trace, "{:.3},{:.4},{:.4},{:.4},{:.3},{:.3},{:.3},{:.3}", time_ns as f64 / 1e9, x, y, yaw, v, steer, cmd_v, cmd_s)?;

        let to_goal = ((x - goal.0).powi(2) + (y - goal.1).powi(2)).sqrt();
        if collided { result = format!("COLLISION at ({x:.2}, {y:.2})"); break; }
        if to_goal <= tol && v.abs() < 0.05 { result = format!("GOAL reached and stopped, {to_goal:.2} m from the goal"); break; }
        if time_ns as f64 / 1e9 > 180.0 { result = format!("TIMEOUT, {to_goal:.2} m from the goal"); break; }
        // keep simulation time in step with wall time
        let target = Duration::from_nanos(time_ns) + Duration::from_secs(5);
        if let Some(wait) = target.checked_sub(wall.elapsed()) { std::thread::sleep(wait); }
    }
    println!("fake_sim: {result} after {:.1} s of simulation | commands received {commands_seen} (wrong lease {bad_lease})",
             time_ns as f64 / 1e9);
    Ok(())
}
