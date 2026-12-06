//! A stand-in for the real car's stack, for testing car_drive end to end without the car.
//!
//! It plays every node car_drive talks to, over the real topics and cev-interfaces messages:
//!   * the lidar stack: simulates a 2D lidar on a course file, builds a world map with our LidarMapper and publishes
//!     it like the car does: cev/sensors/lidar/occupancy_grid/global (100 x 100 m, 0.1 m cells, nav2 values: 0 free,
//!     254 lethal, 255 unknown, plus a 253 ring around obstacles like nav2's inflation) and .../diff, once a second
//!   * localisation: cev/vehicle/state (rear-axle pose, speed, steering) at 20 Hz
//!   * the mission: cev/planning/goal once a second
//!   * the controls node: follows cev/planning/local_path (pure pursuit + the path's speeds), with an optional delay
//!     and dropped messages; brakes if no path came for 0.5 s
//! and simulates the big car (kinematic bicycle with its acceleration, braking and steering-rate limits).
//!
//! Usage (run car_drive next to it with the same CEV_ZENOH_ENDPOINT):
//!   CEV_ZENOH_ENDPOINT=tcp/127.0.0.1:7460 cargo run --release --example fake_car -- courses/big_cones.json
//!   options (env): FAKE_LAG_MS=200 (path delay), FAKE_DROP_PCT=20 (drop that % of paths), FAKE_TIMEOUT_S=150

use cev_interfaces as pb;
use prost::Message;
use sim_drive::mapping::LidarMapper;
use sim_drive::pursuit::Pursuit;
use sst_planner::grid::OCCUPIED;
use sst_planner::state::State;
use std::time::{Duration, Instant};
use zenoh::handlers::RingChannel;
use zenoh::Wait;

/// The sim's big car (its manifest), steering capped at 0.6 rad like car_drive's profile; lidar at the body centre.
struct Car { wheelbase: f64, length: f64, width: f64, rear_axle_x: f64, sensor_x: f64,
             max_accel: f64, max_decel: f64, max_steer: f64, max_steer_rate: f64 }
const CAR: Car = Car { wheelbase: 1.2446, length: 2.6924, width: 1.2446, rear_axle_x: -0.75, sensor_x: 0.75,
                       max_accel: 3.5, max_decel: 6.0, max_steer: 0.6, max_steer_rate: 1.5 };
const LIDAR_BEAMS: usize = 360;
const LIDAR_RANGE: f64 = 30.0;
const DT: f64 = 0.0125;
/// Global map like the car's config.yaml: 100 x 100 m, 0.1 m cells (centred on the course here).
const MAP_SIZE: f32 = 100.0;
const MAP_RES: f32 = 0.1;

/// Obstacles rasterised at 5 cm, the course bounds count as walls.
struct World { raster: Vec<bool>, w: usize, h: usize, bounds: (f64, f64, f64, f64), res: f64 }

impl World {
    fn hit(&self, x: f64, y: f64) -> bool {
        let b = self.bounds;
        if x < b.0 || y < b.1 || x >= b.2 || y >= b.3 { return true; }
        let (col, row) = (((x - b.0) / self.res) as usize, ((y - b.1) / self.res) as usize);
        col >= self.w || row >= self.h || self.raster[row * self.w + col]
    }
}

struct Course { world: World, start: (f64, f64, f64), goal: (f64, f64), tol: f64 }

fn load(path: &str) -> Course {
    let v: serde_json::Value = serde_json::from_str(&std::fs::read_to_string(path).unwrap_or_else(|e| panic!("{path}: {e}"))).expect("JSON");
    let num = |k: &str, i: usize| v[k][i].as_f64().unwrap_or_else(|| panic!("{path}: {k}[{i}]"));
    let bounds = (num("bounds", 0), num("bounds", 1), num("bounds", 2), num("bounds", 3));
    let res = 0.05;
    let (w, h) = (((bounds.2 - bounds.0) / res).ceil() as usize, ((bounds.3 - bounds.1) / res).ceil() as usize);
    let mut raster = vec![false; w * h];
    for b in v["boxes"].as_array().expect("boxes") {
        let f = |k: &str| b[k].as_f64().unwrap_or(0.0);
        let (cx, cy, hx, hy, rot) = (f("x"), f("y"), f("sx") / 2.0, f("sy") / 2.0, f("rot"));
        let (sn, cs) = rot.sin_cos();
        let r = (hx * hx + hy * hy).sqrt();
        let c0 = ((cx - r - bounds.0) / res).floor().max(0.0) as usize;
        let c1 = (((cx + r - bounds.0) / res).ceil() as usize).min(w);
        let r0 = ((cy - r - bounds.1) / res).floor().max(0.0) as usize;
        let r1 = (((cy + r - bounds.1) / res).ceil() as usize).min(h);
        for row in r0..r1 {
            for col in c0..c1 {
                let (px, py) = (bounds.0 + (col as f64 + 0.5) * res - cx, bounds.1 + (row as f64 + 0.5) * res - cy);
                if (cs * px + sn * py).abs() <= hx && (-sn * px + cs * py).abs() <= hy { raster[row * w + col] = true; }
            }
        }
    }
    Course { world: World { raster, w, h, bounds, res },
             start: (num("start", 0), num("start", 1), num("start", 2)), goal: (num("goal", 0), num("goal", 1)),
             tol: v["goal_tolerance"].as_f64().unwrap_or(1.0) }
}

/// Our map → the car's costmap bytes: lethal 254, unknown 255, free 0, and 253 within 0.3 m of lethal (inflation).
fn costmap(m: &LidarMapper) -> Vec<u8> {
    let g = &m.grid;
    let mut data = g.cells.clone(); // FREE 0 / OCCUPIED 254 / UNKNOWN 255 are nav2's values already
    let k = (0.3 / g.resolution).round() as isize;
    for row in 0..g.height as isize {
        for col in 0..g.width as isize {
            if g.cells[row as usize * g.width + col as usize] != OCCUPIED { continue; }
            for dr in -k..=k { for dc in -k..=k {
                let (r, c) = (row + dr, col + dc);
                if r < 0 || c < 0 || r >= g.height as isize || c >= g.width as isize { continue; }
                let i = r as usize * g.width + c as usize;
                if data[i] == 0 { data[i] = 253; }
            }}
        }
    }
    data
}

fn header(seq: &mut u64, t_ns: u64) -> Option<pb::Header> {
    *seq += 1;
    Some(pb::Header { stamp_ns: t_ns, frame_id: "world".into(), seq: *seq })
}

fn main() -> Result<(), Box<dyn std::error::Error + Send + Sync>> {
    let course_path = std::env::args().nth(1).unwrap_or_else(|| "courses/big_cones.json".into());
    let c = load(&course_path);
    let lag_ns = std::env::var("FAKE_LAG_MS").ok().and_then(|v| v.parse::<u64>().ok()).unwrap_or(0) * 1_000_000;
    let drop_pct = std::env::var("FAKE_DROP_PCT").ok().and_then(|v| v.parse::<u64>().ok()).unwrap_or(0);
    let timeout_s = std::env::var("FAKE_TIMEOUT_S").ok().and_then(|v| v.parse::<f64>().ok()).unwrap_or(150.0);

    // a router for car_drive to connect to (CEV_ZENOH_ENDPOINT), so the test never touches anything else
    let endpoint = std::env::var("CEV_ZENOH_ENDPOINT").unwrap_or_else(|_| "tcp/127.0.0.1:7460".into());
    let session = zenoh::open(zenoh::Config::from_json5(&format!(r#"{{ mode: "router", listen: {{ endpoints: ["{endpoint}"] }},
        scouting: {{ multicast: {{ enabled: false }}, gossip: {{ enabled: false }} }} }}"#))?).wait()?;
    let paths = session.declare_subscriber("cev/planning/local_path").with(RingChannel::new(8)).wait()?;
    let statuses = session.declare_subscriber("cev/planning/status").with(RingChannel::new(1)).wait()?;
    let put = |key: &str, bytes: Vec<u8>| { let _ = session.put(key, bytes).wait(); };

    // world map like the car's: 100 x 100 m around the course centre
    let (cx, cy) = (((c.world.bounds.0 + c.world.bounds.2) / 2.0) as f32, ((c.world.bounds.1 + c.world.bounds.3) / 2.0) as f32);
    // (bigger than the car's 100 m if the course is: on the car, outside its map everything is unknown and the
    // safety check keeps the car parked, which is right but not what this test is for)
    let size = MAP_SIZE.max((c.world.bounds.2 - c.world.bounds.0).max(c.world.bounds.3 - c.world.bounds.1) as f32 + 20.0);
    let mut mapper = LidarMapper::new(cx - size / 2.0, cy - size / 2.0, size, size, MAP_RES,
                                      LIDAR_RANGE as f32, 360.0 / LIDAR_BEAMS as f32);
    mapper.wedge_max_gap = 0.2;
    let mut last_costmap: Vec<u8> = vec![];
    let follow = Pursuit { wheelbase: CAR.wheelbase as f32, max_steer: CAR.max_steer as f32, min_lookahead: 2.5, lookahead_time: 0.6,
                           brake: 0.6 * CAR.max_decel as f32, cusp_tol: 0.5, k_e: 2.0, k_psi: 1.5, lead_time: 0.15 };

    let (mut x, mut y, mut yaw) = c.start;
    let (mut v, mut steer) = (0.0_f64, 0.0_f64);
    let mut path: Vec<State> = vec![];
    let mut path_at_ns = 0u64;
    let mut queued: std::collections::VecDeque<(u64, Vec<State>)> = Default::default();
    let (mut seq_grid, mut seq_diff, mut seq_state, mut seq_goal) = (0u64, 0u64, 0u64, 0u64);
    let (mut paths_seen, mut paths_dropped) = (0u64, 0u64);
    let mut rng: u64 = 0x9E3779B97F4A7C15;
    let mut status = String::new();
    let mut time_ns = 0u64;
    let (mut dist, mut top_speed) = (0.0_f64, 0.0_f64);
    let wall = Instant::now();
    let mut block = 0u64;
    println!("fake_car: {course_path}, router on {endpoint}, lag {} ms, dropping {drop_pct}% of paths; starting in 3 s", lag_ns / 1_000_000);
    let result = loop {
        // --- the controls node: take new paths (some dropped, all delayed), follow the newest one that is due
        while let Ok(Some(s)) = paths.try_recv() {
            paths_seen += 1;
            rng = rng.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
            if (rng >> 33) % 100 < drop_pct { paths_dropped += 1; continue; }
            let Ok(m) = pb::Path::decode(&*s.payload().to_bytes()) else { continue };
            let pts: Vec<State> = m.points.iter().map(|p| {
                let pose = p.pose.unwrap_or_default();
                let pos = pose.position.unwrap_or_default();
                State { x: pos.x as f32, y: pos.y as f32, heading: pose.heading as f32, speed: p.speed_mps as f32, steering: p.steering_rad as f32 }
            }).collect();
            queued.push_back((time_ns + lag_ns, pts));
        }
        while queued.front().is_some_and(|q| q.0 <= time_ns) { path = queued.pop_front().unwrap().1; path_at_ns = time_ns; }
        if let Ok(Some(s)) = statuses.try_recv() {
            if let Ok(m) = pb::PlannerStatus::decode(&*s.payload().to_bytes()) { status = m.message; }
        }
        let car = State { x: x as f32, y: y as f32, heading: yaw as f32, speed: v as f32, steering: steer as f32 };
        let stale = time_ns.saturating_sub(path_at_ns) > 500_000_000 || path.len() < 2;
        let (cmd_v, cmd_s) = if stale { (0.0, steer) } else {
            let (a, b) = follow.command(&car, &path);
            (a as f64, b as f64)
        };

        // --- 50 ms of the car
        if wall.elapsed() > Duration::from_secs(3) {
            for _ in 0..4 {
                let dv = cmd_v - v;
                let lim = if dv * v < 0.0 || cmd_v == 0.0 { CAR.max_decel } else { CAR.max_accel };
                v += dv.clamp(-lim * DT, lim * DT);
                steer += (cmd_s.clamp(-CAR.max_steer, CAR.max_steer) - steer).clamp(-CAR.max_steer_rate * DT, CAR.max_steer_rate * DT);
                yaw += v * steer.tan() / CAR.wheelbase * DT;
                x += v * yaw.cos() * DT;
                y += v * yaw.sin() * DT;
                dist += v.abs() * DT;
                time_ns += (DT * 1e9) as u64;
            }
            top_speed = top_speed.max(v.abs());
        }
        block += 1;
        let (sn, cs) = yaw.sin_cos();
        // --- localisation: vehicle state every 50 ms
        let st = pb::VehicleState { header: header(&mut seq_state, time_ns + 1),
            pose: Some(pb::Pose2 { position: Some(pb::Point2 { x, y }), heading: yaw.sin().atan2(yaw.cos()) }),
            speed_mps: v, steering_rad: steer };
        put("cev/vehicle/state", st.encode_to_vec());
        // --- lidar every 100 ms into the world map; the map and its diff every second
        if block % 2 == 0 {
            let (sx, sy) = (x + CAR.sensor_x * cs, y + CAR.sensor_x * sn);
            let mut hits = vec![];
            for b in 0..LIDAR_BEAMS {
                let a = yaw + (b as f64 * 360.0 / LIDAR_BEAMS as f64 - 180.0).to_radians();
                let mut r = 0.05;
                while r < LIDAR_RANGE {
                    if c.world.hit(sx + r * a.cos(), sy + r * a.sin()) { hits.push(((sx + r * a.cos()) as f32, (sy + r * a.sin()) as f32)); break; }
                    r += 0.03;
                }
            }
            mapper.add_scan(sx as f32, sy as f32, yaw as f32, &hits);
        }
        if block % 20 == 0 {
            let data = costmap(&mapper);
            let g = &mapper.grid;
            let diffs: Vec<pb::Diff> = if last_costmap.len() == data.len() {
                data.iter().zip(&last_costmap).enumerate().filter(|(_, (n, o))| n != o)
                    .map(|(i, (n, o))| pb::Diff { mx: (i % g.width) as u32, my: (i / g.width) as u32, old: *o as u32, new: *n as u32 }).collect()
            } else { vec![] };
            let grid = pb::OccupancyGrid { header: header(&mut seq_grid, time_ns), size_x: g.width as u32, size_y: g.height as u32,
                resolution_m: g.resolution, origin_x: g.origin_x, origin_y: g.origin_y, data: data.clone().into() };
            put("cev/sensors/lidar/occupancy_grid/global", grid.encode_to_vec());
            put("cev/sensors/lidar/occupancy_grid/diff", pb::OccupancyGridDiff { header: header(&mut seq_diff, time_ns), diffs }.encode_to_vec());
            last_costmap = data;
            let goal = pb::Goal { header: header(&mut seq_goal, time_ns), tolerance_m: c.tol, use_heading: false, heading_tolerance_rad: 0.0,
                pose: Some(pb::Pose2 { position: Some(pb::Point2 { x: c.goal.0, y: c.goal.1 }), heading: 0.0 }) };
            put("cev/planning/goal", goal.encode_to_vec());
            if block % 40 == 0 {
                println!("fake_car: t={:5.1}s car ({x:6.2}, {y:6.2}) v={v:4.2} | planner: {status}", time_ns as f64 / 1e9);
            }
        }
        // --- collision (body points) / goal / timeout
        let rear = -CAR.length / 2.0 - CAR.rear_axle_x;
        let mut collided = false;
        for fx in (0..=6).map(|i| rear + CAR.length * i as f64 / 6.0) {
            for fy in (0..=4).map(|j| -CAR.width / 2.0 + CAR.width * j as f64 / 4.0) {
                if c.world.hit(x + fx * cs - fy * sn, y + fx * sn + fy * cs) { collided = true; }
            }
        }
        let to_goal = ((x - c.goal.0).powi(2) + (y - c.goal.1).powi(2)).sqrt();
        let t_s = time_ns as f64 / 1e9;
        if collided { break format!("CRASH at ({x:.2},{y:.2})"); }
        if to_goal <= c.tol && v.abs() < 0.05 { break "GOAL".to_string(); }
        if t_s > timeout_s { break format!("TIMEOUT {to_goal:.1}m from goal"); }
        // keep simulation time in step with wall time
        let target = Duration::from_nanos(time_ns) + Duration::from_secs(3);
        if let Some(wait) = target.checked_sub(wall.elapsed()) { std::thread::sleep(wait); } else if wall.elapsed() < Duration::from_secs(3) { std::thread::sleep(Duration::from_millis(50)); }
    };
    let t_s = time_ns as f64 / 1e9;
    println!("fake_car: RESULT {result} | {t_s:.1} s | avg {:.2} m/s | top {top_speed:.2} m/s | paths received {paths_seen}, dropped {paths_dropped}",
             dist / t_s.max(1e-3));
    Ok(())
}
