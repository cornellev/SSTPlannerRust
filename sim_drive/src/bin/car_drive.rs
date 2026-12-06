//! Drive the real car with the SST planner: the same Driver as sim_drive (planner, commitment, speed optimizer,
//! safety checks, retreat/escape), talking to the car's stack over Zenoh with the cev-interfaces messages.
//!
//!   in:  cev/sensors/lidar/occupancy_grid/global  OccupancyGrid  (the lidar stack's world map, nav2 costs, ~1 Hz)
//!        cev/vehicle/state                        VehicleState   (rear-axle pose, speed, steering)
//!        cev/planning/goal                        Goal           (or --goal x,y)
//!   out: cev/planning/local_path                  Path           (what to drive now, from the car on; every tick)
//!        cev/planning/global_path                 Path           (the whole current plan to the goal; 2 Hz)
//!        cev/planning/status                      PlannerStatus  (follow / replan / stop / done + why; every tick)
//!
//! The planner never sends actuator commands; the controls node follows local_path. When anything is missing or
//! stale (no map, no state, no goal, the state stopped coming), local_path is a single stopped point and the
//! status is STOP with the reason.
//!
//! Usage (on the car; see RUN_ON_CAR.md):
//!   cargo run --release --bin car_drive -- [--max-speed 5] [--goal 20,0] [--area x0,y0,x1,y1] [--margin 15]
//!     [--length L --width W --wheelbase B --rear-overhang R --max-steer S --max-steer-rate SR --max-accel A --max-brake D]
//! Zenoh: peer mode with the default config (like the lidar stack), or a client of CEV_ZENOH_ENDPOINT if it is set.

use cev_interfaces as pb;
use prost::Message;
use sim_drive::car::{changed_area, crop, local_path, resample, Mode, PathPt, Window};
use sim_drive::driver::{Driver, DriverOpts, Res};
use sim_drive::profile;
use sst_planner::grid::Grid;
use sst_planner::state::State;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::time::{Duration, Instant};
use zenoh::handlers::{RingChannel, RingChannelHandler};
use zenoh::pubsub::Subscriber;
use zenoh::sample::Sample;
use zenoh::Wait;

const GRID_KEY: &str = "cev/sensors/lidar/occupancy_grid/global";
const STATE_KEY: &str = "cev/vehicle/state";
const GOAL_KEY: &str = "cev/planning/goal";
const LOCAL_KEY: &str = "cev/planning/local_path";
const GLOBAL_KEY: &str = "cev/planning/global_path";
const STATUS_KEY: &str = "cev/planning/status";
/// Stop if the car's state is older than this (s of wall time since it arrived).
const STATE_STALE_S: f32 = 0.5;
/// Stop if the map hasn't come for this long (it normally comes every second).
const MAP_STALE_S: f32 = 5.0;
/// Published path point spacing (m).
const PATH_SPACING: f32 = 0.05;

type Sub = Subscriber<RingChannelHandler<Sample>>;

fn latest<M: Message + Default>(sub: &Sub) -> Option<M> {
    let mut last = None;
    while let Ok(Some(s)) = sub.try_recv() {
        match M::decode(&*s.payload().to_bytes()) {
            Ok(m) => last = Some(m),
            Err(e) => eprintln!("car_drive: dropping a malformed message on {}: {e}", s.key_expr()),
        }
    }
    last
}

fn parse_pair(s: &str) -> Option<(f32, f32)> {
    let (a, b) = s.split_once(',')?;
    Some((a.trim().parse().ok()?, b.trim().parse().ok()?))
}

struct Out<'a> { session: &'a zenoh::Session, seq: u64 }

impl Out<'_> {
    fn header(&mut self, stamp_ns: u64) -> Option<pb::Header> {
        self.seq += 1;
        Some(pb::Header { stamp_ns, frame_id: "world".into(), seq: self.seq })
    }
    fn put<M: Message>(&self, key: &str, m: &M) {
        if let Err(e) = self.session.put(key, m.encode_to_vec())
            .encoding(zenoh::bytes::Encoding::APPLICATION_PROTOBUF)
            .congestion_control(zenoh::qos::CongestionControl::Drop)
            .wait() {
            eprintln!("car_drive: publish {key}: {e}");
        }
    }
    fn path(&mut self, key: &str, pts: &[PathPt], reaches_goal: bool, cost: f32, stamp_ns: u64) {
        let points = pts.iter().map(|p| pb::PathPoint {
            pose: Some(pb::Pose2 { position: Some(pb::Point2 { x: p.x as f64, y: p.y as f64 }), heading: p.heading as f64 }),
            speed_mps: p.speed as f64, steering_rad: p.steering as f64, time_s: p.time_s as f64,
        }).collect();
        let m = pb::Path { header: self.header(stamp_ns), points, reaches_goal, cost: cost as f64 };
        self.put(key, &m);
    }
    fn status(&mut self, mode: Mode, message: &str, stamp_ns: u64) {
        let mode = match mode { Mode::Follow => pb::DriverMode::Follow, Mode::Replan => pb::DriverMode::Replan,
                                Mode::Stop => pb::DriverMode::Stop, Mode::Done => pb::DriverMode::Done };
        let m = pb::PlannerStatus { header: self.header(stamp_ns), mode: mode as i32, message: message.into() };
        self.put(STATUS_KEY, &m);
    }
}

fn now_ns() -> u64 {
    std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map(|d| d.as_nanos() as u64).unwrap_or(0)
}

fn main() -> Res<()> {
    let mut args = std::env::args().skip(1);
    let mut max_speed = 5.0_f32;
    let mut max_steer = 0.6_f32;
    let mut goal_arg: Option<(f32, f32)> = None;
    let mut goal_tol_arg = 1.0_f32;
    let mut area_arg: Option<Window> = None;
    let mut margin = 15.0_f32;
    let mut opts = DriverOpts::default();
    opts.delay_s = 0.15; // unknown on the car until measured: between the browser sim (0.07) and laggy setups (0.25)
    let mut car_spec = profile::CarSpec::default();
    while let Some(a) = args.next() {
        let mut num = |d: f32| args.next().and_then(|v| v.parse().ok()).unwrap_or(d);
        match a.as_str() {
            "--max-speed" => max_speed = num(max_speed),
            "--max-steer" => max_steer = num(max_steer),
            "--goal-tol" => goal_tol_arg = num(goal_tol_arg),
            "--margin" => margin = num(margin),
            "--delay" => opts.delay_s = num(opts.delay_s),
            "--length" => car_spec.length = Some(num(0.0)),
            "--width" => car_spec.width = Some(num(0.0)),
            "--wheelbase" => car_spec.wheelbase = Some(num(0.0)),
            "--rear-overhang" => car_spec.rear_overhang = Some(num(0.0)),
            "--max-steer-rate" => car_spec.max_steer_rate = Some(num(0.0)),
            "--max-accel" => car_spec.max_accel = Some(num(0.0)),
            "--max-brake" => car_spec.max_brake = Some(num(0.0)),
            "--goal" => goal_arg = args.next().as_deref().and_then(parse_pair),
            "--area" => {
                let v: Vec<f32> = args.next().unwrap_or_default().split(',').filter_map(|s| s.trim().parse().ok()).collect();
                if v.len() != 4 { return Err("--area x0,y0,x1,y1".into()); }
                area_arg = Some(Window { x0: v[0], y0: v[1], x1: v[2], y1: v[3] });
            }
            _ => return Err(format!("unknown argument {a}; usage: car_drive [--max-speed 5] [--max-steer 0.6] [--goal x,y] [--goal-tol 1.0] [--area x0,y0,x1,y1] [--margin 15] [--delay 0.15] | the car (defaults: the sim big car): [--length 2.69] [--width 1.24] [--wheelbase 1.245] [--rear-overhang 0.6] [--max-steer 0.6] [--max-steer-rate 1.5] [--max-accel 3.5] [--max-brake 6.0]").into()),
        }
    }
    if max_speed > 5.0 { println!("WARNING: --max-speed {max_speed} is above the 5 m/s agreed for the first outings"); }
    for (name, v) in [("--length", car_spec.length), ("--width", car_spec.width), ("--wheelbase", car_spec.wheelbase),
                      ("--rear-overhang", car_spec.rear_overhang), ("--max-steer-rate", car_spec.max_steer_rate),
                      ("--max-accel", car_spec.max_accel), ("--max-brake", car_spec.max_brake)] {
        if v.is_some_and(|x| !(x > 0.0)) { return Err(format!("{name} must be a positive number").into()); }
    }
    let car_prof = profile::with_car(profile::big_car(max_speed, max_steer), &car_spec);
    {
        let p = &car_prof.params;
        let (back, front) = (p.footprint_offsets[0] - (p.footprint_offsets[1] - p.footprint_offsets[0]) / 2.0,
                             p.footprint_offsets[3] + (p.footprint_offsets[1] - p.footprint_offsets[0]) / 2.0);
        println!("car_drive: car body {:.2} m behind to {:.2} m ahead of the rear axle, footprint 4 circles r={:.2} m | wheelbase {:.3} m | steer {:.0} deg at {:.2} rad/s | accel {:.1} m/s², brake {:.1} m/s² | delay {:.2} s{}",
                 -back, front, p.footprint_radius, p.wheelbase, p.max_steer.to_degrees(), p.max_steer_rate, p.max_accel, p.max_brake, opts.delay_s,
                 if [car_spec.length, car_spec.width, car_spec.wheelbase, car_spec.max_brake].iter().any(|v| v.is_none()) { "  (some values are still the SIM car's: pass the real ones)" } else { "" });
    }

    let stop = Arc::new(AtomicBool::new(false));
    { let s = stop.clone(); ctrlc::set_handler(move || s.store(true, Ordering::SeqCst))?; }

    let config = match std::env::var("CEV_ZENOH_ENDPOINT") {
        Ok(ep) => zenoh::Config::from_json5(&format!(r#"{{ mode: "client", connect: {{ endpoints: ["{ep}"] }},
            scouting: {{ multicast: {{ enabled: false }}, gossip: {{ enabled: false }} }} }}"#))?,
        Err(_) => zenoh::Config::default(),
    };
    let session = zenoh::open(config).wait()?;
    let grid_sub: Sub = session.declare_subscriber(GRID_KEY).with(RingChannel::new(1)).wait()?;
    let state_sub: Sub = session.declare_subscriber(STATE_KEY).with(RingChannel::new(4)).wait()?;
    let goal_sub: Sub = session.declare_subscriber(GOAL_KEY).with(RingChannel::new(1)).wait()?;
    let mut out = Out { session: &session, seq: 0 };
    println!("car_drive: listening on {GRID_KEY}, {STATE_KEY}, {GOAL_KEY}; publishing {LOCAL_KEY}, {GLOBAL_KEY}, {STATUS_KEY} | max {max_speed} m/s");

    // the latest of everything
    let mut costmap: Option<pb::OccupancyGrid> = None;
    let mut costmap_at = Instant::now();
    let mut new_costmap = false;
    let mut state: Option<(State, u64, Instant)> = None; // (car, stamp ns, arrival)
    let mut last_state_stamp = 0u64;
    let mut goal: Option<((f32, f32), f32)> = goal_arg.map(|g| (g, goal_tol_arg));
    // what drives: one Driver per goal, with its planning window and map
    let mut driver: Option<Driver> = None;
    let mut window: Option<Window> = None;
    let mut grid: Option<Grid> = None;
    let mut last_log = Instant::now();
    let mut last_global = Instant::now();
    let mut last_wait_msg = String::new();

    while !stop.load(Ordering::SeqCst) {
        if let Some(m) = latest::<pb::OccupancyGrid>(&grid_sub) { costmap = Some(m); costmap_at = Instant::now(); new_costmap = true; }
        if let Some(m) = latest::<pb::VehicleState>(&state_sub) {
            if let Some(pos) = m.pose.and_then(|p| p.position.map(|q| (q, p.heading))) {
                let car = State { x: pos.0.x as f32, y: pos.0.y as f32, heading: pos.1 as f32, speed: m.speed_mps as f32, steering: m.steering_rad as f32 };
                let stamp = m.header.map(|h| h.stamp_ns).filter(|&s| s > 0).unwrap_or_else(now_ns);
                state = Some((car, stamp, Instant::now()));
            }
        }
        if let Some(m) = latest::<pb::Goal>(&goal_sub) {
            if let Some(p) = m.pose.and_then(|p| p.position) {
                let g = ((p.x as f32, p.y as f32), if m.tolerance_m > 0.0 { m.tolerance_m as f32 } else { goal_tol_arg });
                if goal.is_none_or(|(old, _)| ((old.0 - g.0 .0).powi(2) + (old.1 - g.0 .1).powi(2)).sqrt() > 0.3) {
                    println!("car_drive: goal ({:.2}, {:.2}), tolerance {:.2} m{}", g.0 .0, g.0 .1, g.1,
                             if m.use_heading { " (heading ignored: the planner only plans to a position)" } else { "" });
                    goal = Some(g);
                    driver = None; // a new Driver plans to the new goal
                }
            }
        }

        // anything missing or stale: hold the car with a stopped path and say why
        let fresh_state = state.filter(|(_, _, at)| at.elapsed().as_secs_f32() < STATE_STALE_S);
        let why_not = if state.is_none() { Some("waiting for cev/vehicle/state".to_string()) }
            else if fresh_state.is_none() { Some(format!("cev/vehicle/state is stale (> {STATE_STALE_S} s): stopping")) }
            else if costmap.is_none() { Some("waiting for the global occupancy grid".to_string()) }
            else if costmap_at.elapsed().as_secs_f32() > MAP_STALE_S { Some(format!("occupancy grid is stale (> {MAP_STALE_S} s): stopping")) }
            else if goal.is_none() { Some("waiting for cev/planning/goal".to_string()) }
            else { None };
        if let Some(why) = why_not {
            if let Some((car, ..)) = state {
                if last_wait_msg != why || last_log.elapsed() > Duration::from_secs(2) {
                    let pts = resample(&[State { speed: 0.0, ..car }], PATH_SPACING, 0.2);
                    out.path(LOCAL_KEY, &pts, false, 0.0, now_ns());
                    out.status(Mode::Stop, &why, now_ns());
                }
            }
            if last_wait_msg != why || last_log.elapsed() > Duration::from_secs(2) {
                println!("car_drive: {why}");
                last_wait_msg = why;
                last_log = Instant::now();
            }
            std::thread::sleep(Duration::from_millis(10));
            continue;
        }
        last_wait_msg.clear();
        let (car, stamp, _) = fresh_state.unwrap();
        let ((gx, gy), gtol) = goal.unwrap();

        // a Driver for this goal, planning inside a window around the car and the goal
        if driver.is_none() {
            let cm = costmap.as_ref().unwrap();
            let win = area_arg.unwrap_or_else(|| Window::around((car.x, car.y), (gx, gy), margin));
            let prof = profile::with_map_res(car_prof, cm.resolution_m);
            println!("car_drive: planning from ({:.2}, {:.2}) to ({gx:.2}, {gy:.2}) inside x {:.1}..{:.1}, y {:.1}..{:.1} | map cells {:.2} m",
                     car.x, car.y, win.x0, win.x1, win.y0, win.y1, cm.resolution_m);
            if !win.contains(gx, gy) || !win.contains(car.x, car.y) { println!("WARNING: the car or the goal is outside --area"); }
            driver = Some(Driver::new((gx, gy), gtol, prof, prof.plan, opts));
            window = Some(win);
            grid = None;
            new_costmap = true;
        }
        let d = driver.as_mut().unwrap();
        // the map: crop the newest costmap to the window; tell the planner where it changed
        if new_costmap {
            new_costmap = false;
            let cm = costmap.as_ref().unwrap();
            match crop(&cm.data, cm.size_x as usize, cm.size_y as usize, cm.resolution_m, cm.origin_x, cm.origin_y, window.as_ref().unwrap()) {
                Some(g) => {
                    let area = match &grid { Some(old) => changed_area(old, &g), None => None };
                    if grid.is_none() || area.is_some() {
                        d.send_map(Arc::new(sim_drive::mapping::copy_grid(&g)), area)?;
                    }
                    grid = Some(g);
                }
                None => eprintln!("car_drive: malformed occupancy grid ({} x {}, {} bytes)", cm.size_x, cm.size_y, cm.data.len()),
            }
        }
        let Some(g) = grid.as_ref() else { std::thread::sleep(Duration::from_millis(10)); continue; };

        // one tick per new state
        if stamp == last_state_stamp { std::thread::sleep(Duration::from_millis(2)); continue; }
        last_state_stamp = stamp;
        let t = d.tick(car, stamp as f64 / 1e9, g)?;
        let (pts, mode, msg) = local_path(&t, &car, &d.prof.params, PATH_SPACING);
        out.path(LOCAL_KEY, &pts, t.plan.to_goal, t.plan.cost, stamp);
        out.status(mode, &msg, stamp);
        if last_global.elapsed() > Duration::from_millis(500) {
            let pts = resample(&t.plan.dense, PATH_SPACING, 0.2);
            out.path(GLOBAL_KEY, &pts, t.plan.to_goal, t.plan.cost, stamp);
            last_global = Instant::now();
        }
        if last_log.elapsed() > Duration::from_secs(1) {
            println!("car ({:6.2}, {:6.2}) v={:4.2} | path speed now {:4.2} | {} | {msg} | to goal {:.1} m | slowed {} braked {} retreats {} escapes {} of {} ticks",
                     car.x, car.y, car.speed, pts.first().map_or(0.0, |p| p.speed), t.label, t.to_goal,
                     d.slow_ticks, d.unsafe_ticks, d.retreats, d.escapes, d.ticks);
            last_log = Instant::now();
        }
    }
    // stopping: one last stopped path so the controller doesn't keep driving the old one
    if let Some((car, ..)) = state {
        out.path(LOCAL_KEY, &resample(&[State { speed: 0.0, ..car }], PATH_SPACING, 0.2), false, 0.0, now_ns());
        out.status(Mode::Stop, "car_drive stopped", now_ns());
    }
    if let Some(d) = &driver { println!("what set the speed (share of ticks): {}", d.speed_summary()); }
    Ok(())
}
