//! Drive the ev-sim onboarding car with the SST planner.
//!
//! One process stands in for the onboarding stack's three nodes (perception, planning, controls):
//!   sim `state` + `lidar`  →  our lidar map  →  SST planner thread  →  pure pursuit + safety check  →  `command`
//! It also publishes `map` and `path` so the simulator can draw what the planner sees and plans.
//!
//! Either launch a saved simulator run yourself (click the sim tab first, leave it stopped):
//!   cargo run --release -- --launch eval-road --course courses/road.json
//! or attach to a run the onboarding launcher started (`cargo run -- autonomous --manual-nodes` prints the id):
//!   cargo run --release -- --run <run id>

mod launch;

use cev_onboarding::shared::protocol::{self, pb, FRESH_NS};
use cev_onboarding::shared::transport::{receive, Subscription, Transport};
use cev_onboarding::shared::types::{Point2 as OPoint, Pose2 as OPose};
use sim_drive::driver::{Driver, DriverOpts, Tracker};
use sim_drive::mapping::{copy_grid, LidarMapper};
use sim_drive::profile;
use sim_drive::record::Recorder;
use sst_planner::blocked::BBox;
use sst_planner::grid::{Grid, OCCUPIED, UNKNOWN};
use sst_planner::state::State;
use std::collections::VecDeque;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::time::{Duration, Instant};

type Res<T> = Result<T, Box<dyn std::error::Error + Send + Sync>>;

/// Our connection to one run: the transport, the run's configuration (run_info) and its heartbeat.
/// (Like the onboarding library's Context, minus its 1 m/s vehicle check, so the big car works too.)
struct Session {
    transport: Transport,
    info: pb::RunInfo,
    info_sub: Subscription,
    last_info: Instant,
    interrupted: Arc<AtomicBool>,
}

impl Session {
    /// Connect and wait up to 10 s for this run's run_info.
    fn connect(run: &str, interrupted: Arc<AtomicBool>) -> Res<Self> {
        let transport = Transport::connect(run)?;
        let info_sub = transport.subscribe("run_info", 1)?;
        let deadline = Instant::now() + Duration::from_secs(10);
        let info = loop {
            if interrupted.load(Ordering::SeqCst) { return Err("interrupted while waiting for run_info".into()); }
            if let Some(info) = receive::<pb::RunInfo>(&info_sub, Duration::from_millis(100))? { break info; }
            if Instant::now() > deadline { return Err("No run_info; start a prepared run first".into()); }
        };
        protocol::check_header(&info.header, run, "map")?;
        if info.schema_hash != protocol::fingerprint() { return Err("message schema differs from the run's".into()); }
        Ok(Session { transport, info, info_sub, last_info: Instant::now(), interrupted })
    }

    /// true while the run is alive; false if interrupted; an error if the run's heartbeat stopped for 1.2 s.
    fn poll(&mut self) -> Res<bool> {
        if self.interrupted.load(Ordering::SeqCst) { return Ok(false); }
        while let Some(info) = receive::<pb::RunInfo>(&self.info_sub, Duration::ZERO)? {
            if info != self.info { return Err("run configuration changed".into()); }
            self.last_info = Instant::now();
        }
        if self.last_info.elapsed() > Duration::from_millis(1200) { return Err("Run/router lost; no automatic resume".into()); }
        Ok(true)
    }
}

/// Our grid → the onboarding `Grid` message, shrunk by `factor` in each direction so the browser has little to
/// decode (it is only for drawing). A coarse cell is blocked if any fine cell is, else unknown if any is, else free.
/// Weights: 0 free, 255 blocked, 60 unknown (draws grey).
fn grid_msg(g: &Grid, factor: usize) -> pb::Grid {
    let (w, h) = (g.width.div_ceil(factor), g.height.div_ceil(factor));
    let mut weights = vec![0u32; w * h];
    for row in 0..g.height {
        for col in 0..g.width {
            let v = match g.cells[row * g.width + col] { OCCUPIED => 255, UNKNOWN => 60, _ => 0 };
            let i = (row / factor) * w + col / factor;
            weights[i] = weights[i].max(v);
        }
    }
    pb::Grid {
        origin: Some(pb::Point2 { x: g.origin_x as f64, y: g.origin_y as f64 }),
        resolution_m: (g.resolution * factor as f32) as f64,
        width: w as u32,
        height: h as u32,
        weights,
    }
}

fn main() -> Res<()> {
    let mut args = std::env::args().skip(1);
    let mut run = None;
    let mut launch_id: Option<String> = None;
    let mut course_path: Option<String> = None;
    let mut server = "http://localhost:3000".to_string();
    let mut no_safety = false;
    let mut no_speed_opt = false;
    let mut tracker = Tracker::Mpc;
    let mut no_viz = false;
    let mut no_focus = false;
    let mut no_commit = false;
    let mut allow_reverse = false;
    let mut library: Option<f32> = None;
    let mut no_cusp = false;
    let mut cusp_override: Option<f32> = None;
    let mut delay_s = 0.08_f32; // measured in the browser sim (steering responds ~0.07 s after a command)
    let mut forward_move: Option<f32> = None;
    let mut max_speed = 10.0_f32; // big car only: cap below the manifest's 20 m/s
    let mut max_steer = 0.6_f32;  // big car only: cap below the manifest's 88 deg (see profile.rs)
    let mut no_shortcut = false;
    let mut plan_rate: Option<f32> = None; // planner steering rate as a fraction of the car's (profile default)
    while let Some(a) = args.next() {
        match a.as_str() {
            "--run" => run = args.next(),
            "--launch" => launch_id = args.next(),
            "--course" => course_path = args.next(),
            "--server" => server = args.next().unwrap_or(server),
            "--no-safety" => no_safety = true,
            "--no-speed-opt" => no_speed_opt = true,
            "--no-viz" => no_viz = true,
            "--no-focus" => no_focus = true,
            "--no-commit" => no_commit = true,
            "--allow-reverse" => allow_reverse = true,
            "--library" => library = args.next().and_then(|v| v.parse().ok()),
            "--no-cusp-penalty" => no_cusp = true,
            "--cusp-penalty" => cusp_override = args.next().and_then(|v| v.parse().ok()),
            "--tracker" => tracker = match args.next().as_deref() {
                Some("ff") => Tracker::FeedForward,
                Some("pp") => Tracker::PurePursuit,
                Some("mpc") => Tracker::Mpc,
                other => return Err(format!("--tracker mpc|ff|pp, not {other:?}").into()),
            },
            "--delay" => delay_s = args.next().and_then(|v| v.parse().ok()).unwrap_or(0.25),
            "--blooming" => forward_move = args.next().and_then(|v| v.parse().ok()),
            "--max-speed" => max_speed = args.next().and_then(|v| v.parse().ok()).unwrap_or(max_speed),
            "--no-shortcut" => no_shortcut = true,
            "--plan-steer-rate" => plan_rate = args.next().and_then(|v| v.parse().ok()),
            "--max-steer" => max_steer = args.next().and_then(|v| v.parse().ok()).unwrap_or(max_steer),
            _ => return Err(format!("unknown argument {a}; usage: sim_drive (--run <id> | --launch <saved run> --course <course.json>) [--blooming 0.15] [--no-safety] [--no-speed-opt] [--tracker mpc|ff|pp] [--delay 0.25] [--no-viz] [--max-speed 5] [--max-steer 0.6] [--plan-steer-rate 0.33] [--no-shortcut] [--no-focus] [--no-commit] [--allow-reverse] [--library 0.3] [--no-cusp-penalty] [--cusp-penalty 5]").into()),
        }
    }
    // either launch a saved run ourselves, or attach to one the onboarding launcher started
    let mut launched = match &launch_id {
        Some(id) => {
            let course = launch::Course::load(course_path.as_deref().ok_or("--launch needs --course <course.json>")?)?;
            let l = launch::launch(&server, id, &course)?;
            println!("launched saved run '{id}' as {}", l.run_id);
            Some(l)
        }
        None => None,
    };
    let run = match (&launched, run) {
        (Some(l), _) => l.run_id.clone(),
        (None, Some(r)) => r,
        (None, None) => return Err("usage: sim_drive --run <run id>  or  --launch <saved run> --course <course.json>".into()),
    };

    let interrupted = Arc::new(AtomicBool::new(false));
    let flag = interrupted.clone();
    ctrlc::set_handler(move || flag.store(true, Ordering::SeqCst))?;

    // run_info: goal, vehicle, course grid, control lease
    let mut ctx = Session::connect(&run, interrupted.clone())?;
    let info = ctx.info.clone();
    let goal_pt = info.goal.ok_or("run_info has no goal")?;
    let goal = (goal_pt.x as f32, goal_pt.y as f32);
    let spec = info.vehicle.ok_or("run_info has no vehicle")?;
    let course = info.grid.clone().ok_or("run_info has no grid")?;
    let origin = course.origin.unwrap_or_default();
    // everything car-specific (planner car model, margins, map, lidar, controller distances) comes from the profile
    let mut prof = profile::for_car(spec.length_m, max_speed, max_steer);
    if let Some(f) = plan_rate { prof.plan_steer_rate_frac = f; }
    let params = prof.params;
    let mut cfg = prof.plan;
    if let Some(f) = forward_move { cfg.forward_move = f; }
    if let Some(l) = library { cfg.library_move = l; }
    if no_focus { cfg.path_focus = 0.0; }
    if no_cusp { cfg.cusp_penalty = 0.0; cfg.reverse_penalty = 0.0; }
    if let Some(c) = cusp_override { cfg.cusp_penalty = c; }
    println!("run {run}: {} profile | goal ({:.2}, {:.2}) | car {:.2} x {:.2} m, wheelbase {:.3} m | planning with max {:.1} m/s, steer {:.0} deg, footprint 4 x r={:.3} m | frontier sampling {}",
             prof.name, goal.0, goal.1, spec.length_m, spec.width_m, params.wheelbase, params.max_speed, params.max_steer.to_degrees(),
             params.footprint_radius, if cfg.frontier_sampling { "on" } else { "off" });
    println!("blooming: library (30 moves) {:.0}%, forward move {:.0}%, arc move {:.0}% of iterations | cusp penalty {}, reversing counts x{} | path-focused sampling {:.0}%",
             100.0 * cfg.library_move, 100.0 * cfg.forward_move, 100.0 * cfg.arc_move, cfg.cusp_penalty, 1.0 + cfg.reverse_penalty, 100.0 * cfg.path_focus);

    let width_m = course.width as f32 * course.resolution_m as f32;
    let height_m = course.height as f32 * course.resolution_m as f32;
    // Our map is prof.map_margin bigger than the launcher's course area on every side. The map's edge counts as a
    // wall, and the course area (x -3.6..3.4, y -3.0..3.4) is smaller than the real walls (±4 m), so without the
    // margin the planner sees a wall that isn't there, right next to the goal.
    let mut mapper = LidarMapper::new(origin.x as f32 - prof.map_margin, origin.y as f32 - prof.map_margin,
                                      width_m + 2.0 * prof.map_margin, height_m + 2.0 * prof.map_margin,
                                      prof.map_res, prof.lidar_range, prof.lidar_step_deg);
    mapper.wedge_max_gap = prof.wedge_max_gap;
    let mut driver = Driver::new(goal, info.goal_tolerance_m as f32, prof, cfg, DriverOpts {
        no_safety, no_speed_opt, tracker, commit_mode: !no_commit, allow_reverse, delay_s,
    });
    driver.shortcut = !no_shortcut;

    let states: Subscription = ctx.transport.subscribe("state", 32)?;
    let scans: Subscription = ctx.transport.subscribe("lidar", 8)?;

    // the launcher waits for all three onboarding nodes; this process is all of them
    let mut status_seq = 0u64;
    let mut publish_status = |ctx: &mut Session, detail: &str, time_ns: u64| -> Res<()> {
        for role in ["perception", "planning", "controls"] {
            status_seq += 1;
            ctx.transport.publish(&format!("status/{role}"), &pb::NodeStatus {
                header: Some(protocol::header(&run, status_seq, time_ns, "map")),
                node: role.into(),
                ready: true,
                detail: format!("sim_drive ({detail})"),
                pid: std::process::id(),
            })?;
        }
        Ok(())
    };
    publish_status(&mut ctx, "SST planner ready", 0)?;
    // we launched it ourselves: everything is listening now, so un-pause the run
    if let Some(l) = launched.as_mut() { l.resume()?; println!("run resumed"); }

    let mut history: VecDeque<(u64, pb::Header, OPose, f64)> = VecDeque::new();
    let mut last_state_seq = 0u64;
    let mut pending_area: Option<BBox> = None;
    let mut map_changed = false;
    let mut last_map_send = Instant::now();
    let mut last_map_pub = Instant::now();
    let mut last_status = Instant::now();
    let mut last_log = Instant::now();
    let (mut cmd_seq, mut path_seq, mut map_seq) = (0u64, 0u64, 0u64);
    let mut rec = Recorder::new();
    let mut warned_empty = false;

    loop {
        match ctx.poll() {
            Ok(true) => {}
            Ok(false) => break,
            Err(e) => { println!("run over: {e}"); break; }
        }
        // --- state: keep a short history so scans can be matched to the pose at their capture time
        while let Some(u) = receive::<pb::StateUpdate>(&states, Duration::ZERO)? {
            let (h, s) = protocol::state(&u, &run)?;
            history.push_back((h.time_ns, h.clone(), s.pose, s.speed_mps));
            if history.len() > 50 { history.pop_front(); }
        }
        // --- lidar: into our map, using the pose closest in time
        while let Some(u) = receive::<pb::LidarUpdate>(&scans, Duration::ZERO)? {
            let (h, scan) = protocol::scan(&u, &run)?;
            let Some(&(_, _, pose, _)) = history.iter().min_by_key(|(t, ..)| t.abs_diff(h.time_ns)) else { continue };
            let sensor: OPose = OPose {
                position: pose.transform(scan.sensor_in_vehicle.position),
                yaw_rad: pose.yaw_rad + scan.sensor_in_vehicle.yaw_rad,
            };
            let hits: Vec<(f32, f32)> = scan.points.iter().map(|p: &OPoint| {
                let w = sensor.transform(*p);
                (w.x as f32, w.y as f32)
            }).collect();
            rec.scan(h.time_ns as f64 / 1e9, (sensor.position.x as f32, sensor.position.y as f32, sensor.yaw_rad as f32), &hits);
            let bb = mapper.add_scan(sensor.position.x as f32, sensor.position.y as f32, sensor.yaw_rad as f32, &hits);
            pending_area = sim_drive::driver::union(pending_area, bb);
            map_changed = true;
        }
        if mapper.dropped_scans == 20 && !warned_empty {
            println!("WARNING: the simulator's lidar keeps sending empty scans. The map stays unknown, so the safety check will keep the car parked. Check the lidar in the sim (see README).");
            warned_empty = true;
        }
        if map_changed && last_map_send.elapsed() > Duration::from_millis(100) {
            driver.send_map(Arc::new(copy_grid(&mapper.grid)), pending_area.take())?;
            map_changed = false;
            last_map_send = Instant::now();
        }

        // --- control: once per new state
        let Some((_, h, pose, speed)) = history.back().cloned() else { std::thread::sleep(Duration::from_millis(2)); continue };
        if h.sequence != last_state_seq {
            last_state_seq = h.sequence;
            let car = State { x: pose.position.x as f32, y: pose.position.y as f32, heading: pose.yaw_rad as f32,
                              speed: speed as f32, steering: 0.0 }; // (the driver fills in the last steering command)
            let t_s = h.time_ns as f64 / 1e9;
            let out = driver.tick(car, t_s, &mapper.grid)?;
            let (v, steer, label, plan, reached, to_goal) = (out.speed, out.steer, out.label, out.plan, out.reached, out.to_goal);
            let car = State { steering: steer, ..car };
            let ticks = driver.ticks;
            rec.tick(h.time_ns as f64 / 1e9, &car, v, steer, label, &plan.dense);

            cmd_seq += 1;
            ctx.transport.publish("command", &pb::CommandUpdate {
                header: Some(protocol::header(&run, cmd_seq, h.time_ns, "base_link")),
                source: Some(h.clone()),
                path_sequence: path_seq,
                state_sequence: h.sequence,
                valid_until_ns: h.time_ns + FRESH_NS,
                command: Some(pb::DriveCommand { speed_mps: v as f64, steering_rad: steer as f64 }),
                control_lease_id: info.control_lease_id.clone(),
            })?;

            // path for the simulator to draw: 4 times a second, every 4th point (the browser only draws it)
            if !no_viz && ticks % 5 == 0 {
            path_seq += 1;
            let points: Vec<pb::Point2> = plan.dense.iter().step_by(4).map(|s| pb::Point2 { x: s.x as f64, y: s.y as f64 }).collect();
            ctx.transport.publish("path", &pb::PathUpdate {
                header: Some(protocol::header(&run, path_seq, h.time_ns, "map")),
                source: Some(h.clone()),
                map_sequence: map_seq,
                availability: if points.len() > 1 { pb::Availability::Ready } else { pb::Availability::NoPath } as i32,
                path: Some(pb::Path { points }),
            })?;
            }

            // our lidar map for the simulator to draw: every 2 s, at 4x coarser cells (0.1 m)
            if !no_viz && last_map_pub.elapsed() > Duration::from_millis(2000) {
                map_seq += 1;
                ctx.transport.publish("map", &pb::MapUpdate {
                    header: Some(protocol::header(&run, map_seq, h.time_ns, "map")),
                    source: Some(h.clone()),
                    state: Some(pb::VehicleState {
                        pose: Some(pb::Pose2 { position: Some(pb::Point2 { x: pose.position.x, y: pose.position.y }), yaw_rad: pose.yaw_rad }),
                        speed_mps: speed,
                    }),
                    grid: Some(grid_msg(&mapper.grid, 4)),
                    availability: pb::Availability::Ready as i32,
                })?;
                last_map_pub = Instant::now();
            }
            if last_status.elapsed() > Duration::from_secs(1) {
                publish_status(&mut ctx, if reached { "goal reached" } else { "driving" }, h.time_ns)?;
                last_status = Instant::now();
            }
            if last_log.elapsed() > Duration::from_secs(1) {
                println!("t={:6.2}s car ({:5.2}, {:5.2}) v={:4.2} | cmd v={:4.2} steer={:+.2} | to goal {:.2} m | map known {:3.0}% (empty lidar scans {}) | safety: slowed {} braked {} escapes {} retreats {} of {ticks} | commits {} shortcuts {}{}",
                         h.time_ns as f64 / 1e9, car.x, car.y, speed, v, steer, to_goal, 100.0 * mapper.known_fraction(), mapper.dropped_scans,
                         driver.slow_ticks, driver.unsafe_ticks, driver.escapes, driver.retreats, driver.commits_rx, driver.shortcuts,
                         if reached { " | GOAL REACHED" } else { "" });
                last_log = Instant::now();
            }
        }
        std::thread::sleep(Duration::from_millis(2));
    }
    if let Some(l) = launched.take() { l.finish(); println!("stopped the run and released the control lease"); }
    match rec.save(&run, &mapper.grid) {
        Ok(dir) => println!("recorded this run in {}", dir.display()),
        Err(e) => println!("could not save the run recording: {e}"),
    }
    println!("run ended: {} | safety: slowed {} braked {} of {} ticks", if driver.reached { "goal reached" } else { "goal not reached" },
             driver.slow_ticks, driver.unsafe_ticks, driver.ticks);
    println!("what set the speed (share of ticks): {}", driver.speed_summary());
    Ok(())
}
