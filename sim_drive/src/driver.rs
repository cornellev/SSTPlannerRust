//! The driving logic shared by `sim_drive` (ev-sim) and `car_drive` (the real car): the SST planner thread,
//! commitment, the speed optimizer, the safety checks, steering (MPC), and the stuck rules (retreat, escape, reset).
//!
//! It knows nothing about Zenoh or message formats. Each program feeds it:
//!   * the map (`send_map`), whenever it changed, at most ~10 times a second
//!   * the car's state (`tick`), once per new state; `tick` returns what to drive.
//!
//! (This is the code that used to sit in sim_drive's main loop, moved here unchanged so both programs share one copy.)

use crate::planning::{best_plan, densify, follow_car, make_planner, Follow, Plan, PlanConfig};
use crate::profile::Profile;
use crate::pursuit::Pursuit;
use crate::retreat::Breadcrumbs;
use rand::rngs::StdRng;
use rand::{RngExt, SeedableRng};
use sst_planner::blocked::BBox;
use sst_planner::delay::CommandHistory;
use sst_planner::dynamics::max_steer_at_speed;
use sst_planner::grid::{Grid, OCCUPIED};
use sst_planner::mpc::{self, MpcConfig};
use sst_planner::params::VehicleParams;
use sst_planner::propogate::Control;
use sst_planner::safety::{car_disc_radius, clearance, command_safe, escape_command, safe_speed_factor, safety_field, SPEED_FACTORS};
use sst_planner::speed::{binding_limits, free_along_path, speed_profile, Limit};
use sst_planner::state::State;
use std::collections::BTreeMap;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc;
use std::sync::{Arc, Mutex};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

pub type Res<T> = Result<T, Box<dyn std::error::Error + Send + Sync>>;

/// Commitment: the planner's root runs about COMMIT_S ahead of the car. When the car gets within COMMIT_LEAD_S of the
/// end of its committed path, the next COMMIT_S of the best path from the root is committed. At the start (and after
/// a retreat or reset) the car waits PLAN_FIRST_S / PLAN_AGAIN_S while SST plans before the first commit.
pub const COMMIT_S: f32 = 2.0;
pub const COMMIT_LEAD_S: f32 = 0.8;
pub const PLAN_FIRST_S: f32 = 2.0;
pub const PLAN_AGAIN_S: f32 = 1.0;
/// The safety check looks at points along the path over the next second (and the first one past it).
pub const SAFETY_HORIZON_S: f32 = 1.0;
/// Spacing of the safety check's points along the path (s of plan time).
pub const SAFETY_POINT_S: f32 = 0.2;
/// The speed profile plans braking at this fraction of max deceleration (the safety check assumes 0.8),
/// so a profile that is on schedule never trips the safety check.
pub const PROFILE_BRAKE: f32 = 0.5;
/// How far ahead the command check simulates the actual command. Longer than the command lag
/// (commands can take a few hundred ms to apply), so drift from late commands is caught.
pub const COMMAND_CHECK_S: f32 = 0.6;
/// The safety check's margin grows with speed by this much per m/s (s): at speed, a late command (lag jitter beyond
/// the expected delay) lets the car drift further before a brake takes effect. 0.1 m at rest, +0.15 m at 5 m/s.
pub const SAFETY_MARGIN_PER_MPS: f32 = 0.03;

/// Messages to the planner thread.
enum ToPlanner {
    Map(Arc<Grid>, Option<BBox>),
    Car(State),
    /// The car has been stuck: start a fresh tree from where it is.
    Reset(State),
    /// The car is backing up to this (clear) spot: start a fresh tree there, and leave it alone until the car arrives.
    RetreatTo(State),
    /// Commitment: cut the first `secs` of the best path from the root, send it back (tagged with `gen`), and reroot
    /// the tree at the end of that chunk.
    Commit(f32, u64),
}

/// How far the distance fields measure (m). Must be more than the clearance a footprint circle needs
/// (radius + margin), or every pose looks blocked; +1 m so the speed optimizer and margins see some room.
pub fn distance_cap(p: &VehicleParams) -> f32 {
    p.footprint_radius + p.safety_margin + 1.0
}

/// Does driving (`speed`, `steer`) from `car` for `t` seconds (within the car's limits) keep the gap to obstacles
/// from shrinking? (5 mm of wobble allowed, none when already within 1 cm.) For a car stopped inside the margin.
pub fn command_keeps_gap(car: &State, speed: f32, steer: f32, t: f32, sdf: &sst_planner::grid::DistanceField, p: &VehicleParams) -> bool {
    let c0 = clearance(sdf, p, car);
    let allowed = if c0 < 0.01 { c0 } else { c0 - 0.005 };
    let mut s = *car;
    for _ in 0..(t / p.plan_dt).ceil() as usize {
        let accel = ((speed - s.speed) / p.plan_dt).clamp(-p.max_brake, p.max_accel);
        let rate = ((steer - s.steering) / p.plan_dt).clamp(-p.max_steer_rate, p.max_steer_rate);
        s = sst_planner::propogate::step(&s, accel, rate, p);
        if clearance(sdf, p, &s) < allowed { return false; }
    }
    true
}

/// A straight reversing path from `car` (same heading) of up to `back` metres that stays clear on `sdf`
/// (a safety field), trying shorter ones down to 1 m. Same shape as `Breadcrumbs::retreat_path`: (path, target).
pub fn straight_back(car: &State, back: f32, sdf: &sst_planner::grid::DistanceField, p: &VehicleParams, speed: f32) -> Option<(Vec<State>, State)> {
    let (sn, cs) = car.heading.sin_cos();
    let at = |d: f32| State { x: car.x - d * cs, y: car.y - d * sn, heading: car.heading, speed: -speed, steering: 0.0 };
    let mut d = back;
    while d >= 1.0 {
        let n = (d / 0.1).ceil() as usize;
        let path: Vec<State> = (0..=n).map(|k| at(d * k as f32 / n as f32)).collect();
        if path.iter().skip(1).all(|s| sdf.pose_clear(p, s.x, s.y, s.heading).is_some()) {
            let target = State { speed: 0.0, ..at(d) };
            return Some((path, target));
        }
        d *= 0.5;
    }
    None
}

pub fn union(a: Option<BBox>, b: Option<BBox>) -> Option<BBox> {
    match (a, b) {
        (None, x) | (x, None) => x,
        (Some(a), Some(b)) => Some(BBox { x0: a.x0.min(b.x0), y0: a.y0.min(b.y0), x1: a.x1.max(b.x1), y1: a.y1.max(b.y1) }),
    }
}

fn planner_thread(rx: mpsc::Receiver<ToPlanner>, out: Arc<Mutex<Option<Plan>>>, goal: (f32, f32),
                  params: VehicleParams, cfg: PlanConfig, stop: Arc<AtomicBool>,
                  commit_mode: bool, chunk_tx: mpsc::Sender<(u64, Vec<State>)>) {
    let sdf_cap = distance_cap(&params);
    let mut rng = StdRng::seed_from_u64(1);
    let mut grid: Option<Arc<Grid>> = None;
    let mut area: Option<BBox> = None;
    let mut map_dirty = false;
    let mut car: Option<State> = None;
    let mut sdf = None;
    let mut planner = None;
    let mut plan = Plan::default();
    let mut last_log = Instant::now();
    let (mut reroots, mut resets, mut deleted) = (0usize, 0usize, 0usize);
    let mut anchor: Option<State> = None; // set while the car backs up to a retreat spot
    let mut commits = 0usize;
    let mut iters = 0u64;                 // SST iterations since the last log line
    let (mut busy_map, mut busy_grow) = (Duration::ZERO, Duration::ZERO); // where the planner thread's time goes
    while !stop.load(Ordering::SeqCst) {
        // drain everything that arrived
        loop {
            match rx.try_recv() {
                Ok(ToPlanner::Map(g, bb)) => { grid = Some(g); area = union(area, bb); map_dirty = true; }
                Ok(ToPlanner::Car(s)) => car = Some(s),
                Ok(ToPlanner::Reset(s)) => {
                    car = Some(s);
                    if let Some(field) = sdf.as_ref() {
                        planner = Some(make_planner(s, goal, params, field, &cfg));
                        plan = Plan::default();
                        resets += 1;
                        println!("planner: car stuck, fresh tree from ({:.2}, {:.2})", s.x, s.y);
                    }
                }
                Ok(ToPlanner::RetreatTo(s)) => {
                    if let Some(field) = sdf.as_ref() {
                        planner = Some(make_planner(s, goal, params, field, &cfg));
                        plan = Plan::default();
                        anchor = Some(s);
                        resets += 1;
                        println!("planner: car backing up; planning again from ({:.2}, {:.2})", s.x, s.y);
                    }
                }
                Ok(ToPlanner::Commit(secs, gen)) => {
                    let mut chunk = vec![];
                    if let Some(pl) = planner.as_mut() {
                        let p = best_plan(pl, 4);
                        let root_t = pl.tree.nodes[0].time;
                        // the first node at least `secs` of plan time after the root (or the path's end if it is shorter)
                        let k = p.nodes.iter().position(|&i| pl.tree.nodes[i].time - root_t >= secs)
                            .or(if p.nodes.len() > 1 { Some(p.nodes.len() - 1) } else { None });
                        if let Some(k) = k.filter(|&k| k > 0) {
                            let ctrls: Vec<Control> = p.controls[..k].to_vec(); // controls[j] drives into nodes[j + 1]
                            chunk = densify(&pl.tree.nodes[0].state, &ctrls, &pl.params, 4);
                            let signs: Vec<f32> = chunk.iter().map(|s| s.speed).filter(|v| v.abs() > 0.05).map(f32::signum).collect();
                            let flips = signs.windows(2).filter(|w| w[0] != w[1]).count();
                            println!("commit: {:.1} s from a {} path ({} nodes in tree){}", pl.tree.nodes[p.nodes[k]].time - root_t,
                                     if p.to_goal { "GOAL" } else { "FRONTIER" }, pl.tree.len(),
                                     if flips > 0 { format!(" -- contains {flips} forward/reverse switch(es)") } else { String::new() });
                            pl.reroot(p.nodes[k]);
                            plan = best_plan(pl, 4);
                            *out.lock().unwrap() = Some(plan.clone());
                            commits += 1;
                        }
                    }
                    let _ = chunk_tx.send((gen, chunk));
                }
                Err(mpsc::TryRecvError::Empty) => break,
                Err(mpsc::TryRecvError::Disconnected) => return,
            }
        }
        let (Some(g), Some(c)) = (grid.as_ref(), car) else { std::thread::sleep(Duration::from_millis(10)); continue; };
        let t_map = Instant::now();
        if map_dirty || sdf.is_none() {
            // planner rule: only lethal cells are obstacles, unknown is free
            sdf = Some(g.to_distance_field(OCCUPIED, sdf_cap, true));
            map_dirty = false;
        }
        let field = sdf.as_ref().unwrap();
        let pl = planner.get_or_insert_with(|| make_planner(c, goal, params, field, &cfg));
        if area.is_some() {
            deleted += pl.invalidate(field, area.as_ref());
            area = None;
            pl.swap_goal_grid(sst_planner::grid_goal::GoalGrid::new(field, goal, cfg.goal_grid_res, cfg.goal_grid_inflation));
            plan = best_plan(pl, 4);
        }
        busy_map += t_map.elapsed();
        // while the car backs up to the retreat spot, the tree is rooted there: don't chase the car until it arrives
        if let Some(a) = anchor {
            if ((c.x - a.x).powi(2) + (c.y - a.y).powi(2)).sqrt() < 2.0 * cfg.reroot_dist { anchor = None; }
        }
        // in commitment mode the root is ahead of the car on purpose and only moves on Commit
        if anchor.is_none() && !commit_mode {
            match follow_car(pl, &plan, &c, field, goal, &cfg, 12) {
                Follow::Rerooted => reroots += 1,
                Follow::Reset => resets += 1,
                Follow::Nothing => {}
            }
        }
        // grow the tree for ~20 ms, then publish the best path
        let t = Instant::now();
        while t.elapsed() < Duration::from_millis(20) {
            // path-focused sampling: once a goal path exists, most batches sample around it so it keeps improving
            if plan.to_goal && !plan.node_states.is_empty() && rng.random::<f32>() < cfg.path_focus {
                let s = plan.node_states[rng.random_range(0..plan.node_states.len())];
                pl.focus((s.x, s.y), cfg.path_focus_radius);
            } else {
                pl.sample_whole_map();
            }
            for _ in 0..50 { pl.iterate(field, &mut rng); }
            iters += 50;
        }
        busy_grow += t.elapsed();
        plan = best_plan(pl, 4);
        *out.lock().unwrap() = Some(plan.clone());
        if last_log.elapsed() > Duration::from_secs(1) {
            println!("planner: tree {} nodes | path {} nodes{} cost {:.1} direction changes {} | reroots {reroots} resets {resets} commits {commits} deleted {deleted}",
                     plan.tree_size, plan.nodes.len(), if plan.to_goal { " to the GOAL" } else { " to the frontier" },
                     plan.cost, plan.direction_changes);
            let total = (busy_map + busy_grow).as_secs_f32().max(1e-3);
            println!("planner time: {} SST iterations/s | {:.0}% on map updates (distance field, invalidate, goal grid), {:.0}% growing",
                     iters, 100.0 * busy_map.as_secs_f32() / total, 100.0 * busy_grow.as_secs_f32() / total);
            iters = 0; busy_map = Duration::ZERO; busy_grow = Duration::ZERO;
            last_log = Instant::now();
        }
    }
}

/// How the steering is computed from the path.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Tracker {
    /// Least-squares MPC on the path (the default).
    Mpc,
    /// The plan's own steering (feed-forward) plus offset/heading correction (Pursuit::command).
    FeedForward,
    /// Classic pure pursuit towards a point PP_LOOKAHEAD_S of driving ahead on the path (min_lookahead at least).
    PurePursuit,
}

/// Pure pursuit look-ahead: this many seconds of driving at the current speed.
pub const PP_LOOKAHEAD_S: f32 = 0.8;

/// Switches for experiments (all false/default = the normal driver).
#[derive(Debug, Clone, Copy)]
pub struct DriverOpts {
    pub no_safety: bool,
    pub no_speed_opt: bool,
    pub tracker: Tracker,
    pub commit_mode: bool,
    /// Let the planner plan reversing (off: forward only; the retreat does the reversing).
    pub allow_reverse: bool,
    /// Expected delay from a command (or path) to the car acting on it (s).
    pub delay_s: f32,
}

impl Default for DriverOpts {
    fn default() -> Self {
        DriverOpts { no_safety: false, no_speed_opt: false, tracker: Tracker::Mpc, commit_mode: true, allow_reverse: false, delay_s: 0.25 }
    }
}

/// What `tick` decided.
pub struct TickOut {
    /// The command: speed (m/s, negative = reverse, 0 = brake) and steering (rad).
    pub speed: f32,
    pub steer: f32,
    /// What the safety and stuck rules did: "ok", "slow", "brake", "retreat", "escape".
    pub label: &'static str,
    /// The safety rules' speed factor: the command's speed divided by the speed the path asked for (1 = untouched,
    /// 0 = brake). Only meaningful for "ok"/"slow"/"brake".
    pub safety_factor: f32,
    /// The path being followed (the planner's committed path + continuation, or the retreat path), with the speed
    /// optimizer's speeds.
    pub path: Vec<State>,
    /// The planner's current plan (its `dense` is the path above unless retreating).
    pub plan: Plan,
    pub reached: bool,
    pub to_goal: f32,
}

pub struct Driver {
    pub goal: (f32, f32),
    pub goal_tol: f32,
    pub prof: Profile,
    pub opts: DriverOpts,
    cfg: PlanConfig,
    pursuit: Pursuit,
    mpc_cfg: MpcConfig,
    disc: f32,
    sdf_cap: f32,
    brake: f32,
    tx: mpsc::Sender<ToPlanner>,
    chunk_rx: mpsc::Receiver<(u64, Vec<State>)>,
    shared_plan: Arc<Mutex<Option<Plan>>>,
    stop: Arc<AtomicBool>,
    planner: Option<JoinHandle<()>>,
    sent_cmds: CommandHistory,
    steer_cmd: f32,
    // counters (for logs)
    pub ticks: u64,
    pub unsafe_ticks: u64,
    pub slow_ticks: u64,
    pub escapes: u32,
    pub retreats: u32,
    pub commits_rx: u32,
    pub reached: bool,
    pub limit_counts: BTreeMap<String, u32>,
    // stuck rules
    stuck_since: Option<Instant>,
    brake_since: Option<Instant>,
    escape: Option<(f32, f32, Instant)>,
    crumbs: Breadcrumbs,
    retreat: Option<(Vec<State>, State, Instant)>,
    no_tree_since: Option<Instant>,
    no_route_since: Option<Instant>,
    /// Where the last retreat started, and how many retreats in a row started near there.
    last_retreat_from: Option<(f32, f32)>,
    retreat_streak: u32,
    // commitment
    committed: Vec<State>,
    awaiting_chunk: bool,
    chunk_gen: u64,
    plan_until: Option<Instant>, // the car waits (planning) until then; set at start and after resets
    /// Re-check the committed path when the map changes (the planner's own rule: lethal cells only, planner margin).
    pub recheck_commit: bool,
    pub recommits: u32,
    /// Straighten curvy stretches of the followed path (see shortcut.rs).
    pub shortcut: bool,
    pub shortcuts: u32,
    /// See SAFETY_MARGIN_PER_MPS (0 = fixed margin, the old behaviour).
    pub margin_per_mps: f32,
    last_recommit: Option<(f32, f32, Instant)>,
    new_map: Option<Arc<Grid>>,
}

impl Driver {
    /// Start the planner thread. `cfg` is usually `prof.plan` with any command-line overrides.
    pub fn new(goal: (f32, f32), goal_tol: f32, prof: Profile, cfg: PlanConfig, opts: DriverOpts) -> Driver {
        let params = prof.params;
        let pursuit = Pursuit {
            wheelbase: params.wheelbase,
            max_steer: params.max_steer,
            min_lookahead: prof.min_lookahead,
            lookahead_time: 0.6,
            brake: 0.6 * params.max_brake,
            cusp_tol: prof.cusp_tol,
            k_e: 2.0,
            k_psi: 1.5,
            lead_time: 0.15,
        };
        let (tx, rx) = mpsc::channel();
        let (chunk_tx, chunk_rx) = mpsc::channel::<(u64, Vec<State>)>();
        let shared_plan: Arc<Mutex<Option<Plan>>> = Arc::new(Mutex::new(None));
        let stop = Arc::new(AtomicBool::new(false));
        let planner = {
            let (out, stop) = (shared_plan.clone(), stop.clone());
            // The planner plans FORWARD ONLY (its car model can't reverse), so its paths can't contain reverse-and-go
            // shuffles. Real reversing is done by the retreat (backing up along our own track) when the car is stuck.
            let mut plan_params = params;
            if !opts.allow_reverse { plan_params.max_reverse = 0.0; }
            plan_params.max_steer *= prof.plan_steer_frac;
            // ...and the same fraction of the lateral-acceleration limit, which is what caps steering at speed
            // (0.18 rad at 4.5 m/s for the big car). With the full limit, every fast curve needs all the steering the
            // controller may use, so nothing is left to correct drift with (seen in the browser sim: steering pinned
            // at the limit while the car slid 0.7 m wide on a curve).
            plan_params.max_lat_accel *= prof.plan_steer_frac;
            plan_params.max_steer_rate *= prof.plan_steer_rate_frac;
            let commit_mode = opts.commit_mode;
            std::thread::spawn(move || planner_thread(rx, out, goal, plan_params, cfg, stop, commit_mode, chunk_tx))
        };
        Driver {
            goal, goal_tol, prof, opts, cfg, pursuit,
            mpc_cfg: MpcConfig::default(),
            disc: car_disc_radius(&params, prof.disc_extra),
            sdf_cap: distance_cap(&params),
            brake: 0.8 * params.max_brake,
            tx, chunk_rx, shared_plan, stop, planner: Some(planner),
            sent_cmds: CommandHistory::new(),
            steer_cmd: 0.0,
            ticks: 0, unsafe_ticks: 0, slow_ticks: 0, escapes: 0, retreats: 0, commits_rx: 0, reached: false,
            limit_counts: BTreeMap::new(),
            stuck_since: None, brake_since: None, escape: None,
            crumbs: Breadcrumbs::new(prof.crumb_spacing, 2000),
            retreat: None, no_tree_since: None, no_route_since: None, last_retreat_from: None, retreat_streak: 0,
            committed: vec![], awaiting_chunk: false, chunk_gen: 0, plan_until: None,
            recheck_commit: true, recommits: 0, shortcut: true, shortcuts: 0, margin_per_mps: SAFETY_MARGIN_PER_MPS, last_recommit: None, new_map: None,
        }
    }

    /// The map changed (`area`: where, if known). The planner rebuilds its distance field from it.
    pub fn send_map(&mut self, grid: Arc<Grid>, area: Option<BBox>) -> Res<()> {
        self.new_map = Some(grid.clone());
        self.tx.send(ToPlanner::Map(grid, area))?;
        Ok(())
    }

    /// One control step for the car's latest state. `t_s` is the state's time stamp (s) and `grid` our map
    /// (FREE / OCCUPIED / UNKNOWN cells), used for the safety field.
    pub fn tick(&mut self, car: State, t_s: f64, grid: &Grid) -> Res<TickOut> {
        let car = State { steering: self.steer_cmd, ..car };
        let params = self.prof.params;
        let mut safe_params = self.prof.safe_params;
        safe_params.safety_margin += self.margin_per_mps * car.speed.abs();
        let prof = self.prof;
        let cfg = self.cfg;
        let brake = self.brake;
        let delay_s = self.opts.delay_s;
        self.ticks += 1;
        self.tx.send(ToPlanner::Car(car))?;
        let mut plan = self.shared_plan.lock().unwrap().clone().unwrap_or_default();
        // COMMITMENT: drive the committed path, followed by the planner's current best path from its root
        // (the root sits at the end of the committed path, about COMMIT_S ahead of the car).
        let plan_until_t = *self.plan_until.get_or_insert_with(|| Instant::now() + Duration::from_secs_f32(PLAN_FIRST_S));
        let waiting = self.opts.commit_mode && Instant::now() < plan_until_t;
        if self.opts.commit_mode {
            while let Ok((gen, chunk)) = self.chunk_rx.try_recv() {
                if gen != self.chunk_gen { continue; } // from before a reset or retreat
                self.awaiting_chunk = false;
                if chunk.len() > 1 {
                    self.commits_rx += 1;
                    if self.committed.is_empty() { self.committed = chunk; } else { self.committed.extend(chunk.into_iter().skip(1)); }
                }
            }
            // forget committed points the car has passed
            if self.committed.len() > 1 {
                let c = &self.committed;
                let j = (0..c.len().min(400)).min_by(|&a, &b| {
                    let da = (c[a].x - car.x).powi(2) + (c[a].y - car.y).powi(2);
                    let db = (c[b].x - car.x).powi(2) + (c[b].y - car.y).powi(2);
                    da.total_cmp(&db)
                }).unwrap();
                self.committed.drain(..j);
            }
            let remaining: f32 = self.committed.windows(2).map(|w| ((w[1].x - w[0].x).powi(2) + (w[1].y - w[0].y).powi(2)).sqrt()).sum();
            let lead = (COMMIT_LEAD_S * car.speed.abs()).max(2.0 * prof.cusp_tol);
            if !waiting && !self.awaiting_chunk && self.retreat.is_none() && self.escape.is_none() && remaining < lead {
                self.tx.send(ToPlanner::Commit(COMMIT_S, self.chunk_gen))?;
                self.awaiting_chunk = true;
            }
            if self.committed.len() > 1 {
                let mut d = self.committed.clone();
                // the continuation must start where the commitment ends (the planner's root); right after a re-commit
                // the shared plan can still be the old tree's for a tick
                let end = self.committed[self.committed.len() - 1];
                if plan.dense.first().is_some_and(|s| (s.x - end.x).powi(2) + (s.y - end.y).powi(2) < 0.25) {
                    d.extend(plan.dense.iter().skip(1).copied());
                }
                plan.dense = d;
            } else {
                plan.dense.clear(); // nothing committed yet: hold still
            }
        }
        // RE-CHECK THE COMMITMENT when the map changed: the planner drops tree branches that new obstacles block,
        // but the committed path is fixed, so without this the car drives it until the safety check brakes it in
        // front of the obstacle (and then backs up). If a committed point is now blocked, cut the commitment at the
        // last point before it that the car can still comfortably stop at, and plan again from there while driving.
        if let Some(g) = self.new_map.take().filter(|_| self.opts.commit_mode && self.recheck_commit && self.committed.len() > 1) {
            let field = g.to_distance_field(OCCUPIED, self.sdf_cap, true);
            // margin halfway between the planner's (0.5 m) and the safety check's (0.1 m): the planner's own paths
            // can graze its margin between collision checks (with the full margin the re-commit looped), but with
            // only the safety margin a big car "fits" through the 1.7 m gaps of a cone lane boundary and drives
            // into them (seen at 5 m/s)
            let mut check = params;
            check.safety_margin = (params.safety_margin + safe_params.safety_margin) / 2.0;
            if let Some(k) = (1..self.committed.len()).find(|&i| {
                let c = &self.committed[i];
                field.pose_clear(&check, c.x, c.y, c.heading).is_none()
            }).filter(|&k| {
                // loop guard: not again for (nearly) the same spot within 2 s
                let b = self.committed[k];
                !self.last_recommit.is_some_and(|(x, y, t)| t.elapsed() < Duration::from_secs(2) && (b.x - x).powi(2) + (b.y - y).powi(2) < 1.0)
            }) {
                // the comfortable stopping distance from the current speed (plus the command lag)
                let v = car.speed.abs();
                let d_stop = v * v / (2.0 * PROFILE_BRAKE * params.max_brake) + v * delay_s + 0.5;
                let mut along = 0.0;
                let mut j = self.committed.len() - 1;
                for i in 1..self.committed.len() {
                    let (a, b) = (&self.committed[i - 1], &self.committed[i]);
                    along += ((b.x - a.x).powi(2) + (b.y - a.y).powi(2)).sqrt();
                    if along >= d_stop { j = i; break; }
                }
                let j = j.min(k - 1);
                let from = self.committed[j];
                let b = self.committed[k];
                self.committed.truncate(j + 1);
                let kept: f32 = self.committed.windows(2).map(|w| ((w[1].x - w[0].x).powi(2) + (w[1].y - w[0].y).powi(2)).sqrt()).sum();
                println!("commitment: committed path now blocked at ({:.2}, {:.2}); keeping {kept:.1} m of it and replanning from ({:.2}, {:.2})",
                         b.x, b.y, from.x, from.y);
                self.tx.send(ToPlanner::Reset(from))?;
                self.awaiting_chunk = false;
                self.chunk_gen += 1;
                self.recommits += 1;
                self.last_recommit = Some((b.x, b.y, Instant::now()));
                // what we show this tick: the shortened commitment only (the old continuation started at the old root)
                plan.dense = if self.committed.len() > 1 { self.committed.clone() } else { vec![] };
            }
        }
        // the safety map: unknown counts as an obstacle (except in the disc around the car)
        let safe = safety_field(grid, &car, &safe_params, self.disc, self.sdf_cap);

        // SHORTCUTS: straight lines across loops and wiggles of the path ahead (known free space only, planner margin)
        if self.shortcut && plan.dense.len() > 2 {
            let here = (0..plan.dense.len()).min_by(|&a, &b| {
                let da = (plan.dense[a].x - car.x).powi(2) + (plan.dense[a].y - car.y).powi(2);
                let db = (plan.dense[b].x - car.x).powi(2) + (plan.dense[b].y - car.y).powi(2);
                da.total_cmp(&db)
            }).unwrap_or(0);
            let (d, n) = crate::shortcut::shortcut(&plan.dense, here, &safe, &params, &crate::shortcut::ShortcutConfig::default());
            if n > 0 { plan.dense = d; self.shortcuts += n as u32; }
        }

        // speed optimizer: replace SST's speeds with the fastest profile that corners within the lateral
        // limit, stops at cusps and the path end, and can always stop inside the known-free part of the path
        if !self.opts.no_speed_opt && plan.dense.len() > 1 {
            let free = free_along_path(&plan.dense, &safe, &safe_params);
            // speeds corner at the planner's (reduced) lateral acceleration too, keeping the controller's headroom
            let mut corner_params = params;
            corner_params.max_lat_accel *= prof.plan_steer_frac;
            let speeds = speed_profile(&plan.dense, &free, &corner_params, PROFILE_BRAKE * params.max_brake, car.speed, delay_s);
            // diagnostics: which rule sets the speed where the car is now (a few points ahead, past the lag)
            let lims = binding_limits(&plan.dense, &free, &corner_params, PROFILE_BRAKE * params.max_brake, car.speed, delay_s);
            let here = (0..plan.dense.len()).min_by(|&a, &b| {
                let da = (plan.dense[a].x - car.x).powi(2) + (plan.dense[a].y - car.y).powi(2);
                let db = (plan.dense[b].x - car.x).powi(2) + (plan.dense[b].y - car.y).powi(2);
                da.total_cmp(&db)
            }).unwrap_or(0);
            let look = (here + 3).min(lims.len().saturating_sub(1));
            let name = if !plan.to_goal && speeds.get(look).is_some_and(|v| v.abs() > prof.frontier_speed) { "frontier cap".to_string() }
                       else { format!("{:?}", lims.get(look).copied().unwrap_or(Limit::Top)) };
            *self.limit_counts.entry(name).or_default() += 1;
            // no route to the goal yet (or it was just invalidated): the frontier path can flip around between
            // ticks, so crawl until a goal path exists
            let cap = if plan.to_goal { f32::INFINITY } else { prof.frontier_speed };
            for (s, v) in plan.dense.iter_mut().zip(&speeds) { s.speed = v.clamp(-cap, cap); }
            // what the safety check looks at: points along the path every 0.2 s of plan time (each dense point is
            // 4 frames), carrying the speed the profile will drive them at. Not the tree's nodes: blooming makes long
            // edges, so the next node can be many seconds (and 20+ m) away, far outside what the check should judge.
            let dt_point = 4.0 * params.plan_dt;
            let every = (SAFETY_POINT_S / dt_point).round().max(1.0) as usize;
            let horizon_pts = ((SAFETY_HORIZON_S / dt_point).ceil() as usize + every).min(plan.dense.len());
            plan.node_states = plan.dense[..horizon_pts].iter().skip(every).step_by(every).copied().collect();
            plan.node_times = (1..=plan.node_states.len()).map(|k| k as f32 * every as f32 * dt_point).collect();
        }

        let to_goal = ((car.x - self.goal.0).powi(2) + (car.y - self.goal.1).powi(2)).sqrt();
        if to_goal <= self.goal_tol { self.reached = true; }
        let reached = self.reached;
        // control from where the car will be when this command takes effect (delay compensation)
        let ahead = self.sent_cmds.predict(&car, t_s, delay_s, &params);
        // while retreating, follow the backing-up path instead of the planner's path
        let retreating = self.retreat.is_some();
        let follow: Vec<State> = match &self.retreat { Some((path, _, _)) => path.clone(), None => plan.dense.clone() };
        let (mut v, mut steer) = if reached { (0.0, self.steer_cmd) } else { self.pursuit.command(&ahead, &follow) };
        if self.opts.tracker == Tracker::PurePursuit && !reached {
            let ld = prof.min_lookahead.max(PP_LOOKAHEAD_S * ahead.speed.abs());
            if let Some(s) = self.pursuit.pure_pursuit(&ahead, &follow, ld) { steer = s; } // reversing: feed-forward
        }
        if self.opts.tracker == Tracker::Mpc && !reached {
            if let Some((s0, s1, _, j)) = self.pursuit.segment(&ahead, &follow) {
                let refs = mpc::reference(&follow[s0..=s1], j - s0, self.mpc_cfg.steps, self.mpc_cfg.dt, 0.1);
                steer = mpc::steer(&ahead, &refs, &params, &self.mpc_cfg);
            }
        }
        // never steer harder than the car model allows at this speed (lateral-acceleration limit). The planner's
        // paths obey it; the sim doesn't enforce it, so an unclamped correction makes a fast car swerve.
        let lim = max_steer_at_speed(ahead.speed.abs().max(v.abs()), &params);
        steer = steer.clamp(-lim, lim);
        let v_asked = v;

        // Safety checks start from `ahead` (where the car will be when this command lands), not from where it is
        // now: the motion until then is already committed by commands in flight.
        // safety: on the map where unknown counts as an obstacle, every path point in the next second must
        // be clear with a way to stop from it. If the plan's speed is too fast for that, drive it slower;
        // if no speed works, brake (velocity 0 = brake at max deceleration).
        let (u0, s0) = (self.unsafe_ticks, self.slow_ticks);
        if !self.opts.no_safety && v != 0.0 {
            // (the tree's path isn't what we drive while retreating; the command check below still applies)
            if !retreating {
                match safe_speed_factor(&ahead, &plan.node_states, &plan.node_times, &safe, &safe_params, SAFETY_HORIZON_S, brake) {
                    Some(f) => { if f < 1.0 { self.slow_ticks += 1; } v *= f; }
                    None => { v = 0.0; self.unsafe_ticks += 1; }
                }
            }
            // then the command itself (catches tracking error): COMMAND_CHECK_S of it must stay clear and leave a stop.
            // A stopped car that is already inside the margin was vetted by the recovery rule above instead.
            let recovering = car.speed.abs() < 0.05 && clearance(&safe, &safe_params, &ahead) <= safe_params.safety_margin;
            // ...but even then the command itself must not close the gap: the recovery rule vets the plan's nodes,
            // and the steering we actually send can still point the car at the obstacle (a car stopped 0.3 m from a
            // cone crept into it this way in the baseline runs)
            if v != 0.0 && recovering && !command_keeps_gap(&ahead, v, steer, COMMAND_CHECK_S, &safe, &safe_params) {
                v = 0.0;
                self.unsafe_ticks += 1;
            }
            if v != 0.0 && !recovering && !command_safe(&ahead, v, steer, COMMAND_CHECK_S, &safe, &safe_params, brake) {
                let v0 = v;
                v = SPEED_FACTORS.iter().skip(1).map(|f| v0 * f)
                    .find(|&vv| command_safe(&ahead, vv, steer, COMMAND_CHECK_S, &safe, &safe_params, brake))
                    .unwrap_or(0.0);
                if v == 0.0 { self.unsafe_ticks += 1; } else { self.slow_ticks += 1; }
            }
        }
        let safety_factor = if v_asked != 0.0 { (v / v_asked).clamp(0.0, 1.0) } else { 1.0 };
        let mut label = if self.unsafe_ticks > u0 { "brake" } else if self.slow_ticks > s0 { "slow" } else { "ok" };
        // RETREAT. Breadcrumbs: where the car has really been (only while driving normally).
        if self.retreat.is_none() && car.speed.abs() > 0.05 { self.crumbs.record(&car); }
        // Finish a retreat when the car reached the spot (or it is taking far too long).
        if let Some((path, target, started)) = &self.retreat {
            let at = ((car.x - target.x).powi(2) + (car.y - target.y).powi(2)).sqrt() < 2.0 * cfg.reroot_dist;
            let limit = Duration::from_secs_f32(3.0 + 2.0 * path.len() as f32 * prof.crumb_spacing / 5.0 / prof.retreat_speed);
            if (at && car.speed.abs() < 0.2) || started.elapsed() > limit {
                println!("retreat: done at ({:.2}, {:.2}); following the new plan", car.x, car.y);
                let target = *target;
                self.crumbs.truncate_to(&target);
                self.retreat = None;
                self.plan_until = Some(Instant::now() + Duration::from_secs_f32(PLAN_AGAIN_S)); // plan from there first
            } else {
                label = "retreat";
            }
        }
        // Start one: stopped for a second because the safety check brakes, the car is too close to something,
        // or the planner can't grow a tree from here. Back up along the track to a clear spot and replan there.
        let tree_stuck = plan.tree_size <= 1 && !reached;
        if tree_stuck { self.no_tree_since.get_or_insert_with(Instant::now); } else { self.no_tree_since = None; }
        // ...or the tree grows but no branch gets anywhere better than where the car is (the best path is just the
        // root, nothing committed): a forward-only planner nosed into a dead end. Seen in the baseline runs as a car
        // parked for 100+ s with "ok" from every safety rule.
        let no_route = !reached && !waiting && plan.nodes.len() <= 1 && self.committed.len() <= 1 && self.retreat.is_none();
        if no_route { self.no_route_since.get_or_insert_with(Instant::now); } else { self.no_route_since = None; }
        let too_close = clearance(&safe, &safe_params, &car) < params.safety_margin + params.cell_error;
        let lost = self.no_tree_since.is_some_and(|t| t.elapsed() > Duration::from_millis(1500))
            || self.no_route_since.is_some_and(|t| t.elapsed() > Duration::from_millis(2000));
        if self.retreat.is_none() && self.escape.is_none() && !reached && !waiting && car.speed.abs() < 0.05
            && (label == "brake" || too_close || lost) {
            // braking / too close: wait a second first (brake_since). No tree / no route: their own timers have
            // already waited (and the escape rule below clears brake_since whenever the car isn't braking, so
            // waiting on it here meant this case never retreated)
            let since = *self.brake_since.get_or_insert_with(Instant::now);
            if lost || since.elapsed() > Duration::from_millis(1000) {
                // Stuck again near where the last retreat started: back up further each time (x2, x3), or the planner
                // replans the same approach from the same spot and the car loops (seen: 13 retreats at one gate).
                let again = self.last_retreat_from.is_some_and(|(x, y)| (car.x - x).powi(2) + (car.y - y).powi(2) < 9.0);
                let streak = if again { self.retreat_streak + 1 } else { 0 };
                let dist = prof.retreat_dist * (1 + streak.min(2)) as f32;
                // back along our own track; if there is none left (used up by earlier retreats), straight back
                let way = self.crumbs.retreat_path(&car, dist, &safe, &safe_params, prof.retreat_speed)
                    .map(|w| (w, "along the track"))
                    .or_else(|| straight_back(&car, dist, &safe, &safe_params, prof.retreat_speed).map(|w| (w, "straight back")));
                if let Some(((path, target), how)) = way {
                    let back = ((car.x - target.x).powi(2) + (car.y - target.y).powi(2)).sqrt();
                    println!("retreat: stuck at ({:.2}, {:.2}); backing up {back:.1} m {how} to ({:.2}, {:.2}) to replan",
                             car.x, car.y, target.x, target.y);
                    self.tx.send(ToPlanner::RetreatTo(target))?;
                    self.committed.clear(); self.awaiting_chunk = false; self.chunk_gen += 1;
                    self.retreat = Some((path, target, Instant::now()));
                    self.retreats += 1;
                    self.retreat_streak = streak;
                    self.last_retreat_from = Some((car.x, car.y));
                    self.brake_since = None;
                    self.no_tree_since = None;
                    self.no_route_since = None;
                    label = "retreat";
                }
            }
        }
        // escape: if the safety check has kept a stopped car braking for a second (it ended up too close to
        // something), creep out along whichever short move opens the gap most, then replan from there
        if self.retreat.is_some() {
            // retreating: the escape and stuck rules wait
        } else if let Some((ev, es, started)) = self.escape {
            if started.elapsed() < Duration::from_millis(600) {
                v = ev; steer = es; label = "escape";
            } else {
                self.escape = None;
                self.tx.send(ToPlanner::Reset(car))?;
                self.committed.clear(); self.awaiting_chunk = false; self.chunk_gen += 1;
                self.plan_until = Some(Instant::now() + Duration::from_secs_f32(PLAN_AGAIN_S));
            }
        } else if car.speed.abs() < 0.03 && !reached
            && (label == "brake" || clearance(&safe, &safe_params, &car) < params.safety_margin + params.cell_error) {
            let since = *self.brake_since.get_or_insert_with(Instant::now);
            if since.elapsed() > Duration::from_millis(1000) {
                if let Some((ev, es)) = escape_command(&car, &safe, &safe_params, prof.escape_speed, 0.6) {
                    println!("escape: stuck next to an obstacle, creeping out at v={ev:+.2} steer={es:+.2}");
                    self.escape = Some((ev, es, Instant::now()));
                    self.escapes += 1;
                    v = ev; steer = es; label = "escape";
                }
                self.brake_since = None;
            }
        } else {
            self.brake_since = None;
        }
        self.steer_cmd = steer;
        self.sent_cmds.push(t_s, v, steer);
        // stuck recovery: stopped, commanded to stay stopped, not by the safety check, not at the goal
        if !reached && !waiting && !self.awaiting_chunk && label == "ok" && self.escape.is_none() && self.retreat.is_none()
            && plan.nodes.len() > 1 && car.speed.abs() < 0.02 && v.abs() < 0.01
            && clearance(&safe, &safe_params, &car) >= params.safety_margin + params.cell_error {
            let since = *self.stuck_since.get_or_insert_with(Instant::now);
            if since.elapsed() > Duration::from_millis(1500) {
                self.tx.send(ToPlanner::Reset(car))?;
                self.committed.clear(); self.awaiting_chunk = false; self.chunk_gen += 1;
                self.plan_until = Some(Instant::now() + Duration::from_secs_f32(PLAN_AGAIN_S));
                self.stuck_since = None;
            }
        } else {
            self.stuck_since = None;
        }
        // a retreat that started this tick: follow its path from now on
        let path = match &self.retreat { Some((p, _, _)) => p.clone(), None => follow };
        Ok(TickOut { speed: v, steer, label, safety_factor, path, plan, reached, to_goal })
    }

    /// "what set the speed" line for the end of a run.
    pub fn speed_summary(&self) -> String {
        let total: u32 = self.limit_counts.values().sum();
        let mut by: Vec<_> = self.limit_counts.iter().collect();
        by.sort_by(|a, b| b.1.cmp(a.1));
        by.iter().map(|(k, v)| format!("{k} {:.0}%", 100.0 * **v as f32 / total.max(1) as f32)).collect::<Vec<_>>().join(", ")
    }
}

impl Drop for Driver {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::SeqCst);
        if let Some(h) = self.planner.take() { let _ = h.join(); }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use sst_planner::grid::FREE;

    /// 40 x 20 m open field at 0.1 m, with a wall at x = `wall` (if any).
    fn field(wall: Option<f32>) -> sst_planner::grid::DistanceField {
        let mut g = Grid::new(400, 200, 0.1, 0.0, 0.0);
        g.cells.iter_mut().for_each(|c| *c = FREE);
        if let Some(x) = wall {
            let col = (x / 0.1) as usize;
            for r in 0..200 { g.set(col, r, OCCUPIED); }
        }
        g.to_distance_field(OCCUPIED, 3.0, true)
    }

    fn p() -> VehicleParams { crate::profile::big_car(5.0, 0.6).safe_params }

    #[test]
    fn straight_back_backs_up_in_the_open_and_shortens_near_a_wall() {
        let car = State { x: 20.0, y: 10.0, heading: 0.0, speed: 0.0, steering: 0.0 };
        let (path, target) = straight_back(&car, 5.0, &field(None), &p(), 1.5).expect("open field");
        assert!((target.x - 15.0).abs() < 1e-3 && path.iter().all(|s| s.speed < 0.0));
        // a wall 3 m behind the rear axle: 5 m doesn't fit, a shorter retreat does
        let (_, t) = straight_back(&car, 5.0, &field(Some(17.0)), &p(), 1.5).expect("a shorter one fits");
        assert!(t.x > 17.0 + 1.0, "stays clear of the wall, got {}", t.x);
        // a wall right behind: nothing
        assert!(straight_back(&car, 5.0, &field(Some(18.6)), &p(), 1.5).is_none());
    }

    #[test]
    fn a_command_towards_the_obstacle_closes_the_gap_and_one_away_keeps_it() {
        let p = p();
        // front of the body ~0.3 m from a wall ahead
        let front = p.footprint_offsets[3] + p.footprint_radius;
        let car = State { x: 20.0 - front - 0.3, y: 10.0, heading: 0.0, speed: 0.0, steering: 0.0 };
        let f = field(Some(20.0));
        assert!(!command_keeps_gap(&car, 0.44, 0.0, COMMAND_CHECK_S, &f, &p));
        assert!(command_keeps_gap(&car, -0.5, 0.0, COMMAND_CHECK_S, &f, &p));
    }
}
