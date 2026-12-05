//! SST on the global occupancy grid.
//! Do not enable this beside a_star: both publish cev/planning/local_path.

use std::time::{Duration, SystemTime, UNIX_EPOCH};

use prost::Message;
use rand::Rng;
use sst_planner::blocked::{CellChange, apply_changes};
use sst_planner::grid::{Grid, OCCUPIED};
use sst_planner::params::VehicleParams;
use sst_planner::sst::Planner;
use sst_planner::state::State;

const GRID_KEY: &str = "cev/sensors/lidar/occupancy_grid/global";
const DIFF_KEY: &str = "cev/sensors/lidar/occupancy_grid/diff";
const STATE_KEY: &str = "cev/vehicle/state";
const GOAL_KEY: &str = "cev/planning/goal";
const LOCAL_PATH: &str = "cev/planning/local_path";
const GLOBAL_PATH: &str = "cev/planning/global_path";
const STATUS_KEY: &str = "cev/planning/status";
const ITERS_PER_TICK: usize = 30;

fn now_ns() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_nanos() as u64)
        .unwrap_or(0)
}

fn vehicle_params() -> VehicleParams {
    let mut params = VehicleParams::default();
    params.wheelbase = 0.6604;
    params.max_steer = 11.0_f32.to_radians();
    params.footprint_radius = 0.45;
    if let Some(hw) = cev_config::Hardware::from_env() {
        params.wheelbase = hw.wheelbase_m as f32;
        params.max_steer = hw.max_steering_rad() as f32;
        params.footprint_radius = hw.footprint_radius_m as f32;
    }
    params
}

fn grid_from(msg: &cev_interfaces::OccupancyGrid) -> Option<Grid> {
    let width = msg.size_x as usize;
    let height = msg.size_y as usize;
    if width == 0 || height == 0 || msg.data.len() != width * height || !(msg.resolution_m > 0.0) {
        return None;
    }
    let mut grid = Grid::new(width, height, msg.resolution_m, msg.origin_x, msg.origin_y);
    grid.cells = msg.data.to_vec();
    Some(grid)
}

fn changes_from(msg: &cev_interfaces::OccupancyGridDiff) -> Vec<CellChange> {
    msg.diffs
        .iter()
        .map(|d| CellChange {
            col: d.mx as usize,
            row: d.my as usize,
            old: d.old as u8,
            new: d.new as u8,
        })
        .collect()
}

fn car_from(msg: &cev_interfaces::VehicleState) -> Option<State> {
    let pose = msg.pose.as_ref()?;
    let point = pose.position.as_ref()?;
    Some(State {
        x: point.x as f32,
        y: point.y as f32,
        heading: pose.heading as f32,
        speed: msg.speed_mps as f32,
        steering: msg.steering_rad as f32,
    })
}

fn goal_from(msg: &cev_interfaces::Goal) -> Option<((f32, f32), f32)> {
    let pose = msg.pose.as_ref()?;
    let point = pose.position.as_ref()?;
    let tolerance = if msg.tolerance_m > 0.0 { msg.tolerance_m as f32 } else { 0.5 };
    Some(((point.x as f32, point.y as f32), tolerance))
}

fn root_far(planner: &Planner, x: f32, y: f32) -> bool {
    let root = planner.tree.nodes[0].state;
    (root.x - x).hypot(root.y - y) > 2.0
}

fn encode_path(states: &[State], reaches_goal: bool) -> Vec<u8> {
    let last = states.len().saturating_sub(1);
    let points = states
        .iter()
        .enumerate()
        .map(|(i, state)| cev_interfaces::PathPoint {
            pose: Some(cev_interfaces::Pose2 {
                position: Some(cev_interfaces::Point2 {
                    x: state.x as f64,
                    y: state.y as f64,
                }),
                heading: state.heading as f64,
            }),
            speed_mps: if reaches_goal && i == last { 0.0 } else { state.speed as f64 },
            steering_rad: state.steering as f64,
            time_s: 0.0,
        })
        .collect();
    cev_interfaces::Path {
        header: Some(cev_interfaces::Header {
            stamp_ns: now_ns(),
            frame_id: "world".into(),
            seq: 0,
        }),
        points,
        reaches_goal,
        cost: 0.0,
    }
    .encode_to_vec()
}

fn encode_status(reaches_goal: bool) -> Vec<u8> {
    let (mode, message) = if reaches_goal {
        (cev_interfaces::DriverMode::Follow, "following")
    } else {
        (cev_interfaces::DriverMode::Stop, "no path yet")
    };
    cev_interfaces::PlannerStatus {
        header: Some(cev_interfaces::Header {
            stamp_ns: now_ns(),
            frame_id: "world".into(),
            seq: 0,
        }),
        mode: mode as i32,
        message: message.into(),
    }
    .encode_to_vec()
}

struct Run {
    grid: Option<Grid>,
    sdf: Option<sst_planner::grid::DistanceField>,
    car: Option<State>,
    goal: Option<(f32, f32)>,
    tolerance: f32,
    planner: Option<Planner>,
}

impl Run {
    fn on_grid(&mut self, msg: &cev_interfaces::OccupancyGrid) {
        let Some(grid) = grid_from(msg) else { return };
        self.sdf = Some(grid.to_distance_field(OCCUPIED, 2.0, true));
        self.grid = Some(grid);
        self.planner = None;
    }

    fn on_diff(&mut self, msg: &cev_interfaces::OccupancyGridDiff) {
        let Some((area, sdf)) = self.grid.as_mut().map(|grid| {
            let area = apply_changes(grid, &changes_from(msg));
            // shortcut: full distance-field rebuild. Switch to a local update when the global map is large.
            (area, grid.to_distance_field(OCCUPIED, 2.0, true))
        }) else {
            return;
        };
        if let (Some(planner), Some(area)) = (self.planner.as_mut(), area) {
            planner.invalidate(&sdf, Some(&area));
        }
        self.sdf = Some(sdf);
    }

    fn step(&mut self, rng: &mut impl Rng) -> Option<(Vec<u8>, Vec<u8>)> {
        let car = self.car?;
        let goal = self.goal?;
        let stale = match self.planner.as_ref() {
            None => true,
            Some(planner) => root_far(planner, car.x, car.y) || planner.goal != goal,
        };
        if stale {
            let mut planner = Planner::new(car, goal, vehicle_params());
            planner.goal_radius = self.tolerance;
            planner.focus((car.x, car.y), 25.0);
            self.planner = Some(planner);
        }
        let Some(sdf) = self.sdf.take() else { return None };
        let result = self.planner.as_mut().map(|planner| {
            for _ in 0..ITERS_PER_TICK {
                planner.iterate(&sdf, rng);
            }
            let (states, reaches) = match planner.best_goal_node() {
                Some(idx) => {
                    let path = planner.extract_path(idx);
                    let states = path.iter().map(|&i| planner.tree.nodes[i].state).collect();
                    (states, true)
                }
                None => (Vec::new(), false),
            };
            (encode_path(&states, reaches), encode_status(reaches))
        });
        self.sdf = Some(sdf);
        result
    }
}

#[tokio::main]
async fn main() -> Result<(), Box<dyn std::error::Error + Send + Sync>> {
    let session = zenoh::open(zenoh::Config::default()).await?;
    let grid_sub = session.declare_subscriber(GRID_KEY).await?;
    let diff_sub = session.declare_subscriber(DIFF_KEY).await?;
    let state_sub = session.declare_subscriber(STATE_KEY).await?;
    let goal_sub = session.declare_subscriber(GOAL_KEY).await?;
    let local_pub = session.declare_publisher(LOCAL_PATH).await?;
    let global_pub = session.declare_publisher(GLOBAL_PATH).await?;
    let status_pub = session.declare_publisher(STATUS_KEY).await?;

    let mut run = Run {
        grid: None,
        sdf: None,
        car: None,
        goal: None,
        tolerance: 0.5,
        planner: None,
    };
    let mut tick = tokio::time::interval(Duration::from_millis(100));
    let mut rng = rand::rng();

    loop {
        tokio::select! {
            result = grid_sub.recv_async() => {
                let Ok(sample) = result else { break };
                if let Ok(msg) = cev_interfaces::OccupancyGrid::decode(sample.payload().to_bytes().as_ref()) {
                    run.on_grid(&msg);
                }
            }
            result = diff_sub.recv_async() => {
                let Ok(sample) = result else { break };
                if let Ok(msg) = cev_interfaces::OccupancyGridDiff::decode(sample.payload().to_bytes().as_ref()) {
                    run.on_diff(&msg);
                }
            }
            result = state_sub.recv_async() => {
                let Ok(sample) = result else { break };
                if let Ok(msg) = cev_interfaces::VehicleState::decode(sample.payload().to_bytes().as_ref()) {
                    run.car = car_from(&msg);
                }
            }
            result = goal_sub.recv_async() => {
                let Ok(sample) = result else { break };
                if let Ok(msg) = cev_interfaces::Goal::decode(sample.payload().to_bytes().as_ref()) {
                    if let Some((goal, tolerance)) = goal_from(&msg) {
                        run.goal = Some(goal);
                        run.tolerance = tolerance;
                        run.planner = None;
                    }
                }
            }
            _ = tick.tick() => {
                // shortcut: one tree is both paths until a local replan exists.
                if let Some((path, status)) = run.step(&mut rng) {
                    local_pub.put(path.clone()).await?;
                    global_pub.put(path).await?;
                    status_pub.put(status).await?;
                }
            }
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn grid_from_rejects_a_short_payload() {
        let msg = cev_interfaces::OccupancyGrid {
            header: None,
            size_x: 2,
            size_y: 2,
            resolution_m: 0.05,
            origin_x: 0.0,
            origin_y: 0.0,
            data: vec![0].into(),
        };
        assert!(grid_from(&msg).is_none());
    }
}
