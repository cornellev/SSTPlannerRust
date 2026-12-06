//! Run recording: what the planner saw and did, written to `runs/<run id>/` when the run ends.
//!
//! * `map.pgm` + `map.json`: our lidar map (white free, grey unknown, black lethal), row 0 at the bottom (min y)
//! * `trace.csv`: time, car pose and speed, command, safety outcome, per control tick
//! * `scans.jsonl`: every 10th scan: sensor pose in the world and the hit points in the world
//! * `plans.jsonl`: every 10th tick: the dense path the controller was following (x, y, speed)

use sst_planner::grid::{Grid, FREE, OCCUPIED, UNKNOWN};
use sst_planner::state::State;
use std::fmt::Write as _;
use std::io::Write;
use std::path::PathBuf;

#[derive(Default)]
pub struct Recorder {
    trace: String,
    scans: String,
    plans: String,
    scan_count: u64,
    tick_count: u64,
}

impl Recorder {
    pub fn new() -> Self {
        Recorder { trace: "t,x,y,yaw,speed,cmd_speed,cmd_steer,safety\n".into(), ..Default::default() }
    }

    pub fn tick(&mut self, t: f64, car: &State, cmd_v: f32, cmd_steer: f32, safety: &str, plan: &[State]) {
        let _ = writeln!(self.trace, "{t:.3},{:.4},{:.4},{:.4},{:.3},{cmd_v:.3},{cmd_steer:.3},{safety}",
                         car.x, car.y, car.heading, car.speed);
        if self.tick_count % 10 == 0 {
            let pts: Vec<String> = plan.iter().map(|s| format!("[{:.3},{:.3},{:.2}]", s.x, s.y, s.speed)).collect();
            let _ = writeln!(self.plans, "{{\"t\":{t:.3},\"path\":[{}]}}", pts.join(","));
        }
        self.tick_count += 1;
    }

    pub fn scan(&mut self, t: f64, sensor: (f32, f32, f32), hits: &[(f32, f32)]) {
        if self.scan_count % 10 == 0 {
            let pts: Vec<String> = hits.iter().map(|(x, y)| format!("[{x:.3},{y:.3}]")).collect();
            let _ = writeln!(self.scans, "{{\"t\":{t:.3},\"sensor\":[{:.4},{:.4},{:.4}],\"hits\":[{}]}}",
                             sensor.0, sensor.1, sensor.2, pts.join(","));
        }
        self.scan_count += 1;
    }

    /// Write everything to `runs/<run>/` (relative to the working directory). Returns the folder.
    pub fn save(&self, run: &str, grid: &Grid) -> std::io::Result<PathBuf> {
        let dir = PathBuf::from("runs").join(run);
        std::fs::create_dir_all(&dir)?;
        std::fs::write(dir.join("trace.csv"), &self.trace)?;
        std::fs::write(dir.join("scans.jsonl"), &self.scans)?;
        std::fs::write(dir.join("plans.jsonl"), &self.plans)?;
        std::fs::write(dir.join("map.json"), format!(
            "{{\"origin_x\":{},\"origin_y\":{},\"resolution\":{},\"width\":{},\"height\":{}}}\n",
            grid.origin_x, grid.origin_y, grid.resolution, grid.width, grid.height))?;
        let mut f = std::fs::File::create(dir.join("map.pgm"))?;
        write!(f, "P5\n{} {}\n255\n", grid.width, grid.height)?;
        // PGM rows go top to bottom; our row 0 is the bottom (min y)
        let mut bytes = Vec::with_capacity(grid.cells.len());
        for row in (0..grid.height).rev() {
            for col in 0..grid.width {
                bytes.push(match grid.cells[row * grid.width + col] { FREE => 255, UNKNOWN => 128, OCCUPIED => 0, _ => 64 });
            }
        }
        f.write_all(&bytes)?;
        Ok(dir)
    }
}
