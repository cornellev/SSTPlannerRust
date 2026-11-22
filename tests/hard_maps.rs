// Exploratory: how does the plain planner (no goal grid) cope with a long detour?
// Run with: cargo test --release --test hard_maps -- --ignored --nocapture
use rand::rngs::StdRng;
use rand::SeedableRng;
use sst_planner::grid::{Grid, FREE, OCCUPIED};
use sst_planner::params::VehicleParams;
use sst_planner::sst::Planner;
use sst_planner::state::State;
use std::time::Instant;

fn map(size_cells: usize, wall_col: usize, wall_rows: std::ops::Range<usize>) -> Grid {
    let mut g = Grid::new(size_cells, size_cells, 0.1, 0.0, 0.0);
    for r in 0..size_cells {
        for c in 0..size_cells {
            g.set(c, r, FREE);
        }
    }
    for r in wall_rows {
        g.set(wall_col, r, OCCUPIED);
    }
    g
}

fn trial(label: &str, g: &Grid, start: (f32, f32), goal: (f32, f32), cap: usize) {
    let sdf = g.to_distance_field(OCCUPIED, 2.0, true);
    for seed in 1..=3u64 {
        let s = State { x: start.0, y: start.1, heading: 0.0, speed: 0.0, steering: 0.0 };
        let mut p = Planner::new(s, goal, VehicleParams::default());
        let mut rng = StdRng::seed_from_u64(seed);
        let t = Instant::now();
        let mut found_at = None;
        for i in 0..cap {
            p.iterate(&sdf, &mut rng);
            if i % 50 == 0 && p.best_goal_node().is_some() {
                found_at = Some(i);
                break;
            }
        }
        match found_at {
            Some(i) => println!("{label} seed {seed}: goal after {i} iterations, {} nodes, {:.2?}", p.tree.len(), t.elapsed()),
            None => println!("{label} seed {seed}: NOT found in {cap} iterations ({:.2?}), {} nodes", t.elapsed(), p.tree.len()),
        }
    }
}

#[test]
#[ignore]
fn detour_around_a_long_wall() {
    // 20 m map, wall at x = 10 from y = 2 to 18: gaps of ~2 m at both ends
    trial("20m  wall, short detour", &map(200, 100, 20..180), (2.0, 10.0), (17.0, 10.0), 300_000);
    // 50 m map, wall at x = 25 from y = 0 to 45: one gap at the top
    trial("50m  wall, long detour ", &map(500, 250, 0..450), (5.0, 25.0), (45.0, 25.0), 300_000);
}
