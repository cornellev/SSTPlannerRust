// Planning-speed benchmark: time to first reach the goal on the two hard maps, over many seeds.
// Run with: cargo test --release --test plan_speed -- --ignored --nocapture
// Prints one CSV row per run (map,seed,found,iterations,nodes,ms) and a summary per map.
use rand::rngs::StdRng;
use rand::SeedableRng;
use sst_planner::grid::{Grid, FREE, OCCUPIED};
use sst_planner::params::VehicleParams;
use sst_planner::sst::Planner;
use sst_planner::state::State;
use std::time::Instant;

fn map(size_cells: usize, wall_col: usize, wall_rows: std::ops::Range<usize>) -> Grid {
    let mut g = Grid::new(size_cells, size_cells, 0.1, 0.0, 0.0);
    g.cells.iter_mut().for_each(|c| *c = FREE);
    for r in wall_rows { g.set(wall_col, r, OCCUPIED); }
    g
}

fn pct(v: &mut Vec<f64>, q: f64) -> f64 {
    v.sort_by(|a, b| a.partial_cmp(b).unwrap());
    v[((v.len() - 1) as f64 * q).round() as usize]
}

fn bench(label: &str, g: &Grid, start: (f32, f32), goal: (f32, f32), seeds: u64, cap: usize) {
    let sdf = g.to_distance_field(OCCUPIED, 2.0, true);
    let (mut ms, mut us_per_iter) = (vec![], vec![]);
    let mut found = 0;
    for seed in 1..=seeds {
        let s = State { x: start.0, y: start.1, heading: 0.0, speed: 0.0, steering: 0.0 };
        let mut p = Planner::new(s, goal, VehicleParams::default());
        let mut rng = StdRng::seed_from_u64(seed);
        let t = Instant::now();
        let mut iters = cap;
        for i in 0..cap {
            p.iterate(&sdf, &mut rng);
            if i % 50 == 0 && p.best_goal_node().is_some() { iters = i + 1; break; }
        }
        let el = t.elapsed().as_secs_f64() * 1e3;
        let ok = iters < cap;
        println!("{label},{seed},{ok},{iters},{},{el:.2}", p.tree.len());
        if ok { found += 1; ms.push(el); }
        us_per_iter.push(el * 1e3 / iters as f64);
    }
    println!("SUMMARY {label}: found {found}/{seeds}, time to goal median {:.0} ms, p90 {:.0} ms; per expansion median {:.1} us",
        pct(&mut ms, 0.5), pct(&mut ms, 0.9), pct(&mut us_per_iter, 0.5));
}

#[test]
#[ignore]
fn planning_speed() {
    let seeds = std::env::var("SEEDS").ok().and_then(|s| s.parse().ok()).unwrap_or(30);
    // 20 m map, wall at x = 10 from y = 2 to 18: gaps of ~2 m at both ends
    bench("wall20", &map(200, 100, 20..180), (2.0, 10.0), (17.0, 10.0), seeds, 300_000);
    // 50 m map, wall at x = 25 from y = 0 to 45: one gap at the top
    bench("wall50", &map(500, 250, 0..450), (5.0, 25.0), (45.0, 25.0), seeds, 300_000);
}
