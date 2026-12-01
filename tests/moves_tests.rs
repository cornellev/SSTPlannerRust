// Tests for the moves library (src/moves.rs). Run with: cargo test --test moves_tests
use sst_planner::moves::*;
use sst_planner::params::VehicleParams;
use sst_planner::state::State;
use sst_planner::grid::{DistanceField, Grid, FREE, OCCUPIED};
use rand::rngs::StdRng;
use rand::SeedableRng;

// 30 x 12 m map, 0.1 m cells, free inside; `wall_x`: an occupied column from that x on
fn map(wall_x: Option<f32>) -> DistanceField {
    let mut g = Grid::new(300, 120, 0.1, 0.0, 0.0);
    for r in 0..120 { for c in 0..300 {
        let x = (c as f32 + 0.5) * 0.1;
        g.set(c, r, if wall_x.map_or(false, |w| x >= w) { OCCUPIED } else { FREE });
    } }
    g.to_distance_field(OCCUPIED, 2.0, true)
}
fn st(x: f32, y: f32, speed: f32, steering: f32) -> State { State { x, y, heading: 0.0, speed, steering } }

#[test]
fn forward_drives_ahead_on_an_open_map() {
    let (sdf, p) = (map(None), VehicleParams::default());
    let mut rng = StdRng::seed_from_u64(1);
    let ch = forward(&st(3.0, 6.0, 0.0, 0.0), &sdf, &p, 4.0, &mut rng).expect("open road");
    assert!(ch.last.1.end.x > 6.0 && ch.last.1.end.speed > 0.4);
    assert!(ch.pre.is_empty());                                                  // wheel was already straight
}
#[test]
fn forward_straightens_a_turned_wheel_first() {
    let (sdf, p) = (map(None), VehicleParams::default());
    let mut rng = StdRng::seed_from_u64(2);
    let ch = forward(&st(3.0, 6.0, 0.5, 0.3), &sdf, &p, 4.0, &mut rng).expect("open road");
    assert_eq!(ch.pre.len(), 1);
    assert!(ch.pre[0].1.end.steering.abs() < 0.03);
}
#[test]
fn forward_refuses_when_a_wall_is_close() {
    let (sdf, p) = (map(Some(6.0)), VehicleParams::default());
    let mut rng = StdRng::seed_from_u64(3);
    assert!(forward(&st(3.0, 6.0, 0.0, 0.0), &sdf, &p, 4.0, &mut rng).is_none());
}
#[test]
fn forward_never_ends_where_it_could_not_stop() {
    let (sdf, p) = (map(Some(20.0)), VehicleParams::default());
    for seed in 0..30 {
        let mut rng = StdRng::seed_from_u64(seed);
        if let Some(ch) = forward(&st(3.0, 6.0, 0.0, 0.0), &sdf, &p, 4.0, &mut rng) {
            let e = ch.last.1.end; let to_wall = 20.0 - e.x;
            assert!(e.speed * e.speed / (2.0 * p.max_brake) < to_wall, "seed {seed}: ends at {} m/s with {to_wall} m left", e.speed);
        }
    }
}
#[test]
fn brake_stops_the_car() {
    let (sdf, p) = (map(None), VehicleParams::default());
    let ch = brake_to_stop(&st(3.0, 6.0, 2.0, 0.1), &sdf, &p).unwrap();
    assert!(ch.last.1.end.speed.abs() < 0.05);
    assert!(brake_to_stop(&st(3.0, 6.0, 0.1, 0.0), &sdf, &p).is_none());         // already (almost) stopped
}
#[test]
fn arc_ends_with_a_turned_wheel() {
    let (sdf, p) = (map(None), VehicleParams::default());
    let mut rng = StdRng::seed_from_u64(5); let mut turned = 0;
    for _ in 0..20 { if let Some(ch) = hold_arc(&st(3.0, 6.0, 0.0, 0.0), &sdf, &p, &mut rng) { if ch.last.1.end.steering.abs() > 0.02 { turned += 1; } } }
    assert!(turned >= 10);
}
#[test]
fn lane_change_reaches_the_next_lane() {
    let (sdf, mut p) = (map(None), VehicleParams::default()); p.wheelbase = 1.6;
    let centres = [3.0, 6.0, 9.0]; let mut ok = 0;
    for seed in 0..20 {
        let mut rng = StdRng::seed_from_u64(seed);
        if let Some(ch) = lane_change(&st(2.0, 6.0, 1.0, 0.0), &sdf, &p, &centres, &mut rng) {
            let e = ch.last.1.end; assert!((e.y - 3.0).abs() < 0.2 || (e.y - 9.0).abs() < 0.2, "ended at y={}", e.y); ok += 1;
        }
    }
    assert!(ok >= 1);
}
#[test]
fn k_turn_backs_up_then_drives_forward() {
    let (sdf, p) = (map(None), VehicleParams::default());
    let mut rng = StdRng::seed_from_u64(7);
    let ch = k_turn(&st(10.0, 6.0, 0.0, 0.0), &sdf, &p, &mut rng).expect("room to back up");
    assert!(ch.pre.iter().any(|(_, e)| e.end.speed < -0.3));
    assert!(ch.last.1.end.speed > 0.3);
}
#[test]
fn pick_follows_the_weights() {
    let w = MoveWeights { forward: 0.4, ..Default::default() };
    let mut rng = StdRng::seed_from_u64(9);
    let n = (0..10000).filter(|_| pick(&w, &mut rng) == Some(Move::Forward)).count();
    assert!((3600..4400).contains(&n), "got {n}");
    assert!((0..100).all(|_| pick(&MoveWeights::default(), &mut rng).is_none()));
}
