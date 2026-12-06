//! Stopping moves: ways to brake to a standstill from a state. The safety check uses them to prove
//! that the car can still stop in known-free space.
//!
//! Every stop brakes at a constant rate that lands exactly on zero speed (never rolls into reverse).
//! What differs is the steering while braking. A stop is a list of phases; each phase takes a share
//! of the braking time, turns the wheel to its target (as fast as allowed), then holds it.

use crate::grid::DistanceField;
use crate::params::VehicleParams;
use crate::propogate::{propagate, Control};
use crate::state::State;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum StopKind {
    /// Keep the wheel where it is (continue the current arc).
    Hold,
    /// Turn the wheel back to straight.
    Straighten,
    /// Turn to half lock left / right and hold.
    HalfLeft,
    HalfRight,
    /// Turn to full lock left / right and hold.
    FullLeft,
    FullRight,
    /// Nudge a little left / right for the first 40% of the stop, then straighten.
    NudgeLeftThenStraight,
    NudgeRightThenStraight,
}

/// Gentlest first: keep doing what we're doing, straighten, small swerves, then hard swerves.
pub const STOP_ORDER: [StopKind; 8] = [
    StopKind::Hold,
    StopKind::Straighten,
    StopKind::NudgeLeftThenStraight,
    StopKind::NudgeRightThenStraight,
    StopKind::HalfLeft,
    StopKind::HalfRight,
    StopKind::FullLeft,
    StopKind::FullRight,
];

/// Fraction of full lock used by the nudge stops.
const NUDGE: f32 = 0.3;
/// Share of the braking time the nudge lasts before straightening.
const NUDGE_SHARE: f32 = 0.4;

/// A stopping move that was simulated and found clear.
#[derive(Debug, Clone)]
pub struct Stop {
    pub kind: StopKind,
    /// Controls in order. Empty if the car was already stopped.
    pub controls: Vec<Control>,
    /// Where the car comes to rest.
    pub end: State,
}

/// Steering phases for a stop: (target steering angle in rad, share of the braking time).
/// Shares add up to 1.
fn phases(kind: StopKind, s: &State, p: &VehicleParams) -> Vec<(f32, f32)> {
    let m = p.max_steer;
    match kind {
        StopKind::Hold => vec![(s.steering, 1.0)],
        StopKind::Straighten => vec![(0.0, 1.0)],
        StopKind::HalfLeft => vec![(0.5 * m, 1.0)],
        StopKind::HalfRight => vec![(-0.5 * m, 1.0)],
        StopKind::FullLeft => vec![(m, 1.0)],
        StopKind::FullRight => vec![(-m, 1.0)],
        StopKind::NudgeLeftThenStraight => vec![(NUDGE * m, NUDGE_SHARE), (0.0, 1.0 - NUDGE_SHARE)],
        StopKind::NudgeRightThenStraight => vec![(-NUDGE * m, NUDGE_SHARE), (0.0, 1.0 - NUDGE_SHARE)],
    }
}

/// Brake at `brake` m/s² to exactly zero while steering as `kind` says.
/// None if any part of the stop collides on `sdf`.
pub fn stop_move(s: &State, kind: StopKind, sdf: &DistanceField, p: &VehicleParams, brake: f32) -> Option<Stop> {
    if s.speed.abs() < 0.05 {
        // already stopped: only the pose has to be clear
        sdf.pose_clear(p, s.x, s.y, s.heading)?;
        return Some(Stop { kind, controls: vec![], end: *s });
    }
    let n = ((s.speed.abs() / brake / p.plan_dt).ceil() as u32).max(1);
    let accel = -s.speed / (n as f32 * p.plan_dt); // lands exactly on 0 after n frames

    let mut controls = Vec::new();
    let mut cur = *s;
    let mut used = 0u32; // frames already spent
    let mut share_so_far = 0.0_f32;
    let ph = phases(kind, s, p);
    for (i, &(target, share)) in ph.iter().enumerate() {
        share_so_far += share;
        // the last phase always ends exactly at frame n, so speed hits zero
        let end = if i + 1 == ph.len() { n } else { ((share_so_far * n as f32).round() as u32).min(n) };
        let frames = end.saturating_sub(used);
        if frames == 0 { continue; }
        let diff = target - cur.steering;
        // frames needed to reach the target at full steering rate (at least 1 if there is anything to turn)
        let turn = if diff.abs() < 1e-4 { 0 } else {
            ((diff.abs() / (p.max_steer_rate * p.plan_dt)).ceil() as u32).max(1).min(frames)
        };
        if turn > 0 {
            // exact rate so we land on the target (or as close as the phase allows) instead of overshooting
            let rate = (diff / (turn as f32 * p.plan_dt)).clamp(-p.max_steer_rate, p.max_steer_rate);
            let c = Control { accel, steer_rate: rate, frames: turn };
            cur = propagate(&cur, &c, sdf, p)?.end;
            controls.push(c);
        }
        if frames > turn {
            let c = Control { accel, steer_rate: 0.0, frames: frames - turn };
            cur = propagate(&cur, &c, sdf, p)?.end;
            controls.push(c);
        }
        used = end;
    }
    Some(Stop { kind, controls, end: cur })
}

/// The first stopping move (in `STOP_ORDER`) that stays clear on `sdf`, or None if there is no safe way to stop.
pub fn find_stop(s: &State, sdf: &DistanceField, p: &VehicleParams, brake: f32) -> Option<Stop> {
    STOP_ORDER.iter().find_map(|&k| stop_move(s, k, sdf, p, brake))
}

/// Every stopping move that stays clear (useful for debugging and pictures).
pub fn all_stops(s: &State, sdf: &DistanceField, p: &VehicleParams, brake: f32) -> Vec<Stop> {
    STOP_ORDER.iter().filter_map(|&k| stop_move(s, k, sdf, p, brake)).collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::grid::{Grid, FREE, OCCUPIED};

    fn p() -> VehicleParams { VehicleParams::default() }

    /// 30 m x 20 m, 0.05 m cells, all free.
    fn open() -> Grid {
        let mut g = Grid::new(600, 400, 0.05, 0.0, 0.0);
        g.cells.iter_mut().for_each(|c| *c = FREE);
        g
    }

    fn wall_x(g: &mut Grid, x0: f32, x1: f32, y0: f32, y1: f32) {
        for r in 0..g.height {
            for c in 0..g.width {
                let (x, y) = (c as f32 * 0.05 + 0.025, r as f32 * 0.05 + 0.025);
                if x >= x0 && x <= x1 && y >= y0 && y <= y1 { g.set(c, r, OCCUPIED); }
            }
        }
    }

    fn moving(speed: f32, steering: f32) -> State {
        State { x: 5.0, y: 10.0, heading: 0.0, speed, steering }
    }

    #[test]
    fn every_stop_ends_at_zero_speed_on_an_open_map() {
        let sdf = open().to_distance_field(OCCUPIED, 2.0, true);
        let s = moving(3.0, 0.1);
        let all = all_stops(&s, &sdf, &p(), 0.8 * p().max_brake);
        assert_eq!(all.len(), 8, "all 8 stops should work in open space");
        for st in &all {
            assert!(st.end.speed.abs() < 1e-3, "{:?} ended at speed {}", st.kind, st.end.speed);
            assert!(st.end.x > s.x, "{:?} should move forward while braking", st.kind);
        }
    }

    #[test]
    fn steering_targets_are_reached() {
        let sdf = open().to_distance_field(OCCUPIED, 2.0, true);
        // 0.1 rad: at 3 m/s the lateral-acceleration limit allows only about 0.13 rad
        let s = moving(3.0, 0.1);
        let b = 0.8 * p().max_brake;
        let get = |k| stop_move(&s, k, &sdf, &p(), b).unwrap().end.steering;
        assert!((get(StopKind::Hold) - 0.1).abs() < 1e-3);
        assert!(get(StopKind::Straighten).abs() < 1e-3);
        assert!(get(StopKind::NudgeLeftThenStraight).abs() < 1e-3);
        assert!(get(StopKind::NudgeRightThenStraight).abs() < 1e-3);
        assert!(get(StopKind::FullLeft) > get(StopKind::HalfLeft));
        assert!(get(StopKind::FullRight) < get(StopKind::HalfRight));
    }

    #[test]
    fn nudge_left_ends_left_of_straighten() {
        let sdf = open().to_distance_field(OCCUPIED, 2.0, true);
        let s = moving(3.0, 0.0);
        let b = 0.8 * p().max_brake;
        let y = |k| stop_move(&s, k, &sdf, &p(), b).unwrap().end.y;
        assert!(y(StopKind::NudgeLeftThenStraight) > y(StopKind::Straighten) + 0.01);
        assert!(y(StopKind::NudgeRightThenStraight) < y(StopKind::Straighten) - 0.01);
    }

    #[test]
    fn wall_right_in_front_blocks_every_stop() {
        let mut g = open();
        wall_x(&mut g, 7.5, 8.0, 0.0, 20.0); // 2.5 m ahead of the rear axle, car reach is 1.3 m
        let sdf = g.to_distance_field(OCCUPIED, 2.0, true);
        assert!(find_stop(&moving(3.0, 0.0), &sdf, &p(), 0.8 * p().max_brake).is_none());
    }

    #[test]
    fn wall_ahead_with_room_on_the_left_picks_a_left_stop() {
        let mut g = open();
        // A post just right of the car's line, where the straight stop's front circle ends up.
        // Braking from 2.5 m/s, a left swerve moves the nose about 0.4 m left, enough to clear it;
        // straight and right swerves clip it.
        wall_x(&mut g, 7.9, 8.0, 9.0, 9.95);
        let sdf = g.to_distance_field(OCCUPIED, 2.0, true);
        let s = moving(2.5, 0.0);
        let b = 0.8 * p().max_brake;
        assert!(stop_move(&s, StopKind::Hold, &sdf, &p(), b).is_none());
        assert!(stop_move(&s, StopKind::Straighten, &sdf, &p(), b).is_none());
        assert!(stop_move(&s, StopKind::NudgeRightThenStraight, &sdf, &p(), b).is_none());
        let st = find_stop(&s, &sdf, &p(), b).expect("should swerve left");
        assert!(matches!(st.kind, StopKind::NudgeLeftThenStraight | StopKind::HalfLeft | StopKind::FullLeft),
            "picked {:?}", st.kind);
    }

    #[test]
    fn already_stopped_only_needs_a_clear_pose() {
        let sdf = open().to_distance_field(OCCUPIED, 2.0, true);
        let st = find_stop(&moving(0.0, 0.0), &sdf, &p(), 1.0).unwrap();
        assert!(st.controls.is_empty());
    }

    #[test]
    fn stopping_in_reverse_works_too() {
        let sdf = open().to_distance_field(OCCUPIED, 2.0, true);
        let s = moving(-0.8, 0.0);
        let st = find_stop(&s, &sdf, &p(), 0.8 * p().max_brake).unwrap();
        assert!(st.end.speed.abs() < 1e-3);
        assert!(st.end.x < s.x);
    }
}
