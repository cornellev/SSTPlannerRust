//! Command delay compensation.
//!
//! A command does not act the moment it is sent: it takes `delay` seconds to reach the car (transport, the
//! simulator's step, the actuator). So a controller looking at the car's *measured* state is always reacting to
//! the past. Fix: remember the commands already sent, and before computing a new one, predict where the car will
//! be when the new command finally takes effect by replaying the commands still "in flight" through the car model.
//! Then control from that predicted state.

use crate::params::VehicleParams;
use crate::propogate::step;
use crate::state::State;
use std::collections::VecDeque;

#[derive(Default)]
pub struct CommandHistory {
    /// (time sent in seconds, speed, steering)
    sent: VecDeque<(f64, f32, f32)>,
}

impl CommandHistory {
    pub fn new() -> Self { Self::default() }

    /// Remember a command sent at time `t` (seconds, same clock as `predict`'s `t_now`).
    pub fn push(&mut self, t: f64, speed: f32, steering: f32) {
        self.sent.push_back((t, speed, steering));
        while self.sent.len() > 200 { self.sent.pop_front(); }
    }

    /// The command acting on the car at time `t` (the last one sent at or before `t - delay`), if any.
    fn acting(&self, t: f64, delay: f32) -> Option<(f32, f32)> {
        self.sent.iter().rev().find(|c| c.0 <= t - delay as f64 + 1e-9).map(|c| (c.1, c.2))
    }

    /// Where `car` (measured at time `t_now`) will be `delay` seconds later, given the commands already sent.
    /// The car moves towards each command's speed and steering within its acceleration, braking and steering-rate
    /// limits, like the simulator does.
    pub fn predict(&self, car: &State, t_now: f64, delay: f32, p: &VehicleParams) -> State {
        let mut s = *car;
        let frames = (delay / p.plan_dt).round() as usize;
        for k in 0..frames {
            let t = t_now + (k as f32 * p.plan_dt) as f64;
            let Some((v, steer)) = self.acting(t, delay) else { s = step(&s, 0.0, 0.0, p); continue };
            let accel = ((v - s.speed) / p.plan_dt).clamp(-p.max_brake, p.max_accel);
            let rate = ((steer - s.steering) / p.plan_dt).clamp(-p.max_steer_rate, p.max_steer_rate);
            s = step(&s, accel, rate, p);
        }
        s
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn p() -> VehicleParams { VehicleParams::minicar() }

    #[test]
    fn no_delay_means_no_prediction() {
        let h = CommandHistory::new();
        let car = State { x: 1.0, y: 2.0, heading: 0.3, speed: 0.5, steering: 0.1 };
        assert_eq!(h.predict(&car, 10.0, 0.0, &p()), car);
    }

    #[test]
    fn in_flight_commands_are_replayed() {
        // car driving straight at 0.8 m/s; a full-left command was sent 0.1 s ago and the delay is 0.3 s,
        // so it takes effect 0.2 s into the prediction: the predicted car must have turned left and moved ~0.24 m
        let mut h = CommandHistory::new();
        h.push(9.0, 0.8, 0.0);
        h.push(9.9, 0.8, 0.35);
        let car = State { x: 0.0, y: 0.0, heading: 0.0, speed: 0.8, steering: 0.0 };
        let s = h.predict(&car, 10.0, 0.3, &p());
        assert!((s.x - 0.24).abs() < 0.02, "moved {:.3}", s.x);
        assert!(s.steering > 0.0, "the left command should have started turning the wheel");
        assert!(s.heading >= 0.0);
    }

    #[test]
    fn a_stop_command_in_flight_slows_the_prediction() {
        let mut h = CommandHistory::new();
        h.push(9.5, 0.0, 0.0);
        let car = State { x: 0.0, y: 0.0, heading: 0.0, speed: 0.8, steering: 0.0 };
        let s = h.predict(&car, 10.0, 0.3, &p());
        assert!(s.speed < 0.8);
    }
}
