//! Everything that depends on which car we drive, in one place.
//!
//! The planner, safety check, mapping and controller are the same code for both cars; only these numbers change.

use crate::planning::PlanConfig;
use sst_planner::params::{SimVehicle, VehicleParams};

#[derive(Debug, Clone, Copy)]
pub struct Profile {
    pub name: &'static str,
    /// Car model for planning (with the planner's margin) and for the safety check (with the smaller safety margin).
    /// The difference absorbs tracking error, so normal driving never trips the safety check.
    pub params: VehicleParams,
    pub safe_params: VehicleParams,
    pub plan: PlanConfig,
    /// Our lidar map: cell size and extra margin around the course area (m).
    pub map_res: f32,
    pub map_margin: f32,
    /// The simulated 2D lidar: range (m) and angle between beams (deg). Must match the run's sensor.
    pub lidar_range: f32,
    pub lidar_step_deg: f32,
    /// Half the smallest obstacle we must not miss (m): the mapper only assumes the space between two lidar beams is
    /// free where the beams are closer together than this.
    pub wedge_max_gap: f32,
    /// Unknown cells this far around the car count as known (the lidar can't see right next to the car), m extra.
    pub disc_extra: f32,
    /// Controller: shortest speed look-ahead, and how close counts as having reached a cusp (m).
    pub min_lookahead: f32,
    pub cusp_tol: f32,
    /// Creeping speed for escape moves, and the speed cap while there is no path to the goal (m/s).
    pub escape_speed: f32,
    pub frontier_speed: f32,
    /// Retreat when stuck: breadcrumb spacing along the driven track, how far to back up, reversing speed.
    pub crumb_spacing: f32,
    pub retreat_dist: f32,
    pub retreat_speed: f32,
    /// The planner plans with this fraction of the steering range; the rest is left for the controller to correct
    /// tracking error with (with all of it, tight S-bends the steering can't follow in time under command lag).
    pub plan_steer_frac: f32,
    /// The planner's steering rate as a fraction of the car's (smaller = gentler steering changes in planned paths).
    pub plan_steer_rate_frac: f32,
}

/// Grid cell error for a given map resolution: worst-case distance error of a nearest-cell lookup.
fn with_cell_error(mut p: VehicleParams, map_res: f32) -> VehicleParams {
    p.cell_error = map_res * std::f32::consts::SQRT_2;
    p
}

/// The onboarding minicar (0.30 x 0.21 m, 1 m/s), from its vehicle manifest.
pub fn minicar() -> Profile {
    let car = SimVehicle {
        max_speed: 1.0, max_accel: 3.0, max_decel: 5.0,
        max_steer: 0.349066, max_steer_rate: 1.0471976, wheelbase: 0.18688,
        length: 0.297, width: 0.206, body_center_x: 0.0, rear_axle_x: -0.093454,
    };
    let map_res = 0.025;
    Profile {
        name: "minicar",
        params: with_cell_error(VehicleParams::from_sim(&car, 2.0, 0.07), map_res),
        safe_params: with_cell_error(VehicleParams::from_sim(&car, 2.0, 0.02), map_res),
        plan: PlanConfig::minicar(),
        map_res,
        map_margin: 1.0,
        lidar_range: 20.0,
        lidar_step_deg: 2.0,
        wedge_max_gap: 0.05,  // the course's boxes are 0.1 m
        disc_extra: 0.15,
        min_lookahead: 0.37,
        cusp_tol: 0.1,
        escape_speed: 0.25,
        frontier_speed: 0.3,
        crumb_spacing: 0.05,
        retreat_dist: 0.6,
        retreat_speed: 0.25,
        plan_steer_frac: 1.0,
        plan_steer_rate_frac: 1.0,
    }
}

/// The sim's built-in big car (2.69 x 1.24 m), from VehicleParams::big_car() (its vehicle manifest), with two changes:
/// * top speed capped at `max_speed` (the manifest allows 20 m/s)
/// * steering capped at 0.6 rad (34 deg). The manifest's 88 deg looks like a placeholder: no real car steers that far,
///   and near 90 deg the bicycle model (and the MPC's linearisation, which divides by cos² of the steering angle)
///   stops making sense. `max_steer` overrides it if you want the manifest value back.
pub fn big_car(max_speed: f32, max_steer: f32) -> Profile {
    let map_res = 0.1;
    let make = |margin: f32| {
        let mut p = VehicleParams::big_car();
        p.safety_margin = margin;
        p.check_spacing = 2.0 * margin;
        p.max_speed = max_speed;
        p.max_reverse = (0.3 * max_speed).min(2.0);
        p.max_steer = max_steer;
        with_cell_error(p, map_res)
    };
    Profile {
        name: "big-car",
        params: make(0.5),   // tracking error at 5-7 m/s on bends reaches ~0.45 m, so plan with more room
        safe_params: make(0.1),
        plan: PlanConfig::big_car(),
        map_res,
        map_margin: 3.0,
        lidar_range: 30.0,
        lidar_step_deg: 1.0,
        wedge_max_gap: 0.2,   // posts are 0.4 m
        disc_extra: 0.5,
        min_lookahead: 2.5,
        cusp_tol: 0.5,
        escape_speed: 0.5,
        frontier_speed: 3.0,
        crumb_spacing: 0.4,
        retreat_dist: 5.0,
        retreat_speed: 1.5,
        plan_steer_frac: 0.75,
        plan_steer_rate_frac: 1.0 / 3.0,   // 0.5 rad/s instead of 1.5
    }
}

/// The same profile for a map with a different cell size (the real car's grid): only the cell error changes.
pub fn with_map_res(mut prof: Profile, map_res: f32) -> Profile {
    prof.map_res = map_res;
    prof.params = with_cell_error(prof.params, map_res);
    prof.safe_params = with_cell_error(prof.safe_params, map_res);
    prof
}

/// A real car's measurements. Anything left `None` keeps the profile's (the sim big car's) value.
#[derive(Debug, Default, Clone, Copy)]
pub struct CarSpec {
    /// Body length and width (m), bumper to bumper and side to side (mirrors excluded).
    pub length: Option<f32>,
    pub width: Option<f32>,
    /// Front axle to rear axle (m).
    pub wheelbase: Option<f32>,
    /// Rear axle to the back of the body (m): where the body sits around the rear axle.
    pub rear_overhang: Option<f32>,
    /// How fast the front wheels can turn (rad/s), and the hardest acceleration / braking (m/s²).
    pub max_steer_rate: Option<f32>,
    pub max_accel: Option<f32>,
    pub max_brake: Option<f32>,
}

/// `prof` with a real car's measurements: footprint (4 circles over the body), wheelbase and limits, in both the
/// planner's and the safety check's car model.
pub fn with_car(mut prof: Profile, spec: &CarSpec) -> Profile {
    for p in [&mut prof.params, &mut prof.safe_params] {
        // the profile's current body, recovered from its footprint (body centre is 0 in the sim's convention)
        let seg = (p.footprint_offsets[1] - p.footprint_offsets[0]).abs().max(1e-3); // circles are a quarter-length apart
        let old_len = 4.0 * seg;
        let old_width = 2.0 * (p.footprint_radius.powi(2) - (seg / 2.0).powi(2)).max(0.0).sqrt();
        let old_overhang = -(p.footprint_offsets[0] - 0.5 * seg);
        let length = spec.length.unwrap_or(old_len);
        let width = spec.width.unwrap_or(old_width);
        let overhang = spec.rear_overhang.unwrap_or(old_overhang);
        let (offsets, radius) = sst_planner::params::footprint_from_box(length, width, 0.0, overhang - length / 2.0);
        p.footprint_offsets = offsets;
        p.footprint_radius = radius;
        if let Some(v) = spec.wheelbase { p.wheelbase = v; }
        if let Some(v) = spec.max_steer_rate { p.max_steer_rate = v; }
        if let Some(v) = spec.max_accel { p.max_accel = v; }
        if let Some(v) = spec.max_brake { p.max_brake = v; }
    }
    prof
}

/// Pick the profile from the car's length in run_info (the minicar is 0.3 m long, the big car 2.7 m).
pub fn for_car(length_m: f64, max_speed: f32, max_steer: f32) -> Profile {
    if length_m > 1.0 { big_car(max_speed, max_steer) } else { minicar() }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn with_car_keeps_the_sim_car_when_nothing_is_given_and_rebuilds_the_footprint_otherwise() {
        let base = big_car(5.0, 0.6);
        let same = with_car(base, &CarSpec::default());
        for (a, b) in same.params.footprint_offsets.iter().zip(base.params.footprint_offsets) { assert!((a - b).abs() < 1e-4); }
        assert!((same.params.footprint_radius - base.params.footprint_radius).abs() < 1e-4);
        // a 3.0 x 1.5 m car, rear axle 0.8 m from the back
        let c = with_car(base, &CarSpec { length: Some(3.0), width: Some(1.5), rear_overhang: Some(0.8), max_brake: Some(3.0), ..Default::default() });
        let p = c.params;
        let back = p.footprint_offsets[0] - 3.0 / 8.0;   // first circle sits half a quarter-length from the back
        let front = p.footprint_offsets[3] + 3.0 / 8.0;
        assert!((back + 0.8).abs() < 1e-4 && (front - 2.2).abs() < 1e-4, "body from -0.8 to 2.2 m, got {back} .. {front}");
        assert!(p.footprint_radius >= 0.75, "circles cover the half-width");
        assert_eq!(p.max_brake, 3.0);
        assert_eq!(c.safe_params.max_brake, 3.0);
    }
}
