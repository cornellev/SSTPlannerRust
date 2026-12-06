#[derive(Debug, Clone, Copy)]
pub struct VehicleParams {
    // dynamics
    pub max_accel: f32,        // m/s²
    pub max_speed: f32,        // m/s
    pub max_reverse: f32,      // m/s
    pub max_steer: f32,        // rad
    pub max_steer_rate: f32,   // rad/s
    pub max_lat_accel: f32,    // m/s²
    pub max_brake:f32 ,


    // geometry
    pub wheelbase: f32,        // m
    pub footprint_radius: f32, // m, radius of each collision circle
    pub safety_margin: f32,    // m, extra clearance required from obstacles
    pub footprint_offsets: [f32;4],//Meters of how much the 4 collision circles are ahead of the rear axle (negative = behind)
    pub plan_dt:f32, //how long each frame is
    pub check_spacing:f32, //meters (2 times the safety margin)
    pub cell_error: f32,   // m, worst-case error of a nearest-cell SDF lookup

}

impl Default for VehicleParams {
    fn default() -> Self {
        Self {
            max_accel: 1.2,
            max_speed: 3.0,
            max_reverse: 1.0,
            max_steer: 35.0_f32.to_radians(),
            max_steer_rate: 20.0_f32.to_radians(),
            max_lat_accel: 2.0,
            wheelbase: 0.6,
            footprint_radius: 0.4,
            safety_margin: 0.05,
            footprint_offsets:[0.1, 0.3667, 0.6333, 0.9],
            plan_dt:1.0/80.0,
            check_spacing:0.25,
            cell_error: 0.07,
            max_brake:2.4,
        }
    }
}

/// A car as described in an ev-sim vehicle manifest.
/// The first six fields are the manifest's `kinematics` block; the rest come from `boundingBox` and `wheels`.
/// Body x is forward, measured from the vehicle origin.
#[derive(Debug, Clone, Copy)]
pub struct SimVehicle {
    pub max_speed: f32,      // kinematics.maxSpeed (the sim also allows this much in reverse)
    pub max_accel: f32,      // kinematics.maxAcceleration
    pub max_decel: f32,      // kinematics.maxDeceleration (velocity mode brakes at up to this)
    pub max_steer: f32,      // kinematics.maxSteeringAngle (rad)
    pub max_steer_rate: f32, // kinematics.maxSteeringRate (rad/s)
    pub wheelbase: f32,      // kinematics.wheelbase
    pub length: f32,         // boundingBox.size.x
    pub width: f32,          // boundingBox.size.z
    pub body_center_x: f32,  // boundingBox.center.x
    pub rear_axle_x: f32,    // x of the rear wheels
}

/// Four circles along the body that together cover the whole rectangle.
/// Returns (offsets ahead of the rear axle, radius).
pub fn footprint_from_box(length: f32, width: f32, body_center_x: f32, rear_axle_x: f32) -> ([f32; 4], f32) {
    let rear_end = body_center_x - length / 2.0 - rear_axle_x; // negative: the body sticks out behind the axle
    let seg = length / 4.0;
    let offsets = [rear_end + 0.5 * seg, rear_end + 1.5 * seg, rear_end + 2.5 * seg, rear_end + 3.5 * seg];
    // each circle covers its quarter of the body, corners included
    let radius = ((width / 2.0).powi(2) + (seg / 2.0).powi(2)).sqrt();
    (offsets, radius)
}

impl VehicleParams {
    /// Distance ahead of the rear axle of the middle of the footprint (halfway between the first and last circle).
    pub fn body_centre_offset(&self) -> f32 {
        let o = &self.footprint_offsets;
        (o[0] + o[o.len() - 1]) / 2.0
    }

    /// Farthest any part of the footprint reaches from the rear axle (front or back).
    pub fn reach_from_axle(&self) -> f32 {
        self.footprint_offsets.iter().map(|o| o.abs()).fold(0.0_f32, f32::max) + self.footprint_radius
    }

    /// Planner parameters for a sim car.
    /// `max_lat_accel` (m/s²) is not in the manifest, so it is a planner choice (how hard we let it corner).
    /// `safety_margin` (m) is extra clearance on top of the footprint.
    pub fn from_sim(v: &SimVehicle, max_lat_accel: f32, safety_margin: f32) -> Self {
        let (footprint_offsets, footprint_radius) =
            footprint_from_box(v.length, v.width, v.body_center_x, v.rear_axle_x);
        Self {
            max_accel: v.max_accel,
            max_speed: v.max_speed,
            max_reverse: (0.3 * v.max_speed).min(2.0), // the sim allows full speed backwards; slow reversing makes SST prefer driving forwards
            max_steer: v.max_steer,
            max_steer_rate: v.max_steer_rate,
            max_lat_accel,
            max_brake: v.max_decel,
            wheelbase: v.wheelbase,
            footprint_radius,
            safety_margin,
            footprint_offsets,
            plan_dt: 1.0 / 80.0,
            check_spacing: 2.0 * safety_margin,
            cell_error: 0.07, // depends on the 0.05 m grid, not the car
        }
    }

    /// The onboarding `minicar` (auto-onboarding-fa26 run template): 0.30 m x 0.21 m, 1 m/s.
    pub fn minicar() -> Self {
        Self::from_sim(&SimVehicle {
            max_speed: 1.0, max_accel: 3.0, max_decel: 5.0,
            max_steer: 0.349066, max_steer_rate: 1.0471976, wheelbase: 0.18688,
            length: 0.297, width: 0.206, body_center_x: 0.0, rear_axle_x: -0.093454,
        }, 2.0, 0.02)
    }

    /// ev-sim built-in `big-car` (same kinematics as the `merceves` bundles): 2.69 m x 1.24 m, 20 m/s.
    /// Its manifest lists maxSteeringAngle = 0.49*pi (88 deg), which looks like a placeholder for a real car.
    pub fn big_car() -> Self {
        const INCH: f32 = 0.0254;
        Self::from_sim(&SimVehicle {
            max_speed: 20.0, max_accel: 3.5, max_decel: 6.0,
            max_steer: std::f32::consts::PI * 0.49, max_steer_rate: 1.5, wheelbase: 49.0 * INCH,
            length: 106.0 * INCH, width: 49.0 * INCH, body_center_x: 0.0, rear_axle_x: -0.75,
        }, 3.0, 0.1)
    }

    /// ev-sim built-in `igvc-car`: 0.99 m x 0.68 m, 8 m/s. Its manifest has no wheels, so the rear axle is assumed
    /// to sit half a wheelbase behind the centre.
    pub fn igvc_car() -> Self {
        const INCH: f32 = 0.0254;
        Self::from_sim(&SimVehicle {
            max_speed: 8.0, max_accel: 2.5, max_decel: 4.0,
            max_steer: 0.6, max_steer_rate: 1.0, wheelbase: 1.5,
            length: 38.933 * INCH, width: 26.94 * INCH, body_center_x: 0.0, rear_axle_x: -0.75,
        }, 3.0, 0.05)
    }

    /// ev-sim built-in `scenario-car` (traffic actor): 4.5 m x 2.0 m, 25 m/s.
    pub fn scenario_car() -> Self {
        Self::from_sim(&SimVehicle {
            max_speed: 25.0, max_accel: 4.0, max_decel: 7.0,
            max_steer: 0.6, max_steer_rate: 1.8, wheelbase: 2.52,
            length: 4.5, width: 2.0, body_center_x: 0.0, rear_axle_x: -1.26,
        }, 3.0, 0.1)
    }
}

#[cfg(test)] //Just my first RUST test (not actually useful icl)
mod tests {
    use super::*;

    #[test]
    fn min_turning_radius_makes_sense() {
        let p = VehicleParams::default();
        let r = p.wheelbase / p.max_steer.tan();
        assert!(r > 0.5 && r < 20.0, "radius was {r}");
    }

    /// Every corner of the body rectangle is inside one of the three circles.
    fn covers_box(p: &VehicleParams, length: f32, width: f32, body_center_x: f32, rear_axle_x: f32) {
        let x0 = body_center_x - length / 2.0 - rear_axle_x;
        for &x in &[x0, x0 + length] {
            for &y in &[-width / 2.0, width / 2.0] {
                let ok = p.footprint_offsets.iter().any(|o| ((x - o).powi(2) + y * y).sqrt() <= p.footprint_radius + 1e-5);
                assert!(ok, "corner ({x}, {y}) not covered");
            }
        }
    }

    #[test]
    fn presets_cover_their_bodies() {
        const INCH: f32 = 0.0254;
        covers_box(&VehicleParams::minicar(), 0.297, 0.206, 0.0, -0.093454);
        covers_box(&VehicleParams::big_car(), 106.0 * INCH, 49.0 * INCH, 0.0, -0.75);
        covers_box(&VehicleParams::igvc_car(), 38.933 * INCH, 26.94 * INCH, 0.0, -0.75);
        covers_box(&VehicleParams::scenario_car(), 4.5, 2.0, 0.0, -1.26);
    }

    #[test]
    fn big_car_footprint_numbers() {
        let p = VehicleParams::big_car();
        // body runs from 0.596 m behind the rear axle to 2.096 m ahead of it, in 4 pieces of 0.673 m
        let want = [-0.260, 0.413, 1.087, 1.760];
        for (o, w) in p.footprint_offsets.iter().zip(want) { assert!((o - w).abs() < 0.01, "offset {o} vs {w}"); }
        assert!((p.footprint_radius - 0.707).abs() < 0.01);
        assert!((p.body_centre_offset() - 0.75).abs() < 0.01);
        assert_eq!(p.max_brake, 6.0);
    }
}
