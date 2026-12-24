//! Seven vertical degrees of freedom for the reduced HMMWV.
//!
//! Linearized about static equilibrium, with heave, nose-up pitch, left-side-up
//! roll and four independent unsprung masses. Spring and damping rates are
//! projected onto vertical travel using the shock hardpoints in
//! HMMWV_DoubleWishboneReduced.cpp. This omits camber, bump stops and changes
//! in motion ratio. Terrain inputs are elevations at the wheel centers' XY
//! locations. Sloped terrain does not tilt the direction of tire forces.

use crate::math::Vec3;
use crate::tire::hmmwv_contact;
use crate::vehicle::{load, radius, Error, CG, CORNER_MASS, OFFSETS};

const SPRUNG_MASS: f64 = 2086.52;
const PITCH_INERTIA: f64 = 2955.66;
const ROLL_INERTIA: f64 = 1078.52;
// Chassis COM lies 0.213 m above the spindle plane (HMMWV_Chassis.cpp).
const CG_HEIGHT: f64 = 0.46 + 0.213;
const TIRE_RADIUS: f64 = 0.47;

fn coefficients(i: usize) -> (f64, f64) {
    // Spring and damper rates in lbf/in and lbf s/in. Shock axis from
    // SHOCK_U to SHOCK_C in inches. Project both displacement and force.
    let (k, c, axis) = if i < 2 {
        (954.0, 128.25, Vec3::new(0.27, -3.10, 14.24))
    } else {
        (2108.0, 200.0, Vec3::new(0.0, -2.77, 14.23))
    };
    let factor = 175.12677 * axis.z * axis.z / axis.norm_squared();
    (k * factor, c * factor)
}

/// Suspension state in SI units. Wheel arrays follow FL, FR, RL, RR order.
#[derive(Debug, Clone)]
pub struct Suspension {
    /// Vertical displacement from the initial equilibrium, positive upward.
    pub heave: f64,
    pub heave_rate: f64,
    /// Nose-up angle in radians.
    pub pitch: f64,
    pub pitch_rate: f64,
    /// Left-side-up angle in radians.
    pub roll: f64,
    pub roll_rate: f64,
    /// Absolute wheel center elevations, in meters.
    pub wheel_heights: [f64; 4],
    pub wheel_rates: [f64; 4],
    /// Nonnegative tire forces in newtons, zero when airborne.
    pub normal_loads: [f64; 4],
    rest: [f64; 4],
    pub(crate) road: [f64; 4],
}

impl Suspension {
    pub(crate) fn new(road: [f64; 4]) -> Result<Self, Error> {
        if !road.iter().all(|h| h.is_finite()) {
            return Err(Error::InvalidInput);
        }
        let rest = std::array::from_fn(|i| road[i] + radius(i));
        let mut s = Self {
            heave: 0.0,
            heave_rate: 0.0,
            pitch: 0.0,
            pitch_rate: 0.0,
            roll: 0.0,
            roll_rate: 0.0,
            wheel_heights: rest,
            wheel_rates: [0.0; 4],
            normal_loads: [0.0; 4],
            rest,
            road,
        };
        s.update_loads(road)?;
        Ok(s)
    }

    pub(crate) fn update_loads(&mut self, road: [f64; 4]) -> Result<(), Error> {
        self.road = road;
        for (i, &height) in road.iter().enumerate() {
            let depth = TIRE_RADIUS - (self.wheel_heights[i] - height);
            // The vertical Fiala law includes damping and a unilateral
            // stiffness curve. A step higher than the axle is outside its domain.
            let normal = hmmwv_contact(depth, 0.0, 0.0, self.wheel_rates[i], 0.0, 0.8)[2];
            if !normal.is_finite() {
                return Err(Error::InvalidState);
            }
            self.normal_loads[i] = normal;
        }
        Ok(())
    }

    pub(crate) fn rolling_radius(&self, i: usize) -> f64 {
        (self.wheel_heights[i] - self.road[i]).min(TIRE_RADIUS)
    }

    /// Forces are perturbations from the static preload. A horizontal force
    /// at the road rotates the sprung body about its center of mass.
    pub(crate) fn advance(&mut self, dt: f64, traction: Vec3) -> Result<f64, Error> {
        let mut vertical = 0.0;
        let mut pitch_moment = traction.x * CG_HEIGHT;
        let mut roll_moment = traction.y * CG_HEIGHT;
        for (i, offset) in OFFSETS.iter().enumerate() {
            // OFFSETS are relative to the aggregate mass center.
            let x = offset.x + CG - 0.056;
            let y = offset.y;
            let body_z = self.heave + x * self.pitch + y * self.roll;
            let body_rate = self.heave_rate + x * self.pitch_rate + y * self.roll_rate;
            let (k, c) = coefficients(i);
            let support = k * (self.wheel_heights[i] - self.rest[i] - body_z)
                + c * (self.wheel_rates[i] - body_rate);
            vertical += support;
            pitch_moment += support * x;
            roll_moment += support * y;
            let unsprung = self.normal_loads[i] - load(i) - support;
            self.wheel_rates[i] += dt * unsprung / CORNER_MASS;
            self.wheel_heights[i] += dt * self.wheel_rates[i];
        }
        let acceleration = vertical / SPRUNG_MASS;
        self.heave_rate += dt * acceleration;
        self.pitch_rate += dt * pitch_moment / PITCH_INERTIA;
        self.roll_rate += dt * roll_moment / ROLL_INERTIA;
        self.heave += dt * self.heave_rate;
        self.pitch += dt * self.pitch_rate;
        self.roll += dt * self.roll_rate;
        if ![
            self.heave,
            self.pitch,
            self.roll,
            self.heave_rate,
            self.pitch_rate,
            self.roll_rate,
        ]
        .iter()
        .all(|v| v.is_finite())
        {
            return Err(Error::InvalidState);
        }
        self.update_loads(self.road)?;
        Ok(acceleration)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::vehicle::Vehicle;

    fn car(speed: f64) -> Vehicle {
        let mut v = Vehicle::new(Vec3::Z, 0.0, speed).unwrap();
        v.enable_suspension([0.0; 4]).unwrap();
        v
    }

    #[test]
    fn static_equilibrium_and_constant_height_step() {
        let mut v = car(0.);
        v.step(0.5, [0.; 3], [0.8; 4]).unwrap();
        let rest = v.suspension.as_ref().unwrap();
        assert!(rest.pitch.abs() + rest.roll.abs() + rest.heave.abs() < 1e-12);
        for (i, &force) in rest.normal_loads.iter().enumerate() {
            assert!((force - load(i)).abs() < 1e-8);
        }
        v.step_on_terrain(0.01, [0.; 3], [0.8; 4], [0.02; 4])
            .unwrap();
        assert!(v.velocity.z > 0.);
        for _ in 0..3 {
            v.step(1., [0.; 3], [0.8; 4]).unwrap();
        }
        assert!((v.position.z - 1.02).abs() < 1e-5);
        let s = v.suspension.as_ref().unwrap();
        assert!((s.heave - 0.02).abs() < 1e-5);
        assert!(s.roll.abs() + s.pitch.abs() < 1e-5);
    }

    #[test]
    fn longitudinal_and_lateral_forces_transfer_load() {
        let mut v = car(0.);
        v.step(0.3, [0., 1., 0.], [0.8; 4]).unwrap();
        let s = v.suspension.as_ref().unwrap();
        assert!(s.pitch > 0.0);
        assert!(s.normal_loads[0] < load(0) && s.normal_loads[2] > load(2));
        let mut v = car(10.);
        v.step(0.3, [0., 0., 1.], [0.8; 4]).unwrap();
        let s = v.suspension.as_ref().unwrap();
        assert!(s.pitch < 0.0);
        assert!(s.normal_loads[0] > load(0) && s.normal_loads[2] < load(2));
        let mut v = car(10.);
        v.step(0.4, [0.3, 0., 0.], [0.8; 4]).unwrap();
        let s = v.suspension.as_ref().unwrap();
        assert!(s.roll > 0.0);
        assert!(s.normal_loads[0] < s.normal_loads[1] && s.normal_loads[2] < s.normal_loads[3]);
    }

    #[test]
    fn airborne_wheels_spin_without_traction_and_recontact() {
        let mut v = car(0.);
        v.step_on_terrain(0.01, [0., 1., 0.], [0.8; 4], [-0.05; 4])
            .unwrap();
        assert_eq!(v.suspension.as_ref().unwrap().normal_loads, [0.; 4]);
        assert!(v.wheel_speeds[0] > 0.0);
        assert_eq!(v.speed(), 0.0);
        assert!(v.velocity.z < 0.0);
        v.step(0.4, [0., 1., 0.], [0.8; 4]).unwrap();
        assert!(v.speed() > 0.2);
        assert!(v
            .suspension
            .as_ref()
            .unwrap()
            .normal_loads
            .iter()
            .all(|&f| f > 0.0));
    }

    #[test]
    fn asymmetric_bump_and_invalid_height_rollback() {
        let mut v = car(0.);
        let original = v.wheel_positions();
        let road = [0.03, 0., 0., 0.];
        v.step_on_terrain(0.02, [0.; 3], [0.8; 4], road).unwrap();
        let s = v.suspension.as_ref().unwrap();
        assert!(s.roll > 0. && s.pitch > 0.);
        let points = v.wheel_positions();
        assert!(points[0].z > original[0].z);
        assert!(v.step_on_terrain(0.01, [0.; 3], [0.8; 4], [1.; 4]).is_err());
        assert_eq!(v.wheel_positions(), points);
        assert_eq!(v.time, 0.02);
        v.disable_suspension();
        let z = v.position.z;
        v.step(0.02, [0.; 3], [0.8; 4]).unwrap();
        assert_eq!(v.position.z, z);
    }
}
