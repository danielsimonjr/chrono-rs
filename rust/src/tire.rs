//! Fiala tire forces in the ISO contact frame. Ported from
//! `src/chrono_vehicle/wheeled_vehicle/tire/ChFialaTire.cpp` and
//! `src/chrono_models/vehicle/hmmwv/tire/HMMWV_FialaTire.cpp`.
//! Terrain intersection and transformation into the world frame are external.

use crate::{functions::sine_step, math::Vec3};

/// Tire parameters used by Chrono's Fiala contact patch calculation.
#[derive(Clone, Copy, Debug)]
pub struct Fiala {
    /// Width in meters.
    pub width: f64,
    /// Longitudinal stiffness in N per unit slip.
    pub c_slip: f64,
    /// Cornering stiffness in N/rad.
    pub c_alpha: f64,
    /// Sliding friction coefficient.
    pub u_min: f64,
    /// Friction coefficient at zero slip.
    pub u_max: f64,
    /// Road friction coefficient used for calibration.
    pub mu_0: f64,
}

impl Fiala {
    pub const HMMWV: Self = Self {
        width: 318.0 / 1000.0, // 318 mm
        c_slip: 193929.0,
        c_alpha: 50000.0,
        u_min: 0.5568,
        u_max: 0.9835,
        mu_0: 0.8,
    };

    pub(crate) fn valid(self) -> bool {
        [
            self.width,
            self.c_slip,
            self.c_alpha,
            self.u_min,
            self.u_max,
            self.mu_0,
        ]
        .into_iter()
        .all(|x| x.is_finite() && x > 0.)
            && self.u_min <= self.u_max
    }

    /// Return longitudinal force, lateral force (N) and aligning moment (N m).
    /// Inputs are slip ratio, slip angle (radians), normal load (N) and road
    /// friction (clamped to 0.1–1). Invalid inputs or parameters yield NaNs.
    pub fn patch_forces(self, kappa: f64, alpha: f64, fz: f64, mu: f64) -> [f64; 3] {
        if ![kappa, alpha, fz, mu].into_iter().all(f64::is_finite)
            || fz < 0.0
            || alpha.abs() > std::f64::consts::FRAC_PI_2
            || !self.valid()
        {
            return [f64::NAN; 3];
        }
        if fz == 0.0 {
            return [0.0; 3];
        }

        let tangent = alpha.tan().abs();
        let slip = kappa.hypot(tangent).min(1.0);
        let u = self.u_max - (self.u_max - self.u_min) * slip;
        // Chrono computes both thresholds before scaling by local friction.
        let critical_slip = u * fz / (2.0 * self.c_slip);
        let critical_angle = (3.0 * u * fz / self.c_alpha).atan();
        let limit = u * (mu.clamp(0.1, 1.0) / self.mu_0) * fz;

        let fx = if kappa.abs() < critical_slip || kappa == 0.0 {
            self.c_slip * kappa
        } else {
            kappa.signum() * (limit - limit.powi(2) / (4.0 * kappa.abs() * self.c_slip))
        };
        if alpha == 0.0 {
            return [fx, 0.0, 0.0];
        }
        let signed_limit = limit * alpha.signum();
        if alpha.abs() > critical_angle {
            return [fx, -signed_limit, 0.0];
        }
        let h = 1.0 - self.c_alpha * tangent / (3.0 * limit);
        let h3 = h.powi(3);
        [
            fx,
            -signed_limit * (1.0 - h3),
            signed_limit * self.width * (1.0 - h) * h3,
        ]
    }

    /// Evaluate slip and rolling resistance after the vertical force law.
    pub(crate) fn loaded_contact(
        self,
        velocity: Vec3,
        omega: f64,
        friction: f64,
        fz: f64,
        loaded_radius: f64,
        rolling_resistance: f64,
    ) -> [f64; 5] {
        let speed = velocity.x.abs();
        if speed == 0. || fz == 0. {
            return [0., 0., fz, 0., 0.];
        }
        let slip = (omega * loaded_radius - velocity.x) / speed;
        let angle = velocity.y.atan2(speed);
        let [fx, fy, mz] = self.patch_forces(slip, angle, fz, friction);
        let my = if omega == 0. {
            0.
        } else {
            -sine_step(speed, 0.125, 0., 0.5, 1.)[0] * rolling_resistance * fz * omega.signum()
        };
        [fx, fy, fz, my, mz]
    }
}

/// HMMWV forces and moments `[Fx, Fy, Fz, My, Mz]` in N and N m.
/// Supply penetration (m), wheel-center velocities (m/s, positive z upward),
/// spin (rad/s) and road friction. Nonpositive penetration means no contact.
/// Nonfinite inputs and penetration beyond the unloaded radius yield NaNs.
pub fn hmmwv_contact(depth: f64, vx: f64, vy: f64, vz: f64, omega: f64, mu: f64) -> [f64; 5] {
    const RADIUS: f64 = 0.47;
    if ![depth, vx, vy, vz, omega, mu]
        .into_iter()
        .all(f64::is_finite)
        || depth > RADIUS
    {
        return [f64::NAN; 5];
    }
    if depth <= 0.0 {
        return [0.0; 5];
    }
    // The tabulated stiffness is linear up to 0.25 m and doubles beyond it.
    let spring = if depth <= 0.25 {
        580000.0 * depth
    } else {
        145000.0 + 1160000.0 * (depth - 0.25)
    };
    let fz = (spring - 75.0 * vz).max(0.0);
    Fiala::HMMWV.loaded_contact(Vec3::new(vx, vy, vz), omega, mu, fz, RADIUS - depth, 0.015)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn agrees_with_cpp_patch_forces() {
        // Reference values generated using ChFialaTire::FialaPatchForces
        // with the HMMWV parameters, covering adhesion and sliding.
        for (kappa, alpha, mu, expected) in [
            (
                0.001,
                0.05,
                0.8,
                [193.929, -1999.024658167006, 127.45996777328249],
            ),
            (
                0.1,
                0.05,
                0.6,
                [2705.7568878535612, -1832.3607734679767, 92.111354278822],
            ),
            (0.1, 0.5, 0.8, [2871.130714054549, -2986.0782365330924, 0.0]),
        ] {
            for sign in [-1.0, 1.0] {
                let forces = Fiala::HMMWV.patch_forces(sign * kappa, sign * alpha, 4000.0, mu);
                for (actual, target) in forces.into_iter().zip(expected) {
                    assert!((actual - sign * target).abs() < 1e-9);
                }
            }
        }
    }

    #[test]
    fn no_load_and_invalid_parameters() {
        let tire = Fiala::HMMWV;
        assert_eq!(tire.patch_forces(0., 0., 0., 0.8), [0.; 3]);
        assert!(tire
            .patch_forces(0., 0., -1., 0.8)
            .into_iter()
            .all(f64::is_nan));
        let invalid = Fiala {
            c_alpha: 0.,
            ..tire
        };
        assert!(invalid
            .patch_forces(0., 0., 4000., 0.8)
            .into_iter()
            .all(f64::is_nan));
    }

    #[test]
    fn contact_load_and_rolling_resistance() {
        assert_eq!(hmmwv_contact(0., 2., 0., -1., 4., 0.8), [0.; 5]);
        assert_eq!(hmmwv_contact(0.001, 2., 0., 10., 4., 0.8), [0.; 5]);
        assert_eq!(
            hmmwv_contact(0.05, 0., 0., -1., 4., 0.8),
            [0., 0., 29075., 0., 0.]
        );
        assert!((hmmwv_contact(0.30, 0., 0., 0., 0., 0.8)[2] - 203000.).abs() < 1e-9);
        for sign in [-1., 1.] {
            let [fx, fy, fz, my, mz] = hmmwv_contact(0.05, sign * 4.2, 0., 0., sign * 10., 0.8);
            assert!(fx.abs() < 1e-9);
            assert_eq!([fy, fz, my, mz], [0., 29000., -435. * sign, 0.]);
        }
        assert_eq!(hmmwv_contact(0.05, 0.1, 0., 0., 1., 0.8)[3], 0.);
        assert_eq!(hmmwv_contact(0.05, 4.2, 0., 0., 0., 0.8)[3], 0.);
    }
}
