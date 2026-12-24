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
    /// friction, clamped to the float bounds 0.1f and 1 of Chrono. Invalid
    /// inputs or parameters yield NaNs.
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
        let slip = crate::math::hypot(kappa, tangent).min(1.0);
        let u = self.u_max - (self.u_max - self.u_min) * slip;
        // Chrono computes both thresholds before scaling by local friction.
        let critical_slip = u * fz / (2.0 * self.c_slip);
        let critical_angle = (3.0 * u * fz / self.c_alpha).atan();
        // The float clamp of ChFialaTire::Synchronize: 0.1f widens to 0.10000000149011612.
        let limit = u * (mu.clamp(f64::from(0.1_f32), 1.0) / self.mu_0) * fz;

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

/// Widest tire accepted by [estimate_inertia], in mm. The sidewall search
/// then takes at most 2.5 million steps of 1 µm.
pub const MAX_ESTIMATE_WIDTH_MM: f64 = 5000.;

/// Largest sidewall thickness, in m, that [estimate_inertia] searches with
/// `compiled_quirks` (ten million steps of 1 µm).
pub const MAX_QUIRK_THICKNESS: f64 = 10.;

/// ChTire::EstimateInertia: principal moments of inertia (kg·m², spin axis
/// Y) of a rubber tire of density 1050 kg/m³ from its width (mm), aspect
/// ratio (percent of the width), rim diameter (inch) and mass (kg). The
/// sidewall thickness t grows in steps of 1 µm, accumulated as in Chrono,
/// until the tread (thickness `thickness_factor` t) and both sidewalls reach
/// the mass. Chrono's default thickness factor is 2.
///
/// Chrono takes the tread inner radius as r - factor·t for the mass and the
/// tipping inertia but as r - 2t for the spin inertia
/// (ChTire.cpp:512-513). The documented model uses the factor in all three;
/// `compiled_quirks` reproduces r - 2t. Both agree for the default factor.
///
/// Returns None for nonfinite or nonpositive width, aspect ratio, mass or
/// factor, a negative rim diameter, a width above [MAX_ESTIMATE_WIDTH_MM],
/// and, in the documented mode, a mass that a solid tire of this size cannot
/// reach: the search stops when the sidewalls meet or the tread fills the
/// section. Chrono's loop (ChTire.cpp:503) runs on through negative tread
/// and sidewall volumes until the cubic terms reach the mass, e.g. 315 mm,
/// 80 %, 22.5 in and 180 kg give a sidewall thicker than the section;
/// `compiled_quirks` reproduces that result, up to a thickness of
/// [MAX_QUIRK_THICKNESS] m.
pub fn estimate_inertia(
    tire_width: f64,
    aspect_ratio: f64,
    rim_diameter: f64,
    tire_mass: f64,
    thickness_factor: f64,
    compiled_quirks: bool,
) -> Option<Vec3> {
    if ![
        tire_width,
        aspect_ratio,
        rim_diameter,
        tire_mass,
        thickness_factor,
    ]
    .into_iter()
    .all(f64::is_finite)
        || [tire_width, aspect_ratio, tire_mass, thickness_factor]
            .into_iter()
            .any(|v| v <= 0.)
        || rim_diameter < 0.
        || tire_width > MAX_ESTIMATE_WIDTH_MM
    {
        return None;
    }
    use std::f64::consts::PI;
    const RHO: f64 = 1050.;
    let volume =
        |outer: f64, inner: f64, height: f64| PI * height * (outer * outer - inner * inner);
    let rotating = |mass: f64, outer: f64, inner: f64| mass * (outer * outer + inner * inner) / 2.;
    let tipping = |mass: f64, outer: f64, inner: f64, height: f64| {
        mass * (3. * (outer * outer + inner * inner) + height * height) / 12.
    };
    let width = tire_width / 1000.;
    let section = (aspect_ratio / 100.) * width;
    let r_rim = (rim_diameter / 2.) * 0.0254;
    let r_tire = r_rim + section;
    let f = thickness_factor;
    let (mut t, mut m_test) = (0., 0.);
    while tire_mass - m_test > 0. {
        t += 1e-6;
        let unphysical = 2. * t >= width || f * t >= section || t >= section;
        if (unphysical && !compiled_quirks) || t > MAX_QUIRK_THICKNESS {
            return None;
        }
        m_test = RHO
            * (volume(r_tire, r_tire - f * t, width - 2. * t) + 2. * volume(r_tire - t, r_rim, t));
    }
    let r_steiner = (width - t) / 2.;
    let m_tread = RHO * volume(r_tire, r_tire - f * t, width - 2. * t);
    let spin_inner = if compiled_quirks { 2. * t } else { f * t };
    let rot_tread = rotating(m_tread, r_tire, r_tire - spin_inner);
    let tip_tread = tipping(m_tread, r_tire, r_tire - f * t, width - 2. * t);
    let m_side = RHO * volume(r_tire - t, r_rim, t);
    let rot_side = rotating(m_side, r_tire - t, r_rim);
    let tip_side = tipping(m_side, r_tire - t, r_rim, t) + m_side * r_steiner.powi(2);
    let tip = tip_tread + 2. * tip_side;
    let inertia = Vec3::new(tip, rot_tread + 2. * rot_side, tip);
    inertia.is_finite().then_some(inertia)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn estimated_inertia_matches_a_solid_tire_and_rejects_unreachable_mass() {
        // 315/80 R22.5 truck tire of 70 kg; with the default factor the
        // documented and compiled spin inertia agree.
        let a = estimate_inertia(315., 80., 22.5, 70., 2., false).unwrap();
        assert_eq!(a, estimate_inertia(315., 80., 22.5, 70., 2., true).unwrap());
        assert_eq!(a.x, a.z);
        assert!(a.y > a.x && a.x > 0.);
        // A factor of 3 changes only the spin moment between the two modes;
        // the documented one uses the thicker tread, so it is smaller.
        let d = estimate_inertia(315., 80., 22.5, 70., 3., false).unwrap();
        let q = estimate_inertia(315., 80., 22.5, 70., 3., true).unwrap();
        assert_eq!((d.x, d.z), (q.x, q.z));
        assert!(d.y < q.y);
        for bad in [
            (0., 80., 22.5, 70., 2.),
            (315., -80., 22.5, 70., 2.),
            (315., 80., -1., 70., 2.),
            (315., 80., 22.5, 0., 2.),
            (315., 80., 22.5, 70., 0.),
            (315., 80., 22.5, f64::NAN, 2.),
            (MAX_ESTIMATE_WIDTH_MM * 1.01, 80., 22.5, 70., 2.),
            // Heavier than the solid section: rejected in the documented mode.
            (315., 80., 22.5, 5000., 2.),
        ] {
            assert!(estimate_inertia(bad.0, bad.1, bad.2, bad.3, bad.4, false).is_none());
        }
    }

    #[test]
    fn friction_clamps_at_the_float_lower_bound() {
        // ChFialaTire::Synchronize clamps a float friction to [0.1f, 1.0f]
        // (ChFialaTire.cpp:78): the lower bound is 0.1 rounded to single
        // precision, 0.10000000149011612.
        let low = f64::from(0.1_f32);
        for (kappa, alpha) in [(0.5, 0.3), (-0.2, -0.6)] {
            let below = Fiala::HMMWV.patch_forces(kappa, alpha, 4000., 0.05);
            assert_eq!(below, Fiala::HMMWV.patch_forces(kappa, alpha, 4000., low));
            // 0.1 lies below 0.1f and is raised to it.
            assert_eq!(below, Fiala::HMMWV.patch_forces(kappa, alpha, 4000., 0.1));
        }
        let contact = hmmwv_contact(0.05, 5., 1., 0., 0., 0.);
        assert_eq!(contact, hmmwv_contact(0.05, 5., 1., 0., 0., low));
    }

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
