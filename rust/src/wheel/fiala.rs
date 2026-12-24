//! Configurable Fiala model from FialaTire.cpp and ChFialaTire.cpp.
use crate::{math::Vec3, shaft::lookup, tire::Fiala};

#[derive(Clone, Debug)]
pub struct FialaTire {
    /// Tire mass in kg.
    pub mass: f64,
    /// Principal moments of inertia in kg·m².
    pub inertia: Vec3,
    /// Unloaded radius in metres.
    pub radius: f64,
    /// Linear vertical stiffness in N/m, used only with an empty curve.
    pub stiffness: f64,
    /// Vertical damping in N·s/m.
    pub damping: f64,
    pub rolling_resistance: f64,
    /// Optional (penetration in m, spring force in N) knots.
    pub curve: Vec<[f64; 2]>,
    pub patch: Fiala,
}

impl FialaTire {
    pub fn valid(&self) -> bool {
        [
            self.mass,
            self.inertia.x,
            self.inertia.y,
            self.inertia.z,
            self.radius,
            self.stiffness,
        ]
        .into_iter()
        .all(|v| v.is_finite() && v > 0.)
            && self.patch.valid()
            && [self.damping, self.rolling_resistance]
                .into_iter()
                .all(|v| v.is_finite() && v >= 0.)
            && self.curve.len() != 1
            && self
                .curve
                .iter()
                .flatten()
                .all(|&v| v.is_finite() && v >= 0.)
            && self.curve.windows(2).all(|w| w[0][0] < w[1][0])
            && self.final_slope().is_finite()
    }

    fn final_slope(&self) -> f64 {
        match self.curve.as_slice() {
            [.., [x0, y0], [x1, y1]] => (y1 - y0) / (x1 - x0),
            _ => self.stiffness,
        }
    }

    /// Instantaneous ISO contact-frame forces and moments [Fx, Fy, Fz, My, Mz]
    /// in N and N·m. Supply penetration in metres, wheel center velocity in
    /// m/s (+Z upward), spin in rad/s, and terrain friction. Nonpositive
    /// penetration or a separating contact with no compressive load gives zero.
    pub fn contact(
        &self,
        depth: f64,
        velocity: Vec3,
        omega: f64,
        friction: f64,
    ) -> Option<[f64; 5]> {
        if !self.valid() {
            return None;
        }
        self.contact_validated(depth, velocity, omega, friction)
    }

    // Mounted tires and their tables are immutable after validation.
    pub(super) fn contact_validated(
        &self,
        depth: f64,
        velocity: Vec3,
        omega: f64,
        friction: f64,
    ) -> Option<[f64; 5]> {
        if !velocity.is_finite()
            || ![depth, omega, friction].into_iter().all(f64::is_finite)
            || depth > self.radius
        {
            return None;
        }
        if depth <= 0. {
            return Some([0.; 5]);
        }

        let spring = match self.curve.last() {
            None => self.stiffness * depth,
            Some(&[end, load]) if depth > end => load + self.final_slope() * (depth - end),
            Some(_) => lookup(&self.curve, depth),
        };
        let fz = spring - self.damping * velocity.z;
        if !fz.is_finite() {
            return None;
        }
        if fz <= 0. {
            return Some([0.; 5]);
        }
        let contact = self.patch.loaded_contact(
            velocity,
            omega,
            friction,
            fz,
            self.radius - depth,
            self.rolling_resistance,
        );
        contact.iter().all(|v| v.is_finite()).then_some(contact)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn hmmwv() -> FialaTire {
        FialaTire::from_json(include_str!(
            "../../../data/vehicle/hmmwv/tire/HMMWV_FialaTire.json"
        ))
        .unwrap()
    }

    #[test]
    fn vertical_table_interpolates_and_continues_the_last_segment() {
        let tire = hmmwv();
        for (depth, expected) in [(0.0125, 1819.), (0.080, 21699.), (0.090, 24919.)] {
            let load = tire.contact(depth, -Vec3::Z, 2., 0.8).unwrap();
            assert!((load[2] - (expected + 7500.)).abs() < 1e-9);
            assert_eq!([load[0], load[1], load[3], load[4]], [0.; 4]);
        }
        assert_eq!(tire.contact(0., -Vec3::Z, 5., 1.), Some([0.; 5]));
        assert_eq!(tire.contact(0.01, Vec3::Z, 5., 1.), Some([0.; 5]));
    }

    #[test]
    fn combined_slip_matches_cpp_patch_reference_at_four_kn() {
        let tire = hmmwv();
        // At 20 mm, spring load 3477 N plus damping 523 N gives 4000 N.
        // Reference values from ChFialaTire::FialaPatchForces at kappa=0.1.
        let v = Vec3::new(4.5, 4.5 * 0.05_f64.tan(), -523. / 7500.);
        let actual = tire.contact(0.02, v, 11., 0.6).unwrap();
        let expected = [
            2705.7568878535612,
            -1832.3607734679767,
            4000.,
            -60.,
            92.111354278822,
        ];
        for (value, target) in actual.into_iter().zip(expected) {
            assert!((value - target).abs() < 1e-9);
        }
    }

    #[test]
    fn linear_models_and_rolling_resistance_ramp() {
        let tire = FialaTire::from_json(include_str!(
            "../../../data/vehicle/generic/tire/FialaTire.json"
        ))
        .unwrap();
        for sign in [-1., 1.] {
            let v = Vec3::new(sign * 0.3125, 0., -0.5);
            let spin = v.x / (0.3099 - 0.01);
            let result = tire.contact(0.01, v, spin, 0.8).unwrap();
            assert!(result[0].abs() < 1e-9);
            assert_eq!(result[2], 4650.);
            assert!((result[3] + sign * 2.325).abs() < 1e-12);
        }
        let converted = FialaTire::from_json(include_str!(
            "../../../data/vehicle/hmmwv/tire/HMMWV_Fiala_converted.json"
        ))
        .unwrap();
        let load = converted.contact(0.01, Vec3::ZERO, 0., 1.).unwrap();
        assert!((load[2] - 3263.324234).abs() < 1e-9);
    }

    #[test]
    fn rejects_invalid_geometry_curves_and_nonfinite_loads() {
        let mut tire = hmmwv();
        assert!(tire.contact(0.5, Vec3::ZERO, 0., 1.).is_none());
        assert!(tire.contact(0.1, Vec3::Z * f64::MAX, 0., 1.).is_none());
        assert!(tire.contact(0.1, Vec3::ZERO, 0., f64::NAN).is_none());
        for curve in [
            vec![[0., 0.]],
            vec![[0., 1.], [0., 2.]],
            vec![[0., 0.], [0.01, -1.]],
        ] {
            tire.curve = curve;
            assert!(!tire.valid());
        }
        tire.curve.clear();
        tire.inertia.y = 0.;
        assert!(!tire.valid());
    }
}
