//! External cylindrical gear loads from `utest_CH_gears.cpp`, with stiffness
//! and reaction conventions from `src/chrono/physics/ChShaftsGear.cpp`.
//! Gear A is held stationary and torque is applied to gear B.

use std::f64::consts::FRAC_PI_2;

/// Equilibrium loads at the pitch circle, expressed in gear B's local basis.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GearLoad {
    /// Signed shaft speed ratio B/A for external gears.
    pub ratio: f64,
    /// Signed tangential force in N.
    pub tangential: f64,
    /// Separating force in N.
    pub radial: f64,
    /// Signed thrust in N.
    pub axial: f64,
    /// Resultant tooth force magnitude in N.
    pub normal: f64,
    /// Tangential tooth stiffness in N/m.
    pub tangential_stiffness: f64,
    /// Equivalent stiffness at shaft B in N·m/rad.
    pub torsional_stiffness: f64,
    /// Signed tangential deformation at the pitch circle in m.
    pub deformation: f64,
    /// Angular displacement of B due to compliance in radians.
    pub slip: f64,
}

/// Compute loads on a spur or helical gear pair. Supply positive pitch radii
/// in meters, torque in N·m, and normal pressure and signed helix angles in
/// radians. Reversing the torque switches tooth flanks, leaving the radial
/// separating force positive. A normal mesh stiffness of zero selects the
/// rigid model and returns zero for both stiffness fields and deflections.
pub fn analyze(
    radius_a: f64,
    radius_b: f64,
    torque_b: f64,
    pressure_angle: f64,
    helix_angle: f64,
    normal_stiffness: f64,
) -> Option<GearLoad> {
    if !radius_a.is_finite()
        || radius_a <= 0.0
        || !radius_b.is_finite()
        || radius_b <= 0.0
        || !torque_b.is_finite()
        || !(0.0..FRAC_PI_2).contains(&pressure_angle)
        || !helix_angle.is_finite()
        || helix_angle.abs() >= FRAC_PI_2
        || !normal_stiffness.is_finite()
        || normal_stiffness < 0.0
    {
        return None;
    }

    let ratio = -radius_a / radius_b;
    let tangential = torque_b / radius_b;
    let radial = tangential.abs() * (pressure_angle.tan() / helix_angle.cos());
    let axial = tangential * helix_angle.tan();
    let normal = crate::math::hypot(crate::math::hypot(tangential, radial), axial);

    // Both the displacement and the tooth force are projected onto the tangent.
    let projection = pressure_angle.cos() * helix_angle.cos();
    let tangential_stiffness = normal_stiffness * projection.powi(2);
    let torsional_stiffness = tangential_stiffness * radius_b * radius_b;
    let deformation = if normal_stiffness == 0.0 {
        0.0
    } else {
        if torsional_stiffness == 0.0 {
            return None;
        }
        tangential / tangential_stiffness
    };
    let slip = deformation / radius_b;
    if ratio == 0.0
        || ![ratio, normal, torsional_stiffness, deformation, slip]
            .into_iter()
            .all(f64::is_finite)
    {
        return None;
    }
    Some(GearLoad {
        ratio,
        tangential,
        radial,
        axial,
        normal,
        tangential_stiffness,
        torsional_stiffness,
        deformation,
        slip,
    })
}

impl GearLoad {
    /// Compliant shaft reaction multiplier in N·m, using the same convention
    /// as [crate::shaft::step]. Shaft angles are relative to the unloaded
    /// phases. Damping is torsional damping at B in N·m·s/rad. A rigid pair
    /// requires the constraint solver and returns None here.
    pub fn reaction(
        &self,
        a: &crate::shaft::Shaft,
        b: &crate::shaft::Shaft,
        damping: f64,
    ) -> Option<f64> {
        if self.torsional_stiffness <= 0.0 || !damping.is_finite() || damping < 0.0 {
            return None;
        }
        let deflection = b.angle - self.ratio * a.angle;
        let rate = b.speed - self.ratio * a.speed;
        let torque = self.torsional_stiffness * deflection + damping * rate;
        torque.is_finite().then_some(torque)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::shaft::{step, Link, Shaft};

    fn fixture(stiffness: f64) -> GearLoad {
        analyze(
            4.,
            2.,
            1000.,
            20_f64.to_radians(),
            10_f64.to_radians(),
            stiffness,
        )
        .unwrap()
    }

    fn shafts() -> [Shaft; 2] {
        let a = Shaft {
            inertia: 100.,
            angle: 0.,
            speed: 0.,
            torque: 0.,
            fixed: true,
        };
        let b = Shaft {
            inertia: 314.,
            torque: 1000.,
            fixed: false,
            ..a
        };
        [a, b]
    }

    #[test]
    fn cylindrical_rigid_loads_match_chrono_fixture_and_shaft_solve() {
        let load = fixture(0.);
        assert_eq!(load.ratio, -2.);
        assert_eq!(load.tangential, 500.);
        assert!((load.radial - 184.79253090409537).abs() < 1e-10);
        assert!((load.axial - 88.1634903542325).abs() < 1e-10);
        assert!((load.normal - 540.2972149746673).abs() < 1e-10);
        assert_eq!(load.slip, 0.);
        let mut pair = shafts();
        let links = [Link::Gear {
            a: 0,
            b: 1,
            ratio: load.ratio,
        }];
        for _ in 0..20 {
            let reaction = step(&mut pair, &links, 0.001).unwrap()[0];
            assert!((reaction / 2. - load.tangential).abs() < 1e-4);
        }
        assert!(load.reaction(&pair[0], &pair[1], 0.).is_none());
    }

    #[test]
    fn cylindrical_compliance_matches_chrono_fixture() {
        let load = fixture(1e6);
        assert!((load.tangential_stiffness - 856395.8435744602).abs() < 1e-8);
        assert!((load.torsional_stiffness - 3425583.374297841).abs() < 1e-8);
        assert!((load.deformation - 0.0005838421610187638).abs() < 1e-15);
        assert!((load.slip.to_degrees() - 0.0167258458640863).abs() < 1e-14);
        let [a, mut b] = shafts();
        b.angle = load.slip;
        let damping = 0.01 * load.torsional_stiffness;
        assert!((load.reaction(&a, &b, damping).unwrap() - b.torque).abs() < 1e-10);
        b.speed = 1.;
        assert!((load.reaction(&a, &b, damping).unwrap() - b.torque - damping).abs() < 1e-9);
    }

    #[test]
    fn signed_torque_and_helix() {
        let spur = analyze(1., 1., -10., 0., 0., 100.).unwrap();
        assert_eq!(spur.axial, 0.);
        assert_eq!(spur.normal, 10.);
        assert_eq!(spur.slip, -0.1);
        let reverse = analyze(
            4.,
            2.,
            -1000.,
            20_f64.to_radians(),
            10_f64.to_radians(),
            1e6,
        )
        .unwrap();
        let forward = fixture(1e6);
        assert_eq!(reverse.radial, forward.radial);
        assert_eq!(reverse.axial, -forward.axial);
        assert_eq!(reverse.slip, -forward.slip);
        let opposite = analyze(
            4.,
            2.,
            1000.,
            20_f64.to_radians(),
            -10_f64.to_radians(),
            1e6,
        )
        .unwrap();
        assert_eq!(opposite.axial, -forward.axial);
        assert_eq!(opposite.slip, forward.slip);
    }

    #[test]
    fn invalid_geometry_and_stiffness() {
        assert!(analyze(1., 0., 20., 0., 0., 1.).is_none());
        assert!(analyze(1., 1., 20., FRAC_PI_2, 0., 1.).is_none());
        assert!(analyze(1., 1., 20., 0., -FRAC_PI_2, 1.).is_none());
        assert!(analyze(1., 1., 20., 0., f64::NAN, 1.).is_none());
        assert!(analyze(1., 1., 20., 0., 0., -1.).is_none());
    }
}
