//! Material Hertz contact with tangential history. Values below were computed
//! independently using materialPropertyCombine, ChDemSMC.cuh and the
//! material-based branch of ChDemHelpers.cuh. All quantities are in SI.
use chrono_rs::{
    dem::{restitution_beta, Dem, Material},
    math::Vec3,
};

const SPHERE: Material = Material {
    young: 1500.,
    poisson: 0.25,
    restitution: 0.8,
};
const WALL: Material = Material {
    young: 2400.,
    poisson: 0.,
    restitution: 0.4,
};
const MIN: Vec3 = Vec3::new(-10., -10., 0.);
const MAX: Vec3 = Vec3::new(10., 10., 10.);
const DT: f64 = 0.01;

fn system(coefficient: f64, gravity: Vec3) -> Dem {
    Dem::from_materials(1., 2., SPHERE, WALL, coefficient, gravity, MIN, MAX).unwrap()
}
// Damping scales with beta. The values below use the double formula
// ln e / sqrt(ln² e + pi²); the C++ evaluates beta with float logarithms
// (restitution_beta), which this ratio carries into each damping term.
fn ratio(restitution: f64, boundary: bool) -> f64 {
    let log = restitution.max(1e-7).ln();
    restitution_beta(restitution, boundary)
        / (log / (log * log + std::f64::consts::PI.powi(2)).sqrt())
}

fn near(actual: Vec3, expected: Vec3) {
    assert!(
        (actual - expected).norm() < 1e-10,
        "{actual:?} vs {expected:?}"
    );
}

#[test]
fn mixed_wall_contact_uses_minimum_restitution_and_full_mass() {
    // E* = 960, G* = 2400/11. At 0.25 m penetration, Sn = 960,
    // kn = 640, kt = 9600/11. Restitution 0.4 gives damping magnitudes
    // 22.3998394668 and 21.3574089367 N s/m for normal and tangent.
    let mut dem = system(0.5, Vec3::ZERO);
    let velocity = Vec3::new(0.4, 0., -0.3);
    let id = dem.add_particle(0.75 * Vec3::Z, velocity).unwrap();
    dem.step(DT).unwrap();
    // Elastic 3.4909 N and 160 N plus the damping of the two directions.
    let r = ratio(0.4, true);
    let reaction = Vec3::new(
        0.004 * 9600. / 11. + 0.4 * 21.35740893670391 * r,
        0.,
        -160. - 0.3 * 22.3998394668 * r,
    );
    near(dem.wall_forces()[4], reaction);
    near(
        dem.particle(id).unwrap().velocity,
        velocity - reaction * (DT / 2.),
    );
    near(
        dem.angular_velocity(id).unwrap(),
        Vec3::Y * (0.75 * reaction.x * DT / 0.8),
    );
}

#[test]
fn pair_contact_uses_sphere_properties_and_reduced_radius_and_mass() {
    // E* = 800, G* = 1200/7. With R* = 0.5 and overlap = 0.125,
    // sqrt(R* overlap) = 0.25. Sn = 400 and kt = 2400/7.
    let mut dem = system(0.5, Vec3::ZERO);
    let v = Vec3::new(0.3, 0.4, 0.);
    let a = dem.add_particle(3. * Vec3::Z, v).unwrap();
    let b = dem
        .add_particle(Vec3::new(1.875, 0., 3.), Vec3::ZERO)
        .unwrap();
    dem.step(DT).unwrap();
    let r = ratio(0.8, false);
    let force = Vec3::new(
        100. / 3. + (34.10945948579365 - 100. / 3.) * r,
        9.6 / 7. + (2.329499493971099 - 9.6 / 7.) * r,
        0.,
    );
    near(dem.particle(a).unwrap().velocity, v - force * (DT / 2.));
    near(dem.particle(b).unwrap().velocity, force * (DT / 2.));
    for id in [a, b] {
        near(
            dem.angular_velocity(id).unwrap(),
            -Vec3::Z * (0.9375 * force.y * DT / 0.8),
        );
    }
}

#[test]
fn corrected_shear_displacement_survives_until_the_next_step() {
    // Gravity balances the static 160 N normal reaction. Slip 0.4 m/s
    // contributes 3.4909 N elastic + 8.5430 N viscous. A cap of 8 N
    // leaves a negative spring force when the damping disappears.
    let viscous = 0.4 * 21.35740893670391 * ratio(0.4, true);
    for (mu, first, second) in [
        (0.5, 0.004 * 9600. / 11. + viscous, 0.004 * 9600. / 11.),
        (0.05, 8., 8. - viscous),
        (0., 0., 0.),
    ] {
        let mut dem = system(mu, -80. * Vec3::Z);
        let id = dem.add_particle(0.75 * Vec3::Z, 0.4 * Vec3::X).unwrap();
        dem.step(DT).unwrap();
        near(dem.wall_forces()[4], Vec3::new(first, 0., -160.));
        let spin = dem.particle(id).unwrap().velocity.x / 0.75;
        assert!(dem.set_angular_velocity(id, spin * Vec3::Y));
        dem.step(DT).unwrap();
        near(dem.wall_forces()[4], Vec3::new(second, 0., -160.));
    }
}

#[test]
fn rebound_speed_recovers_the_specified_restitution() {
    for (sphere, wall) in [(SPHERE, WALL), (WALL, SPHERE)] {
        let mut dem = Dem::new(1., 2., 1., 0., Vec3::ZERO, MIN, MAX).unwrap();
        assert!(dem.set_materials(sphere, wall, 0.));
        let id = dem.add_particle(Vec3::Z, -Vec3::Z).unwrap();
        // Integrate through loading, unloading and separation.
        for _ in 0..3000 {
            dem.step(0.0001).unwrap();
        }
        let p = dem.particle(id).unwrap();
        assert!(p.position.z > 1.);
        assert!(
            (p.velocity.z - 0.4).abs() < 5e-5,
            "rebound {}",
            p.velocity.z
        );
        assert_eq!(dem.wall_forces()[4], Vec3::ZERO);
    }
}

#[test]
fn zero_restitution_uses_finite_logarithm_and_invalid_updates_are_atomic() {
    let mut dem = system(0., Vec3::ZERO);
    assert!(dem.set_materials(
        SPHERE,
        Material {
            restitution: 0.,
            ..WALL
        },
        0.
    ));
    dem.add_particle(0.75 * Vec3::Z, -0.3 * Vec3::Z).unwrap();
    for invalid in [
        Material {
            young: 0.,
            ..SPHERE
        },
        Material {
            young: f64::INFINITY,
            ..SPHERE
        },
        Material {
            poisson: -1.,
            ..SPHERE
        },
        Material {
            poisson: 0.5,
            ..SPHERE
        },
        Material {
            restitution: -0.1,
            ..SPHERE
        },
        Material {
            restitution: 1.01,
            ..SPHERE
        },
    ] {
        assert!(Dem::from_materials(1., 2., invalid, WALL, 0., Vec3::ZERO, MIN, MAX).is_none());
        assert!(!dem.set_materials(SPHERE, invalid, 0.));
    }
    for mu in [-0.1, f64::NAN] {
        assert!(!dem.set_materials(SPHERE, WALL, mu));
    }
    dem.step(DT).unwrap();
    // beta evaluated at log(1e-7), yielding a damping magnitude of 78.52236.
    let damping = 183.55670819110304 - 160.;
    near(
        dem.wall_forces()[4],
        -(160. + damping * ratio(0., true)) * Vec3::Z,
    );
}
