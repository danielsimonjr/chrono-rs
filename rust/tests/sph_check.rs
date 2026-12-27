//! Replays sph-check.csv: CheckSPHParameters, SetContainerDim, the default domain of Initialize and AddBoxSPH of
//! ChFsiFluidSystemSPH.cpp (src/tests/rust/sph-check.sh).
//!
//! Tolerance, declared before the comparison: texts, counts and domains are equal bit for bit, particle
//! positions within 1e-15 m.
use chrono_rs::math::Vec3;
use chrono_rs::sph::boundary::Problem;
use chrono_rs::sph::check::{container_domain, Checked};
use chrono_rs::sph::crm::{Rheology, Viscosity};
use chrono_rs::sph::problem::ParticleProperties;
use chrono_rs::sph::run::{Config, Granular, Integrator, Particle, System};
use chrono_rs::sph::shifting::Method;
use chrono_rs::sph::{Eos, Kernel};

const TOLERANCE: f64 = 1e-15;

fn rows(tag: f64) -> Vec<Vec<f64>> {
    include_str!("sph-check.csv")
        .lines()
        .map(|l| l.split(',').map(|x| x.parse().unwrap()).collect::<Vec<_>>())
        .filter(|r| r[0] == tag)
        .map(|r| r[1..].to_vec())
        .collect()
}

fn v3(r: &[f64]) -> Vec3 {
    Vec3::new(r[0], r[1], r[2])
}

fn text(codes: &[f64]) -> String {
    String::from_utf8(codes.iter().map(|&c| c as u8).collect()).unwrap()
}

fn checked(r: &[f64]) -> Checked {
    Checked {
        problem: [Problem::Cfd, Problem::Crm][r[1] as usize],
        implicit: r[2] == 1.,
        non_newtonian: r[3] == 1.,
        viscosity: [
            Viscosity::Laminar,
            Viscosity::ArtificialUnilateral,
            Viscosity::ArtificialBilateral,
        ][r[4] as usize],
        mu0: r[5],
        rheology: [Rheology::MuOfI, Rheology::Mcc][r[6] as usize],
        mcc: [r[7], r[8], r[9], r[10]],
        domain: (v3(&r[11..]), v3(&r[14..])),
        h: r[17],
        d0_multiplier: r[18],
        kernel: [
            Kernel::Quadratic,
            Kernel::CubicSpline,
            Kernel::QuinticSpline,
            Kernel::Wendland,
        ][r[19] as usize],
        num_bce_layers: r[20] as u32,
        shifting_method: [
            None,
            Some(Method::Ppst),
            Some(Method::Xsph),
            Some(Method::PpstXsph),
            Some(Method::Diffusion),
            Some(Method::DiffusionXsph),
        ][r[21] as usize],
        shifting: [r[22], r[23], r[24]],
    }
}

#[test]
fn replay_matches_the_compiled_parameter_check() {
    let mut cases = rows(1.);
    // Rows 7: the parameters that were not finite numbers.
    let special = rows(7.);
    for r in &special {
        let case = cases.iter_mut().find(|c| c[0] == r[0]).unwrap();
        case[r[1] as usize - 1] = [f64::NAN, f64::INFINITY][r[2] as usize];
    }
    assert_eq!(special.len(), 5);
    let (errors, warnings) = (rows(2.), rows(3.));
    assert_eq!((cases.len(), errors.len(), warnings.len()), (99, 19, 41));
    for r in &cases {
        let expected = match errors.iter().find(|e| e[0] == r[0]) {
            Some(e) => Err(text(&e[1..])),
            None => {
                let mine = warnings.iter().filter(|w| w[0] == r[0]);
                Ok(mine.map(|w| text(&w[1..])).collect::<Vec<_>>())
            }
        };
        assert_eq!(checked(r).check(), expected, "case {}", r[0]);
    }
    // Case 0 is InitParams.
    assert_eq!(checked(&cases[0]), Checked::default());
}

#[test]
fn replay_matches_the_default_domain_of_a_container() {
    let rows = rows(4.);
    assert_eq!(rows.len(), 6);
    for r in rows {
        let (min, max) = container_domain(v3(&r), r[3]).unwrap();
        assert_eq!((min, max), (v3(&r[4..]), v3(&r[7..])));
        // GetContainerDim.
        assert_eq!(v3(&r[10..]), v3(&r));
    }
    let size = Vec3::new(1., 2., 3.);
    for bad in [
        Vec3::new(-1., 2., 3.),
        Vec3::new(1., f64::NAN, 3.),
        Vec3::new(1., 2., 1e308),
        Vec3::new(f64::INFINITY, 2., 3.),
    ] {
        assert_eq!(container_domain(bad, 0.1), None);
    }
    for h in [0., -1., f64::NAN, f64::INFINITY] {
        assert_eq!(container_domain(size, h), None);
    }
}

/// A Cam-Clay problem, or water, at the spacing `d0`.
fn config(d0: f64, mcc: bool) -> Config {
    Config {
        problem: if mcc { Problem::Crm } else { Problem::Cfd },
        kernel: Kernel::CubicSpline,
        d0,
        h: 1.2 * d0,
        rho0: 1000.,
        mu0: 0.001,
        sound_speed: 30.,
        eos: Eos::Isothermal,
        base_pressure: 0.,
        viscosity: Viscosity::ArtificialUnilateral,
        artificial_viscosity: 0.1,
        use_delta_sph: false,
        density_delta: 0.1,
        eps_min_dis: 0.01,
        gravity: Vec3::new(0., 0., -9.81),
        body_force: Vec3::ZERO,
        free_surface_threshold: 2.4,
        shifting: None,
        granular: Granular {
            rheology: Rheology::Mcc,
            young_modulus: 1e6,
            poisson_ratio: 0.3,
            mu_fric_s: 0.7,
            mu_fric_2: 0.7,
            mu_i0: 0.03,
            average_diameter: 0.005,
            cohesion: 0.,
            mcc_m: 1.,
            mcc_kappa: 0.01,
            mcc_lambda: 0.05,
            mcc_v_lambda: 1.8,
        },
        integrator: Integrator::Rk2,
        domain_min: Vec3::splat(-4.),
        domain_max: Vec3::splat(4.),
        periodic: [false; 3],
        density_reinit_steps: i32::MAX as u32,
        proximity_search_steps: 1,
        variable_time_step: false,
        boundary_method: chrono_rs::sph::boundary::Method::Adami,
        consistent_gradient: false,
        consistent_laplacian: false,
    }
}

fn props(c: &Config) -> ParticleProperties {
    ParticleProperties {
        density: c.rho0,
        viscosity: c.mu0,
        sound_speed: c.sound_speed,
        gravity: c.gravity,
        zero_height: Some(3.5),
        velocity: Some(Vec3::new(0.1, 0.2, -0.3)),
        mcc_spacing: (c.problem == Problem::Crm).then_some(c.d0),
        base_pressure: c.base_pressure,
    }
}

#[test]
fn add_box_sph_replays_the_compiled_points() {
    let (boxes, points) = (rows(5.), rows(6.));
    assert_eq!((boxes.len(), points.len()), (8, 557));
    let mut largest = 0f64;
    for r in boxes {
        let c = config(r[1], false);
        let mut s = System::new(c, &[], &[Vec3::splat(-3.)]).unwrap();
        let n = s.add_box_sph(v3(&r[2..]), v3(&r[5..]), &props(&c));
        assert_eq!(n, Some(r[8] as usize), "box {}", r[0]);
        let mine = points.iter().filter(|p| p[0] == r[0]);
        assert_eq!(mine.clone().count(), r[8] as usize);
        for (p, x) in mine.zip(&s.state().position) {
            let e = (*x - v3(&p[1..])).norm();
            assert!(e <= TOLERANCE, "box {}: {x:?} against {p:?}", r[0]);
            largest = largest.max(e);
        }
        // The wall marker stays last.
        assert_eq!(s.state().position.last(), Some(&Vec3::splat(-3.)));
    }
    println!("largest error {largest:e} m");
}

#[test]
fn a_box_of_particles_is_the_same_as_the_particles_themselves() {
    for mcc in [false, true] {
        let c = config(0.05, mcc);
        let props = props(&c);
        let walls: Vec<Vec3> = (0..36)
            .map(|i| Vec3::new(0.05 * f64::from(i % 6), 0.05 * f64::from(i / 6), -0.05))
            .collect();
        let points = [(0.1, 0.), (0.1, 0.4)].map(|(x, z)| {
            let center = Vec3::new(x, 0.1, z + 0.1);
            let half = Vec3::new(0.1, 0.1, 0.1);
            (center, half)
        });
        let mut boxes = System::new(c, &[], &walls).unwrap();
        for (center, half) in points {
            assert_eq!(boxes.add_box_sph(center, half, &props), Some(125));
        }
        let at = boxes.state().position[..250].to_vec();
        let particles: Vec<Particle> = at
            .iter()
            .map(|&p| Particle::at(p, props.state(p).unwrap()))
            .collect();
        let mut same = System::new(c, &particles, &walls).unwrap();
        assert_eq!(boxes.state(), same.state());
        for _ in 0..3 {
            assert!(boxes.step(1e-4).is_ok() && same.step(1e-4).is_ok());
        }
        assert_eq!(boxes.state(), same.state());
        // After the first step the box is refused.
        assert_eq!(boxes.add_box_sph(Vec3::ZERO, Vec3::ZERO, &props), None);
        assert_eq!(boxes.state(), same.state());
    }
}

#[test]
fn refused_boxes_leave_the_system_unchanged() {
    let c = config(0.05, true);
    let props = props(&c);
    let mut s = System::new(c, &[], &[Vec3::splat(-3.)]).unwrap();
    s.add_box_sph(Vec3::ZERO, Vec3::splat(0.05), &props)
        .unwrap();
    let before = s.state().clone();
    let one = Vec3::splat(0.05);
    let bad = [
        (Vec3::new(f64::NAN, 0., 0.), one),
        (Vec3::ZERO, Vec3::new(0.1, f64::INFINITY, 0.1)),
        (Vec3::ZERO, Vec3::new(0.1, -0.1, 0.1)),
        // A lattice beyond the marker limit.
        (Vec3::ZERO, Vec3::splat(1e3)),
        (Vec3::ZERO, Vec3::splat(1e300)),
    ];
    for (center, half) in bad {
        assert_eq!(s.add_box_sph(center, half, &props), None);
    }
    // Cam-Clay without gravity has no depth pressure.
    let weightless = ParticleProperties {
        gravity: Vec3::ZERO,
        ..props
    };
    assert_eq!(s.add_box_sph(Vec3::ZERO, one, &weightless), None);
    assert_eq!(s.state(), &before);
}

#[test]
fn a_system_reports_the_warnings_about_its_settings() {
    let s = System::new(config(0.05, true), &[], &[]).unwrap();
    let warnings = s.check_parameters().unwrap();
    assert_eq!(warnings.len(), 1);
    assert!(warnings[0].starts_with("Viscosity type ARTIFICIAL_UNILATERAL"));
    // Settings that throw are refused when the system is made.
    let laminar = Config {
        viscosity: Viscosity::Laminar,
        ..config(0.05, true)
    };
    assert!(laminar.checked(3).check().is_err());
    assert!(System::new(laminar, &[], &[]).is_none());
}
