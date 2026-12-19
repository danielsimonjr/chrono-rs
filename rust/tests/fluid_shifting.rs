//! Independent checks of Calc_Shifting_D (SphForceWCSPH.cu) and
//! PositionMidpointStep (SphFluidDynamics.cu). Use h = 1 and m = rho0 = 2.
use chrono_rs::{
    flex,
    fluid::{Fluid, Integrator, Marker, Shifting},
    fsi,
    math::Vec3,
    physics::{Body, System},
    shell::Mesh,
    shell_material::Material,
};
use std::f64::consts::PI;

const GRAD: f64 = 0.75 / PI; // magnitude of the cubic gradient at d = h
const DT: f64 = 0.02;

fn water(gravity: Vec3) -> Fluid {
    Fluid::new(1., 2., 2., 3., 0., gravity).unwrap()
}

fn close(a: f64, b: f64) {
    assert!((a - b).abs() < 1e-12, "{a} != {b}");
}

#[test]
fn symplectic_acceleration_and_xsph_survive_whole_laps() {
    let laps = 2_f64.powi(53) * Vec3::X;
    let periodic = |gravity| {
        let mut f = water(gravity);
        assert!(f.set_periodic_domain(Vec3::ZERO, Vec3::new(8., 1., 1.), [true, false, false]));
        f
    };
    let mut single = periodic(Vec3::X);
    single.add_particle(0.25 * Vec3::X, laps, 2.).unwrap();
    single.step_with(1., Integrator::Symplectic).unwrap();
    assert_eq!(single.particle(0).unwrap().position.x, 0.75);

    // A common drift must not absorb the transverse XSPH correction.
    let shear = |drift| {
        let mut f = periodic(Vec3::ZERO);
        assert!(f.set_stabilization(0., 0.5));
        f.add_particle(Vec3::ZERO, drift, 2.).unwrap();
        f.add_particle(Vec3::Y, drift + 2. * Vec3::X, 2.).unwrap();
        f.step_euler(1.).unwrap();
        [
            f.particle(0).unwrap().position,
            f.particle(1).unwrap().position,
        ]
    };
    let stationary = shear(Vec3::ZERO);
    close(stationary[0].x, 0.25 / PI);
    assert_eq!(shear(laps), stationary);

    // Avoid overflowing dt² before multiplying by zero acceleration.
    let mut still = water(Vec3::ZERO);
    still.add_particle(Vec3::Y, Vec3::ZERO, 2.).unwrap();
    still.step_with(1e160, Integrator::Symplectic).unwrap();
    assert_eq!(still.particle(0).unwrap().position, Vec3::Y);
}

#[test]
fn failed_shift_keeps_the_initial_state_for_retry() {
    let mut f = water(Vec3::ZERO);
    for x in [0., 1.] {
        f.add_particle(x * Vec3::X, 10. * Vec3::Y, 2.).unwrap();
    }
    let mut baseline = f.clone();
    assert!(f.set_shifting(Some(Shifting::Diffusion {
        spacing: 1.,
        coefficient: f64::MAX,
        lower: 0.,
        upper: 0.1
    })));
    assert!(f.step_adaptive_with(DT, Integrator::Symplectic).is_err());
    assert_eq!(f.time(), 0.);
    assert_eq!(f.particles(), baseline.particles());
    assert!(f.set_shifting(None));
    f.step_with(DT, Integrator::Symplectic).unwrap();
    baseline.step_with(DT, Integrator::Symplectic).unwrap();
    assert_eq!(f.particles(), baseline.particles());
}

#[test]
fn ppst_push_pull_cutoff_and_reset_affect_transport_only() {
    let law = Shifting::Ppst {
        spacing: 1.,
        push: 0.1,
        pull: 0.2,
    };
    // The fictitious diameter is 1.241. Attraction saturates at -0.1
    // relative overlap, then vanishes altogether beyond 1.25 diameters.
    for (d, shift) in [
        (1., 0.1 * (1.241 - 1.) / 1.241),
        (1.45, -0.2 * f64::from(0.1_f32)),
        (1.6, 0.),
    ] {
        let mut fluid = water(Vec3::ZERO);
        for x in [0., d] {
            fluid.add_particle(x * Vec3::X, Vec3::Y, 2.).unwrap();
        }
        let mut legacy = fluid.clone();
        legacy.step_euler(DT).unwrap();
        assert!(fluid.set_shifting(Some(law)));
        assert!(!fluid.set_shifting(Some(Shifting::Diffusion {
            spacing: 1.,
            coefficient: 1.,
            lower: 1.,
            upper: 1.,
        })));
        let mut reset = fluid.clone();
        assert!(reset.set_shifting(None));
        reset.step_with(DT, Integrator::Euler).unwrap();
        assert_eq!(reset.particles(), legacy.particles());
        fluid.step_with(DT, Integrator::Euler).unwrap();
        close(fluid.particles()[0].position.x, -DT * shift);
        close(fluid.particles()[1].position.x, d + DT * shift);
        for p in fluid.particles() {
            close(p.position.y, DT);
            assert_eq!(p.velocity, Vec3::Y);
            assert_eq!(p.density, 2.);
        }
    }
}

#[test]
fn ppst_limiter_uses_accepted_duration_and_stage_speed() {
    let mut fluid = water(Vec3::Y);
    for x in [0., 1.] {
        fluid.add_particle(x * Vec3::X, Vec3::Y, 2.).unwrap();
    }
    assert!(fluid.set_shifting(Some(Shifting::Ppst {
        spacing: 1.,
        push: 1.,
        pull: 0.
    })));
    // Choose a tiny cap to make the 1e-9 denominator offset observable.
    // Both particles accelerate equally, so the physical pressure stays zero.
    let cap = 1e-8;
    let limited = |d: f64, speed: f64| {
        let travel = cap * speed;
        let raw = travel * (1.241 - d) / 1.241;
        raw * (f64::from(0.05_f32) * travel) / (raw + f64::from(1e-9_f32))
    };
    let midpoint_distance = 1. + limited(1., 1.);
    let expected = limited(midpoint_distance, 1. + cap / 2.);
    for method in [Integrator::Midpoint, Integrator::Symplectic] {
        let mut trial = fluid.clone();
        assert_eq!(trial.step_adaptive_with(cap, method).unwrap(), cap);
        let p = trial.particles()[0];
        close(-p.position.x / cap, expected / cap);
        close(p.velocity.y, 1. + cap);
        close(p.velocity.x, 0.);
    }
}

#[test]
fn diffusion_taper_uses_spacing_cubed_and_adds_xsph() {
    let spacing = 0.5_f64;
    let divergence = spacing.powi(3) * GRAD;
    for (lower, upper, ramp) in [(1., 2., 0.), (0.5, 1.5, 0.5), (0., 0.5, 1.)] {
        let mut fluid = water(Vec3::ZERO);
        assert!(fluid.set_stabilization(0., 0.4));
        assert!(fluid.set_shifting(Some(Shifting::Diffusion {
            spacing,
            coefficient: 0.2,
            lower: lower * divergence,
            upper: upper * divergence,
        })));
        fluid.add_particle(Vec3::ZERO, Vec3::Y, 2.).unwrap();
        fluid.add_particle(Vec3::X, -Vec3::Y, 4.).unwrap();
        fluid.step_with(DT, Integrator::Euler).unwrap();
        let [a, b] = fluid.particles() else {
            unreachable!()
        };
        // Concentration uses m/rho_j, distinct from the nominal volume
        // in the taper. XSPH uses mean density 3 and W(h) = 1/(4 pi).
        close(a.position.x, -DT * 0.2 * ramp * GRAD * 2. / 4.);
        close(b.position.x, 1. + DT * 0.2 * ramp * GRAD);
        let transport = 1. - 0.4 * 2. * 2. / (3. * 4. * PI);
        close(a.position.y, DT * transport);
        close(b.position.y, -DT * transport);
        assert_eq!((a.velocity.y, b.velocity.y), (1., -1.));
    }
}

#[test]
fn only_diffusion_includes_boundary_markers_in_concentration() {
    let mut seed = water(Vec3::ZERO);
    seed.add_particle(Vec3::X, Vec3::Y, 2.).unwrap();
    for (law, drift) in [
        (
            Shifting::Ppst {
                spacing: 1.,
                push: 1.,
                pull: 0.,
            },
            0.,
        ),
        (
            Shifting::Diffusion {
                spacing: 1.,
                coefficient: 0.3,
                lower: 0.,
                upper: 0.1,
            },
            0.3 * GRAD,
        ),
    ] {
        let mut fluid = seed.clone();
        assert!(fluid.set_shifting(Some(law)));
        let loads = fluid
            .step_markers_with(DT, &[Marker::default()], Integrator::Euler)
            .unwrap();
        close(fluid.particles()[0].position.x, 1. + DT * drift);
        close(loads[0].norm(), 0.);
    }
}

// A particle approaching an Adami wall at the origin sees a reflected
// velocity of +X. At the first stage pressure is zero, drho/dt = 4 |grad W|.
// At the second stage both wall and particle acquire the same pressure.
fn check_impact(fluid: &Fluid, reaction: Vec3, dt: f64) {
    let distance = 1. - dt / 2.;
    let grad = (3. * distance - 2.25 * distance * distance) / PI;
    let density = 2. + 2. * dt * GRAD;
    let pressure = 9. * (density - 2.);
    let acceleration = 4. * pressure * grad / density.powi(2);
    let p = fluid.particles()[0];
    close(fluid.time(), dt);
    close(p.density, 2. + dt * 4. * grad);
    close(p.velocity.x, -1. + dt * acceleration);
    close(p.position.x, 1. - dt + 0.5 * dt * dt * acceleration);
    close((reaction + Vec3::X * (2. * acceleration)).norm(), 0.);
}

#[test]
fn symplectic_wall_impact_uses_midpoint_acceleration_in_both_couplings() {
    let mut seed = water(Vec3::ZERO);
    seed.add_particle(Vec3::X, -Vec3::X, 2.).unwrap();
    let markers = [Marker::default()];
    for adaptive in [false, true] {
        // The acoustic bound 0.3 h/c wins for an initially unpressurized wall.
        let dt = if adaptive { 0.1 } else { DT };
        let mut fluid = seed.clone();
        let mut rigid = fsi::Coupling::default();
        let mut world = System::default();
        world.add_body(Body::new(4., Vec3::ZERO).unwrap());
        rigid.attach(&world, 0, &[Vec3::ZERO]).unwrap();
        if adaptive {
            close(
                rigid
                    .step_symplectic_adaptive(&mut fluid, &mut world, 1.)
                    .unwrap(),
                dt,
            );
        } else {
            rigid.step_symplectic(&mut fluid, &mut world, dt).unwrap();
        }
        check_impact(&fluid, rigid.load(0).unwrap().force, dt);
        close(world.time(), dt);
        close(
            4. * world.body(0).unwrap().velocity.x + 2. * fluid.particles()[0].velocity.x,
            -2.,
        );

        let mut mesh = Mesh::default();
        for p in [Vec3::ZERO, Vec3::Y, Vec3::Z] {
            mesh.add_node(p, false).unwrap();
        }
        mesh.add_triangle([0, 1, 2], Material::isotropic(1000., 0.).unwrap(), 60., 0.1)
            .unwrap();
        let mut shell = flex::Coupling::default();
        shell.attach(&mesh, 0, [1., 0., 0.]).unwrap();
        let mut fluid = seed.clone();
        if adaptive {
            close(
                shell
                    .step_symplectic_adaptive(&mut fluid, &mut mesh, 1.)
                    .unwrap(),
                dt,
            );
        } else {
            shell.step_symplectic(&mut fluid, &mut mesh, dt).unwrap();
        }
        check_impact(&fluid, shell.force(0).unwrap(), dt);
        close(mesh.time(), dt);

        let mut fluid = seed.clone();
        let loads = if adaptive {
            let (used, loads) = fluid
                .step_markers_adaptive_with(1., &markers, Integrator::Symplectic)
                .unwrap();
            close(used, dt);
            loads
        } else {
            fluid
                .step_markers_with(dt, &markers, Integrator::Symplectic)
                .unwrap()
        };
        check_impact(&fluid, loads[0], dt);
    }
}
