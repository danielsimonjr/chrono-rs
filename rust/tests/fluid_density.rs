//! Independent checks against calcRho_kernel (SphForceWCSPH.cu) and
//! ReCalcDensityD_F1 (SphFluidDynamics.cu). Use h = 1, m = rho0 = 2, c = 3.
use chrono_rs::{
    flex,
    fluid::{
        DensityMethod::{Shepard, Summation},
        Fluid, Marker,
    },
    fsi,
    joints::Joint,
    math::{Frame, Quat, Vec3},
    physics::{Body, System},
    shell::Mesh,
    shell_material::Material,
    sph::{Eos, Kernel},
};
use std::f64::consts::PI;

const DT: f64 = 0.001;
const GRAD: f64 = 0.75 / PI; // Magnitude of the cubic gradient at d = 1.

fn water(gravity: Vec3) -> Fluid {
    Fluid::new(1., 2., 2., 3., 0., gravity).unwrap()
}

#[test]
fn rotated_box_includes_faces_and_edges_at_any_quaternion_scale() {
    let mut fluid = water(Vec3::ZERO);
    let center = Vec3::new(1., -2., 3.);
    let size = Vec3::new(2., 1., 1.);
    let frame = |k| Frame {
        position: center,
        rotation: Quat::new(k, 0., 0., k),
    };
    assert!(fluid
        .find_particles_in_box(frame(1.), size)
        .unwrap()
        .is_empty());
    for p in [
        Vec3::Y,
        -Vec3::Y,
        Vec3::Y * (1. + 1e-10),
        Vec3::new(0.5, 1., -0.5),
        Vec3::X,
    ] {
        fluid.add_particle(center + p, Vec3::ZERO, 2.).unwrap();
    }
    for k in [std::f64::consts::FRAC_1_SQRT_2, f64::from_bits(1), f64::MAX] {
        assert_eq!(
            fluid.find_particles_in_box(frame(k), size).unwrap(),
            [0, 1, 3]
        );
    }
    for k in [0., f64::INFINITY, f64::NAN] {
        assert!(fluid.find_particles_in_box(frame(k), size).is_err());
    }
}

#[test]
fn rejected_tait_pressure_preserves_particles_time_and_pending_correction() {
    let mut fluid = Fluid::new(1., 1e130, 1., 10., 0., Vec3::ZERO).unwrap();
    fluid.configure(Kernel::CubicSpline, Eos::Tait, 0.).unwrap();
    fluid.add_particle(Vec3::ZERO, Vec3::X, 1.).unwrap();
    assert!(fluid.set_density_reinitialization(Some((Summation, 2))));
    fluid.step(DT).unwrap();
    let before = fluid.particles()[0];
    // Summation gives a finite density whose seventh power overflows.
    assert!(fluid.reinitialize_density(Summation).is_err());
    for _ in 0..2 {
        assert!(fluid.step(DT).is_err());
        assert_eq!(fluid.particles(), &[before]);
        assert_eq!(fluid.time(), DT);
    }
    assert!(fluid.set_density_reinitialization(None));
    fluid.step(DT).unwrap();
    assert_eq!(fluid.time(), 2. * DT);
}

#[test]
fn scheduled_summation_predicts_the_marker_at_the_end_of_the_step() {
    let mut fluid = water(Vec3::ZERO);
    fluid.add_particle(Vec3::ZERO, Vec3::ZERO, 2.).unwrap();
    let marker = Marker {
        position: 2.1 * Vec3::X,
        velocity: -Vec3::X,
        acceleration: -4. * Vec3::X,
    };
    assert!(fluid.set_density_reinitialization(Some((Summation, 1))));
    // The marker is outside support at step start. At t = 0.5 its distance is 1.1.
    fluid
        .step_markers_with(0.5, &[marker], chrono_rs::fluid::Integrator::Euler)
        .unwrap();
    densities(&fluid, &[weight(0.) + weight(1.1)]);
}

// m W(r,h) with Chrono's 0.01 h minimum distance, including for self.
fn weight(distance: f64) -> f64 {
    let q = distance.max(0.01);
    if q < 1. {
        2. * (1. - 1.5 * q * q + 0.75 * q.powi(3)) / PI
    } else {
        (2. - q).max(0.).powi(3) / (2. * PI)
    }
}

fn close(actual: f64, expected: f64) {
    assert!((actual - expected).abs() < 1e-11, "{actual} vs {expected}");
}

fn densities(fluid: &Fluid, expected: &[f64]) {
    assert_eq!(fluid.particles().len(), expected.len());
    for (p, &rho) in fluid.particles().iter().zip(expected) {
        close(p.density, rho);
        close(p.pressure, 9. * (rho - 2.));
    }
}

#[test]
fn density_methods_use_distinct_stencils_and_original_neighbor_densities() {
    let mut fluid = water(Vec3::ZERO);
    assert!(fluid.set_periodic_domain(Vec3::ZERO, Vec3::new(8., 1., 1.), [true, false, false]));
    let a = 0.5 * Vec3::X;
    let b = 7.5 * Vec3::X;
    for (position, rho) in [(a, 2.), (a, 3.), (b, 4.), (a + 4. * Vec3::Y, 5.)] {
        fluid.add_particle(position, Vec3::ZERO, rho).unwrap();
    }
    let markers = [Marker {
        position: b,
        ..Marker::default()
    }];
    let self_w = weight(0.);
    let across = weight(1.);
    // The Shepard pass reads all old densities before publishing any.
    // Its denominator excludes self and the coincident boundary marker.
    let shepard = [
        (self_w + across) / (1e-7 + self_w / 3. + across / 4.),
        (self_w + across) / (1e-7 + self_w / 2. + across / 4.),
        2. * across / (1e-7 + across / 2. + across / 3.),
        5.,
    ];
    let summed = [
        2. * (self_w + across),
        2. * (self_w + across),
        2. * (self_w + across),
        self_w,
    ];
    let before = fluid.particles().to_vec();
    let report = fluid.diagnostics_with_markers(1., 1., &markers).unwrap();
    assert_eq!(report.len(), 4);
    for (i, entry) in report.iter().enumerate() {
        let neighbors = (entry.fluid_neighbors, entry.boundary_neighbors);
        assert_eq!(neighbors, if i == 3 { (0, 0) } else { (2, 1) });
        close(entry.summed_density, summed[i]);
        close(entry.shepard_density, shepard[i]);
    }
    assert_eq!(fluid.particles(), before);
    let mut copy = fluid.clone();
    assert_eq!(
        fluid
            .reinitialize_density_with_markers(Shepard, &markers)
            .unwrap(),
        3
    );
    densities(&fluid, &shepard);
    assert_eq!(
        copy.reinitialize_density_with_markers(Summation, &markers)
            .unwrap(),
        4
    );
    densities(&copy, &summed);
    for system in [&fluid, &copy] {
        assert_eq!(system.time(), 0.);
        for (p, old) in system.particles().iter().zip(&before) {
            assert_eq!((p.position, p.velocity), (old.position, old.velocity));
        }
    }
}

#[test]
fn diagnostics_report_physical_rates_and_nominal_volume_divergence() {
    let gravity = -3. * Vec3::Y;
    let mut fluid = water(gravity);
    fluid.add_particle(Vec3::ZERO, Vec3::X, 2.).unwrap();
    fluid.add_particle(Vec3::X, -Vec3::X, 2.).unwrap();
    for (threshold, surface) in [(1., false), (2., true)] {
        for d in fluid.diagnostics(2., threshold).unwrap() {
            // At rest density pressure is zero. Both particles are approaching.
            assert_eq!(d.acceleration, gravity);
            assert_eq!(d.force, 2. * gravity);
            close(d.density_rate, 4. * GRAD);
            close(d.position_divergence, 8. * GRAD);
            assert_eq!(d.free_surface, surface);
        }
    }
    assert_eq!(fluid.time(), 0.);
}

#[test]
fn cadence_counts_successful_steps_and_restarts_after_manual_or_config_changes() {
    // Coincidence yields zero physical gradient despite nonzero pressure.
    // Any density change must come from the reinitialization pass.
    let mut fluid = water(Vec3::ZERO);
    for _ in 0..2 {
        fluid.add_particle(Vec3::ZERO, Vec3::ZERO, 2.).unwrap();
    }
    let schedule = Some((Summation, 2));
    assert!(fluid.set_density_reinitialization(schedule));
    fluid.step_euler(DT).unwrap();
    densities(&fluid, &[2.; 2]);
    assert!(fluid.set_density_reinitialization(schedule));
    fluid.step(DT).unwrap();
    densities(&fluid, &[2.; 2]);
    assert_eq!(fluid.reinitialize_density(Shepard).unwrap(), 2);
    let manual = weight(0.) / (1e-7 + weight(0.) / 2.);
    fluid.step_adaptive(DT, true).unwrap();
    densities(&fluid, &[manual; 2]);
    let t = fluid.time();
    assert!(!fluid.set_density_reinitialization(Some((Shepard, 0))));
    assert!(fluid.step(-DT).is_err());
    fluid.time_step_limits().unwrap();
    fluid.diagnostics(1., 1.).unwrap();
    assert_eq!(fluid.time(), t);
    densities(&fluid, &[manual; 2]);
    fluid.step_euler(DT).unwrap();
    densities(&fluid, &[2. * weight(0.); 2]);
}

#[test]
fn rigid_failure_restores_the_due_pass_until_retry() {
    let mut fluid = water(Vec3::ZERO);
    fluid.add_particle(1.25 * Vec3::X, -Vec3::X, 2.1).unwrap();
    assert!(fluid.set_density_reinitialization(Some((Summation, 2))));
    let mut world = System::default();
    let mut wall = Body::new(4., Vec3::ZERO).unwrap();
    wall.fixed = true;
    world.add_body(wall);
    let mut bridge = fsi::Coupling::default();
    bridge.attach(&world, 0, &[Vec3::ZERO]).unwrap();
    bridge.step(&mut fluid, &mut world, DT).unwrap();
    let before = fluid.particles()[0];
    let force = bridge.load(0).unwrap().force;
    assert!(force.x < 0.);
    assert!(before.density > 2.);
    // Reject the rigid update after the trial fluid and scheduled density pass.
    world.joints.push(Joint::Guide {
        body: 99,
        origin: Vec3::ZERO,
        axis: Vec3::X,
    });
    assert!(matches!(
        bridge.step_adaptive(&mut fluid, &mut world, DT),
        Err(fsi::Error::Rigid(_))
    ));
    assert_eq!(fluid.particles(), &[before]);
    assert_eq!(bridge.load(0).unwrap().force, force);
    assert_eq!((fluid.time(), world.time()), (DT, DT));
    world.joints.clear();
    assert_eq!(
        bridge.step_adaptive(&mut fluid, &mut world, DT).unwrap(),
        DT
    );
    let x = fluid.particles()[0].position.x;
    assert!(x < before.position.x);
    densities(&fluid, &[weight(0.) + weight(x)]);
    assert_eq!((fluid.time(), world.time()), (2. * DT, 2. * DT));
}

#[test]
fn rigid_and_shell_diagnostics_use_the_attached_marker_without_stepping() {
    let mut seed = water(Vec3::ZERO);
    let point = Vec3::new(0.5, 0.5, 0.);
    seed.add_particle(point + Vec3::Z, -Vec3::Z, 2.).unwrap();
    let mut other = seed.clone();
    let mut world = System::default();
    world.add_body(Body::new(4., Vec3::ZERO).unwrap());
    let mut rigid = fsi::Coupling::default();
    rigid.attach(&world, 0, &[point]).unwrap();
    let mut mesh = Mesh::default();
    for p in [Vec3::ZERO, Vec3::X * 2., Vec3::Y * 2.] {
        mesh.add_node(p, true).unwrap();
    }
    mesh.add_triangle([0, 1, 2], Material::isotropic(1000., 0.).unwrap(), 60., 0.1)
        .unwrap();
    let mut shell = flex::Coupling::default();
    shell.attach(&mesh, 0, [0.5, 0.25, 0.25]).unwrap();
    for report in [
        rigid.fluid_diagnostics(&mut seed, &world, 1., 0.5).unwrap(),
        shell.fluid_diagnostics(&mut other, &mesh, 1., 0.5).unwrap(),
    ] {
        let d = &report[0];
        assert_eq!((d.fluid_neighbors, d.boundary_neighbors), (0, 1));
        close(d.position_divergence, GRAD);
        // Adami reflects -Z into +Z, doubling the relative velocity.
        close(d.density_rate, 4. * GRAD);
        close(d.summed_density, weight(0.) + weight(1.));
        close(d.shepard_density, 2.);
    }
    assert_eq!(
        rigid
            .reinitialize_density(&mut seed, &world, Summation)
            .unwrap(),
        1
    );
    assert_eq!(
        shell
            .reinitialize_density(&mut other, &mesh, Summation)
            .unwrap(),
        1
    );
    densities(&seed, &[weight(0.) + weight(1.)]);
    assert_eq!(seed.particles(), other.particles());
    assert_eq!(
        (seed.time(), other.time(), world.time(), mesh.time()),
        (0., 0., 0., 0.)
    );
    assert_eq!(rigid.load(0).unwrap().force, Vec3::ZERO);
    assert_eq!(shell.force(0), Some(Vec3::ZERO));
}
