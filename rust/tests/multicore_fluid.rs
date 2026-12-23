//! Replay of multicore-fluid.csv (src/tests/rust/multicore-fluid.sh): three
//! ChSystemMulticoreNSC scenes with a ChFluidContainer, compared step by
//! step on the state of every body and particle, the impulses of all rows
//! and the densities. The compiled density normalization reads the
//! densities in place (with one thread), which `compiled_quirks` gives.

use chrono_rs::collision::system::{ModelShape, Narrowphase, ShapeInstance};
use chrono_rs::math::{Quat, Vec3};
use chrono_rs::multicore_contact::particles::{
    container_spiky_gradient, particle_neighbors, FluidSettings, ParticleContainer,
    ParticleSettings,
};
use chrono_rs::multicore_contact::settings::SolverSettings;
use chrono_rs::multicore_contact::system::{RigidBody, SystemNsc};
use chrono_rs::multicore_contact::Mode;
use chrono_rs::physics::contact_material::ContactMaterialNsc;

const TABLE: &str = include_str!("multicore-fluid.csv");
const TOL: f64 = 1e-12;
const H: f64 = 0.032;
const DT: f64 = 0.001;

fn material(mu: f32) -> ContactMaterialNsc {
    let mut m = ContactMaterialNsc::default();
    m.friction.set_friction(mu);
    m
}

fn shape(shape: ModelShape, position: Vec3) -> ShapeInstance {
    ShapeInstance {
        shape,
        position,
        rotation: Quat::IDENTITY,
    }
}

fn fixed(position: Vec3) -> RigidBody {
    let mut b = RigidBody::new(
        1.,
        Vec3::new(1., 1., 1.),
        Vec3::ZERO,
        position,
        Quat::IDENTITY,
    )
    .unwrap();
    b.set_fixed(true);
    b.enable_collision(true);
    b
}

fn rows() -> Vec<Vec<f64>> {
    TABLE
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect()
}

/// The 27 particles of the generator, read from its first row (positions
/// and velocities after the one fixed body of scene 0).
fn lattice() -> (Vec<Vec3>, Vec<Vec3>) {
    let row = &rows()[0];
    let values = &row[8 + 13..];
    assert_eq!(values.len(), 27 * 6);
    let at = |i: usize, k: usize| {
        Vec3::new(
            values[6 * i + k],
            values[6 * i + k + 1],
            values[6 * i + k + 2],
        )
    };
    (
        (0..27).map(|i| at(i, 0)).collect(),
        (0..27).map(|i| at(i, 3)).collect(),
    )
}

fn container(scene: usize) -> ParticleContainer {
    let spacing = 0.9 * H;
    let settings = ParticleSettings {
        kernel_radius: H,
        collision_envelope: 0.,
        mass: 1000. * (spacing * spacing * spacing * 0.8),
        contact_mu: if scene == 2 { 0.3 } else { 0. },
        ..ParticleSettings::default()
    };
    let fluid = FluidSettings {
        tau: 0.001 * 4.,
        epsilon: 1e-3,
        rho: 1000.,
        artificial_pressure: scene != 1,
        artificial_pressure_k: 0.01,
        artificial_pressure_dq: 0.2 * H,
        artificial_pressure_n: 4.,
        viscosity: if scene == 1 { 0.01 } else { 0. },
        enable_viscosity: scene == 1,
    };
    let mut c = ParticleContainer::fluid(settings, fluid).unwrap();
    let (pos, vel) = lattice();
    assert!(c.add(&pos, &vel));
    c
}

fn scene(index: usize, compiled_quirks: bool) -> SystemNsc {
    let mut sys = SystemNsc::with_quirks(compiled_quirks);
    assert!(sys.set_gravity(Vec3::new(0., 0., -9.81)));
    sys.set_solver_settings(SolverSettings {
        solver_mode: Mode::Sliding,
        max_iteration_normal: 0,
        max_iteration_sliding: 40,
        max_iteration_spinning: 0,
        max_iteration_bilateral: 0,
        tolerance: 1e-3,
        alpha: 0.,
        use_full_inertia_tensor: false,
        contact_recovery_speed: 100000.,
        ..SolverSettings::default()
    });
    let c = sys.collision_mut();
    c.set_envelope(H * 0.05).unwrap();
    c.set_narrowphase(Narrowphase::Hybrid);
    c.set_grid_resolution([2, 2, 2]).unwrap();
    if index < 2 {
        let s = shape(ModelShape::Sphere { radius: 0.01 }, Vec3::ZERO);
        sys.add_body(fixed(Vec3::new(0., 0., -5.)), &[(s, material(0.5))])
            .unwrap();
    } else {
        let floor = shape(
            ModelShape::Box {
                half: Vec3::new(0.2, 0.2, 0.02),
            },
            Vec3::new(0., 0., -0.02),
        );
        sys.add_body(fixed(Vec3::ZERO), &[(floor, material(0.5))])
            .unwrap();
        let mut ball = RigidBody::new(
            0.05,
            Vec3::new(2e-5, 2e-5, 2e-5),
            Vec3::ZERO,
            Vec3::new(0.005, -0.004, 0.13),
            Quat::IDENTITY,
        )
        .unwrap();
        assert!(ball.set_velocity(Vec3::new(0., 0., -0.5)));
        ball.enable_collision(true);
        let s = shape(ModelShape::Sphere { radius: 0.03 }, Vec3::ZERO);
        sys.add_body(ball, &[(s, material(0.2))]).unwrap();
    }
    sys.set_particles(container(index));
    sys
}

fn state(sys: &SystemNsc) -> Vec<f64> {
    let mut out = Vec::new();
    for b in sys.bodies() {
        let (p, q, v, w) = (
            b.position(),
            b.rotation(),
            b.velocity(),
            b.angular_velocity_local(),
        );
        out.extend([
            p.x, p.y, p.z, q.w, q.x, q.y, q.z, v.x, v.y, v.z, w.x, w.y, w.z,
        ]);
    }
    let c = sys.particles().unwrap();
    for (p, v) in c.positions().iter().zip(c.velocities()) {
        out.extend([p.x, p.y, p.z, v.x, v.y, v.z]);
    }
    out
}

fn compare(got: &[f64], expected: &[f64], what: &str, worst: &mut f64) {
    assert_eq!(got.len(), expected.len(), "{what}: column count");
    for (j, (a, e)) in got.iter().zip(expected).enumerate() {
        let err = (a - e).abs();
        *worst = worst.max(err);
        assert!(err <= TOL, "{what} column {j}: {a} vs {e}");
    }
}

#[test]
fn fluid_scenes_follow_the_compiled_steps() {
    let mut worst = 0f64;
    let mut checked = 0;
    let mut forces = 0;
    let table = rows();
    for index in 0..3 {
        let mut sys = scene(index, true);
        for r in table.iter().filter(|r| r[0] as usize == index) {
            let step = r[1] as usize;
            let what = format!("scene {index} step {step}");
            match r[2] as usize {
                0 => {
                    if step > 0 {
                        let report = sys.step(DT).unwrap();
                        // Rigid-particle contacts, neighbour entries and
                        // iterations, then the residual.
                        let counts = sys.container_counts().unwrap();
                        let got = [counts.rigid_contacts, counts.neighbors, report.iterations];
                        assert_eq!(got.map(|n| n as f64)[..], r[4..7], "{what}");
                        compare(
                            &[report.residual],
                            &r[7..8],
                            &format!("{what} residual"),
                            &mut worst,
                        );
                        assert_eq!(
                            sys.contacts().len(),
                            r[3] as usize,
                            "{what}: rigid contacts"
                        );
                    }
                    compare(&state(&sys), &r[8..], &format!("{what} state"), &mut worst);
                    checked += 1;
                }
                1 => compare(
                    sys.impulses(),
                    &r[3..],
                    &format!("{what} impulses"),
                    &mut worst,
                ),
                2 => compare(
                    sys.particles().unwrap().density(),
                    &r[3..],
                    &format!("{what} density"),
                    &mut worst,
                ),
                _ => {
                    // CalculateContactForces, GetBodyContactForce and
                    // GetBodyContactTorque, then GetFluidForce.
                    let all = sys.particle_contact_forces().unwrap();
                    assert_eq!(all.len(), 6 * sys.bodies().len() + 3 * 27);
                    let mut got = Vec::new();
                    for b in 0..sys.bodies().len() {
                        let (f, t) = sys.particle_body_contact(b).unwrap();
                        got.extend([f.x, f.y, f.z, t.x, t.y, t.z]);
                    }
                    for f in sys.fluid_forces().unwrap() {
                        got.extend([f.x, f.y, f.z]);
                    }
                    compare(&got, &r[3..], &format!("{what} forces"), &mut worst);
                    forces += 1;
                }
            }
        }
    }
    assert_eq!(checked, 123);
    assert_eq!(forces, 120);
    println!("123 states and 120 force rows, largest error {worst:.1e}");
}

#[test]
fn the_documented_normalization_reads_the_raw_densities() {
    // The compiled normalization reads lower neighbours already normalized
    // (a race with more threads); the documented one reads the raw sums.
    let mut compiled = scene(0, true);
    let mut documented = scene(0, false);
    assert!(compiled.step(DT).is_some());
    assert!(documented.step(DT).is_some());
    let (c, d) = (
        compiled.particles().unwrap().density(),
        documented.particles().unwrap().density(),
    );
    assert_ne!(c, d);
    // Both are near the rest density ratio of a uniform lattice.
    for (a, b) in c.iter().zip(d) {
        assert!((a - b).abs() < 0.2 * b.abs(), "{a} {b}");
    }
}

#[test]
fn fluid_rows_keep_the_momentum_without_gravity() {
    // Every density and viscous row sums to zero over its particles, so the
    // impulses only exchange momentum between particles.
    for viscous in [false, true] {
        let mut sys = SystemNsc::new();
        assert!(sys.set_gravity(Vec3::ZERO));
        sys.set_particles(container(if viscous { 1 } else { 0 }));
        let total = |sys: &SystemNsc| {
            sys.particles()
                .unwrap()
                .velocities()
                .iter()
                .fold(Vec3::ZERO, |a, &b| a + b)
        };
        let before = total(&sys);
        for _ in 0..10 {
            assert!(sys.step(DT).is_some());
        }
        assert!((total(&sys) - before).norm() < 1e-12, "viscous {viscous}");
    }
}

#[test]
fn the_container_gradient_is_the_spiky_gradient_times_the_distance() {
    use chrono_rs::multicore_contact::fluid_kernels::grad_spiky;
    for (x, y, z) in [
        (0.01, 0.002, -0.003),
        (0.0, 0.02, 0.0),
        (-0.015, 0.01, 0.005),
    ] {
        let xij = Vec3::new(x, y, z);
        let d = xij.norm();
        let g = grad_spiky(xij, d, H, false).unwrap();
        let c = container_spiky_gradient(xij, d, H);
        assert!((c - g * d).norm() <= 1e-12 * c.norm());
    }
}

#[test]
fn invalid_fluids_are_refused() {
    let s = ParticleSettings::default();
    for bad in [
        FluidSettings {
            rho: 0.,
            ..FluidSettings::default()
        },
        FluidSettings {
            epsilon: -1.,
            ..FluidSettings::default()
        },
        FluidSettings {
            artificial_pressure_dq: 0.,
            ..FluidSettings::default()
        },
        FluidSettings {
            viscosity: f64::NAN,
            ..FluidSettings::default()
        },
    ] {
        assert!(ParticleContainer::fluid(s, bad).is_none());
    }
    assert!(
        ParticleContainer::fluid(ParticleSettings { mass: 0., ..s }, FluidSettings::default())
            .is_none()
    );
    let c = ParticleContainer::fluid(s, FluidSettings::default()).unwrap();
    assert!(c.density().is_empty());
    assert_eq!(c.fluid_settings(), Some(&FluidSettings::default()));
}

#[test]
fn neighbours_past_the_kernel_radius_add_nothing_unless_compiled() {
    // With a collision envelope the neighbour list reaches h + 2 e. The
    // poly6 and spiky kernels end at h; the compiled KPOLY6 and KGSPIKY
    // macros have no cutoff (ChFluidContainer.cpp:227, :229, :256, :297), so a
    // neighbour past h subtracts density and enters the density row.
    let settings = ParticleSettings {
        kernel_radius: H,
        collision_envelope: 0.2 * H,
        mass: 0.02,
        ..ParticleSettings::default()
    };
    let fluid = FluidSettings {
        enable_viscosity: true,
        viscosity: 0.01,
        ..FluidSettings::default()
    };
    let rows_of = |pos: &[Vec3], quirks: bool| {
        let mut c = ParticleContainer::fluid(settings, fluid).unwrap();
        assert!(c.add(pos, &[]));
        let n = particle_neighbors(pos, &settings).unwrap();
        (
            n.lists.clone(),
            c.rows(&n, &[], &[], &[], 0, DT, quirks).unwrap(),
        )
    };
    // 1.2 h apart along the diagonal, so that every viscous row has terms.
    let x = 1.2 * H / 3f64.sqrt();
    let pair = [Vec3::ZERO, Vec3::new(x, x, x)];
    let (lists, documented) = rows_of(&pair, false);
    assert!(lists.iter().all(|l| l.len() == 2), "{lists:?}");
    let (_, alone) = rows_of(&pair[..1], false);
    let (_, compiled) = rows_of(&pair, true);
    for a in 0..2 {
        assert_eq!(documented.density[a], alone.density[0]);
        assert_ne!(compiled.density[a], alone.density[0]);
        // Density row then three viscous rows: no coefficient on the
        // columns of the far neighbour, nor on the particle itself.
        for row in [a, 2 + 3 * a, 3 + 3 * a, 4 + 3 * a] {
            assert!(documented.rows[row].iter().all(|e| e.1 == 0.), "{row}");
            assert!(compiled.rows[row].iter().any(|e| e.1 != 0.), "{row}");
        }
    }
}
