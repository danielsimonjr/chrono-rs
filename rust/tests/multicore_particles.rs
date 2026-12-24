//! Replay of multicore-particles.csv (src/tests/rust/multicore-particles.sh):
//! three ChSystemMulticoreNSC scenes with a ChParticleContainer, compared
//! step by step on the state of every body and particle and on the
//! impulses of all rows.

use chrono_rs::collision::system::{ModelShape, Narrowphase, ShapeInstance};
use chrono_rs::math::{Quat, Vec3};
use chrono_rs::multicore_contact::particles::{
    bounding_box, particle_neighbors, ParticleContainer, ParticleSettings, MAX_NEIGHBORS,
    MAX_PARTICLES,
};
use chrono_rs::multicore_contact::settings::{SolverSettings, SolverType};
use chrono_rs::multicore_contact::system::{RigidBody, SystemNsc};
use chrono_rs::multicore_contact::Mode;
use chrono_rs::physics::contact_material::ContactMaterialNsc;

const TABLE: &str = include_str!("multicore-particles.csv");
const TOL: f64 = 1e-12;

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

/// The 27 particles of the generator, read from its first row (positions
/// and velocities after the one fixed body of scene 0).
fn lattice() -> (Vec<Vec3>, Vec<Vec3>) {
    let row: Vec<f64> = TABLE
        .lines()
        .next()
        .unwrap()
        .split(',')
        .map(|v| v.parse().unwrap())
        .collect();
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

fn settings(scene: usize) -> ParticleSettings {
    let mut s = ParticleSettings {
        kernel_radius: 0.1,
        collision_envelope: 0.001,
        mass: 0.05,
        contact_recovery_speed: 0.5,
        max_velocity: 20.,
        ..ParticleSettings::default()
    };
    match scene {
        0 => s.max_velocity = 2.5,
        1 => {
            s.mu = 0.3;
            s.cohesion = 0.01;
            s.compliance = 1e-6;
            s.alpha = 0.1;
        }
        _ => {
            s.mu = 0.2;
            s.contact_mu = 0.4;
        }
    }
    s
}

fn scene(index: usize) -> SystemNsc {
    scene_with(index, index == 3)
}

/// Scene `index` of the generator; scene 3 is scene 2 with a normal stage.
fn scene_with(index: usize, compiled_quirks: bool) -> SystemNsc {
    let mut sys = SystemNsc::with_quirks(compiled_quirks);
    assert!(sys.set_gravity(Vec3::new(0., 0., -9.81)));
    let (mode, normal, sliding) = match index {
        0 | 1 => (Mode::Normal, 40, 0),
        2 => (Mode::Sliding, 0, 40),
        _ => (Mode::Sliding, 10, 40),
    };
    sys.set_solver_settings(SolverSettings {
        solver_mode: mode,
        max_iteration_normal: normal,
        max_iteration_sliding: sliding,
        max_iteration_spinning: 0,
        max_iteration_bilateral: 0,
        tolerance: 1e-4,
        ..SolverSettings::default()
    });
    let c = sys.collision_mut();
    c.set_envelope(0.005).unwrap();
    c.set_narrowphase(Narrowphase::Hybrid);
    if index < 2 {
        let anchor = fixed(Vec3::new(0., 0., -5.));
        let s = shape(ModelShape::Sphere { radius: 0.01 }, Vec3::ZERO);
        sys.add_body(anchor, &[(s, material(0.5))]).unwrap();
    } else {
        let ground = fixed(Vec3::ZERO);
        let floor = shape(
            ModelShape::Box {
                half: Vec3::new(1., 1., 0.1),
            },
            Vec3::new(0., 0., -0.1),
        );
        sys.add_body(ground, &[(floor, material(0.5))]).unwrap();
        let mut ball = RigidBody::new(
            0.4,
            Vec3::new(0.0036, 0.0036, 0.0036),
            Vec3::ZERO,
            Vec3::new(0.03, -0.02, 0.48),
            Quat::IDENTITY,
        )
        .unwrap();
        assert!(ball.set_velocity(Vec3::new(0., 0., -1.)));
        ball.enable_collision(true);
        let s = shape(ModelShape::Sphere { radius: 0.15 }, Vec3::ZERO);
        sys.add_body(ball, &[(s, material(0.2))]).unwrap();
    }
    let mut p = ParticleContainer::new(settings(index)).unwrap();
    let (pos, vel) = lattice();
    assert!(p.add(&pos, &vel));
    sys.set_particles(p);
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
fn particle_scenes_follow_the_compiled_steps() {
    let rows: Vec<Vec<f64>> = TABLE
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect();
    let mut worst = 0f64;
    let mut checked = 0;
    let mut forces = 0;
    for index in 0..4 {
        let mut sys = scene(index);
        for r in rows.iter().filter(|r| r[0] as usize == index) {
            let step = r[1] as usize;
            if r[2] == 0. {
                if step > 0 {
                    let report = sys.step(0.005).unwrap();
                    // Rigid-particle contacts, particle pairs and
                    // iterations, then the residual.
                    let counts = sys.container_counts().unwrap();
                    let got = [counts.rigid_contacts, counts.pairs, report.iterations];
                    assert_eq!(
                        got.map(|n| n as f64)[..],
                        r[4..7],
                        "scene {index} step {step}"
                    );
                    assert_eq!(counts.neighbors, 27 + 2 * counts.pairs);
                    compare(
                        &[report.residual],
                        &r[7..8],
                        &format!("scene {index} step {step} residual"),
                        &mut worst,
                    );
                    assert_eq!(
                        sys.contacts().len(),
                        r[3] as usize,
                        "scene {index} step {step}: rigid contacts"
                    );
                }
                compare(
                    &state(&sys),
                    &r[8..],
                    &format!("scene {index} step {step} state"),
                    &mut worst,
                );
                checked += 1;
            } else if r[2] == 1. {
                compare(
                    sys.impulses(),
                    &r[3..],
                    &format!("scene {index} step {step} impulses"),
                    &mut worst,
                );
            } else {
                // CalculateContactForces, GetBodyContactForce and
                // GetBodyContactTorque, then GetPressureForce.
                let mut got = Vec::new();
                for b in 0..sys.bodies().len() {
                    let (f, t) = sys.particle_body_contact(b).unwrap();
                    got.extend([f.x, f.y, f.z, t.x, t.y, t.z]);
                }
                for f in sys.pressure_forces().unwrap() {
                    got.extend([f.x, f.y, f.z]);
                }
                compare(
                    &got,
                    &r[3..],
                    &format!("scene {index} step {step} forces"),
                    &mut worst,
                );
                forces += 1;
            }
        }
    }
    assert_eq!(checked, 127);
    assert_eq!(forces, 123);
    println!("127 states and 123 force rows, largest error {worst:.1e}");
}

#[test]
fn a_staged_solve_keeps_the_particle_rows_unless_compiled() {
    // The normal stage below SLIDING: the compiled product leaves the
    // 3-DOF rows out, the documented one keeps them, so the steps differ;
    // both stay finite and the documented particles stay above the floor.
    let mut compiled = scene_with(3, true);
    let mut documented = scene_with(3, false);
    for _ in 0..3 {
        assert!(compiled.step(0.005).is_some());
        assert!(documented.step(0.005).is_some());
    }
    assert_ne!(state(&compiled), state(&documented));
    // The compiled SetR reads past the rows in step 4 (C++ corrupts its
    // heap there): the step is refused with the state kept.
    let before = state(&compiled);
    assert!(compiled.step(0.005).is_none());
    assert_eq!(state(&compiled), before);
    for _ in 0..40 {
        assert!(documented.step(0.005).is_some());
    }
    let p = documented.particles().unwrap();
    assert!(
        p.positions().iter().all(|p| p.z > 0.04),
        "{:?}",
        p.positions()
    );
}

#[test]
fn particles_alone_need_no_rigid_shape() {
    // C++ crashes here (ChConstraintUtils.cpp:126 reads counts that
    // ChNarrowphase.cpp:71 cleared); the documented step runs.
    let mut sys = SystemNsc::new();
    let mut p = ParticleContainer::new(settings(0)).unwrap();
    let (pos, vel) = lattice();
    assert!(p.add(&pos, &vel));
    sys.set_particles(p);
    for _ in 0..5 {
        assert!(sys.step(0.005).is_some());
    }
    // The particles fall together: the center of mass follows gravity.
    let c = sys.particles().unwrap();
    let z: f64 = c.positions().iter().map(|p| p.z).sum::<f64>() / 27.;
    let z0: f64 = pos.iter().map(|p| p.z).sum::<f64>() / 27.;
    assert!(z < z0);
}

#[test]
fn particle_momentum_is_kept_without_gravity() {
    // Contacts between particles only exchange momentum.
    let mut sys = SystemNsc::new();
    assert!(sys.set_gravity(Vec3::ZERO));
    let mut s = settings(1);
    s.max_velocity = 100.;
    let mut p = ParticleContainer::new(s).unwrap();
    let (pos, vel) = lattice();
    assert!(p.add(&pos, &vel));
    sys.set_particles(p);
    let total = |sys: &SystemNsc| {
        let v = sys.particles().unwrap().velocities();
        v.iter().fold(Vec3::ZERO, |a, &b| a + b)
    };
    let before = total(&sys);
    for _ in 0..10 {
        assert!(sys.step(0.005).is_some());
    }
    let after = total(&sys);
    assert!((after - before).norm() < 1e-9, "{before:?} {after:?}");
}

#[test]
fn invalid_particles_are_refused() {
    assert!(ParticleContainer::new(ParticleSettings {
        kernel_radius: 0.,
        ..ParticleSettings::default()
    })
    .is_none());
    assert!(ParticleContainer::new(ParticleSettings {
        mu: f64::NAN,
        ..ParticleSettings::default()
    })
    .is_none());
    let mut p = ParticleContainer::new(ParticleSettings::default()).unwrap();
    let one = [Vec3::ZERO];
    assert!(!p.add(&one, &[Vec3::ZERO, Vec3::ZERO]));
    assert!(!p.add(&[Vec3::new(f64::NAN, 0., 0.)], &[]));
    assert!(p.is_empty());
    let many = vec![Vec3::ZERO; MAX_PARTICLES + 1];
    assert!(!p.add(&many, &[]));
    assert!(p.add(&many[..MAX_PARTICLES], &[]));
    assert_eq!(p.len(), MAX_PARTICLES);
    assert_eq!(p.velocities()[0], Vec3::ZERO);
    let before = p.clone();
    assert!(!p.set_settings(ParticleSettings {
        mass: -1.,
        ..ParticleSettings::default()
    }));
    assert_eq!(p, before);
}

#[test]
fn a_crowded_particle_refuses_the_step_and_keeps_the_state() {
    // 65 particles within reach of each other: the neighbour list would pass
    // 64, where C++ cuts it and miscounts its rows.
    let s = ParticleSettings {
        kernel_radius: 0.1,
        ..ParticleSettings::default()
    };
    let pos: Vec<Vec3> = (0..MAX_NEIGHBORS + 1)
        .map(|i| Vec3::new(0.0005 * i as f64, 0., 0.))
        .collect();
    assert!(particle_neighbors(&pos, &s).is_none());
    assert!(particle_neighbors(&pos[..MAX_NEIGHBORS], &s).is_some());
    let mut sys = SystemNsc::new();
    let mut p = ParticleContainer::new(s).unwrap();
    assert!(p.add(&pos, &[]));
    sys.set_particles(p.clone());
    assert!(sys.step(0.01).is_none());
    assert_eq!(sys.particles(), Some(&p));
    assert_eq!(sys.time(), 0.);
}

#[test]
fn neighbours_are_symmetric_and_include_the_particle() {
    let (pos, _) = lattice();
    let s = settings(0);
    let n = particle_neighbors(&pos, &s).unwrap();
    let reach = s.kernel_radius + 2. * s.collision_envelope;
    for (a, list) in n.lists.iter().enumerate() {
        assert!(list.contains(&a));
        for &b in list {
            assert!(n.lists[b].contains(&a));
            assert!((n.sorted[a] - n.sorted[b]).norm() < reach);
        }
    }
    // Every pair within reach is found.
    for a in 0..27 {
        for b in 0..27 {
            if (n.sorted[a] - n.sorted[b]).norm() < reach * 0.999 {
                assert!(n.lists[a].contains(&b));
            }
        }
    }
    let (lo, hi) = bounding_box(&pos, s.kernel_radius + s.collision_envelope).unwrap();
    assert_eq!((lo, hi), (n.min, n.max));
}

#[test]
fn jacobi_and_gauss_seidel_refuse_particle_rows() {
    for kind in [SolverType::Jacobi, SolverType::GaussSeidel] {
        let mut sys = scene(1);
        assert!(sys.change_solver_type(kind));
        let mut s = *sys.solver_settings();
        s.solver_type = kind;
        sys.set_solver_settings(s);
        let before = state(&sys);
        assert!(sys.step(0.005).is_none());
        assert_eq!(state(&sys), before);
    }
}

#[test]
fn container_masses_positions_and_force_queries() {
    // ComputeMass and ComputeInvMass: three diagonal entries per particle.
    let mut p = ParticleContainer::new(settings(0)).unwrap();
    let (pos, vel) = lattice();
    assert!(p.add(&pos, &vel));
    assert_eq!(p.mass_diagonal(), vec![0.05; 81]);
    assert_eq!(p.inverse_mass_diagonal(), vec![1.0 / 0.05; 81]);
    // SetPos and SetPosDt; invalid input leaves the container unchanged.
    assert!(p.set_position(3, Vec3::new(1., 2., 3.)));
    assert!(p.set_velocity(3, Vec3::new(-1., 0., 0.)));
    assert_eq!(p.positions()[3], Vec3::new(1., 2., 3.));
    assert_eq!(p.velocities()[3], Vec3::new(-1., 0., 0.));
    let before = p.clone();
    assert!(!p.set_position(27, Vec3::ZERO));
    assert!(!p.set_velocity(0, Vec3::new(f64::NAN, 0., 0.)));
    assert_eq!(p, before);
    // Before the first step the forces are zero; a fluid query on particles,
    // a pressure query on a fluid and a body past the system are refused.
    let mut sys = scene(2);
    assert_eq!(sys.particle_contact_forces(), Some(vec![0.; 6 * 2 + 81]));
    assert_eq!(sys.pressure_forces(), Some(vec![Vec3::ZERO; 27]));
    assert!(sys.fluid_forces().is_none());
    assert!(sys.step(0.005).is_some());
    assert!(sys.particle_body_contact(1).is_some());
    assert!(sys.particle_body_contact(2).is_none());
    assert!(SystemNsc::new().particle_contact_forces().is_none());
}

#[test]
fn rigid_particle_cohesion_keeps_separated_contacts_and_takes_the_smaller_value() {
    // CorrectionRigidParticleBoundary: with contact_cohesion the depth is
    // clamped to at most 0 before the bias max(depth / (h + alpha),
    // -recovery); the cohesion of a contact is std::min<float> of the body
    // and container values (ProjectRigidParticleBoundary).
    use chrono_rs::collision::system::ParticleContact;
    use chrono_rs::multicore_contact::constraints::Body;
    let body = Body {
        position: Vec3::ZERO,
        rotation: Quat::IDENTITY,
        active: true,
        inverse_mass: 1.,
        inverse_inertia: [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]],
    };
    let contact = |depth: f64| ParticleContact {
        particle: 0,
        body: 0,
        normal: Vec3::new(0., 0., 1.),
        point: Vec3::new(0., 0., 0.1),
        depth,
    };
    let pos = [Vec3::new(0., 0., 0.15)];
    let rows = |cohesion: f64, depth: f64| {
        let s = ParticleSettings {
            contact_cohesion: cohesion,
            contact_recovery_speed: 1.,
            ..ParticleSettings::default()
        };
        let mut c = ParticleContainer::new(s).unwrap();
        assert!(c.add(&pos, &[]));
        let n = particle_neighbors(&pos, &s).unwrap();
        c.rows(
            &n,
            &[contact(depth)],
            &[body],
            &[(0.5, 0.03)],
            0,
            0.01,
            false,
        )
        .unwrap()
    };
    // Separated by 1 mm: without cohesion the row lets the gap close at
    // 0.1 m/s; with cohesion it holds the particle (bias 0).
    assert_eq!(rows(0., 0.001).bias[0], 0.001 / 0.01);
    assert_eq!(rows(0.01, 0.001).bias[0], 0.);
    // Penetrating: the bias is the same with and without cohesion.
    assert_eq!(rows(0.01, -0.001).bias[0], rows(0., -0.001).bias[0]);
    assert_eq!(rows(0.01, 0.001).block.boundary[0][1], 0.01f32 as f64);
    assert_eq!(rows(0.05, 0.001).block.boundary[0][1], 0.03f32 as f64);
}

#[test]
fn rows_past_the_entry_limit_are_refused_before_they_are_built() {
    // A 16³ lattice with about 58 neighbours per particle: the frictionless
    // pair rows fit, three rows per pair with friction pass
    // MAX_ROW_ENTRIES, and so do the viscous rows of a fluid. The count is
    // made before any row is allocated.
    use chrono_rs::multicore_contact::particles::{FluidSettings, MAX_ROW_ENTRIES};
    let s = 0.01;
    let mut pos = Vec::new();
    for k in 0..16 {
        for j in 0..16 {
            for i in 0..16 {
                pos.push(Vec3::new(i as f64 * s, j as f64 * s, k as f64 * s));
            }
        }
    }
    let settings = |mu: f64| ParticleSettings {
        kernel_radius: 2.4 * s,
        mu,
        mass: 0.001,
        ..ParticleSettings::default()
    };
    let rows = |c: ParticleContainer, st: &ParticleSettings| {
        let mut c = c;
        assert!(c.add(&pos, &[]));
        let n = particle_neighbors(&pos, st).unwrap();
        c.rows(&n, &[], &[], &[], 0, 1e-3, false)
    };
    let frictionless = settings(0.);
    let few = rows(ParticleContainer::new(frictionless).unwrap(), &frictionless).unwrap();
    let entries: usize = few.rows.iter().map(Vec::len).sum();
    assert!(entries <= MAX_ROW_ENTRIES, "{entries}");
    let friction = settings(0.3);
    assert!(rows(ParticleContainer::new(friction).unwrap(), &friction).is_none());
    let viscous = FluidSettings {
        enable_viscosity: true,
        viscosity: 0.01,
        ..FluidSettings::default()
    };
    let fluid = ParticleContainer::fluid(frictionless, viscous).unwrap();
    assert!(rows(fluid, &frictionless).is_none());
}

#[test]
fn container_forces_after_a_change_of_container_are_zero() {
    // The rows of the last step belong to 27 particles and two bodies; a
    // new container of another size gives zero forces, sized for it.
    let mut sys = scene(2);
    assert!(sys.step(0.005).is_some());
    let mut fewer = ParticleContainer::new(settings(2)).unwrap();
    let (pos, vel) = lattice();
    assert!(fewer.add(&pos[..5], &vel[..5]));
    sys.set_particles(fewer);
    assert_eq!(sys.particle_contact_forces(), Some(vec![0.; 6 * 2 + 15]));
    assert_eq!(sys.particle_body_contact(1), Some((Vec3::ZERO, Vec3::ZERO)));
    assert_eq!(sys.pressure_forces(), Some(vec![Vec3::ZERO; 5]));
}

#[test]
fn bilateral_impulses_leave_out_the_particle_rows() {
    // Scene 2 with one bilateral row that holds the ball at its height
    // (the Z row of a point on the fixed body): the multipliers are those
    // of the bilateral rows (SetLagrangeMultiplier of
    // ChSystemMulticore::AdvanceDynamics), not the rows of the container
    // that follow them.
    use chrono_rs::multicore_contact::constraints::BilateralRow;
    let mut sys = scene(2);
    let row = BilateralRow {
        bodies: [1, 0],
        jacobian: [[0., 0., 1., 0., 0., 0.], [0., 0., -1., 0., 0., 0.]],
        rhs: 0.,
    };
    assert!(sys.set_bilaterals(&[row]));
    sys.step(0.005).unwrap();
    let rows = sys.last_rows().unwrap().problem();
    assert!(rows.nodes().rows() > 0);
    assert_eq!(sys.bilateral_impulses().len(), 1);
    // The row carries the weight impulse of the ball and its momentum:
    // 0.4 (1 + 9.81 × 0.005) N s, less what the particles take.
    assert!(
        sys.bilateral_impulses()[0] > 0.3,
        "{:?}",
        sys.bilateral_impulses()
    );
}
