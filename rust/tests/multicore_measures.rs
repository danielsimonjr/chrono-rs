//! Replay of multicore-measures.csv (src/tests/rust/multicore-measures.sh):
//! the settings, the collision and solver measures, the mass matrix, the
//! matrix-free contact products, the body map of the smooth-contact forces,
//! SolveSystem and AssembleSystem of Chrono::Multicore.

use chrono_rs::collision::broadphase::GridType;
use chrono_rs::collision::system::{ModelShape, Narrowphase, ShapeInstance};
use chrono_rs::math::{Quat, Vec3};
use chrono_rs::multicore_contact::links::{LinkLock, LockKind};
use chrono_rs::multicore_contact::particles::{ParticleContainer, ParticleSettings};
use chrono_rs::multicore_contact::settings::{
    CollisionMeasures, MeasuresContainer, Settings, SolverMeasures, SolverSettings, SolverType,
};
use chrono_rs::multicore_contact::shafts::{Shaft, ShaftLink};
use chrono_rs::multicore_contact::smc;
use chrono_rs::multicore_contact::system::{RigidBody, SystemNsc, SystemSmc};
use chrono_rs::multicore_contact::Mode;
use chrono_rs::physics::contact_material::{ContactMaterialNsc, ContactMaterialSmc};

const TABLE: &str = include_str!("multicore-measures.csv");
/// Largest difference relative to max(1, |value|).
const TOL: f64 = 1e-12;
const DT: f64 = 0.002;

fn rows(scene: usize, tag: usize) -> Vec<Vec<f64>> {
    let out: Vec<Vec<f64>> = TABLE
        .lines()
        .map(|l| {
            l.split(',')
                .map(|v| v.parse().unwrap())
                .collect::<Vec<f64>>()
        })
        .filter(|r: &Vec<f64>| r[0] as usize == scene && r[1] as usize == tag)
        .collect();
    assert!(!out.is_empty(), "scene {scene} tag {tag}");
    out
}

fn close(got: &[f64], expected: &[f64], what: &str) -> f64 {
    assert_eq!(got.len(), expected.len(), "{what}: count");
    let mut worst = 0f64;
    for (i, (a, e)) in got.iter().zip(expected).enumerate() {
        let error = (a - e).abs() / e.abs().max(1.);
        worst = worst.max(error);
        assert!(error <= TOL, "{what} {i}: {a} vs {e}");
    }
    worst
}

fn v3(v: Vec3) -> [f64; 3] {
    [v.x, v.y, v.z]
}

/// The bodies of a scene with the shape of each: ground, ball, box, bob.
fn bodies(scene: usize) -> Vec<(RigidBody, Option<ShapeInstance>)> {
    let shape = |shape, z| {
        Some(ShapeInstance {
            shape,
            position: Vec3::new(0., 0., z),
            rotation: Quat::IDENTITY,
        })
    };
    let body = |mass, moments, products, position| {
        RigidBody::new(mass, moments, products, position, Quat::IDENTITY).unwrap()
    };
    let mut ground = body(1., Vec3::new(1., 1., 1.), Vec3::ZERO, Vec3::ZERO);
    ground.set_fixed(true);
    let half = Vec3::new(2., 2., 0.1);
    let mut out = Vec::new();
    if scene == 2 {
        ground.enable_collision(false);
        out.push((ground, None));
    } else {
        out.push((ground, shape(ModelShape::Box { half }, -0.1)));
        let mut ball = body(
            0.4,
            Vec3::new(0.004, 0.005, 0.006),
            Vec3::new(0.0005, -0.00025, 0.001),
            Vec3::new(1., 0.25, 0.1496),
        );
        assert!(ball.set_velocity(Vec3::new(0.25, -0.125, 0.)));
        assert!(ball.set_angular_velocity_parent(Vec3::new(1., -2., 0.5)));
        out.push((ball, shape(ModelShape::Sphere { radius: 0.15 }, 0.)));
        let mut slab = body(
            0.5,
            Vec3::new(0.01, 0.0125, 0.015),
            Vec3::ZERO,
            Vec3::new(0.25, -1., 0.1246),
        );
        assert!(slab.set_velocity(Vec3::new(0., 0.5, 0.)));
        let half = Vec3::new(0.25, 0.1875, 0.125);
        out.push((slab, shape(ModelShape::Box { half }, 0.)));
    }
    let mut bob = body(
        0.7,
        Vec3::new(0.01, 0.02, 0.03),
        Vec3::ZERO,
        Vec3::new(-1., 0., 1.),
    );
    assert!(bob.set_angular_velocity_parent(Vec3::new(0., 0.5, 0.25)));
    bob.enable_collision(false);
    out.push((bob, None));
    out
}

fn joint(all: &[RigidBody]) -> LinkLock {
    let frame = (Vec3::new(-1.5, 0., 1.), Quat::IDENTITY);
    LinkLock::initialize(LockKind::Spherical, all.len() - 1, 0, frame, frame, all).unwrap()
}

fn nsc(scene: usize) -> SystemNsc {
    let mut sys = SystemNsc::with_quirks(true);
    let mut solver = SolverSettings {
        max_iteration_bilateral: 10,
        ..SolverSettings::default()
    };
    if scene == 0 {
        solver.max_iteration_sliding = 20;
        let c = sys.collision_mut();
        c.set_envelope(0.005).unwrap();
        c.set_grid_resolution([8, 6, 4]).unwrap();
        c.set_narrowphase(Narrowphase::Hybrid);
    }
    sys.set_solver_settings(solver);
    let mut material = ContactMaterialNsc::default();
    material.friction.set_friction(0.4);
    for (body, shape) in bodies(scene) {
        let shapes: Vec<_> = shape.into_iter().map(|s| (s, material)).collect();
        sys.add_body(body, &shapes).unwrap();
    }
    let link = joint(sys.bodies());
    sys.add_link(link).unwrap();
    if scene == 0 {
        for (inertia, torque) in [(0.5, 1.5), (1.2, 0.)] {
            sys.add_shaft(Shaft {
                inertia,
                torque,
                ..Shaft::default()
            })
            .unwrap();
        }
        sys.add_shaft_link(ShaftLink::gear(0, 1, -2.).unwrap())
            .unwrap();
        let mut particles = ParticleContainer::new(ParticleSettings {
            kernel_radius: 0.1,
            collision_envelope: 0.001,
            mass: 0.05,
            ..ParticleSettings::default()
        })
        .unwrap();
        let s = 0.09375;
        let at = |i: usize| {
            let (x, y, z) = (i % 2, i / 2 % 2, i / 4);
            Vec3::new(-0.5 + s * x as f64, s * y as f64, 0.0625 + s * z as f64)
        };
        assert!(particles.add(&(0..8).map(at).collect::<Vec<_>>(), &[]));
        sys.set_particles(particles);
    }
    sys
}

fn smc_system() -> SystemSmc {
    let mut sys = SystemSmc::with_quirks(true);
    assert!(sys.set_solver_settings(SolverSettings {
        max_iteration_bilateral: 10,
        ..SolverSettings::default()
    }));
    sys.collision_mut().set_grid_resolution([8, 6, 4]).unwrap();
    let mut material = ContactMaterialSmc {
        young_modulus: 1e6,
        ..ContactMaterialSmc::default()
    };
    material.friction.set_friction(0.4);
    for (body, shape) in bodies(1) {
        let shapes: Vec<_> = shape.into_iter().map(|s| (s, material)).collect();
        sys.add_body(body, &shapes).unwrap();
    }
    let link = joint(sys.bodies());
    sys.add_link(link).unwrap();
    sys
}

fn state(all: &[RigidBody]) -> Vec<f64> {
    let mut out = Vec::new();
    for b in all {
        let q = b.rotation();
        out.extend(v3(b.position()));
        out.extend([q.w, q.x, q.y, q.z]);
        out.extend(v3(b.velocity()));
        out.extend(v3(b.angular_velocity_local()));
    }
    out
}

fn collision_values(c: &CollisionMeasures, particles: bool) -> Vec<f64> {
    let mut out = Vec::new();
    let points = [
        c.min_bounding_point,
        c.max_bounding_point,
        c.global_origin,
        c.bin_size,
        c.inv_bin_size,
    ];
    out.extend(points.into_iter().flat_map(v3));
    out.extend([
        c.number_of_bins_active as f64,
        c.number_of_bin_intersections as f64,
        c.number_of_contacts_possible as f64,
    ]);
    out.extend(v3(c.rigid_min_bounding_point));
    out.extend(v3(c.rigid_max_bounding_point));
    if particles {
        out.extend(c.part_bins_per_axis.map(|b| b as f64));
        out.extend(v3(c.part_min_bounding_point));
        out.extend(v3(c.part_max_bounding_point));
    }
    out
}

fn solver_values(m: &SolverMeasures, residual: f64) -> Vec<f64> {
    let mut out = vec![
        f64::from(m.total_iteration),
        m.residual,
        m.objective_value,
        m.old_objective_value,
        m.bilateral_apgd_step_length,
        m.normal_apgd_step_length,
        m.sliding_apgd_step_length,
        m.spinning_apgd_step_length,
        m.lambda_max,
        residual,
        m.maxd_hist.len() as f64,
    ];
    out.extend(&m.maxd_hist);
    out.extend(&m.maxdeltalambda_hist);
    out
}

/// The measures that no C++ code fills.
fn unused_values(m: &MeasuresContainer) -> Vec<f64> {
    let (c, s) = (&m.collision, &m.solver);
    let mut out = c.tet_bins_per_axis.map(|b| b as f64).to_vec();
    out.extend(v3(c.tet_min_bounding_point));
    out.extend(v3(c.tet_max_bounding_point));
    let lists = [
        &s.time,
        &s.apgd_beta,
        &s.apgd_step,
        &s.apgd_step_time,
        &s.violation,
    ];
    out.extend(lists.map(|l| l.len() as f64));
    out
}

fn mode(m: Mode) -> f64 {
    match m {
        Mode::Normal => 0.,
        Mode::Sliding => 1.,
        Mode::Spinning => 2.,
    }
}

fn step_settings(s: &Settings) -> Vec<f64> {
    let g = s.gravity;
    vec![
        s.step_size,
        g[0],
        g[1],
        g[2],
        s.solver.tol_speed,
        mode(s.solver.local_solver_mode),
    ]
}

/// The largest magnitude, then every residual.
fn violation(residuals: &[f64]) -> Vec<f64> {
    let largest = residuals.iter().fold(0f64, |a, v| a.max(v.abs()));
    std::iter::once(largest)
        .chain(residuals.iter().copied())
        .collect()
}

fn triplets(m: &[(usize, usize, f64)]) -> Vec<f64> {
    m.iter()
        .flat_map(|&(r, c, v)| [r as f64, c as f64, v])
        .collect()
}

#[test]
fn measures_and_matrices_follow_the_compiled_steps() {
    let mut worst = 0f64;
    let mut check = |got: &[f64], row: &[f64], what: &str| {
        worst = worst.max(close(got, &row[3..], what));
    };
    let mut sys = nsc(0);
    let table: Vec<_> = (0..14)
        .map(|tag| (tag != 6 && tag != 8).then(|| rows(0, tag)))
        .collect();
    let at = |tag: usize, k: usize| &table[tag].as_ref().unwrap()[k];
    for k in 0..10 {
        let report = sys.step(DT).unwrap();
        let m: &MeasuresContainer = sys.measures();
        assert_eq!(report.iterations, m.solver.maxd_hist.len());
        assert_eq!(report.residual, m.solver.residual);
        check(&step_settings(&sys.settings()), at(1, k), "settings");
        check(&collision_values(&m.collision, true), at(2, k), "collision");
        let solver = solver_values(&m.solver, sys.solver_residual());
        check(&solver, at(3, k), "solver");
        check(&triplets(&sys.mass_matrix()), at(4, k), "mass");
        let contact = sys.last_rows().unwrap();
        let mut products = contact.dx(sys.impulses()).unwrap();
        products.extend(contact.d_tx(sys.velocities()).unwrap());
        check(&products, at(5, k), "Dx, D_Tx");
        check(&state(sys.bodies()), at(9, k), "state");
        check(&sys.applied_forces(), at(10, k), "applied");
        check(
            &violation(&sys.constraint_violation()),
            at(11, k),
            "violation",
        );
        let problem = contact.problem();
        let bilaterals = problem.bilaterals();
        let counts = [
            sys.bodies().len() + sys.particles().unwrap().len(),
            sys.shafts().shafts().len(),
            sys.contact_count(),
            bilaterals + problem.unilaterals(),
            bilaterals,
            problem.unilaterals(),
        ];
        check(&counts.map(|n| n as f64), at(12, k), "counts");
        check(&unused_values(sys.measures()), at(13, k), "unused");
    }
    // SolveSystem: the impulses and velocities of the next step, with the
    // bodies, the particles and the time kept.
    let before = (sys.bodies().to_vec(), sys.time());
    let positions = sys.particles().unwrap().positions().to_vec();
    let mut stepped = sys.clone();
    let report = sys.solve_system(DT).unwrap();
    let mut got = vec![sys.impulses().len() as f64];
    got.extend(sys.impulses());
    got.extend(sys.velocities());
    check(&got, at(7, 0), "SolveSystem");
    check(&state(sys.bodies()), at(9, 10), "state after SolveSystem");
    assert_eq!((sys.bodies().to_vec(), sys.time()), before);
    assert_eq!(sys.particles().unwrap().positions(), positions);
    assert_eq!(stepped.step(DT), Some(report));
    assert_eq!(stepped.velocities(), sys.velocities());

    let mut sys = smc_system();
    let table: Vec<_> = [1, 2, 3, 4, 6, 9, 10, 11, 12, 13]
        .map(|tag| rows(1, tag))
        .into();
    for k in 0..10 {
        let report = sys.step(DT).unwrap();
        let m = sys.measures();
        assert_eq!(report.residual, m.solver.residual);
        check(
            &step_settings(&sys.settings()),
            &table[0][k],
            "SMC settings",
        );
        let collision = collision_values(&m.collision, false);
        check(&collision, &table[1][k], "SMC collision");
        let solver = solver_values(&m.solver, sys.solver_residual());
        check(&solver, &table[2][k], "SMC solver");
        check(&triplets(&sys.mass_matrix()), &table[3][k], "SMC mass");
        let map: Vec<f64> = sys
            .contact_forces_map()
            .iter()
            .map(|i| i.map_or(-1., |i| i as f64))
            .collect();
        check(&map, &table[4][k], "ct_body_map");
        check(&state(sys.bodies()), &table[5][k], "SMC state");
        check(&sys.applied_forces(), &table[6][k], "SMC applied");
        let residuals = violation(sys.constraint_violation());
        check(&residuals, &table[7][k], "SMC violation");
        let n = sys.constraint_violation().len();
        let counts = [sys.bodies().len(), 0, sys.contacts().len(), n, n, 0];
        check(&counts.map(|n| n as f64), &table[8][k], "SMC counts");
        check(&unused_values(sys.measures()), &table[9][k], "SMC unused");
    }
    println!("20 steps and SolveSystem, largest error {worst:.1e}");
}

#[test]
fn settings_start_as_the_compiled_constructors_set_them() {
    for scene in 0..2 {
        let row = &rows(scene, 0)[0][3..];
        let (settings, grid) = if scene == 0 {
            let mut sys = SystemNsc::new();
            (sys.settings(), sys.collision_mut().grid())
        } else {
            let mut sys = SystemSmc::new();
            (sys.settings(), sys.collision_mut().grid())
        };
        // Envelope 0, no active box, a fixed resolution of 10 bins (enum
        // value 0) and the hybrid narrowphase (2); bin size 1 and density 5
        // belong to the other grid types.
        assert_eq!(row[..3], [0., 0., 0.]);
        let bins = [row[3], row[4], row[5]].map(|b| b as u32);
        assert_eq!(grid, GridType::FixedResolution(bins));
        assert_eq!(row[6..11], [1., 1., 1., 5., 2.]);
        let s = &settings.solver;
        let flag = |b: bool| f64::from(u8::from(b));
        let kind = [SolverType::Apgd, SolverType::ApgdRef];
        let got = [
            s.tolerance,
            s.tol_speed,
            s.tolerance_objective,
            flag(s.update_rhs),
            flag(s.test_objective),
            s.alpha,
            s.contact_recovery_speed,
            s.bilateral_clamp_speed,
            flag(s.clamp_bilaterals),
            flag(s.compute_n),
            flag(s.use_full_inertia_tensor),
            f64::from(s.max_iteration),
            f64::from(s.max_iteration_normal),
            f64::from(s.max_iteration_sliding),
            f64::from(s.max_iteration_spinning),
            f64::from(s.max_iteration_bilateral),
            // SolverType::APGD is enumerator 8.
            8. + kind.iter().position(|k| *k == s.solver_type).unwrap() as f64,
            mode(s.solver_mode),
            mode(s.local_solver_mode),
            // Hooke 0, Hertz 1; constant adhesion 0; OneStep 1.
            flag(s.smc.model == smc::ForceModel::Hertz),
            flag(s.smc.adhesion != smc::AdhesionModel::Constant),
            flag(s.smc.displacement == smc::Displacement::OneStep),
            flag(s.smc.use_material_properties),
            s.smc.characteristic_velocity,
            s.smc.min_slip_velocity,
            s.smc.min_roll_velocity,
            s.smc.min_spin_velocity,
            flag(s.cache_step_length),
            flag(s.precondition),
            flag(s.use_power_iteration),
            f64::from(s.max_power_iteration),
            s.power_iter_tolerance,
            f64::from(s.skip_residual),
            settings.step_size,
        ];
        assert_eq!(got[..], row[11..], "scene {scene}");
        assert_eq!(settings.smooth_contact, scene == 1);
    }
}

#[test]
fn assemble_system_gives_the_compiled_descriptor_without_contacts() {
    let mut sys = nsc(2);
    assert!(sys.step(DT).is_some());
    close(&state(sys.bodies()), &rows(2, 9)[0][3..], "state");
    let before = format!("{sys:?}");
    let assembled = sys.assemble_system(DT, 0.6).unwrap();
    assert_eq!(format!("{sys:?}"), before);
    let expected = &rows(2, 8)[0][3..];
    // Three constraints of 13 values: Cq_a of the bob, Cq_b of the ground;
    // D^T stores the lower body index first.
    let entries = assembled.rows.d_t();
    assert_eq!(entries.len(), 36);
    let mut got = Vec::new();
    for (row, bias) in assembled.rows.bias().iter().enumerate() {
        let line: Vec<f64> = entries[12 * row..12 * row + 12]
            .iter()
            .map(|e| e.2)
            .collect();
        got.extend_from_slice(&line[6..]);
        got.extend_from_slice(&line[..6]);
        got.push(*bias);
    }
    got.extend(&assembled.velocity);
    got.extend(&assembled.force);
    close(&got, expected, "descriptor");
    // The clamp is the argument, not the solver setting: the drift of the
    // joint over the step passes a bound of 1e-9 m/s.
    let clamped = sys.assemble_system(DT, 1e-9).unwrap();
    assert!(clamped.rows.bias().iter().all(|b| b.abs() <= 1e-9));
    assert!(sys.assemble_system(DT, -1.).is_none());
    assert!(sys.assemble_system(DT, f64::NAN).is_none());
    assert!(sys.assemble_system(0., 0.6).is_none());
}

#[test]
fn assemble_system_ends_with_contacts() {
    // The compiled loop never ends here; the documented one gives the rows
    // that the step solves.
    let mut sys = nsc(0);
    let assembled = sys.assemble_system(DT, 0.6).unwrap();
    sys.step(DT).unwrap();
    let rows = sys.last_rows().unwrap();
    assert!(!sys.contacts().is_empty());
    assert_eq!(assembled.rows.d_t(), rows.d_t());
    assert_eq!(assembled.rows.bias(), rows.bias());
}

#[test]
fn a_fixed_shaft_has_no_mass_unless_compiled() {
    for quirks in [false, true] {
        let mut sys = SystemNsc::with_quirks(quirks);
        let shaft = Shaft {
            inertia: 0.5,
            ..Shaft::default()
        };
        sys.add_shaft(shaft).unwrap();
        sys.add_shaft(Shaft {
            fixed: true,
            ..shaft
        })
        .unwrap();
        let held = if quirks { 0.5 } else { 0. };
        assert_eq!(sys.mass_matrix(), [(0, 0, 0.5), (1, 1, held)]);
    }
    // A clone of either system steps to the same state.
    let mut sys = smc_system();
    let mut copy = sys.clone();
    assert_eq!(copy.step(DT), sys.step(DT));
    assert_eq!(state(copy.bodies()), state(sys.bodies()));
    // Without the full tensor only the diagonal is stored.
    let mut sys = nsc(0);
    let full = sys.mass_matrix().len();
    let mut s = *sys.solver_settings();
    s.use_full_inertia_tensor = false;
    sys.set_solver_settings(s);
    assert_eq!(full - sys.mass_matrix().len(), 4 * 6);
}

#[test]
fn measures_before_a_step_and_after_a_refusal() {
    let mut sys = nsc(0);
    let m = sys.measures();
    assert_eq!(*m, MeasuresContainer::default());
    assert_eq!(m.solver.normal_apgd_step_length, 1.);
    assert_eq!(sys.solver_residual(), 0.);
    assert!(sys.velocities().is_empty() && sys.constraint_violation().is_empty());
    assert_eq!(sys.applied_forces(), vec![0.; 24]);
    assert_eq!(sys.contact_count(), 0);
    sys.step(DT).unwrap();
    let before = sys.measures().clone();
    assert!(sys.step(-1.).is_none());
    assert!(sys.solve_system(f64::NAN).is_none());
    assert_eq!(*sys.measures(), before);
    let rows = sys.last_rows().unwrap();
    assert!(rows.dx(&[]).is_none());
    assert!(rows.d_tx(&[0.; 5]).is_none());
    // A NORMAL layout has no sliding rows: only the normal ones count.
    let mut sys = nsc(0);
    let mut s = *sys.solver_settings();
    s.solver_mode = Mode::Normal;
    s.max_iteration_normal = 5;
    sys.set_solver_settings(s);
    sys.set_particles(ParticleContainer::new(ParticleSettings::default()).unwrap());
    sys.step(DT).unwrap();
    let n = sys.contacts().len();
    let rows = sys.last_rows().unwrap();
    assert_eq!(rows.d_tx(sys.velocities()).unwrap().len(), n);
    let force = rows.dx(sys.impulses()).unwrap();
    assert!(force[8] > 0. && force[2] < 0.);
    // The torque rows of a SPINNING layout are left out.
    s.solver_mode = Mode::Spinning;
    s.max_iteration_normal = 0;
    let mut sys = nsc(0);
    sys.set_solver_settings(s);
    sys.set_particles(ParticleContainer::new(ParticleSettings::default()).unwrap());
    sys.step(DT).unwrap();
    let rows = sys.last_rows().unwrap();
    assert_eq!(rows.problem().unilaterals(), 6 * sys.contacts().len());
    let v = sys.velocities();
    assert_eq!(rows.d_tx(v).unwrap().len(), 3 * sys.contacts().len());
}

#[test]
fn bodies_without_contact_or_collision_stay_out_of_the_measures() {
    // Balls at z = 5 (in the air), on the floor, and at x = 50 without
    // collision: the map numbers the bodies in contact, and the bounds hold
    // the colliding shapes.
    let mut sys = SystemSmc::new();
    let material = ContactMaterialSmc::default();
    let (ground, floor) = bodies(1).remove(0);
    sys.add_body(ground, &[(floor.unwrap(), material)]).unwrap();
    let at = [
        Vec3::new(0., 0., 5.),
        Vec3::new(0., 0., 0.0999),
        Vec3::new(50., 0., 0.),
    ];
    for (i, position) in at.into_iter().enumerate() {
        let j = Vec3::new(1., 1., 1.);
        let mut b = RigidBody::new(1., j, Vec3::ZERO, position, Quat::IDENTITY).unwrap();
        b.enable_collision(i < 2);
        let ball = ShapeInstance {
            shape: ModelShape::Sphere { radius: 0.1 },
            position: Vec3::ZERO,
            rotation: Quat::IDENTITY,
        };
        sys.add_body(b, &[(ball, material)]).unwrap();
    }
    sys.step(DT).unwrap();
    assert_eq!(sys.contact_forces_map(), [Some(0), None, Some(1), None]);
    let c = &sys.measures().collision;
    assert_eq!(c.rigid_max_bounding_point, Vec3::new(2., 2., 5.1));
}

#[test]
fn a_body_added_after_a_step_has_no_applied_force() {
    // The shaft columns follow the bodies: the load of the shaft must not
    // become the force of a body added after the step.
    let shaft = Shaft {
        inertia: 0.5,
        torque: 1.5,
        ..Shaft::default()
    };
    let body = || {
        let j = Vec3::new(1., 1., 1.);
        RigidBody::new(1., j, Vec3::ZERO, Vec3::ZERO, Quat::IDENTITY).unwrap()
    };
    let mut sys = SystemSmc::new();
    sys.add_body(body(), &[]).unwrap();
    sys.add_shaft(shaft).unwrap();
    sys.step(DT).unwrap();
    sys.add_body(body(), &[]).unwrap();
    assert!(sys.applied_forces()[2] < 0.);
    assert_eq!(sys.applied_forces()[6..], [0.; 6]);
    let mut sys = SystemNsc::new();
    sys.add_body(body(), &[]).unwrap();
    sys.add_shaft(shaft).unwrap();
    sys.step(DT).unwrap();
    sys.add_body(body(), &[]).unwrap();
    assert!(sys.applied_forces()[2] < 0.);
    assert_eq!(sys.applied_forces()[6..], [0.; 6]);
}
