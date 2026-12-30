//! 200 compiled steps of a chain of link constraints with contacts
//! (src/tests/rust/multicore-bilateral.sh), each replayed from the state
//! before it: the rows of the ChLinkLockSpherical and ChLinkLockRevolute
//! links that `UpdateLinks` injects into the descriptor, computed by the
//! step and compared with the compiled rows, ChConstraintBilateral, the
//! bilateral block of ChSchurProduct and the MINRES stabilization on
//! ChSchurProductBilateral, in ChSystemMulticoreNSC (three solvers) and
//! ChSystemMulticoreSMC.
use chrono_rs::collision::system::{ModelShape, ShapeInstance};
use chrono_rs::math::{Quat, Vec3};
use chrono_rs::multicore_contact::constraints::BilateralRow;
use chrono_rs::multicore_contact::links::{LinkLock, LockKind};
use chrono_rs::multicore_contact::settings::{SolverSettings, SolverType};
use chrono_rs::multicore_contact::system::{RigidBody, SystemNsc, SystemSmc};
use chrono_rs::multicore_contact::Mode;
use chrono_rs::physics::contact_material::{ContactMaterialNsc, ContactMaterialSmc};

/// Largest absolute difference of a state value (m, m/s, quaternion
/// components and their derivatives) and of a Lagrange multiplier (N·s),
/// and relative difference of the residual, declared before any
/// comparison. The replay follows the compiled operation order, so it is
/// expected to agree to the last bits.
const TOL: f64 = 1e-12;
const BODIES: usize = 4;
const STEPS: usize = 50;
const ROW: usize = 16;

fn rows() -> Vec<Vec<f64>> {
    include_str!("multicore-bilateral.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect()
}

fn v3(s: &[f64]) -> Vec3 {
    Vec3::new(s[0], s[1], s[2])
}

fn q4(s: &[f64]) -> Quat {
    Quat::new(s[0], s[1], s[2], s[3])
}

/// The bodies of the chain at the state of `row`: the fixed body with the
/// floor, two boxes and a sphere.
fn bodies(row: &[f64]) -> Vec<(RigidBody, ModelShape)> {
    let props = [
        (1., Vec3::new(1., 1., 1.), Vec3::ZERO),
        (1., Vec3::new(0.001, 0.008, 0.008), Vec3::ZERO),
        (
            0.8,
            Vec3::new(0.0008, 0.0064, 0.0062),
            Vec3::new(0.0001, 0., -0.0002),
        ),
        (0.5, Vec3::new(0.0013, 0.0013, 0.0013), Vec3::ZERO),
    ];
    let cube = ModelShape::Box {
        half: Vec3::new(0.15, 0.04, 0.04),
    };
    let shapes = [
        ModelShape::Box {
            half: Vec3::new(2., 2., 0.1),
        },
        cube.clone(),
        cube,
        ModelShape::Sphere { radius: 0.08 },
    ];
    (0..BODIES)
        .map(|i| {
            let s = &row[6 + 14 * i..6 + 14 * (i + 1)];
            let (mass, moments, products) = props[i];
            let mut b = RigidBody::new(mass, moments, products, v3(s), q4(&s[3..])).unwrap();
            assert!(b.set_rotation_dt(q4(&s[7..])));
            assert!(b.set_velocity(v3(&s[11..])));
            b.set_fixed(i == 0);
            (b, shapes[i].clone())
        })
        .collect()
}

fn offset(i: usize) -> Vec3 {
    if i == 0 {
        Vec3::new(0., 0., -0.1)
    } else {
        Vec3::ZERO
    }
}

fn instance(shape: ModelShape, i: usize) -> ShapeInstance {
    ShapeInstance {
        shape,
        position: offset(i),
        rotation: Quat::IDENTITY,
    }
}

/// The links of `chain` in the generator, initialized at the poses of the
/// first row of a scene: a spherical joint of box 1 to the fixed body at
/// the anchor, a revolute joint of box 2 to box 1 with its axis along world
/// Y, and a spherical joint of the sphere to box 2 with a gap between its
/// two marker frames.
fn links(scene: usize, first: &[f64]) -> Vec<LinkLock> {
    let bodies: Vec<RigidBody> = bodies(first).into_iter().map(|(b, _)| b).collect();
    let clearance = if scene == 3 { -0.0002 } else { 0.0001 };
    let (top, reach): (f64, f64) = (0.5, 0.68);
    // The generator places box 1 at anchor + 0.15*d. Recover its horizontal
    // direction from this input pose instead of evaluating cos(asin(s))
    // again on another host. One ulp here changes the residual at step 2.
    let horizontal = bodies[1].position().x / 0.15;
    let vertical = (top - 0.08 - clearance) / reach;
    assert!((horizontal * horizontal + vertical * vertical - 1.).abs() <= f64::EPSILON);
    let anchor = Vec3::new(0., 0., top);
    let d = Vec3::new(horizontal, 0., -vertical);
    let at = |k: f64| anchor + d * k;
    let id = Quat::IDENTITY;
    let about_x = Quat::from_axis_angle(Vec3::X, std::f64::consts::FRAC_PI_2);
    let gap = at(0.6) + Vec3::new(0.01, 0.005, 0.002);
    vec![
        LinkLock::initialize(
            LockKind::Spherical,
            1,
            0,
            (anchor, id),
            (anchor, id),
            &bodies,
        )
        .unwrap(),
        LinkLock::initialize(
            LockKind::Revolute,
            2,
            1,
            (at(0.3), about_x),
            (at(0.3), about_x),
            &bodies,
        )
        .unwrap(),
        LinkLock::initialize(LockKind::Spherical, 3, 2, (gap, id), (at(0.6), id), &bodies).unwrap(),
    ]
}

fn bilaterals(row: &[f64]) -> Vec<BilateralRow> {
    let n = row[5] as usize;
    let first = 6 + 14 * BODIES;
    (0..n)
        .map(|k| {
            let r = &row[first + ROW * k..first + ROW * (k + 1)];
            let mut j = [[0.; 6]; 2];
            j[0].copy_from_slice(&r[2..8]);
            j[1].copy_from_slice(&r[8..14]);
            BilateralRow {
                bodies: [r[0] as usize, r[1] as usize],
                jacobian: j,
                rhs: r[14],
            }
        })
        .collect()
}

fn multipliers(row: &[f64]) -> Vec<f64> {
    let first = 6 + 14 * BODIES;
    (0..row[5] as usize)
        .map(|k| row[first + ROW * k + 15])
        .collect()
}

/// The NSC system of `scene` (0 to 2) at the state of `row`.
fn nsc(scene: usize, row: &[f64]) -> SystemNsc {
    let mut sys = SystemNsc::new();
    sys.collision_mut().set_envelope(0.005).unwrap();
    let mut s = SolverSettings::default();
    let mut floor = ContactMaterialNsc::default();
    let mut mat = ContactMaterialNsc::default();
    floor.friction.set_friction(0.5);
    mat.friction.set_friction(0.4);
    match scene {
        0 => {
            s.solver_mode = Mode::Sliding;
            (s.max_iteration_normal, s.max_iteration_sliding) = (10, 30);
            (s.max_iteration_spinning, s.max_iteration_bilateral) = (0, 100);
        }
        1 => {
            s.solver_mode = Mode::Spinning;
            assert!(sys.change_solver_type(SolverType::Bb));
            (s.max_iteration_normal, s.max_iteration_sliding) = (5, 10);
            (s.max_iteration_spinning, s.max_iteration_bilateral) = (10, 0);
            s.clamp_bilaterals = false;
            s.solver_type = SolverType::Bb;
            mat.friction.rolling_friction = 0.01;
            mat.friction.spinning_friction = 0.005;
        }
        _ => {
            s.solver_mode = Mode::Sliding;
            assert!(sys.change_solver_type(SolverType::GaussSeidel));
            (s.max_iteration_normal, s.max_iteration_sliding) = (0, 20);
            (s.max_iteration_spinning, s.max_iteration_bilateral) = (0, 20);
            s.use_full_inertia_tensor = false;
            s.solver_type = SolverType::GaussSeidel;
        }
    }
    sys.set_solver_settings(s);
    for (i, (b, shape)) in bodies(row).into_iter().enumerate() {
        let m = if i == 0 { floor } else { mat };
        sys.add_body(b, &[(instance(shape, i), m)]).unwrap();
    }
    sys
}

/// The SMC system of scene 3 at the state of `row`.
fn smc(row: &[f64]) -> SystemSmc {
    let mut sys = SystemSmc::new();
    let mut s = *sys.solver_settings();
    s.max_iteration_bilateral = 50;
    assert!(sys.set_solver_settings(s));
    let floor = ContactMaterialSmc {
        young_modulus: 1e7,
        ..Default::default()
    };
    let mut mat = floor;
    mat.friction.set_friction(0.4);
    for (i, (b, shape)) in bodies(row).into_iter().enumerate() {
        let m = if i == 0 { floor } else { mat };
        sys.add_body(b, &[(instance(shape, i), m)]).unwrap();
    }
    sys
}

fn state(bodies: &[RigidBody]) -> Vec<f64> {
    bodies
        .iter()
        .flat_map(|b| {
            let (p, q, d, v) = (b.position(), b.rotation(), b.rotation_dt(), b.velocity());
            [
                p.x, p.y, p.z, q.w, q.x, q.y, q.z, d.w, d.x, d.y, d.z, v.x, v.y, v.z,
            ]
        })
        .collect()
}

fn close(a: &[f64], b: &[f64], what: &str) -> f64 {
    assert_eq!(a.len(), b.len(), "{what}");
    let mut worst: f64 = 0.;
    for (j, (x, y)) in a.iter().zip(b).enumerate() {
        let e = (x - y).abs();
        worst = worst.max(e);
        assert!(e < TOL, "{what} value {j}: {x} vs {y}");
    }
    worst
}

#[test]
fn a_chain_with_contacts_follows_the_compiled_steps() {
    let rows = rows();
    assert_eq!(rows.len(), 4 * (STEPS + 1));
    let (mut worst, mut worst_row): (f64, f64) = (0., 0.);
    for (scene, chunk) in rows.chunks(STEPS + 1).enumerate() {
        let joints = links(scene, &chunk[0]);
        for k in 1..=STEPS {
            let (before, row) = (&chunk[k - 1], &chunk[k]);
            assert_eq!(row[..2], [scene as f64, k as f64]);
            let what = format!("scene {scene} step {k}");
            let expected = bilaterals(row);
            assert_eq!(expected.len(), 11);
            let dt = if scene < 3 { 0.005 } else { 5e-4 };
            let check = |got: Vec<BilateralRow>| {
                assert_eq!(got.len(), expected.len(), "{what}");
                let mut e: f64 = 0.;
                for (g, x) in got.iter().zip(&expected) {
                    assert_eq!(g.bodies, x.bodies, "{what}");
                    let a = g.jacobian.iter().flatten().chain([&g.rhs]);
                    let b = x.jacobian.iter().flatten().chain([&x.rhs]);
                    e = a.zip(b).fold(e, |m, (p, q)| m.max((p - q).abs()));
                }
                assert!(e < TOL, "{what}: row error {e}");
                e
            };
            let (contacts, iterations, residual, s, lambda) = if scene < 3 {
                let mut sys = nsc(scene, before);
                for l in &joints {
                    sys.add_link(*l).unwrap();
                }
                worst_row = worst_row.max(check(sys.bilateral_rows(dt).unwrap()));
                let r = sys.step(dt).unwrap();
                let lambda = sys.bilateral_impulses().to_vec();
                (
                    r.contacts,
                    r.iterations,
                    r.residual,
                    state(sys.bodies()),
                    lambda,
                )
            } else {
                let mut sys = smc(before);
                for l in &joints {
                    sys.add_link(*l).unwrap();
                }
                worst_row = worst_row.max(check(sys.bilateral_rows(dt).unwrap()));
                let r = sys.step(dt).unwrap();
                let lambda = sys.bilateral_impulses().to_vec();
                (
                    r.contacts,
                    r.iterations,
                    r.residual,
                    state(sys.bodies()),
                    lambda,
                )
            };
            assert_eq!(contacts as f64, row[2], "{what}");
            assert_eq!(iterations as f64, row[3], "{what}");
            assert!(
                (residual - row[4]).abs() <= TOL * row[4].abs(),
                "{what}: residual {residual} vs {}",
                row[4]
            );
            worst = worst.max(close(&s, &row[6..6 + 14 * BODIES], &what));
            worst = worst.max(close(&lambda, &multipliers(row), &what));
        }
    }
    eprintln!("multicore bilateral: 200 steps, largest error {worst:e}, rows from the links {worst_row:e}");
}

#[test]
fn the_bilateral_block_is_added_last_in_a_sub_block_product() {
    // One contact of a SPINNING layout and one bilateral row on one
    // unknown, at the SLIDING stage: m_tmp = (1e16 - 1e16) + 1 as
    // ChSchurProduct adds the normal, tangent and bilateral blocks in turn;
    // the bilateral block first would give (1 + 1e16) - 1e16 = 0.
    use chrono_rs::multicore_contact::solver::SchurProblem;
    let m_inv_d = [(0, 0, 1e16), (0, 1, -1e16), (0, 6, 1.)];
    let d_t = [(6, 0, 1.)];
    let p = SchurProblem::with_bilaterals(
        Mode::Spinning,
        &[[0.5, 0., 0., 0.]],
        1,
        1,
        &d_t,
        &m_inv_d,
        &[0.; 7],
    )
    .unwrap();
    assert_eq!((p.size(), p.unilaterals(), p.bilaterals()), (7, 6, 1));
    let (mut tmp, mut out) = ([0.], [0.; 7]);
    p.product(Mode::Sliding, &[1.; 7], &mut tmp, &mut out);
    assert_eq!(out[6], 1.);
    // The full product of the layout sums the row in storage order.
    p.product(Mode::Spinning, &[1.; 7], &mut tmp, &mut out);
    assert_eq!(out[6], 1.);
    // SetR keeps the bilateral row at every stage.
    let r = p.stage_rhs(Mode::Normal, &[1.; 7]).unwrap();
    assert_eq!(r, [1., 0., 0., 0., 0., 0., 1.]);
}

#[test]
fn stabilization_alone_sets_the_iterations_and_the_residual() {
    // The chain of scene 0 without contact stages: the step reports the
    // MINRES iterations and residual of PerformStabilization.
    let rows = rows();
    let mut sys = nsc(0, &rows[0]);
    let mut s = *sys.solver_settings();
    (s.max_iteration_normal, s.max_iteration_sliding) = (0, 0);
    sys.set_solver_settings(s);
    assert!(sys.set_bilaterals(&bilaterals(&rows[1])));
    let r = sys.step(0.005).unwrap();
    assert!(r.iterations > 0 && r.iterations < 100, "{r:?}");
    assert!(r.residual > 0. && r.residual < 1e-4 * 0.005, "{r:?}");
    // Without stabilization nothing is solved before the stages either.
    let mut sys = nsc(0, &rows[0]);
    let mut s = *sys.solver_settings();
    (
        s.max_iteration_normal,
        s.max_iteration_sliding,
        s.max_iteration_bilateral,
    ) = (0, 0, 0);
    sys.set_solver_settings(s);
    assert!(sys.set_bilaterals(&bilaterals(&rows[1])));
    let r = sys.step(0.005).unwrap();
    assert_eq!((r.iterations, r.residual), (0, 0.));
    assert!(sys.bilateral_impulses().iter().all(|&g| g == 0.));
}

#[test]
fn contact_forces_leave_out_the_bilateral_impulses() {
    // CalculateContactForces uses D_u γ_u only: a large impulse on a joint
    // row does not change the forces of the contact rows.
    use chrono_rs::collision::system::RigidContact;
    use chrono_rs::multicore_contact::constraints::{Body, RigidRigid};
    use chrono_rs::multicore_contact::Contact;
    let body = |z: f64, active: bool| Body {
        position: Vec3::new(0., 0., z),
        rotation: Quat::IDENTITY,
        active,
        inverse_mass: 1.,
        inverse_inertia: [[10., 0., 0.], [0., 10., 0.], [0., 0., 10.]],
    };
    let bodies = [body(0., false), body(0.1, true), body(0.3, true)];
    let contact = RigidContact {
        bodies: (0, 1),
        shapes: (0, 1),
        normal: Vec3::new(0., 0., 1.),
        point_a: Vec3::new(0., 0., 0.),
        point_b: Vec3::new(0., 0., 0.),
        depth: -0.001,
        effective_radius: 0.1,
    };
    let material = Contact {
        friction: [0.5, 0., 0.],
        ..Default::default()
    };
    let joint = BilateralRow {
        bodies: [2, 1],
        jacobian: [[0., 0., 1., 0., 0., 0.], [0., 0., -1., 0.1, 0., 0.]],
        rhs: 0.,
    };
    let build = |rows: &[BilateralRow]| {
        RigidRigid::with_bilaterals(
            Mode::Sliding,
            &[contact],
            &[material],
            rows,
            &bodies,
            0.01,
            0.2,
            0.6,
            true,
        )
        .unwrap()
    };
    let (alone, both) = (build(&[]), build(&[joint]));
    assert_eq!(both.problem().size(), 4);
    let forces = alone.contact_forces(&[2., 0.1, 0.2], 0.01).unwrap();
    assert_eq!(
        both.contact_forces(&[2., 0.1, 0.2, 50.], 0.01).unwrap(),
        forces
    );
    assert_eq!(forces[8], 200.);
    // The joint row: the lower body index first, E zero, b the rhs.
    assert_eq!(
        &both.d_t()[both.d_t().len() - 12..][..6]
            .iter()
            .map(|e| e.2)
            .collect::<Vec<_>>(),
        &[0., 0., -1., 0.1, 0., 0.]
    );
    assert_eq!(both.problem().compliance()[3], 0.);
    assert_eq!(both.bias()[3], 0.);
    // MAX_BILATERALS rows are the most accepted, through with_bilaterals
    // and the with_nodes it delegates to; one more is refused.
    use chrono_rs::multicore_contact::constraints::MAX_BILATERALS;
    let most = vec![joint; MAX_BILATERALS];
    let over = vec![joint; MAX_BILATERALS + 1];
    let with_nodes = |rows: &[BilateralRow]| {
        RigidRigid::with_nodes(
            Mode::Sliding,
            &[contact],
            &[material],
            rows,
            None,
            &bodies,
            0.01,
            0.2,
            0.6,
            true,
        )
    };
    assert_eq!(build(&most).problem().size(), 3 + MAX_BILATERALS);
    assert_eq!(
        with_nodes(&most).unwrap().problem().bilaterals(),
        MAX_BILATERALS
    );
    assert!(with_nodes(&over).is_none());
    assert!(RigidRigid::with_bilaterals(
        Mode::Sliding,
        &[contact],
        &[material],
        &over,
        &bodies,
        0.01,
        0.2,
        0.6,
        true,
    )
    .is_none());
}

#[test]
fn invalid_rows_are_refused_and_leave_the_system_unchanged() {
    let rows = rows();
    let good = bilaterals(&rows[1]);
    let mut sys = nsc(0, &rows[0]);
    assert!(sys.set_bilaterals(&good));
    let mut bad = good.clone();
    bad[0].bodies = [1, 1];
    assert!(!sys.set_bilaterals(&bad));
    bad[0].bodies = [1, 4];
    assert!(!sys.set_bilaterals(&bad));
    bad = good.clone();
    bad[3].jacobian[1][4] = f64::NAN;
    assert!(!sys.set_bilaterals(&bad));
    bad = good.clone();
    bad[2].rhs = f64::INFINITY;
    assert!(!sys.set_bilaterals(&bad));
    let many = vec![good[0]; chrono_rs::multicore_contact::constraints::MAX_BILATERALS + 1];
    assert!(!sys.set_bilaterals(&many));
    assert_eq!(sys.bilaterals(), good);
    let mut smc = smc(&rows[0]);
    assert!(!smc.set_bilaterals(&bad));
    assert!(smc.bilaterals().is_empty());
    // A rejected step keeps the bodies; the replay goes on as compiled.
    let before = state(sys.bodies());
    assert!(sys.step(f64::NAN).is_none());
    assert_eq!(state(sys.bodies()), before);
    let r = sys.step(0.005).unwrap();
    assert_eq!(r.iterations as f64, rows[1][3]);
    close(
        &state(sys.bodies()),
        &rows[1][6..6 + 14 * BODIES],
        "after rejections",
    );
}

#[test]
fn settings_that_gauss_seidel_never_reads_leave_the_chain_unchanged() {
    // The Gauss-Seidel scene with cache_step_length, use_power_iteration and
    // update_rhs set: Gauss-Seidel and the MINRES stabilization read none of
    // them, so every step still follows the compiled table.
    let rows = rows();
    let chunk = &rows[2 * (STEPS + 1)..3 * (STEPS + 1)];
    let mut worst: f64 = 0.;
    for k in 1..=STEPS {
        let (before, row) = (&chunk[k - 1], &chunk[k]);
        let mut sys = nsc(2, before);
        let mut s = *sys.solver_settings();
        (s.cache_step_length, s.use_power_iteration, s.update_rhs) = (true, true, true);
        sys.set_solver_settings(s);
        assert!(sys.set_bilaterals(&bilaterals(row)));
        let r = sys.step(0.005).unwrap();
        assert_eq!(r.iterations as f64, row[3]);
        worst = worst.max(close(
            &state(sys.bodies()),
            &row[6..6 + 14 * BODIES],
            "state",
        ));
        worst = worst.max(close(
            sys.bilateral_impulses(),
            &multipliers(row),
            "multipliers",
        ));
    }
    assert_eq!(worst, 0.);
    // The stored N of compute_N holds the link rows as well: the chain
    // steps with APGD and with Gauss-Seidel.
    for scene in [0, 2] {
        let mut sys = nsc(scene, &rows[scene * (STEPS + 1)]);
        let mut s = *sys.solver_settings();
        s.compute_n = true;
        sys.set_solver_settings(s);
        assert!(sys.set_bilaterals(&bilaterals(&rows[scene * (STEPS + 1) + 1])));
        sys.step(0.005).unwrap();
        assert!(state(sys.bodies()).iter().all(|v| v.is_finite()));
    }
}

#[test]
fn a_chain_with_contacts_runs_free_from_the_initial_state() {
    // One system per scene, built from row 0 with its three links and
    // stepped 50 times: nothing comes from the table but the initial state;
    // state, solver memory, the kept residual and the contact history carry
    // over between steps.
    let rows = rows();
    let mut worst: f64 = 0.;
    for (scene, chunk) in rows.chunks(STEPS + 1).enumerate() {
        let joints = links(scene, &chunk[0]);
        let mut nsc_sys = (scene < 3).then(|| nsc(scene, &chunk[0]));
        let mut smc_sys = (scene == 3).then(|| smc(&chunk[0]));
        for l in &joints {
            nsc_sys.as_mut().map(|s| s.add_link(*l).unwrap());
            smc_sys.as_mut().map(|s| s.add_link(*l).unwrap());
        }
        for (k, row) in chunk.iter().enumerate().skip(1) {
            let what = format!("free run scene {scene} step {k}");
            let (contacts, iterations, residual, s, lambda) = if let Some(sys) = &mut nsc_sys {
                let r = sys.step(0.005).unwrap();
                (
                    r.contacts,
                    r.iterations,
                    r.residual,
                    state(sys.bodies()),
                    sys.bilateral_impulses().to_vec(),
                )
            } else {
                let sys = smc_sys.as_mut().unwrap();
                let r = sys.step(5e-4).unwrap();
                (
                    r.contacts,
                    r.iterations,
                    r.residual,
                    state(sys.bodies()),
                    sys.bilateral_impulses().to_vec(),
                )
            };
            assert_eq!(contacts as f64, row[2], "{what}");
            assert_eq!(iterations as f64, row[3], "{what}");
            assert!(
                (residual - row[4]).abs() <= TOL * row[4].abs(),
                "{what}: residual {residual} vs {}",
                row[4]
            );
            worst = worst.max(close(&s, &row[6..6 + 14 * BODIES], &what));
            worst = worst.max(close(&lambda, &multipliers(row), &what));
        }
    }
    eprintln!("multicore bilateral free run: 200 steps, largest error {worst:e}");
}

#[test]
fn links_of_the_joints_module_give_the_same_rows() {
    // A crate::joints joint of the ChLinkLockSpherical or ChLinkLockRevolute
    // form that carries the marker frames of a link gives that link: body A
    // is C++ body 1, marker 2 measures the rows.
    use chrono_rs::joints::{Joint, Rotation};
    let rows = rows();
    let exact = links(0, &rows[0]);
    let bodies: Vec<RigidBody> = bodies(&rows[0]).into_iter().map(|(b, _)| b).collect();
    for l in &exact {
        let [(p1, q1), (p2, q2)] = l.markers();
        let [a, b] = l.bodies();
        let rotation = match l.kind() {
            LockKind::Spherical => Rotation::LockSpherical {
                marker_a: q1,
                marker_b: q2,
            },
            _ => Rotation::LockRevolute {
                marker_a: q1,
                marker_b: q2,
            },
        };
        let joint = Joint::Anchored {
            a,
            b,
            local_a: p1,
            local_b: p2,
            rotation,
        };
        let from = LinkLock::from_joint(&joint).unwrap();
        let (mut x, mut y) = (Vec::new(), Vec::new());
        l.rows(&bodies, 0.005, 0.6, true, &mut x).unwrap();
        from.rows(&bodies, 0.005, 0.6, true, &mut y).unwrap();
        assert_eq!(x, y);
    }
    // Joints without a ChLinkLock form are refused.
    let free = Joint::Anchored {
        a: 1,
        b: 0,
        local_a: Vec3::ZERO,
        local_b: Vec3::ZERO,
        rotation: Rotation::Free,
    };
    assert!(LinkLock::from_joint(&free).is_none());
}

#[test]
fn refused_links_leave_the_system_unchanged() {
    use chrono_rs::multicore_contact::links::link_rows;
    let rows = rows();
    let mut sys = nsc(0, &rows[0]);
    let good = links(0, &rows[0]);
    let bad = LinkLock::from_markers(LockKind::Spherical, [1, 7], good[0].markers()).unwrap();
    assert!(sys.add_link(bad).is_none());
    assert!(sys.links().is_empty());
    assert_eq!(sys.add_link(good[0]), Some(0));
    assert!(LinkLock::from_markers(LockKind::Lock, [2, 2], good[0].markers()).is_none());
    let nan = [
        (Vec3::new(f64::NAN, 0., 0.), Quat::IDENTITY),
        good[0].markers()[1],
    ];
    assert!(LinkLock::from_markers(LockKind::Lock, [1, 2], nan).is_none());
    let bodies = sys.bodies().to_vec();
    let unit = Quat::new(1., 1., 0., 0.);
    assert!(LinkLock::initialize(
        LockKind::Lock,
        1,
        2,
        (Vec3::ZERO, unit),
        (Vec3::ZERO, Quat::IDENTITY),
        &bodies
    )
    .is_none());
    assert!(LinkLock::initialize(
        LockKind::Lock,
        1,
        9,
        (Vec3::ZERO, Quat::IDENTITY),
        (Vec3::ZERO, Quat::IDENTITY),
        &bodies
    )
    .is_none());
    for dt in [0., -1., f64::NAN] {
        assert!(link_rows(&good, &bodies, dt, 0.6, true).is_none());
        assert!(sys.bilateral_rows(dt).is_none());
    }
    // A failed step leaves the links and the bodies as they were.
    let before = state(sys.bodies());
    assert!(sys.step(-1.).is_none());
    assert_eq!(state(sys.bodies()), before);
    assert_eq!(sys.links().len(), 1);
    // The clamp of ConstraintsBiLoad_C: the gap of the third link (1.1 cm)
    // over one step exceeds 0.6 m/s.
    let mut out = Vec::new();
    good[2].rows(&bodies, 0.005, 0.6, true, &mut out).unwrap();
    assert!(out.iter().any(|r| r.rhs.abs() == 0.6));
    out.clear();
    good[2].rows(&bodies, 0.005, 0.6, false, &mut out).unwrap();
    assert!(
        out.iter().all(|r| r.rhs.abs() < 2.5 && r.rhs.abs() != 0.6)
            && out.iter().any(|r| r.rhs.abs() > 0.6)
    );
}

#[test]
fn every_lock_mask_gives_its_rows() {
    // The masks of BuildLink: rows in X, Y, Z, E1, E2, E3 order.
    let rows = rows();
    let bodies: Vec<RigidBody> = bodies(&rows[0]).into_iter().map(|(b, _)| b).collect();
    let revolute = links(0, &rows[0])[1];
    let mut full = Vec::new();
    LinkLock::from_markers(LockKind::Lock, [2, 1], revolute.markers())
        .unwrap()
        .rows(&bodies, 0.005, 0.6, true, &mut full)
        .unwrap();
    for kind in [
        LockKind::Lock,
        LockKind::Spherical,
        LockKind::PointPlane,
        LockKind::PointLine,
        LockKind::Revolute,
        LockKind::Cylindrical,
        LockKind::Prismatic,
        LockKind::Planar,
        LockKind::Oldham,
        LockKind::Align,
        LockKind::Parallel,
        LockKind::Perpend,
        LockKind::RevolutePrismatic,
    ] {
        let mut out = Vec::new();
        LinkLock::from_markers(kind, [2, 1], revolute.markers())
            .unwrap()
            .rows(&bodies, 0.005, 0.6, true, &mut out)
            .unwrap();
        let picked: Vec<_> = kind
            .mask()
            .iter()
            .zip(&full)
            .filter(|(m, _)| **m)
            .map(|(_, r)| *r)
            .collect();
        assert_eq!(out, picked, "{kind:?}");
        assert_eq!(out.len(), kind.rows());
    }
}

#[test]
fn each_lock_kind_constrains_the_coordinates_of_its_build_link() {
    // ChLinkLock::ChangeType (ChLinkLock.cpp:303-339): the BuildLink flags
    // X, Y, Z, E1, E2, E3 of each type (E0 is free for all). A small
    // displacement or rotation of body 1 along each marker coordinate
    // changes the right-hand side of a row exactly when the coordinate is
    // locked, and the rows follow the flag order.
    let (t, f) = (true, false);
    let table = [
        (LockKind::Lock, [t, t, t, t, t, t]),
        (LockKind::Spherical, [t, t, t, f, f, f]),
        (LockKind::PointPlane, [f, f, t, f, f, f]),
        (LockKind::PointLine, [f, t, t, f, f, f]),
        (LockKind::Revolute, [t, t, t, t, t, f]),
        (LockKind::Cylindrical, [t, t, f, t, t, f]),
        (LockKind::Prismatic, [t, t, f, t, t, t]),
        (LockKind::Planar, [f, f, t, t, t, f]),
        (LockKind::Oldham, [f, f, t, t, t, t]),
        (LockKind::Align, [f, f, f, t, t, t]),
        (LockKind::Parallel, [f, f, f, t, t, f]),
        (LockKind::Perpend, [f, f, f, t, f, t]),
        (LockKind::RevolutePrismatic, [f, t, t, t, t, f]),
    ];
    let body = || {
        RigidBody::new(
            1.,
            Vec3::new(1., 1., 1.),
            Vec3::ZERO,
            Vec3::ZERO,
            Quat::IDENTITY,
        )
        .unwrap()
    };
    let frame = (Vec3::ZERO, Quat::IDENTITY);
    let a: f64 = 1e-3;
    for (kind, mask) in table {
        assert_eq!(kind.mask(), mask, "{kind:?}");
        let link = LinkLock::initialize(kind, 0, 1, frame, frame, &[body(), body()]).unwrap();
        for coordinate in 0..6 {
            let mut moved = body();
            let (s, c) = ((a / 2.).sin(), (a / 2.).cos());
            let pose = match coordinate {
                0 => (Vec3::new(a, 0., 0.), Quat::IDENTITY),
                1 => (Vec3::new(0., a, 0.), Quat::IDENTITY),
                2 => (Vec3::new(0., 0., a), Quat::IDENTITY),
                3 => (Vec3::ZERO, Quat::new(c, s, 0., 0.)),
                4 => (Vec3::ZERO, Quat::new(c, 0., s, 0.)),
                _ => (Vec3::ZERO, Quat::new(c, 0., 0., s)),
            };
            assert!(moved.set_pose(pose.0, pose.1));
            let mut out = Vec::new();
            link.rows(&[moved, body()], 0.01, 1e9, false, &mut out)
                .unwrap();
            assert_eq!(out.len(), mask.iter().filter(|&&m| m).count());
            let active: Vec<usize> = (0..6).filter(|&k| mask[k]).collect();
            for (row, &k) in out.iter().zip(&active) {
                let moved_k = row.rhs.abs() > 1e-6;
                assert_eq!(
                    moved_k,
                    k == coordinate,
                    "{kind:?} coordinate {coordinate} row {k}"
                );
            }
        }
    }
}
