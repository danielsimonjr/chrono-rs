//! 200 compiled steps with ChShaft elements in Chrono::Multicore
//! (src/tests/rust/multicore-shafts.sh), each replayed from the state
//! before it: the shaft and motor columns after the body columns and before
//! the particle columns, the rows of ChShaftsGear, ChShaftsPlanetary,
//! ChShaftsGearbox, ChShaftsGearboxAngled and ChShaftBodyRotation
//! (SHAFT_SHAFT, SHAFT_SHAFT_SHAFT, SHAFT_SHAFT_BODY, SHAFT_BODY) computed
//! by the step and compared with the compiled rows, the shaft diagonal of
//! M^-1 and the scatter of `AdvanceDynamics`, in ChSystemMulticoreNSC with
//! a particle container and a ChLinkMotorRotationSpeed and in
//! ChSystemMulticoreSMC with a fixed shaft.
use chrono_rs::collision::system::{ModelShape, ShapeInstance};
use chrono_rs::math::{Quat, Vec3};
use chrono_rs::multicore_contact::constraints::{BilateralRow, ShaftRow};
use chrono_rs::multicore_contact::particles::{ParticleContainer, ParticleSettings};
use chrono_rs::multicore_contact::settings::SolverSettings;
use chrono_rs::multicore_contact::shafts::{MotorVariable, Shaft, ShaftLink};
use chrono_rs::multicore_contact::system::{RigidBody, SystemNsc, SystemSmc};
use chrono_rs::multicore_contact::Mode;
use chrono_rs::physics::contact_material::{ContactMaterialNsc, ContactMaterialSmc};

/// Largest absolute difference of a state value (m, m/s, rad, rad/s,
/// rad/s², quaternion components and their derivatives), a row entry and a
/// Lagrange multiplier (N·s, N·m·s), and relative difference of the
/// residual, declared before any comparison. The replay follows the
/// compiled operation order, so it is expected to agree to the last bits.
const TOL: f64 = 1e-12;
const BODIES: usize = 3;
const STEPS: usize = 100;
const RECORD: usize = 24;
const PARTICLES: usize = 8;
const HEAD: usize = 8;

fn rows() -> Vec<Vec<f64>> {
    include_str!("multicore-shafts.csv")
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

fn shafts_of(scene: usize) -> usize {
    if scene == 0 {
        7
    } else {
        8
    }
}

/// Offsets of the shafts, the motor, the particles and the records.
fn layout(scene: usize) -> (usize, usize, usize, usize) {
    let shafts = HEAD + 14 * BODIES;
    let motor = shafts + 3 * shafts_of(scene);
    let particles = motor + usize::from(scene == 0);
    let records = particles + if scene == 0 { 6 * PARTICLES } else { 0 };
    (shafts, motor, particles, records)
}

/// The floor, the housing box and the sphere at the state of `row`.
fn bodies(row: &[f64]) -> Vec<(RigidBody, ShapeInstance)> {
    let props = [
        (1., Vec3::new(1., 1., 1.)),
        (2., Vec3::new(0.02, 0.03, 0.04)),
        (1., Vec3::new(0.004, 0.004, 0.004)),
    ];
    let shapes = [
        (
            ModelShape::Box {
                half: Vec3::new(2., 2., 0.1),
            },
            Vec3::new(0., 0., -0.1),
        ),
        (
            ModelShape::Box {
                half: Vec3::new(0.2, 0.15, 0.1),
            },
            Vec3::ZERO,
        ),
        (ModelShape::Sphere { radius: 0.1 }, Vec3::ZERO),
    ];
    (0..BODIES)
        .map(|i| {
            let s = &row[HEAD + 14 * i..HEAD + 14 * (i + 1)];
            let (mass, moments) = props[i];
            let mut b = RigidBody::new(mass, moments, Vec3::ZERO, v3(s), q4(&s[3..])).unwrap();
            assert!(b.set_rotation_dt(q4(&s[7..])));
            assert!(b.set_velocity(v3(&s[11..])));
            b.set_fixed(i == 0);
            let (shape, position) = shapes[i].clone();
            (
                b,
                ShapeInstance {
                    shape,
                    position,
                    rotation: Quat::IDENTITY,
                },
            )
        })
        .collect()
}

/// The shafts of `scene` at the state of `row`.
fn shafts(scene: usize, row: &[f64]) -> Vec<Shaft> {
    let inertia = [0.5, 1.2, 0.3, 0.8, 0.6, 0.4, 0.9, 0.7];
    let (first, ..) = layout(scene);
    (0..shafts_of(scene))
        .map(|i| Shaft {
            inertia: inertia[i],
            angle: row[first + 3 * i],
            speed: row[first + 3 * i + 1],
            torque: if i == 0 { 1.5 } else { 0. },
            fixed: i == 7,
        })
        .collect()
}

/// The shaft items of the generator in the order of `Add`.
fn links(scene: usize) -> Vec<ShaftLink> {
    let mut out = vec![
        ShaftLink::gear(0, 1, -2.).unwrap(),
        ShaftLink::planetary_ordinary([1, 2, 3], -0.5).unwrap(),
        ShaftLink::gearbox(4, 3, 1, Vec3::new(2., 0., 0.), 0.25).unwrap(),
        ShaftLink::gearbox_angled(5, 4, 1, [Vec3::X, Vec3::Y], 1.5).unwrap(),
        ShaftLink::body_rotation(6, 2, Vec3::new(0., 0., 2.)).unwrap(),
        ShaftLink::gearbox_angled(6, 5, 2, [Vec3::Z, Vec3::X], -0.8).unwrap(),
    ];
    if scene == 1 {
        out.push(ShaftLink::gear(7, 0, 1.).unwrap());
    }
    out
}

/// The kind, the three indices and the 18 Jacobian values of a record.
fn record(r: &ShaftRow) -> (f64, [f64; 3], [f64; 18]) {
    let mut cq = [0.; 18];
    let i = |v: usize| v as f64;
    match *r {
        ShaftRow::ShaftShaft { shafts, cq: c } => {
            (cq[0], cq[6]) = (c[0], c[1]);
            (1., [i(shafts[0]), i(shafts[1]), -1.], cq)
        }
        ShaftRow::ShaftBody {
            shaft,
            body,
            cq_shaft,
            cq_body,
        } => {
            cq[0] = cq_shaft;
            cq[6..12].copy_from_slice(&cq_body);
            (2., [i(shaft), i(body), -1.], cq)
        }
        ShaftRow::ShaftShaftShaft { shafts, cq: c } => {
            (cq[0], cq[6], cq[12]) = (c[0], c[1], c[2]);
            (3., shafts.map(i), cq)
        }
        ShaftRow::ShaftShaftBody {
            shafts,
            body,
            cq: c,
            cq_body,
        } => {
            (cq[0], cq[6]) = (c[0], c[1]);
            cq[12..].copy_from_slice(&cq_body);
            (4., [i(shafts[0]), i(shafts[1]), i(body)], cq)
        }
    }
}

/// The ChConstraintTwoBodies rows of the link of `row` (kind 0) and the
/// records of the shaft items.
fn split(scene: usize, row: &[f64]) -> (Vec<BilateralRow>, Vec<&[f64]>) {
    let (.., first) = layout(scene);
    let mut body = Vec::new();
    let mut shaft = Vec::new();
    for k in 0..row[7] as usize {
        let r = &row[first + RECORD * k..first + RECORD * (k + 1)];
        if r[0] == 0. {
            let mut j = [[0.; 6]; 2];
            j[0].copy_from_slice(&r[4..10]);
            j[1].copy_from_slice(&r[10..16]);
            body.push(BilateralRow {
                bodies: [r[1] as usize, r[2] as usize],
                jacobian: j,
                rhs: r[22],
            });
        } else {
            shaft.push(r);
        }
    }
    (body, shaft)
}

fn multipliers(scene: usize, row: &[f64]) -> Vec<f64> {
    let (.., first) = layout(scene);
    (0..row[7] as usize)
        .map(|k| row[first + RECORD * k + 23])
        .collect()
}

fn particle_settings() -> ParticleSettings {
    ParticleSettings {
        kernel_radius: 0.1,
        collision_envelope: 0.001,
        mass: 0.05,
        contact_recovery_speed: 0.5,
        max_velocity: 20.,
        mu: 0.2,
        contact_mu: 0.3,
        ..ParticleSettings::default()
    }
}

/// The NSC system of scene 0 at the state of `row`, with the speed of the
/// motor ramp at time `time`.
fn nsc(row: &[f64], time: f64) -> SystemNsc {
    let mut sys = SystemNsc::with_quirks(true);
    sys.collision_mut().set_envelope(0.005).unwrap();
    let mut s = SolverSettings {
        solver_mode: Mode::Sliding,
        ..SolverSettings::default()
    };
    (s.max_iteration_normal, s.max_iteration_sliding) = (0, 30);
    (s.max_iteration_spinning, s.max_iteration_bilateral) = (0, 40);
    sys.set_solver_settings(s);
    let mut mat = ContactMaterialNsc::default();
    mat.friction.set_friction(0.4);
    for (b, shape) in bodies(row) {
        sys.add_body(b, &[(shape, mat)]).unwrap();
    }
    for s in shafts(0, row) {
        sys.add_shaft(s).unwrap();
    }
    for l in links(0) {
        sys.add_shaft_link(l).unwrap();
    }
    let (_, motor, particles, _) = layout(0);
    let speed = 0.5 + 3. * time;
    sys.add_motor(MotorVariable {
        speed,
        aux: row[motor],
    })
    .unwrap();
    let mut c = ParticleContainer::new(particle_settings()).unwrap();
    let p = &row[particles..particles + 6 * PARTICLES];
    let pos: Vec<Vec3> = p.chunks(6).map(v3).collect();
    let vel: Vec<Vec3> = p.chunks(6).map(|s| v3(&s[3..])).collect();
    assert!(c.add(&pos, &vel));
    sys.set_particles(c);
    sys
}

/// The SMC system of scene 1 at the state of `row`.
fn smc(row: &[f64]) -> SystemSmc {
    let mut sys = SystemSmc::with_quirks(true);
    let mut s = *sys.solver_settings();
    s.max_iteration_bilateral = 60;
    assert!(sys.set_solver_settings(s));
    let mut mat = ContactMaterialSmc {
        young_modulus: 1e7,
        ..Default::default()
    };
    mat.friction.set_friction(0.4);
    for (b, shape) in bodies(row) {
        sys.add_body(b, &[(shape, mat)]).unwrap();
    }
    for s in shafts(1, row) {
        sys.add_shaft(s).unwrap();
    }
    for l in links(1) {
        sys.add_shaft_link(l).unwrap();
    }
    sys
}

fn body_state(bodies: &[RigidBody]) -> Vec<f64> {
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

/// What one replayed step gives: the header values, the state after the
/// step in the layout of the table and the multipliers.
struct Replay {
    head: [f64; 7],
    state: Vec<f64>,
    lambda: Vec<f64>,
    rows: Vec<ShaftRow>,
}

fn shaft_state(set: &chrono_rs::multicore_contact::shafts::ShaftSet) -> Vec<f64> {
    set.shafts()
        .iter()
        .zip(set.accelerations())
        .flat_map(|(s, a)| [s.angle, s.speed, *a])
        .collect()
}

fn replay(scene: usize, before: &[f64], row: &[f64], time: f64) -> Replay {
    let (body_rows, _) = split(scene, row);
    if scene == 0 {
        let mut sys = nsc(before, time);
        assert!(sys.set_bilaterals(&body_rows));
        let rows = sys.shafts().rows(true, |b| sys.bodies()[b].rotation());
        let r = sys.step(0.005).unwrap();
        let nodes = sys.last_rows().unwrap().problem().nodes().clone();
        let mut state = body_state(sys.bodies());
        state.extend(shaft_state(sys.shafts()));
        state.push(sys.shafts().motors()[0].aux);
        let c = sys.particles().unwrap();
        for (p, v) in c.positions().iter().zip(c.velocities()) {
            state.extend([p.x, p.y, p.z, v.x, v.y, v.z]);
        }
        Replay {
            head: [
                r.contacts as f64,
                nodes.boundary.len() as f64,
                nodes.pairs as f64,
                r.iterations as f64,
                r.residual,
                (body_rows.len() + rows.len()) as f64,
                0.,
            ],
            state,
            lambda: sys.bilateral_impulses().to_vec(),
            rows,
        }
    } else {
        let mut sys = smc(before);
        assert!(sys.set_bilaterals(&body_rows));
        let rows = sys.shafts().rows(true, |b| sys.bodies()[b].rotation());
        let r = sys.step(5e-4).unwrap();
        let mut state = body_state(sys.bodies());
        state.extend(shaft_state(sys.shafts()));
        Replay {
            head: [
                r.contacts as f64,
                0.,
                0.,
                r.iterations as f64,
                r.residual,
                (body_rows.len() + rows.len()) as f64,
                0.,
            ],
            state,
            lambda: sys.bilateral_impulses().to_vec(),
            rows,
        }
    }
}

#[test]
fn shafts_with_bodies_and_particles_follow_the_compiled_steps() {
    let rows = rows();
    assert_eq!(rows.len(), 2 * (STEPS + 1));
    let (mut worst, mut worst_row): (f64, f64) = (0., 0.);
    let mut pairs_seen = false;
    for (scene, chunk) in rows.chunks(STEPS + 1).enumerate() {
        let mut time = 0.;
        let (_, _, _, records) = layout(scene);
        for k in 1..=STEPS {
            let (before, row) = (&chunk[k - 1], &chunk[k]);
            assert_eq!(row[..2], [scene as f64, k as f64]);
            let what = format!("scene {scene} step {k}");
            let out = replay(scene, before, row, time);
            time += if scene == 0 { 0.005 } else { 5e-4 };
            // Rigid contacts, rigid-particle contacts, particle pairs,
            // iterations, residual and row count.
            assert_eq!(out.head[0], row[2], "{what}: contacts");
            assert_eq!(out.head[1], row[3], "{what}: rigid-particle contacts");
            assert_eq!(out.head[2], row[4], "{what}: particle pairs");
            assert_eq!(out.head[3], row[5], "{what}: iterations");
            assert!(
                (out.head[4] - row[6]).abs() <= TOL * row[6].abs(),
                "{what}: residual {} vs {}",
                out.head[4],
                row[6]
            );
            assert_eq!(out.head[5], row[7], "{what}: rows");
            pairs_seen |= row[4] > 0.;
            // The shaft rows computed by the step against the compiled ones.
            let (_, expected) = split(scene, row);
            assert_eq!(out.rows.len(), expected.len(), "{what}");
            for (got, x) in out.rows.iter().zip(&expected) {
                let (kind, ids, cq) = record(got);
                assert_eq!(kind, x[0], "{what}");
                assert_eq!(ids, [x[1], x[2], x[3]], "{what}");
                worst_row = worst_row.max(close(&cq, &x[4..22], &what));
                assert_eq!(x[22], 0., "{what}: right-hand side");
            }
            worst = worst.max(close(&out.state, &row[HEAD..records], &what));
            worst = worst.max(close(&out.lambda, &multipliers(scene, row), &what));
        }
    }
    assert!(pairs_seen);
    eprintln!("multicore shafts: 200 steps, largest error {worst:e}, shaft rows {worst_row:e}");
}

#[test]
fn a_fixed_shaft_holds_its_gear_partner_unless_compiled() {
    // Shaft 0 (inertia 0.5, 1.5 N m) geared 1:1 to a fixed shaft 1. With
    // the documented zero inverse inertia of the fixed shaft the gear row
    // holds shaft 0 at rest; the compiled M^-1 lets both share the torque:
    // the row gives w0 - w1 = 0 with w1 moving in the solve, so shaft 0
    // spins at half the free acceleration (inertias 0.5 and 0.5).
    let run = |quirks: bool| {
        let mut sys = SystemSmc::with_quirks(quirks);
        let mut s = *sys.solver_settings();
        s.max_iteration_bilateral = 50;
        assert!(sys.set_solver_settings(s));
        sys.add_shaft(Shaft {
            inertia: 0.5,
            torque: 1.5,
            ..Shaft::default()
        })
        .unwrap();
        sys.add_shaft(Shaft {
            inertia: 0.5,
            fixed: true,
            ..Shaft::default()
        })
        .unwrap();
        sys.add_shaft_link(ShaftLink::gear(1, 0, 1.).unwrap())
            .unwrap();
        sys.step(0.01).unwrap();
        (
            sys.shafts().shafts()[0].speed,
            sys.shafts().shafts()[1].speed,
        )
    };
    let (documented, fixed) = run(false);
    assert!(documented.abs() < 1e-12, "{documented}");
    assert_eq!(fixed, 0.);
    let (compiled, fixed) = run(true);
    // Free: 1.5 / 0.5 × 0.01 = 0.03 rad/s; shared: 0.015.
    assert!((compiled - 0.015).abs() < 1e-12, "{compiled}");
    assert_eq!(fixed, 0.);
}

#[test]
fn invalid_shaft_input_leaves_the_system_unchanged() {
    let mut sys = SystemNsc::new();
    assert_eq!(sys.add_shaft(Shaft::default()), Some(0));
    assert_eq!(
        sys.add_shaft(Shaft {
            inertia: -1.,
            ..Shaft::default()
        }),
        None
    );
    // A body index that does not exist and a shaft that does not exist.
    assert_eq!(
        sys.add_shaft_link(ShaftLink::body_rotation(0, 0, Vec3::Z).unwrap()),
        None
    );
    assert_eq!(sys.add_shaft_link(ShaftLink::gear(0, 1, 1.).unwrap()), None);
    assert!(!sys.set_shaft(1, Shaft::default()));
    assert!(!sys.set_motor_speed(0, 1.));
    assert_eq!(sys.shafts().shafts().len(), 1);
    assert!(sys.shafts().links().is_empty());
    assert!(sys.shafts().motors().is_empty());
}

#[test]
fn particle_columns_follow_the_shaft_and_motor_columns() {
    // One particle on the floor with two shafts and a motor: the rows of
    // the rigid-particle contact address column 6 nb + 3 for the particle.
    let row: Vec<f64> = rows()[0].clone();
    let mut sys = nsc(&row, 0.);
    sys.step(0.005).unwrap();
    let r = sys.last_rows().unwrap();
    assert_eq!(r.body_columns(), 18);
    assert_eq!(r.particle_offset(), 18 + 7 + 1);
    assert_eq!(r.m_inv_rows(), 18 + 8 + 3 * PARTICLES);
    let nodes = r.problem().nodes();
    let first = r.problem().unilaterals() + r.problem().bilaterals();
    assert!(!nodes.boundary.is_empty());
    let cols: Vec<usize> = r
        .d_t()
        .iter()
        .filter(|e| e.0 == first)
        .map(|e| e.1)
        .collect();
    assert!(cols.iter().any(|&c| c >= 26), "{cols:?}");
    assert!(cols.iter().all(|&c| !(18..26).contains(&c)), "{cols:?}");
}

#[test]
fn shaft_rows_follow_the_link_rows_in_build_d() {
    // RigidRigid::with_columns without shaft columns builds what
    // RigidRigid::with_bilaterals builds; with them, the rows of the items
    // come after the link rows with ShaftRow::entries: the body columns,
    // then the shaft columns from 6 nb by ascending shaft index (a
    // SHAFT_SHAFT_SHAFT row given in the order 2, 0, 1 is stored as 0, 1, 2).
    use chrono_rs::multicore_contact::constraints::{Body, RigidRigid, ShaftColumns};
    let body = |p: Vec3| Body {
        position: p,
        rotation: Quat::IDENTITY,
        active: true,
        inverse_mass: 1.,
        inverse_inertia: [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]],
    };
    let bodies = [body(Vec3::ZERO), body(Vec3::X)];
    let link = BilateralRow {
        bodies: [1, 0],
        jacobian: [[1., 0., 0., 0., 0., 0.], [-1., 0., 0., 0., 0., 0.]],
        rhs: 0.25,
    };
    let build = |columns: ShaftColumns| {
        RigidRigid::with_columns(
            Mode::Normal,
            &[],
            &[],
            &[link],
            columns,
            None,
            &bodies,
            0.01,
            0.,
            0.6,
            true,
        )
    };
    let plain = RigidRigid::with_bilaterals(
        Mode::Normal,
        &[],
        &[],
        &[link],
        &bodies,
        0.01,
        0.,
        0.6,
        true,
    )
    .unwrap();
    let same = build(ShaftColumns::default()).unwrap();
    assert_eq!(plain.d_t(), same.d_t());
    assert_eq!(plain.bias(), same.bias());
    let rows = [
        ShaftRow::ShaftShaftShaft {
            shafts: [2, 0, 1],
            cq: [3., 1., 2.],
        },
        ShaftRow::ShaftShaftBody {
            shafts: [1, 0],
            body: 1,
            cq: [5., 4.],
            cq_body: [0., 0., 0., 7., 8., 9.],
        },
    ];
    let inverse = [2., 0.5, 4.];
    let columns = ShaftColumns {
        inverse_inertia: &inverse,
        motors: 1,
        rows: &rows,
    };
    let r = build(columns).unwrap();
    assert_eq!(r.m_inv_rows(), 12 + 3 + 1);
    assert_eq!(r.particle_offset(), 16);
    let row = |i: usize| -> Vec<(usize, f64)> {
        r.d_t()
            .iter()
            .filter(|e| e.0 == i)
            .map(|e| (e.1, e.2))
            .collect()
    };
    assert_eq!(row(1), vec![(12, 1.), (13, 2.), (14, 3.)]);
    assert_eq!(
        row(2),
        vec![
            (6, 0.),
            (7, 0.),
            (8, 0.),
            (9, 7.),
            (10, 8.),
            (11, 9.),
            (12, 4.),
            (13, 5.)
        ]
    );
    assert_eq!(r.bias(), &[0.25, 0., 0.]);
    assert_eq!(
        rows[0].entries(2, 3, 12),
        Some(vec![(12, 1.), (13, 2.), (14, 3.)])
    );
    // A shaft out of range, a body out of range, a shaft twice.
    assert_eq!(rows[0].entries(2, 2, 12), None);
    assert_eq!(rows[1].entries(1, 3, 12), None);
    let twice = ShaftRow::ShaftShaft {
        shafts: [1, 1],
        cq: [1., -1.],
    };
    assert_eq!(twice.entries(2, 3, 12), None);
    let bad = [twice];
    let refused = ShaftColumns {
        inverse_inertia: &inverse,
        motors: 0,
        rows: &bad,
    };
    assert!(build(refused).is_none());
    let negative = [-1.];
    assert!(build(ShaftColumns {
        inverse_inertia: &negative,
        motors: 0,
        rows: &[],
    })
    .is_none());
}

#[test]
fn item_reactions_and_body_rows_follow_the_compiled_signs() {
    // Shaft 0 (inertia 0.5, 1.5 N m) held by a ChShaftBodyRotation on a
    // fixed body and shaft 1 (0.5, 1.5 N m) geared 1:1 to the fixed shaft
    // 2. Each row holds its shaft at rest with the multiplier 1.5 × 0.01:
    // ConstraintsFetch_react gives -multiplier / step for
    // ChShaftBodyRotation (ChShaftBodyConstraint.cpp:143) and
    // +multiplier / step for ChShaftsCouple. Shafts 3 and 4 (inertia 1)
    // turn in a ChShaftsGearbox on the free body 1, direction
    // (0.3, 0.4, 1.2) as given, ratio 0.25: after the step the row
    // r1 w3 + r2 w4 + r3 (direction · w_body) is zero
    // (ChShaftsGearbox.cpp:149-160, r1 = 0.25, r2 = -1, r3 = 0.75).
    let mut sys = SystemSmc::new();
    assert!(sys.set_gravity(Vec3::ZERO));
    let mut s = *sys.solver_settings();
    s.max_iteration_bilateral = 50;
    assert!(sys.set_solver_settings(s));
    let one = Vec3::new(1., 1., 1.);
    let mut ground = RigidBody::new(1., one, Vec3::ZERO, Vec3::ZERO, Quat::IDENTITY).unwrap();
    ground.set_fixed(true);
    sys.add_body(ground, &[]).unwrap();
    let mut free = RigidBody::new(1., one, Vec3::ZERO, Vec3::ZERO, Quat::IDENTITY).unwrap();
    assert!(free.set_angular_velocity_local(Vec3::new(0.2, -0.5, 0.7)));
    sys.add_body(free, &[]).unwrap();
    let driven = Shaft {
        inertia: 0.5,
        torque: 1.5,
        ..Shaft::default()
    };
    sys.add_shaft(driven).unwrap();
    sys.add_shaft(driven).unwrap();
    sys.add_shaft(Shaft {
        inertia: 0.5,
        fixed: true,
        ..Shaft::default()
    })
    .unwrap();
    for speed in [1., -2.] {
        sys.add_shaft(Shaft {
            inertia: 1.,
            speed,
            ..Shaft::default()
        })
        .unwrap();
    }
    let direction = Vec3::new(0.3, 0.4, 1.2);
    sys.add_shaft_link(ShaftLink::body_rotation(0, 0, Vec3::Z).unwrap())
        .unwrap();
    sys.add_shaft_link(ShaftLink::gear(2, 1, 1.).unwrap())
        .unwrap();
    sys.add_shaft_link(ShaftLink::gearbox(3, 4, 1, direction, 0.25).unwrap())
        .unwrap();
    sys.step(0.01).unwrap();
    let reactions = sys.shafts().reactions();
    assert!((reactions[0] + 1.5).abs() < 1e-9, "{reactions:?}");
    assert!((reactions[1] - 1.5).abs() < 1e-9, "{reactions:?}");
    let w = sys.bodies()[1].angular_velocity_local();
    let shafts = sys.shafts().shafts();
    let row = 0.25 * shafts[3].speed - shafts[4].speed + 0.75 * direction.dot(w);
    assert!(row.abs() < 1e-9, "{row}");
    assert!(w != Vec3::new(0.2, -0.5, 0.7));
}
