//! ChLoadHydrodynamics as [HydrodynamicLoad] in a [System]. Reference: src/tests/rust/core-hydrodynamics.sh, which writes
//! rust/tests/core-hydrodynamics.csv (scene, hook, values; the hooks are listed there).
use chrono_rs::{
    geometry::Contact,
    joints::{Joint, Solver},
    loads::{HydrodynamicLoad, MAX_HYDRODYNAMIC_ENTRIES},
    math::{Frame, Quat, Vec3},
    physics::{
        contact_material::{ContactMaterial, ContactMaterialNsc, SurfaceFriction},
        BbContactSettings, Body, Error, Hit, Nsc, System,
    },
    solver::Apgd,
    tdpf::added_mass::{AddedMass, AddedMassFrame},
    timestepper::Type,
};
use std::collections::BTreeMap;

const TABLE: &str = include_str!("core-hydrodynamics.csv");
const LEGACY: &str = include_str!("core-hydrodynamics-legacy.csv");
const DT: f64 = 5e-3;

type Scene = BTreeMap<usize, Vec<f64>>;

fn scenes() -> BTreeMap<usize, Scene> {
    read_scenes(TABLE)
}

fn read_scenes(csv: &str) -> BTreeMap<usize, Scene> {
    let mut out: BTreeMap<usize, Scene> = BTreeMap::new();
    for line in csv.lines() {
        let row: Vec<f64> = line.split(',').map(|v| v.parse().unwrap()).collect();
        let hooks = out.entry(row[0] as usize).or_default();
        assert!(hooks.insert(row[1] as usize, row[2..].to_vec()).is_none());
    }
    out
}

fn v3(d: &[f64]) -> Vec3 {
    Vec3::new(d[0], d[1], d[2])
}

fn quat(d: &[f64]) -> Quat {
    Quat::new(d[0], d[1], d[2], d[3])
}

fn axes(flag: f64) -> AddedMassFrame {
    [AddedMassFrame::Inertial, AddedMassFrame::Body][flag as usize]
}

/// The 6 x 6n blocks of n bodies from their 36 n² coefficients.
fn blocks(d: &[f64]) -> Vec<Vec<f64>> {
    let n = (d.len() / 36).isqrt();
    d.chunks(36 * n).map(<[f64]>::to_vec).collect()
}

/// The system of a setup row and its load.
fn world(d: &[f64], compiled_quirks: bool) -> (System, usize) {
    let mut system = System::new(Vec3::new(0.3, -0.2, -9.81));
    let n = d[0] as usize;
    for b in d[1..1 + 25 * n].chunks(25) {
        let mut body = Body::new(b[0], v3(&b[4..])).unwrap();
        body.inertia = v3(&b[1..]);
        body.orientation = quat(&b[7..]);
        body.velocity = v3(&b[11..]);
        body.angular_velocity = body.orientation.rotate(v3(&b[14..]));
        body.reference_to_com = Frame::new(v3(&b[17..]), quat(&b[20..]));
        body.fixed = b[24] == 1.;
        system.add_body(body);
    }
    let rest = &d[1 + 25 * n..];
    let n = rest[0] as usize;
    let ids: Vec<usize> = rest[1..=n].iter().map(|&i| i as usize).collect();
    let mut load =
        HydrodynamicLoad::new(AddedMass::new(&blocks(&rest[n + 2..]), axes(rest[n + 1])).unwrap());
    load.compiled_quirks = compiled_quirks;
    let id = system.add_hydrodynamic_load(&ids, load).unwrap();
    (system, id)
}

fn close(actual: &[f64], expected: &[f64], tol: f64, what: &str) -> f64 {
    assert_eq!(actual.len(), expected.len(), "{what}");
    let mut worst = 0f64;
    for (i, (a, e)) in actual.iter().zip(expected).enumerate() {
        let error = (a - e).abs() / e.abs().max(1.);
        assert!(error <= tol, "{what} [{i}]: {a} against {e}");
        worst = worst.max(error);
    }
    worst
}

fn state(system: &System) -> Vec<f64> {
    let mut out = Vec::new();
    for b in system.bodies() {
        let (p, q, v) = (b.position, b.orientation, b.velocity);
        let w = q.conjugate().rotate(b.angular_velocity);
        out.extend([
            p.x, p.y, p.z, q.w, q.x, q.y, q.z, v.x, v.y, v.z, w.x, w.y, w.z,
        ]);
    }
    out
}

// Measured 4.6e-15.
#[test]
fn hooks_match_chrono() {
    let mut worst = 0f64;
    for (csv, legacy) in [(TABLE, false), (LEGACY, true)] {
        let records = read_scenes(csv);
        for id in 0..4 {
            if legacy && id < 2 {
                continue;
            }
            let s = &records[&id];
            let (system, load) = world(&s[&0], legacy);
            let n = s[&1].len();
            let mut r: Vec<f64> = (0..n).map(|i| 0.05 * i as f64).collect();
            system.hydrodynamic_residual_f(load, &mut r, 0.7).unwrap();
            worst = worst.max(close(&r, &s[&1], 4e-14, &format!("scene {id} F")));
            let w: Vec<f64> = (0..n).map(|i| 0.1 * i as f64 - 0.4).collect();
            let mut r = vec![0.; n];
            system
                .hydrodynamic_residual_mv(load, &mut r, &w, 0.3)
                .unwrap();
            worst = worst.max(close(&r, &s[&2], 4e-14, &format!("scene {id} Mv")));
            let krm = system.hydrodynamic_krm(load, 1.3).unwrap();
            worst = worst.max(close(&krm, &s[&3], 4e-14, &format!("scene {id} KRM")));
            assert!(system
                .hydrodynamic_load(load)
                .unwrap()
                .supports_checkpoint());
        }
    }
    println!("hooks {worst:e}");
}

/// The steps of a scene, with a checkpoint before the blocks change.
fn steps(
    id: usize,
    s: &Scene,
    mut system: System,
    load: usize,
    last: usize,
    every: usize,
    tol: f64,
) -> f64 {
    let mut worst = 0f64;
    for step in 1..=last {
        if step == 31 {
            let saved = system.checkpoint().unwrap();
            system = System::from_checkpoint(&saved).unwrap();
            assert_eq!(system.checkpoint().unwrap(), saved);
            let mut next = system.hydrodynamic_load(load).unwrap().clone();
            next.mass.set_blocks(&blocks(&s[&4][1..])).unwrap();
            next.mass.set_frame(axes(s[&4][0]));
            system.set_hydrodynamic_load(load, next).unwrap();
        }
        system.step(DT).unwrap();
        if step % every == 0 {
            let hook = 9 + step / every;
            worst = worst.max(close(
                &state(&system),
                &s[&hook],
                tol,
                &format!("scene {id} step {step}"),
            ));
        }
    }
    worst
}

// Measured 4.6e-14, with the joint 5.1e-14.
#[test]
fn steps_match_chrono_with_each_solver() {
    let s = scenes();
    for (id, solver) in [
        (10, Solver::Psor),
        (11, Solver::Psor),
        (12, Solver::BarzilaiBorwein),
        (13, Solver::BarzilaiBorwein),
        (14, Solver::Apgd),
        (15, Solver::Apgd),
    ] {
        let (mut system, load) = world(&s[&id][&0], false);
        system.joint_solver = solver;
        println!(
            "scene {id}: {:e}",
            steps(id, &s[&id], system, load, 60, 5, 4e-13)
        );
    }
    let (mut system, load) = world(&s[&22][&0], false);
    let first = &system.bodies()[0];
    let a = Frame::new(first.position, first.orientation);
    let at = a * Frame::new(Vec3::new(0.4, 0., 0.), Quat::IDENTITY);
    let joint = Joint::lock_revolute(0, 1, at, system.bodies()).unwrap();
    system.joints.push(joint);
    println!(
        "scene 22: {:e}",
        steps(22, &s[&22], system, load, 60, 5, 4e-13)
    );
}

// Measured 1.8e-12 (Barzilai-Borwein) and 6.0e-15 (accelerated descent).
// A mass is symmetric, so the accelerated descent takes it, where it refuses a load with K or R.
#[test]
fn a_ball_slides_on_a_floor_in_a_fluid_as_in_chrono() {
    let s = scenes();
    for (id, solver) in [(30, Solver::BarzilaiBorweinContact), (31, Solver::Apgd)] {
        let s = &s[&id];
        let (mut system, load) = world(&s[&0], false);
        system.joint_solver = solver;
        // Scene 31 was generated with the original C++ APGD line search.
        if solver == Solver::Apgd {
            system.set_compiled_quirks(chrono_rs::physics::CompiledQuirks {
                apgd_search: true,
                ..Default::default()
            });
        }
        assert!(system.set_nsc(Some(Nsc::default())));
        assert!(system.set_bb_contact_settings(BbContactSettings {
            max_iterations: 200,
            ..system.bb_contact_settings()
        }));
        assert!(system.set_apgd_settings(Apgd {
            max_iterations: 200,
            ..system.apgd_settings()
        }));
        let friction = SurfaceFriction {
            static_friction: 0.3,
            sliding_friction: 0.3,
            ..SurfaceFriction::default()
        };
        let material = ContactMaterial::Nsc(ContactMaterialNsc {
            friction,
            ..ContactMaterialNsc::default()
        });
        let mut worst = 0f64;
        for step in 1..=40 {
            if step == 31 {
                let mut next = system.hydrodynamic_load(load).unwrap().clone();
                next.mass.set_frame(axes(s[&4][0]));
                system.set_hydrodynamic_load(load, next).unwrap();
            }
            let p = system.bodies()[1].position;
            let gap = p.z - 0.25;
            if gap <= 0.01 {
                let hit = Hit {
                    a: 0,
                    b: 1,
                    contact: Contact {
                        point_a: Vec3::new(p.x, p.y, 0.),
                        point_b: Vec3::new(p.x, p.y, gap),
                        normal: Vec3::Z,
                        depth: gap,
                        effective_radius: 0.25,
                    },
                };
                assert!(system.add_contact(hit, Some([material; 2])));
            }
            system.step(DT).unwrap();
            if step % 5 == 0 {
                let what = format!("scene {id} step {step}");
                worst = worst.max(close(&state(&system), &s[&(9 + step / 5)], 1e-11, &what));
            }
        }
        println!("scene {id}: {worst:e}");
    }
}

// Before #835 the residual hooks put an inactive body's rows on the first free body.
#[test]
fn a_fixed_body_loads_no_other_body_by_default() {
    let s = scenes();
    let old = read_scenes(LEGACY);
    for id in [20, 21] {
        for (table, legacy) in [(&s, false), (&old, true)] {
            let (system, load) = world(&table[&id][&0], legacy);
            println!(
                "scene {id} legacy={legacy} error {:e}",
                steps(id, &table[&id], system, load, 4, 1, 1e-12)
            );
        }
        let (mut system, load) = world(&s[&id][&0], false);
        // The first body is out of the fluid: it falls and keeps its horizontal speed.
        let first = system.bodies()[0].velocity;
        let mut r = vec![0.; 18];
        system.hydrodynamic_residual_f(load, &mut r, 1.).unwrap();
        system
            .hydrodynamic_residual_mv(load, &mut r, &[1.; 18], 1.)
            .unwrap();
        assert!(r[..6].iter().all(|&v| v == 0.) && r[6..].iter().all(|&v| v != 0.));
        for _ in 0..4 {
            system.step(DT).unwrap();
        }
        let moved = system.bodies()[0].velocity - first;
        assert!((moved - Vec3::new(0.3, -0.2, -9.81) * (4. * DT)).norm() < 1e-14);
        assert!((system.bodies()[3].velocity - Vec3::new(0.6, -0.1, 0.)).norm() < 1e-15);
    }
}

fn diagonal(n: usize, value: f64) -> Vec<Vec<f64>> {
    (0..n)
        .map(|i| {
            let mut block = vec![0.; 36 * n];
            for r in 0..6 {
                block[r * 6 * n + 6 * i + r] = value;
            }
            block
        })
        .collect()
}

fn load(n: usize, value: f64) -> HydrodynamicLoad {
    HydrodynamicLoad::new(AddedMass::new(&diagonal(n, value), AddedMassFrame::Inertial).unwrap())
}

// Every solver of the default stepper takes the load, with rows to solve or without; the matrix of the masses alone does not.
#[test]
fn every_joint_solver_takes_an_added_mass() {
    for solver in [
        Solver::Psor,
        Solver::BarzilaiBorwein,
        Solver::BarzilaiBorweinContact,
        Solver::PJacobi,
        Solver::ChronoPsor,
        Solver::Apgd,
        Solver::ChronoBb,
    ] {
        let mut system = System::new(Vec3::new(0., 0., -10.));
        system.joint_solver = solver;
        let ids = [0., 1.].map(|x| system.add_body(Body::new(2., Vec3::new(x, 0., 0.)).unwrap()));
        let joint = Joint::spherical(0, 1, Vec3::new(0.5, 0., 0.), system.bodies()).unwrap();
        system.joints.push(joint);
        system.add_hydrodynamic_load(&ids, load(2, 3.)).unwrap();
        system.step(0.1).unwrap();
        for body in system.bodies() {
            assert!(
                (body.velocity.z + 0.1 * 20. / 5.).abs() < 1e-12,
                "{solver:?}"
            );
        }
    }
}

// The matrix of the masses of the bodies and the steppers without a place for the block of a load refuse the system.
#[test]
fn other_steppers_refuse_an_added_mass() {
    let mut system = System::new(Vec3::Z);
    let id = system.add_body(Body::new(2., Vec3::ZERO).unwrap());
    system.add_hydrodynamic_load(&[id], load(1, 3.)).unwrap();
    assert!(system.mass_matrix().is_err());
    for kind in [
        Type::EulerImplicit,
        Type::Hht,
        Type::Newmark,
        Type::RungeKutta,
        Type::Heun,
    ] {
        let mut other = system.clone();
        other.set_timestepper_type(kind).unwrap();
        assert_eq!(other.step(DT), Err(Error::ConstraintFailure), "{kind:?}");
        assert_eq!(other.bodies()[0].velocity, Vec3::ZERO);
    }
}

// A fixed body does not turn: the speed that it stores puts no centripetal term -A_ba w x (w x r) on a coupled body, unless
// `compiled_quirks` reads it as C++ did before #835. Here w = 2 rad/s about z, r = 1 m on x and A_ba = 0.5 kg; the
// historical class also puts the row of the fixed body, 3 kg x 4 m/s2, on the first free body.
#[test]
fn a_stored_speed_of_a_fixed_body_loads_no_other_body() {
    for (quirks, fixed, force) in [(false, true, 0.), (true, true, 14.), (false, false, 2.)] {
        let mut system = System::new(Vec3::ZERO);
        let mut body = Body::new(2., Vec3::ZERO).unwrap();
        body.angular_velocity = Vec3::Z * 2.;
        body.reference_to_com.position = Vec3::X;
        body.fixed = fixed;
        let a = system.add_body(body);
        let b = system.add_body(Body::new(2., Vec3::Y * 3.).unwrap());
        let mut blocks = diagonal(2, 3.);
        blocks[1][0] = 0.5;
        blocks[0][6] = 0.5;
        let mut load =
            HydrodynamicLoad::new(AddedMass::new(&blocks, AddedMassFrame::Inertial).unwrap());
        load.compiled_quirks = quirks;
        let id = system.add_hydrodynamic_load(&[a, b], load).unwrap();
        let offset = if fixed { 0 } else { 6 };
        let mut r = vec![0.; offset + 6];
        system.hydrodynamic_residual_f(id, &mut r, 1.).unwrap();
        assert!((r[offset] - force).abs() < 1e-14, "{quirks} {fixed}: {r:?}");
    }
}

// A checkpoint holds the matrix, the axes and the flag of a load: the restored system has the same load and the same motion.
#[test]
fn a_checkpoint_restores_the_load() {
    for (frame, quirks) in [
        (AddedMassFrame::Inertial, true),
        (AddedMassFrame::Body, false),
    ] {
        let mut system = System::new(Vec3::Z);
        let mut body = Body::new(2., Vec3::ZERO).unwrap();
        body.angular_velocity = Vec3::new(1., 2., 3.);
        body.reference_to_com.position = Vec3::X;
        let id = system.add_body(body);
        let mut blocks = diagonal(1, 3.);
        blocks[0][0] = 5.;
        let mut load = HydrodynamicLoad::new(AddedMass::new(&blocks, frame).unwrap());
        load.compiled_quirks = quirks;
        let id = system.add_hydrodynamic_load(&[id], load).unwrap();
        let mut other = System::from_checkpoint(&system.checkpoint().unwrap()).unwrap();
        let restored = other.hydrodynamic_load(id).unwrap();
        assert_eq!(restored.mass.frame(), frame);
        assert_eq!(restored.compiled_quirks, quirks);
        assert_eq!(restored.mass.coefficients(), &blocks[0][..]);
        for _ in 0..3 {
            system.step(DT).unwrap();
            other.step(DT).unwrap();
        }
        assert_eq!(system.checkpoint(), other.checkpoint());
    }
}

// A mass m with an added mass a under a force f gains f / (m + a) in each second.
#[test]
fn an_added_mass_slows_a_body_in_closed_form() {
    let mut system = System::new(Vec3::new(0., 0., -10.));
    let id = system.add_body(Body::new(2., Vec3::ZERO).unwrap());
    let hydro = system.add_hydrodynamic_load(&[id], load(1, 3.)).unwrap();
    system.step(0.1).unwrap();
    assert!((system.bodies()[0].velocity.z + 0.1 * 20. / 5.).abs() < 1e-15);
    let mut next = system.hydrodynamic_load(hydro).unwrap().clone();
    let own: [[f64; 6]; 6] =
        std::array::from_fn(|r| std::array::from_fn(|c| f64::from(r == c) * 8.));
    next.mass.update_self_blocks(&[own]).unwrap();
    system.set_hydrodynamic_load(hydro, next).unwrap();
    let before = system.bodies()[0].velocity.z;
    system.step(0.1).unwrap();
    assert!((system.bodies()[0].velocity.z - before + 0.1 * 20. / 10.).abs() < 1e-15);
}

#[test]
fn refused_loads_leave_the_system_unchanged() {
    let mut system = System::new(Vec3::ZERO);
    for i in 0..64 {
        system.add_body(Body::new(1., Vec3::new(i as f64, 0., 0.)).unwrap());
    }
    let hydro = system.add_hydrodynamic_load(&[1, 0], load(2, 1.)).unwrap();
    let before = system.checkpoint().unwrap();
    for bodies in [&[0][..], &[0, 0], &[0, 64], &[0, 1, 2]] {
        assert!(
            system.add_hydrodynamic_load(bodies, load(2, 1.)).is_none(),
            "{bodies:?}"
        );
    }
    assert!(system.set_hydrodynamic_load(hydro, load(1, 1.)).is_none());
    assert!(system
        .set_hydrodynamic_load(hydro + 1, load(2, 1.))
        .is_none());
    assert!(system.hydrodynamic_load(hydro + 1).is_none() && system.custom_load(hydro).is_none());
    let mut r = vec![1.; 383];
    assert!(system.hydrodynamic_residual_f(hydro, &mut r, 1.).is_none());
    assert!(system
        .hydrodynamic_residual_mv(hydro, &mut r, &[0.; 383], 1.)
        .is_none());
    let mut r = vec![1.; 384];
    assert!(system
        .hydrodynamic_residual_f(hydro, &mut r, f64::NAN)
        .is_none());
    assert!(system
        .hydrodynamic_residual_mv(hydro, &mut r, &[f64::MAX; 384], 10.)
        .is_none());
    assert!(r.iter().all(|&v| v == 1.) && system.hydrodynamic_krm(hydro, f64::INFINITY).is_none());
    assert_eq!(system.checkpoint().unwrap(), before);
    // The body of a load stays, and a second load of 64 bodies passes the limit of coefficients.
    assert!(!system.remove_body(0));
    let all: Vec<usize> = (0..64).collect();
    system.add_hydrodynamic_load(&all, load(64, 1.)).unwrap();
    const { assert!(2 * 36 * 64 * 64 > MAX_HYDRODYNAMIC_ENTRIES) };
    assert!(system.add_hydrodynamic_load(&all, load(64, 1.)).is_none());
    // A record cut short, or with another flag, is refused.
    let saved = system.checkpoint().unwrap();
    let at = saved.windows(4).position(|w| w == b"HL01").unwrap();
    for end in [at + 6, at + 12, at + 30, saved.len() - 1] {
        assert!(System::from_checkpoint(&saved[..end]).is_none());
    }
    let mut other = saved.clone();
    other[at + 4 + 4 + 4 + 8] = 7;
    assert!(System::from_checkpoint(&other).is_none());
    assert!(System::from_checkpoint(&saved).is_some());
}
