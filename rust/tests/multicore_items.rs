//! 160 compiled steps with the items of
//! ChSystemMulticore::AddOtherPhysicsItem that load shafts and bodies and
//! with ChShaftBodyTranslation (src/tests/rust/multicore-items.sh), in
//! ChSystemMulticoreNSC and ChSystemMulticoreSMC. Each row is replayed from
//! its own start state, and a second step follows where the reference goes
//! on without a change, so that the loads that depend on time are read at
//! a later time too. Scenes 0 and 2 hold the items as compiled (the row of
//! the translation and the loads of ChLoadContainer are ignored,
//! `compiled_quirks`), scenes 1 and 3 the documented behaviour.
use chrono_rs::collision::system::{ModelShape, ShapeInstance};
use chrono_rs::loads::{BodyLoad, Modulation};
use chrono_rs::math::{Quat, Vec3};
use chrono_rs::multicore_contact::constraints::ShaftRow;
use chrono_rs::multicore_contact::loads::ShaftLoad;
use chrono_rs::multicore_contact::shafts::{Shaft, ShaftLink, ShaftSet};
use chrono_rs::multicore_contact::system::{RigidBody, SystemNsc, SystemSmc};
use chrono_rs::physics::contact_material::{ContactMaterialNsc, ContactMaterialSmc};
use chrono_rs::shaft::{converter::Converter, engine::Engine};

/// Largest absolute difference of a state value (m, m/s, rad, rad/s,
/// quaternion components and their derivatives), a multiplier and a
/// Jacobian entry, declared before any comparison. An acceleration and a
/// reaction are a speed and a multiplier over the step, with the bound over
/// the step.
const TOL: f64 = 1e-11;
const STEPS: usize = 40;
const SHAFTS: usize = 4 + 2 * 14;
const REACTIONS: usize = SHAFTS + 3 * 8;

fn rows() -> Vec<Vec<f64>> {
    include_str!("multicore-items.csv")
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

/// The floor and the two spheres at the state of `row`.
fn bodies(row: &[f64]) -> Vec<(RigidBody, ShapeInstance)> {
    let inertia = [Vec3::new(0.02, 0.03, 0.04), Vec3::new(0.01, 0.02, 0.015)];
    let mut floor = RigidBody::new(
        1.,
        Vec3::new(1., 1., 1.),
        Vec3::ZERO,
        Vec3::ZERO,
        Quat::IDENTITY,
    )
    .unwrap();
    floor.set_fixed(true);
    let instance = |shape, position| ShapeInstance {
        shape,
        position,
        rotation: Quat::IDENTITY,
    };
    let slab = ModelShape::Box {
        half: Vec3::new(2., 2., 0.1),
    };
    let mut out = vec![(floor, instance(slab, Vec3::Z * -0.1))];
    for i in 0..2 {
        let s = &row[4 + 14 * i..4 + 14 * (i + 1)];
        let mass = [2., 1.][i];
        let mut b = RigidBody::new(mass, inertia[i], Vec3::ZERO, v3(s), q4(&s[3..])).unwrap();
        assert!(b.set_rotation_dt(q4(&s[7..])) && b.set_velocity(v3(&s[11..])));
        out.push((b, instance(ModelShape::Sphere { radius: 0.1 }, Vec3::ZERO)));
    }
    out
}

fn shafts(row: &[f64]) -> Vec<Shaft> {
    [0.5, 1.2, 0.3, 0.8, 0.6, 0.4, 0.9, 0.7]
        .into_iter()
        .enumerate()
        .map(|(i, inertia)| Shaft {
            inertia,
            angle: row[SHAFTS + 3 * i],
            speed: row[SHAFTS + 3 * i + 1],
            torque: if i == 2 { 1.5 } else { 0. },
            fixed: false,
        })
        .collect()
}

/// A ramp of the generator, for a system whose clock starts at `time`.
fn ramp(intercept: f64, slope: f64, time: f64) -> Modulation {
    Modulation::Ramp {
        intercept: intercept + slope * time,
        slope,
    }
}

fn shaft_loads(time: f64) -> Vec<ShaftLoad> {
    let mut engine = Engine::new([2, 3]);
    assert!(engine.set_torque_curve(vec![[-5., 2.], [0., 8.], [10., 20.]]));
    assert!(engine.set_throttle(0.6));
    let mut converter = Converter::new([3, 4, 5]);
    assert!(converter.set_capacity_curve(vec![[0., 12.], [0.5, 14.], [1., 30.]]));
    assert!(converter.set_torque_ratio_curve(vec![[0., 2.], [0.8, 1.1], [1., 1.]]));
    vec![
        ShaftLoad::Torque {
            shafts: [0, 1],
            torque: ramp(0.5, 30., time),
        },
        ShaftLoad::Torque {
            shafts: [4, 0],
            torque: Modulation::Constant(0.75),
        },
        ShaftLoad::Spring {
            shafts: [1, 2],
            stiffness: 40.,
            damping: 0.7,
        },
        ShaftLoad::Engine(engine),
        ShaftLoad::Converter(converter),
    ]
}

fn links() -> [ShaftLink; 2] {
    [
        ShaftLink::body_translation(6, 1, Vec3::new(1., 2., -0.5), Vec3::new(0.03, -0.02, 0.05))
            .unwrap(),
        ShaftLink::gear(6, 7, 1.5).unwrap(),
    ]
}

fn body_loads(time: f64) -> [BodyLoad; 3] {
    let force = BodyLoad {
        body: 1,
        vector: Vec3::new(3., -2., 5.),
        local: true,
        point: Some(Vec3::new(0.1, 0.05, -0.02)),
        point_local: true,
        reaction: None,
        modulation: ramp(1., 20., time),
        compiled_frame: None,
    };
    let world = BodyLoad {
        body: 2,
        vector: Vec3::new(1., 2., 3.),
        local: false,
        point: Some(Vec3::new(0.1, 1.05, 0.52)),
        point_local: false,
        modulation: Modulation::Constant(1.),
        ..force
    };
    let torque = BodyLoad {
        vector: Vec3::new(0.2, -0.1, 0.3),
        point: None,
        ..world
    };
    [force, world, torque]
}

fn state(bodies: &[RigidBody], set: &ShaftSet) -> (Vec<f64>, Vec<f64>) {
    let mut out: Vec<f64> = bodies[1..]
        .iter()
        .flat_map(|b| {
            let (p, q, d, v) = (b.position(), b.rotation(), b.rotation_dt(), b.velocity());
            [
                p.x, p.y, p.z, q.w, q.x, q.y, q.z, d.w, d.x, d.y, d.z, v.x, v.y, v.z,
            ]
        })
        .collect();
    out.extend(set.shafts().iter().flat_map(|s| [s.angle, s.speed]));
    let mut rates = set.accelerations().to_vec();
    rates.extend(set.reactions());
    (out, rates)
}

/// The state and the values over the step of a reference row.
fn reference(row: &[f64]) -> (Vec<f64>, Vec<f64>) {
    let shafts = &row[SHAFTS..REACTIONS];
    let mut out = row[4..SHAFTS].to_vec();
    out.extend(shafts.chunks(3).flat_map(|s| [s[0], s[1]]));
    let mut rates: Vec<f64> = shafts.chunks(3).map(|s| s[2]).collect();
    rates.extend(&row[REACTIONS..REACTIONS + 2]);
    (out, rates)
}

fn close(a: &[f64], b: &[f64], bound: f64, what: &str) -> f64 {
    assert_eq!(a.len(), b.len(), "{what}");
    let mut worst: f64 = 0.;
    for (j, (x, y)) in a.iter().zip(b).enumerate() {
        let e = (x - y).abs();
        worst = worst.max(e / bound * TOL);
        assert!(e < bound, "{what} value {j}: {x} vs {y}");
    }
    worst
}

/// The Jacobian of the translation row as D^T stores it: the body, then the
/// shaft.
fn jacobian(row: Option<&ShaftRow>) -> [f64; 7] {
    let mut out = [0.; 7];
    if let Some(ShaftRow::ShaftBody {
        cq_shaft, cq_body, ..
    }) = row
    {
        out[..6].copy_from_slice(cq_body);
        out[6] = *cq_shaft;
    }
    out
}

macro_rules! replay {
    ($sys:ident, $material:expr, $before:expr, $after:expr, $dt:expr, $quirks:expr, $what:expr) => {{
        let mut sys = $sys::with_quirks($quirks);
        let mut s = *sys.solver_settings();
        s.max_iteration_bilateral = 60;
        sys.set_solver_settings(s);
        for (b, shape) in bodies($before) {
            sys.add_body(b, &[(shape, $material)]).unwrap();
        }
        for s in shafts($before) {
            sys.add_shaft(s).unwrap();
        }
        for l in shaft_loads($before[3]) {
            sys.add_shaft_load(l).unwrap();
        }
        for l in links() {
            sys.add_shaft_link(l).unwrap();
        }
        for l in body_loads($before[3]) {
            sys.add_body_load(l).unwrap();
        }
        let mut worst: f64 = 0.;
        for row in $after {
            let row: &[f64] = row;
            let rows = sys.shafts().rows($quirks, |b| sys.bodies()[b].rotation());
            let n = row[REACTIONS + 2] as usize;
            assert_eq!(rows.len(), n, "{}", $what);
            let cq = jacobian(rows.first().filter(|_| n == 2));
            worst = worst.max(close(&cq, &row[REACTIONS + 5..], TOL, &$what));
            sys.step($dt).unwrap();
            let (now, rates) = state(sys.bodies(), sys.shafts());
            let (want, want_rates) = reference(row);
            worst = worst.max(close(&now, &want, TOL, &$what));
            worst = worst.max(close(&rates, &want_rates, TOL / $dt, &$what));
            let lambda = &row[REACTIONS + 3..REACTIONS + 3 + n];
            worst = worst.max(close(sys.bilateral_impulses(), lambda, TOL, &$what));
        }
        worst
    }};
}

#[test]
fn compiled_steps_with_loads_and_a_translation_match() {
    let rows = rows();
    assert_eq!(rows.len(), 2 * 4 * STEPS);
    let mut worst: f64 = 0.;
    for scene in 0..4 {
        let quirks = scene % 2 == 0;
        for k in 1..=STEPS {
            let at = 2 * (STEPS * scene + k - 1);
            let before = &rows[at];
            assert_eq!(before[..3], [scene as f64, k as f64, 0.]);
            // The generator changes three speeds before the steps 10, 20
            // and 30.
            let second = k < STEPS && !((k + 1) % 10 == 0 && k + 1 < STEPS);
            let mut after = vec![&rows[at + 1]];
            after.extend(second.then(|| &rows[at + 3]));
            let what = format!("scene {scene} step {k}");
            let e = if scene < 2 {
                let m = ContactMaterialNsc::default();
                replay!(SystemNsc, m, before, after, 2e-3, quirks, what)
            } else {
                let m = ContactMaterialSmc::default();
                replay!(SystemSmc, m, before, after, 5e-4, quirks, what)
            };
            worst = worst.max(e);
        }
    }
    println!("multicore items: 160 steps, largest error {worst:e}");
}

#[test]
fn refused_items_leave_the_systems_unchanged() {
    let row = &rows()[0];
    let mut nsc = SystemNsc::with_quirks(false);
    let mut smc = SystemSmc::with_quirks(false);
    let bad_load = BodyLoad {
        body: 1,
        ..body_loads(0.)[2]
    };
    let translation = links()[0];
    // No body and no shaft exists yet.
    assert_eq!(nsc.add_body_load(bad_load), None);
    assert_eq!(smc.add_body_load(bad_load), None);
    assert_eq!(nsc.add_shaft_link(translation), None);
    assert_eq!(smc.add_shaft_link(translation), None);
    for load in shaft_loads(0.) {
        assert_eq!(nsc.add_shaft_load(load.clone()), None);
        assert_eq!(smc.add_shaft_load(load), None);
    }
    assert!(nsc.shafts().loads().is_empty() && smc.shafts().loads().is_empty());
    // A load that overflows during a run refuses the step.
    for s in shafts(row) {
        nsc.add_shaft(s).unwrap();
    }
    let overflow = ShaftLoad::Torque {
        shafts: [0, 1],
        torque: Modulation::Ramp {
            intercept: 0.,
            slope: f64::MAX,
        },
    };
    nsc.add_shaft_load(overflow).unwrap();
    nsc.step(3.).unwrap();
    let before = nsc.shafts().clone();
    assert!(nsc.step(3.).is_none());
    assert_eq!(nsc.shafts(), &before);
}
