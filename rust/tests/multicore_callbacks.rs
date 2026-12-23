//! Replay of multicore-callbacks.csv (src/tests/rust/multicore-callbacks.sh):
//! SetMaterialCompositionStrategy, RegisterAddContactCallback and AddContact
//! from a custom collision callback with ChSystemMulticoreNSC and
//! ChSystemMulticoreSMC.

use chrono_rs::collision::system::{ModelShape, RigidContact, ShapeInstance};
use chrono_rs::math::{Quat, Vec3};
use chrono_rs::multicore_contact::contacts::{
    AddContactCallback, AddedContact, MAX_ADDED_CONTACTS,
};
use chrono_rs::multicore_contact::settings::SolverSettings;
use chrono_rs::multicore_contact::smc::Displacement;
use chrono_rs::multicore_contact::system::{RigidBody, SystemNsc, SystemSmc};
use chrono_rs::physics::contact_material::{
    CombineLaw::{Max, Mean, Min},
    CompositeNsc, CompositeSmc, CompositionLaws, ContactMaterialNsc, ContactMaterialSmc,
};
use std::sync::{Arc, Mutex};

const TABLE: &str = include_str!("multicore-callbacks.csv");
/// Largest absolute difference (m, m/s, rad/s) and of a callback argument.
const TOL: f64 = 1e-12;
const DT: f64 = 0.002;
const LAWS: CompositionLaws = CompositionLaws([Max, Max, Max, Max, Mean, Max, Min, Max]);

fn rows() -> Vec<Vec<f64>> {
    TABLE
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect()
}

fn friction(k: usize) -> f32 {
    if k == 0 {
        0.4
    } else {
        0.25 * k as f32
    }
}

fn nsc_material(k: usize) -> ContactMaterialNsc {
    let (f, n) = (k as f32, k as f32 + 1.);
    let mut m = ContactMaterialNsc::default();
    m.friction.set_friction(friction(k));
    m.friction.rolling_friction = 0.01 * f;
    m.friction.spinning_friction = 0.02 * f;
    m.cohesion = 0.001 * n;
    m.compliance = 1e-5 * n;
    m.compliance_t = 2e-5 * n;
    m.compliance_rolling = 3e-5 * n;
    m.compliance_spinning = 4e-5 * n;
    m
}

fn smc_material(k: usize) -> ContactMaterialSmc {
    let (f, n) = (k as f32, k as f32 + 1.);
    let mut m = ContactMaterialSmc::default();
    m.friction.set_friction(friction(k));
    m.friction.rolling_friction = 0.01 * f;
    m.friction.spinning_friction = 0.02 * f;
    m.friction.restitution = 0.1 * n;
    m.young_modulus = 1e6 * n;
    m.poisson_ratio = 0.3;
    m.constant_adhesion = 0.01 * n;
    m.adhesion_mult_dmt = 0.1 * n;
    m.adhesion_s_perko = 0.2 * n;
    m.kn = 1e5 * n;
    m.kt = 1.5e5 * n;
    m.gn = 10. * n;
    m.gt = 5. * n;
    m
}

fn bodies() -> Vec<(RigidBody, ShapeInstance)> {
    let at = [
        Vec3::ZERO,
        Vec3::new(-0.5, 0.25, 0.1496),
        Vec3::new(0.25, 0.75, 0.1496),
        Vec3::new(0.75, -0.5, 0.424),
    ];
    let speed = [
        Vec3::ZERO,
        Vec3::new(0.5, 0.25, 0.),
        Vec3::new(-0.25, 0.5, 0.),
        Vec3::new(0.75, 0., 0.),
    ];
    (0..4)
        .map(|k| {
            let moments = Vec3::new(0.004, 0.005, 0.006);
            let mut b = RigidBody::new(0.4, moments, Vec3::ZERO, at[k], Quat::IDENTITY).unwrap();
            assert!(b.set_velocity(speed[k]));
            b.set_fixed(k == 0);
            let shape = match k {
                0 => ModelShape::Box {
                    half: Vec3::new(2., 2., 0.1),
                },
                3 => ModelShape::Sphere { radius: 0.05 },
                _ => ModelShape::Sphere { radius: 0.15 },
            };
            let z = if k == 0 { -0.1 } else { 0. };
            let instance = ShapeInstance {
                shape,
                position: Vec3::new(0., 0., z),
                rotation: Quat::IDENTITY,
            };
            (b, instance)
        })
        .collect()
}

fn nsc(quirks: bool) -> SystemNsc {
    let mut sys = SystemNsc::with_quirks(quirks);
    sys.set_solver_settings(SolverSettings {
        max_iteration_sliding: 30,
        max_iteration_bilateral: 0,
        ..SolverSettings::default()
    });
    sys.collision_mut().set_envelope(0.005).unwrap();
    for (k, (body, shape)) in bodies().into_iter().enumerate() {
        sys.add_body(body, &[(shape, nsc_material(k))]).unwrap();
    }
    sys
}

fn smc(quirks: bool) -> SystemSmc {
    let mut sys = SystemSmc::with_quirks(quirks);
    for (k, (body, shape)) in bodies().into_iter().enumerate() {
        sys.add_body(body, &[(shape, smc_material(k))]).unwrap();
    }
    sys
}

/// The contact of body 3 with the ground at the plane z = 0.3.
fn plane(body: &RigidBody) -> RigidContact {
    let p = body.position();
    RigidContact {
        bodies: (3, 0),
        shapes: (3, 0),
        normal: Vec3::new(0., 0., -1.),
        point_a: Vec3::new(p.x, p.y, p.z - 0.125),
        point_b: Vec3::new(p.x, p.y, 0.3),
        depth: p.z - 0.125 - 0.3,
        effective_radius: 0.125,
    }
}

type Calls = Arc<Mutex<Vec<f64>>>;

fn record(calls: &Calls, c: &RigidContact) -> (f32, bool) {
    let mut out = calls.lock().unwrap();
    out.extend([c.bodies.0 as f64, c.bodies.1 as f64]);
    for v in [c.normal, c.point_a, c.point_b] {
        out.extend([v.x, v.y, v.z]);
    }
    out.extend([c.depth, c.effective_radius]);
    ((1. + c.point_a.x) as f32, c.point_b.y > 0.5)
}

fn nsc_callback(calls: &Calls) -> AddContactCallback<CompositeNsc> {
    let calls = Arc::clone(calls);
    AddContactCallback::new(move |c, m: &mut CompositeNsc| {
        let (scale, far) = record(&calls, c);
        m.sliding_friction *= if far { 0. } else { scale };
        if far {
            m.cohesion = 0.25;
        }
    })
}

fn smc_callback(calls: &Calls) -> AddContactCallback<CompositeSmc> {
    let calls = Arc::clone(calls);
    AddContactCallback::new(move |c, m: &mut CompositeSmc| {
        let (scale, far) = record(&calls, c);
        m.mu_eff *= if far { 0. } else { scale };
        if far {
            m.adhesion_eff = 0.25;
        }
    })
}

fn state(all: &[RigidBody]) -> Vec<f64> {
    let mut out = Vec::new();
    for b in all {
        let (p, q) = (b.position(), b.rotation());
        let (v, w) = (b.velocity(), b.angular_velocity_local());
        out.extend([p.x, p.y, p.z, q.w, q.x, q.y, q.z]);
        out.extend([v.x, v.y, v.z, w.x, w.y, w.z]);
    }
    out
}

fn compare(got: &[f64], expected: &[f64], what: &str, worst: &mut f64) {
    assert_eq!(got.len(), expected.len(), "{what}: count");
    for (i, (a, e)) in got.iter().zip(expected).enumerate() {
        *worst = worst.max((a - e).abs());
        assert!((a - e).abs() <= TOL, "{what} {i}: {a} vs {e}");
    }
}

/// The contacts with their composites and the state of the bodies.
fn nsc_row(sys: &SystemNsc) -> Vec<f64> {
    let mut out = vec![sys.contacts().len() as f64];
    for (c, m) in sys.contacts().iter().zip(sys.contact_materials()) {
        out.extend([c.bodies.0 as f64, c.bodies.1 as f64]);
        out.extend(m.friction);
        out.push(m.cohesion);
        out.extend(m.compliance);
    }
    out.extend(state(sys.bodies()));
    out
}

fn smc_row(sys: &SystemSmc) -> Vec<f64> {
    let mut out = vec![sys.contacts().len() as f64];
    for (c, m) in sys.contacts().iter().zip(sys.contact_materials()) {
        out.extend([c.bodies.0 as f64, c.bodies.1 as f64]);
        out.extend(m.friction);
        out.extend([m.young, m.shear]);
        out.extend(m.adhesion);
        out.push(m.restitution);
        out.extend(m.user);
    }
    out.extend(state(sys.bodies()));
    out
}

#[test]
fn strategies_callbacks_and_added_contacts_follow_the_compiled_steps() {
    let table = rows();
    let (mut worst, mut states, mut called) = (0f64, 0, 0);
    let calls = Calls::default();
    let mut hard = [nsc(true), nsc(true), nsc(true)];
    let mut soft = [smc(true), smc(true), smc(true)];
    hard[0].set_material_composition_strategy(LAWS);
    soft[0].set_material_composition_strategy(LAWS);
    assert!(hard[1].add_contact_callback().is_none());
    hard[1].register_add_contact_callback(Some(nsc_callback(&calls)));
    soft[1].register_add_contact_callback(Some(smc_callback(&calls)));
    assert!(hard[1].add_contact_callback().is_some());
    assert!(soft[1].add_contact_callback().is_some());
    for r in &table {
        let (scene, step) = (r[0] as usize, r[1] as usize);
        let what = format!("scene {scene} step {step}");
        if r[2] == 1. {
            let got = std::mem::take(&mut *calls.lock().unwrap());
            compare(&got, &r[3..], &format!("{what} calls"), &mut worst);
            called += 1;
            continue;
        }
        let kind = scene % 3;
        let got = if scene < 3 {
            let sys = &mut hard[kind];
            if step > 0 {
                if kind == 2 {
                    assert!(sys.add_contact(AddedContact {
                        contact: plane(&sys.bodies()[3]),
                        materials: Some((nsc_material(3), nsc_material(1))),
                    }));
                }
                assert!(sys.step(DT).is_some(), "{what}");
            }
            nsc_row(sys)
        } else {
            let sys = &mut soft[kind];
            if step > 0 {
                if kind == 2 {
                    assert!(sys.add_contact(AddedContact {
                        contact: plane(&sys.bodies()[3]),
                        materials: Some((smc_material(3), smc_material(1))),
                    }));
                }
                assert!(sys.step(DT).is_some(), "{what}");
            }
            smc_row(sys)
        };
        compare(&got, &r[3..], &what, &mut worst);
        states += 1;
    }
    assert_eq!((states, called), (96, 30));
    println!("96 states and 30 rows of calls, largest error {worst:.1e}");
}

#[test]
fn the_callback_receives_world_points_unless_compiled() {
    // The compiled call adds the position of each body to a point that is
    // already in the world frame.
    for quirks in [false, true] {
        let calls = Calls::default();
        let mut sys = nsc(quirks);
        let p = sys.bodies()[1].position();
        sys.register_add_contact_callback(Some(nsc_callback(&calls)));
        let mut soft = smc(quirks);
        soft.register_add_contact_callback(Some(smc_callback(&calls)));
        for smooth in [false, true] {
            if smooth {
                soft.step(DT).unwrap();
            } else {
                sys.step(DT).unwrap();
            }
            let got = std::mem::take(&mut *calls.lock().unwrap());
            assert_eq!(got.len(), 26);
            // Contact of the ground (first) with ball 1 at its lowest point.
            let shift = if quirks { p } else { Vec3::ZERO };
            let point = [p.x + shift.x, p.y + shift.y, p.z - 0.15 + shift.z];
            for (a, e) in got[8..11].iter().zip(point) {
                assert!((a - e).abs() < 1e-12, "{quirks} {smooth}: {got:?}");
            }
        }
    }
}

#[test]
fn a_composite_out_of_range_refuses_the_step() {
    for bad in [f32::NAN, -0.1, f32::INFINITY] {
        let mut sys = nsc(false);
        let callback = AddContactCallback::new(move |_, m: &mut CompositeNsc| m.compliance = bad);
        sys.register_add_contact_callback(Some(callback));
        let before = state(sys.bodies());
        assert!(sys.step(DT).is_none(), "{bad}");
        assert_eq!(state(sys.bodies()), before);
        assert_eq!(sys.time(), 0.);
        // A value that the step does not read counts too.
        let unread = AddContactCallback::new(move |_, m: &mut CompositeNsc| m.restitution = bad);
        sys.register_add_contact_callback(Some(unread));
        assert!(sys.step(DT).is_none(), "{bad}");
        sys.register_add_contact_callback(None);
        assert!(sys.step(DT).is_some());
        let mut sys = smc(false);
        let callback = AddContactCallback::new(move |_, m: &mut CompositeSmc| m.kn = bad);
        sys.register_add_contact_callback(Some(callback));
        assert!(sys.step(DT).is_none(), "{bad}");
        assert_eq!(state(sys.bodies()), before);
        sys.register_add_contact_callback(None);
        assert!(sys.step(DT).is_some());
    }
}

#[test]
fn candidates_are_the_contacts_of_the_step_before_the_callback() {
    let mut sys = nsc(false);
    sys.set_material_composition_strategy(LAWS);
    let calls = Calls::default();
    sys.register_add_contact_callback(Some(nsc_callback(&calls)));
    let candidates = sys.candidate_contacts().unwrap();
    assert!(calls.lock().unwrap().is_empty());
    sys.step(DT).unwrap();
    let contacts: Vec<_> = candidates.iter().map(|c| c.0).collect();
    assert_eq!(contacts, sys.contacts());
    assert_eq!(candidates[1].1.sliding_friction, 0.5);
    assert_eq!(candidates[1].1.compliance, 2e-5);
    let mut sys = smc(false);
    let candidates = sys.candidate_contacts().unwrap();
    sys.step(DT).unwrap();
    let contacts: Vec<_> = candidates.iter().map(|c| c.0).collect();
    assert_eq!(contacts, sys.contacts());
    assert_eq!(candidates[0].1.kn, 1.5e5);
}

#[test]
fn an_added_contact_lasts_one_step_and_takes_the_shape_materials() {
    let mut sys = nsc(false);
    let contact = plane(&sys.bodies()[3]);
    // AddContact(cinfo): the materials of shapes 3 and 0.
    assert!(sys.add_contact(AddedContact {
        contact,
        materials: None
    }));
    // A refused step keeps it.
    assert!(sys.step(0.).is_none());
    assert_eq!(sys.step(DT).unwrap().contacts, 3);
    let added = sys.contacts()[2];
    assert_eq!((added.bodies, added.shapes), ((0, 3), (0, 3)));
    assert_eq!(added.normal, Vec3::new(0., 0., 1.));
    assert_eq!(added.point_a, contact.point_b);
    let c = sys.contact_materials()[2];
    assert_eq!(c.friction[0], f64::from(0.4f32));
    assert_eq!(c.cohesion, f64::from(0.001f32));
    assert_eq!(sys.step(DT).unwrap().contacts, 2);
    // A contact between two inactive bodies does not count.
    sys.body_mut(3).unwrap().set_fixed(true);
    assert!(sys.add_contact(AddedContact {
        contact,
        materials: None
    }));
    assert_eq!(sys.step(DT).unwrap().contacts, 2);
    // The smooth-contact system keeps the order of the bodies, and with the
    // MultiStep model the history follows the shapes of the contact.
    let mut sys = smc(false);
    let mut s = *sys.solver_settings();
    s.smc.displacement = Displacement::MultiStep;
    assert!(sys.set_solver_settings(s));
    for step in 1..=3 {
        let contact = plane(&sys.bodies()[3]);
        assert!(sys.add_contact(AddedContact {
            contact,
            materials: None
        }));
        assert_eq!(sys.step(DT).unwrap().contacts, 3);
        assert_eq!(sys.contacts()[2].bodies, (3, 0));
        let slot = sys.history().iter().find(|h| h.neighbor == [0, 3, 0]);
        let duration = slot.unwrap().duration;
        assert!((duration - DT * (step - 1) as f64).abs() < 1e-15);
    }
}

#[test]
fn invalid_added_contacts_are_refused() {
    let mut sys = nsc(false);
    let good = plane(&sys.bodies()[3]);
    let nan = Vec3::new(f64::NAN, 0., 0.);
    let cases = [
        RigidContact {
            bodies: (3, 4),
            ..good
        },
        RigidContact {
            bodies: (3, 3),
            ..good
        },
        RigidContact {
            normal: Vec3::new(0., 0., 2.),
            ..good
        },
        RigidContact {
            normal: nan,
            ..good
        },
        RigidContact {
            point_a: nan,
            ..good
        },
        RigidContact {
            point_b: nan,
            ..good
        },
        RigidContact {
            depth: f64::NAN,
            ..good
        },
        RigidContact {
            effective_radius: 0.,
            ..good
        },
        // Shapes of other bodies or none, without materials.
        RigidContact {
            shapes: (0, 3),
            ..good
        },
        RigidContact {
            shapes: (4, 0),
            ..good
        },
    ];
    for (i, contact) in cases.into_iter().enumerate() {
        let added = AddedContact {
            contact,
            materials: None,
        };
        assert!(!sys.add_contact(added), "case {i}");
    }
    let mut bad = nsc_material(1);
    bad.cohesion = -1.;
    for materials in [(bad, nsc_material(1)), (nsc_material(1), bad)] {
        assert!(!sys.add_contact(AddedContact {
            contact: good,
            materials: Some(materials)
        }));
    }
    assert_eq!(sys.step(DT).unwrap().contacts, 2);
    // The limit is inclusive; a step refuses more contacts than its limit.
    let added = AddedContact {
        contact: good,
        materials: None,
    };
    assert!((0..MAX_ADDED_CONTACTS).all(|_| sys.add_contact(added)));
    assert!(!sys.add_contact(added));
    assert!(sys.step(DT).is_none());
    // The refused step keeps the contacts, so the caller can remove them.
    assert_eq!(sys.added_contacts(), MAX_ADDED_CONTACTS);
    sys.clear_added_contacts();
    assert_eq!(sys.added_contacts(), 0);
    assert_eq!(sys.step(DT).unwrap().contacts, 2);
    let mut sys = smc(false);
    let contact = plane(&sys.bodies()[3]);
    assert!(sys.add_contact(AddedContact {
        contact,
        materials: None
    }));
    assert_eq!(sys.added_contacts(), 1);
    sys.clear_added_contacts();
    assert_eq!(sys.step(DT).unwrap().contacts, 2);
}

#[test]
fn threads_and_proximities_change_nothing() {
    let mut plain = nsc(false);
    let mut sys = nsc(false);
    sys.collision_mut().set_num_threads(8);
    assert_eq!(sys.step(DT), plain.step(DT));
    assert_eq!(state(sys.bodies()), state(plain.bodies()));
    assert!(!sys.contacts().is_empty());
    assert!(sys.collision_mut().report_proximities().is_empty());
}
