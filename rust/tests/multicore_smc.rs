//! Replays `multicore-smc.csv` from `src/tests/rust/multicore-smc.sh`: the
//! Chrono::Multicore SMC contact force kernel (`function_CalcContactForces`) over every
//! force model, adhesion model and displacement model, with multistep histories.

use chrono_rs::math::{Quat, Vec3};
use chrono_rs::multicore_contact::smc::{
    body_forces, contact_forces, new_history, AdhesionModel, Body, Contact, Displacement,
    ForceModel, Material, Settings, Slot, MAX_SHEAR, MAX_SMC_BODIES, MAX_SMC_CONTACTS,
};

/// Relative tolerance, declared before any comparison.
const TOL: f64 = 1e-11;

fn rows() -> Vec<Vec<f64>> {
    include_str!("multicore-smc.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect()
}

fn v3(r: &[f64]) -> Vec3 {
    Vec3::new(r[0], r[1], r[2])
}

fn body(r: &[f64]) -> Body {
    Body {
        mass: r[0],
        position: v3(&r[1..]),
        rotation: Quat::new(r[4], r[5], r[6], r[7]),
        velocity: v3(&r[8..]),
        angular_velocity: v3(&r[11..]),
    }
}

fn rest() -> Body {
    Body {
        mass: 1.,
        position: Vec3::default(),
        rotation: Quat::new(1., 0., 0., 0.),
        velocity: Vec3::default(),
        angular_velocity: Vec3::default(),
    }
}

fn settings(r: &[f64]) -> Settings {
    Settings {
        model: [
            ForceModel::Hooke,
            ForceModel::Hertz,
            ForceModel::PlainCoulomb,
            ForceModel::Flores,
        ][r[2] as usize],
        adhesion: [
            AdhesionModel::Constant,
            AdhesionModel::Dmt,
            AdhesionModel::Perko,
        ][r[3] as usize],
        displacement: [
            Displacement::None,
            Displacement::OneStep,
            Displacement::MultiStep,
        ][r[4] as usize],
        use_material_properties: r[5] == 1.,
        characteristic_velocity: r[6],
        min_slip_velocity: r[7],
        min_roll_velocity: r[8],
        min_spin_velocity: r[9],
        // The compiled duration growth of the replayed kernel.
        compiled_quirks: true,
        step: r[10],
    }
}

fn contact(r: &[f64]) -> Contact {
    Contact {
        bodies: [r[11] as usize, r[12] as usize],
        shapes: [r[13] as usize, r[14] as usize],
        material: Material {
            friction: [r[43], r[44], r[45]],
            young: r[46],
            shear: r[47],
            adhesion: [r[48], r[49], r[50]],
            restitution: r[51],
            user: [r[52], r[53], r[54], r[55]],
        },
        point_a: v3(&r[56..]),
        point_b: v3(&r[59..]),
        normal: v3(&r[62..]),
        depth: r[65],
        effective_radius: r[66],
    }
}

#[test]
fn replay_matches_cpp() {
    let rows = rows();
    assert_eq!(rows.len(), 508);
    let (mut series, mut bodies, mut history) = (-1., Vec::new(), Vec::new());
    let (mut worst, mut overflows, mut rolling) = (0f64, 0, 0);
    for r in &rows {
        assert_eq!(r.len(), 82);
        if r[0] != series {
            series = r[0];
            bodies = vec![rest(); r[1] as usize];
            history = new_history(bodies.len()).unwrap();
            overflows = 0;
        }
        let c = contact(r);
        bodies[c.bodies[0]] = body(&r[15..]);
        bodies[c.bodies[1]] = body(&r[29..]);
        // Count the rows whose result needs rolling or spinning resistance.
        let plain = Contact {
            material: Material {
                friction: [c.material.friction[0], 0., 0.],
                ..c.material
            },
            ..c
        };
        let probe = contact_forces(&settings(r), &bodies, &[plain], &mut history.clone())
            .unwrap()
            .0[0];
        let (f, o) = contact_forces(&settings(r), &bodies, &[c], &mut history).unwrap();
        overflows += o;
        let got = [f[0].force, -f[0].force, f[0].torque[0], f[0].torque[1]];
        for (k, g) in got.iter().enumerate() {
            for (a, b) in [g.x, g.y, g.z].into_iter().zip(&r[69 + 3 * k..72 + 3 * k]) {
                let err = (a - b).abs() / b.abs().max(1.);
                assert!(err <= TOL, "series {series}: {a} vs {b}");
                worst = worst.max(err);
            }
        }
        assert_eq!((r[67], r[68]), (r[11], r[12]));
        assert_eq!(overflows as f64, r[81]);
        rolling += usize::from(probe.torque != f[0].torque);
    }
    assert_eq!(overflows, 4);
    assert!(
        rolling >= 40,
        "{rolling} rows with rolling or spinning resistance"
    );
    eprintln!("multicore_smc: {} rows, {rolling} with rolling or spinning resistance, largest relative difference {worst:e}", rows.len());
}

fn pair(depth: f64, model: ForceModel) -> (Settings, [Body; 2], Contact) {
    let mut b = [rest(), rest()];
    b[1].position = Vec3::new(0., 0., 0.2 + depth);
    b[0].mass = 2.;
    let c = Contact {
        bodies: [0, 1],
        shapes: [0, 1],
        point_a: Vec3::new(0., 0., 0.1),
        point_b: Vec3::new(0., 0., 0.1 + depth),
        normal: Vec3::new(0., 0., 1.),
        depth,
        effective_radius: 0.05,
        material: Material {
            friction: [0.4, 0., 0.],
            young: 1e6,
            shear: 4e5,
            restitution: 0.6,
            user: [2e4, 1e4, 10., 5.],
            ..Material::default()
        },
    };
    (
        Settings {
            model,
            ..Settings::default()
        },
        b,
        c,
    )
}

#[test]
fn hooke_and_hertz_follow_their_closed_forms() {
    let delta = 1e-3;
    let (mut s, b, c) = pair(-delta, ForceModel::Hertz);
    let mut h = new_history(2).unwrap();
    let f = contact_forces(&s, &b, &[c], &mut h).unwrap().0[0];
    let kn = 2. / 3. * 2. * 1e6 * (0.05 * delta).sqrt();
    assert!((f.force.z + kn * delta).abs() <= 1e-12 * kn * delta);
    s.model = ForceModel::Hooke;
    s.use_material_properties = false;
    let f = contact_forces(&s, &b, &[c], &mut h).unwrap().0[0];
    assert!((f.force.z + 2e4 * delta).abs() <= 1e-12);
    s.model = ForceModel::Hertz;
    let f = contact_forces(&s, &b, &[c], &mut h).unwrap().0[0];
    assert!((f.force.z + 0.05 * delta.sqrt() * 2e4 * delta).abs() <= 1e-12);
}

#[test]
fn friction_is_bounded_by_coulomb() {
    let (mut s, mut b, c) = pair(-1e-3, ForceModel::Hooke);
    s.use_material_properties = false;
    b[1].velocity = Vec3::new(3., 0., 0.);
    let mut h = new_history(2).unwrap();
    let f = contact_forces(&s, &b, &[c], &mut h).unwrap().0[0];
    assert!((f.force.x - 0.4 * 2e4 * 1e-3).abs() <= 1e-12);
    s.displacement = Displacement::None;
    b[1].velocity = Vec3::default();
    let f = contact_forces(&s, &b, &[c], &mut h).unwrap().0[0];
    assert_eq!(f.force.x, 0.);
}

#[test]
fn separated_contacts_give_no_force() {
    let (s, b, c) = pair(1e-3, ForceModel::Hertz);
    let mut h = new_history(2).unwrap();
    let f = contact_forces(&s, &b, &[c], &mut h).unwrap().0[0];
    assert_eq!(f.force, Vec3::default());
    assert_eq!(f.torque, [Vec3::default(); 2]);
}

#[test]
fn multistep_history_fills_and_overflows() {
    let (mut s, _, c) = pair(-1e-3, ForceModel::Hertz);
    s.displacement = Displacement::MultiStep;
    let bodies = vec![rest(); MAX_SHEAR + 2];
    let mut h = new_history(bodies.len()).unwrap();
    let last = MAX_SHEAR + 1;
    let contacts: Vec<Contact> = (0..=MAX_SHEAR)
        .map(|i| Contact {
            bodies: [i, last],
            shapes: [i, 100 + i],
            ..c
        })
        .collect();
    let (_, overflows) = contact_forces(&s, &bodies, &contacts, &mut h).unwrap();
    assert_eq!(overflows, 1);
    assert!(h[MAX_SHEAR * last..]
        .iter()
        .all(|slot| slot.touch && slot.neighbor[0] >= 0));
    let (_, overflows) = contact_forces(&s, &bodies, &contacts[..MAX_SHEAR], &mut h).unwrap();
    assert_eq!(overflows, 0);
    assert!((h[MAX_SHEAR * last].duration - s.step).abs() < 1e-18);
}

#[test]
fn body_totals_sum_in_body_order() {
    let (s, mut b, c) = pair(-1e-3, ForceModel::Hertz);
    b[0].mass = 1.;
    let bodies = [b[0], b[1], rest()];
    let other = Contact {
        bodies: [2, 0],
        shapes: [2, 0],
        normal: Vec3::new(0., 0., -1.),
        point_a: Vec3::new(0., 0., -0.1),
        point_b: Vec3::new(0., 0., -0.099),
        ..c
    };
    let mut h = new_history(3).unwrap();
    let (single, _) = contact_forces(&s, &bodies, &[c, other], &mut h).unwrap();
    let totals = body_forces(&s, &bodies, &[c, other], &mut h).unwrap();
    assert_eq!(totals.body, [0, 1, 2]);
    assert_eq!(totals.force[0], single[0].force - single[1].force);
    assert_eq!(totals.force[1], -single[0].force);
    assert_eq!(totals.force[2], single[1].force);
}

#[test]
fn rejections_leave_the_history_unchanged() {
    let (s, b, c) = pair(-1e-3, ForceModel::Hertz);
    let ms = Settings {
        displacement: Displacement::MultiStep,
        ..s
    };
    let mut h = new_history(2).unwrap();
    contact_forces(&ms, &b, &[c], &mut h).unwrap();
    let before: Vec<Slot> = h.clone();
    let bad_contacts = [
        Contact {
            bodies: [0, 2],
            ..c
        },
        Contact {
            bodies: [1, 1],
            ..c
        },
        Contact {
            normal: Vec3::new(0., 0., 2.),
            ..c
        },
        Contact {
            depth: f64::NAN,
            ..c
        },
        Contact {
            effective_radius: 0.,
            ..c
        },
        Contact {
            material: Material {
                restitution: -1.,
                ..c.material
            },
            ..c
        },
    ];
    for bad in bad_contacts {
        assert!(contact_forces(&ms, &b, &[c, bad], &mut h).is_none());
        assert_eq!(h, before);
    }
    for bad in [
        Settings { step: 0., ..ms },
        Settings {
            characteristic_velocity: f64::INFINITY,
            ..ms
        },
    ] {
        assert!(contact_forces(&bad, &b, &[c], &mut h).is_none());
    }
    let mut bodies = b;
    bodies[0].rotation = Quat::new(2., 0., 0., 0.);
    assert!(contact_forces(&ms, &bodies, &[c], &mut h).is_none());
    bodies[0] = Body { mass: 0., ..b[0] };
    assert!(contact_forces(&ms, &bodies, &[c], &mut h).is_none());
    assert!(contact_forces(&ms, &b, &[c], &mut h[1..]).is_none());
    assert_eq!(h, before);
    assert!(new_history(MAX_SMC_BODIES).is_some());
    assert!(new_history(MAX_SMC_BODIES + 1).is_none());
    let many = vec![c; MAX_SMC_CONTACTS + 1];
    assert!(contact_forces(&s, &b, &many, &mut h).is_none());
    assert!(contact_forces(&s, &b, &many[1..], &mut h).is_some());
}

#[test]
fn ended_contacts_release_their_slots() {
    let (mut s, b, c) = pair(-1e-3, ForceModel::Hertz);
    s.displacement = Displacement::MultiStep;
    let mut h = new_history(2).unwrap();
    for _ in 0..3 {
        body_forces(&s, &b, &[c], &mut h).unwrap();
    }
    assert!((h[MAX_SHEAR].duration - 2. * s.step).abs() < 1e-18);
    // A step without the contact frees its slot; the next touch starts a fresh history.
    body_forces(&s, &b, &[], &mut h).unwrap();
    assert!(h[MAX_SHEAR..].iter().all(|slot| slot.neighbor[0] == -1));
    body_forces(&s, &b, &[c], &mut h).unwrap();
    assert_eq!(h[MAX_SHEAR].neighbor, [0, 1, 0]);
    assert_eq!(h[MAX_SHEAR].duration, 0.);
    // A listed but separated contact does not touch its slot either.
    body_forces(&s, &b, &[Contact { depth: 1e-3, ..c }], &mut h).unwrap();
    assert_eq!(h[MAX_SHEAR].neighbor[0], -1);
    // Released slots take new contacts: 21 contacts, then 10 of them, then 11 others.
    let bodies = vec![rest(); MAX_SHEAR + 2];
    let last = MAX_SHEAR + 1;
    let all: Vec<Contact> = (0..=MAX_SHEAR)
        .map(|i| Contact {
            bodies: [i, last],
            shapes: [i, 100 + i],
            ..c
        })
        .collect();
    let mut h = new_history(bodies.len()).unwrap();
    assert_eq!(body_forces(&s, &bodies, &all, &mut h).unwrap().overflows, 1);
    assert_eq!(
        body_forces(&s, &bodies, &all[..10], &mut h)
            .unwrap()
            .overflows,
        0
    );
    assert_eq!(
        body_forces(&s, &bodies, &all[10..], &mut h)
            .unwrap()
            .overflows,
        1
    );
    let used = h[MAX_SHEAR * last..]
        .iter()
        .filter(|slot| slot.neighbor[0] >= 0);
    assert_eq!(used.count(), 10);
    // A rejected step leaves the touch flags and the slots as they were.
    let before = h.clone();
    assert!(body_forces(&s, &bodies[1..], &all, &mut h).is_none());
    assert_eq!(h, before);
}

#[test]
fn degenerate_coefficients_are_rejected() {
    let (base, b, c) = pair(-1e-3, ForceModel::Hertz);
    let mut moving = b;
    moving[1].velocity = Vec3::new(0.3, 0., -0.1);
    // User coefficients with kt = 0 and gt > 0: the Coulomb rescale of the multistep history
    // divides by kt.
    let soft = Contact {
        material: Material {
            user: [2e4, 0., 10., 50.],
            friction: [0.01, 0., 0.],
            ..c.material
        },
        ..c
    };
    let user = Settings {
        use_material_properties: false,
        displacement: Displacement::MultiStep,
        ..base
    };
    // Hooke with E = 0, and Flores with a characteristic velocity of 0.
    let limp = Contact {
        material: Material {
            young: 0.,
            ..c.material
        },
        ..c
    };
    let mut cases = vec![
        (user, soft),
        (
            Settings {
                model: ForceModel::Hooke,
                ..base
            },
            limp,
        ),
    ];
    for model in [ForceModel::Flores] {
        for displacement in [Displacement::OneStep, Displacement::MultiStep] {
            cases.push((
                Settings {
                    model,
                    displacement,
                    characteristic_velocity: 0.,
                    ..base
                },
                c,
            ));
        }
    }
    // C++ gives a NaN or infinite force or history for each case; the port rejects them all
    // and keeps the history.
    for (s, contact) in cases {
        let mut h = new_history(2).unwrap();
        contact_forces(
            &Settings {
                model: ForceModel::Hertz,
                ..base
            },
            &moving,
            &[c],
            &mut h,
        )
        .unwrap();
        let before = h.clone();
        assert!(
            contact_forces(&s, &moving, &[contact], &mut h).is_none(),
            "{s:?}"
        );
        assert!(
            body_forces(&s, &moving, &[contact], &mut h).is_none(),
            "{s:?}"
        );
        assert_eq!(h, before);
    }
    // The same coefficients stay valid where C++ computes a finite result.
    let one_step = Settings {
        displacement: Displacement::OneStep,
        ..user
    };
    let mut h = new_history(2).unwrap();
    let (f, _) = contact_forces(&one_step, &moving, &[soft], &mut h).unwrap();
    assert!(f[0].force.x.is_finite());
    let hertz = Settings {
        model: ForceModel::Hertz,
        ..base
    };
    assert!(contact_forces(&hertz, &moving, &[limp], &mut h).is_some());
}

#[test]
fn slip_and_roll_thresholds_switch_friction() {
    // Plain Coulomb friction acts from a tangential speed of min_slip_velocity on.
    let (mut s, mut b, c) = pair(-1e-3, ForceModel::PlainCoulomb);
    let mut h = new_history(2).unwrap();
    b[1].velocity = Vec3::new(1.5e-4, 0., 0.);
    let f = contact_forces(&s, &b, &[c], &mut h).unwrap().0[0];
    assert!(f.force.x > 0.);
    s.min_slip_velocity = 2e-4;
    let f = contact_forces(&s, &b, &[c], &mut h).unwrap().0[0];
    assert_eq!(f.force.x, 0.);
    // Over-damped user coefficients apply rolling resistance at once, from a rolling speed
    // of min_roll_velocity on (here |v_rot| = 0.1 m * 5e-3 rad/s = 5e-4 m/s).
    let (mut s, mut b, c) = pair(-1e-3, ForceModel::Hooke);
    s.use_material_properties = false;
    let rolling = Contact {
        material: Material {
            friction: [0.4, 0.05, 0.],
            user: [2e4, 1e4, 1e3, 5.],
            ..c.material
        },
        ..c
    };
    let plain = Contact {
        material: Material {
            friction: [0.4, 0., 0.],
            ..rolling.material
        },
        ..rolling
    };
    b[1].angular_velocity = Vec3::new(5e-3, 0., 0.);
    let torque = |s: &Settings, c: Contact| {
        contact_forces(s, &b, &[c], &mut new_history(2).unwrap())
            .unwrap()
            .0[0]
            .torque
    };
    assert_ne!(torque(&s, rolling), torque(&s, plain));
    s.min_roll_velocity = 1e-3;
    assert_eq!(torque(&s, rolling), torque(&s, plain));
}

#[test]
fn coulomb_at_rest_with_zero_slip_threshold_has_no_friction() {
    // relvel_t = 0 passes `relvel_t_mag >= 0`; C++ then scales by 0/0 and gives NaN. The
    // limit of tanh(5 v) / v * v_t for v -> 0 is zero tangential force.
    let (mut s, b, c) = pair(-1e-3, ForceModel::PlainCoulomb);
    s.min_slip_velocity = 0.;
    let f = contact_forces(&s, &b, &[c], &mut new_history(2).unwrap())
        .unwrap()
        .0[0];
    assert!(f.force.z.is_finite() && f.force.z < 0.);
    assert_eq!((f.force.x, f.force.y), (0., 0.));
}

#[test]
fn zero_characteristic_velocity_is_valid_unless_flores_divides_by_it() {
    let (base, b, c) = pair(-1e-3, ForceModel::Hertz);
    for model in [
        ForceModel::Hooke,
        ForceModel::Hertz,
        ForceModel::PlainCoulomb,
    ] {
        let s = Settings {
            model,
            characteristic_velocity: 0.,
            ..base
        };
        let f = contact_forces(&s, &b, &[c], &mut new_history(2).unwrap())
            .unwrap()
            .0[0];
        assert!(f.force.z.is_finite(), "{model:?}");
    }
}
