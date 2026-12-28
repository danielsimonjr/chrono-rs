//! ChGenerator and ChMixtureIngredient from
//! src/tests/rust/utils-generators.sh: every body, the random engine, the
//! totals and the text of writeObjectInfo.
use chrono_rs::math::Vec3;
use chrono_rs::physics::contact_material::{
    ContactMaterial, ContactMaterialNsc, ContactMaterialSmc, ContactMethod, SurfaceFriction,
};
use chrono_rs::physics::{Nsc, Smc, System};
use chrono_rs::sampling::{RandomEngine, Sampler};
use chrono_rs::utils::generators::{
    AddBodyCallback, CreateObjectsCallback, GeneratedBody, Generator, MixtureIngredient,
    MixtureType, MAX_INGREDIENTS,
};
use std::cell::RefCell;
use std::ops::Range;
use std::rc::Rc;

/// Largest error relative to max(1, |C++|): 3.29e-16.
const TOLERANCE: f64 = 1e-15;

const KINDS: [MixtureType; 6] = [
    MixtureType::Sphere,
    MixtureType::Ellipsoid,
    MixtureType::Box,
    MixtureType::Cylinder,
    MixtureType::Cone,
    MixtureType::Capsule,
];

/// The numbers of every row, and its text after the case number.
fn rows() -> Vec<(Vec<f64>, String)> {
    include_str!("utils-generators.csv")
        .lines()
        .map(|l| {
            let numbers = l.split(',');
            let text = l.splitn(3, ',').nth(2).unwrap().to_owned();
            (numbers.map(|s| s.parse().unwrap()).collect(), text)
        })
        .collect()
}

fn vec3(r: &[f64]) -> Vec3 {
    Vec3::new(r[0], r[1], r[2])
}

fn method(code: f64) -> ContactMethod {
    [ContactMethod::Nsc, ContactMethod::Smc][code as usize]
}

fn set(m: &mut MixtureIngredient, method: ContactMethod, code: f64, v: &[f64]) -> bool {
    let f = |i: usize| v[i] as f32;
    match code as u8 {
        1 => {
            let friction = SurfaceFriction {
                static_friction: f(0),
                sliding_friction: f(1),
                restitution: f(2),
                ..SurfaceFriction::default()
            };
            m.set_default_material(match method {
                ContactMethod::Nsc => ContactMaterial::Nsc(ContactMaterialNsc {
                    friction,
                    cohesion: f(3),
                    ..ContactMaterialNsc::default()
                }),
                ContactMethod::Smc => ContactMaterial::Smc(ContactMaterialSmc {
                    friction,
                    young_modulus: f(3),
                    poisson_ratio: f(4),
                    constant_adhesion: f(5),
                    ..ContactMaterialSmc::default()
                }),
            })
        }
        2 => m.set_default_density(v[0]),
        3 => m.set_default_size(vec3(v)),
        4 => m.set_distribution_friction(f(0), f(1), f(2), f(3)),
        5 => m.set_distribution_cohesion(f(0), f(1), f(2), f(3)),
        6 => m.set_distribution_young(f(0), f(1), f(2), f(3)),
        7 => m.set_distribution_poisson(f(0), f(1), f(2), f(3)),
        8 => m.set_distribution_restitution(f(0), f(1), f(2), f(3)),
        9 => m.set_distribution_density(v[0], v[1], v[2], v[3]),
        _ => m.set_distribution_size(v[0], v[1], vec3(&v[2..]), vec3(&v[5..])),
    }
}

/// The columns 3 to 25 of a body row, without the callback count.
fn record(b: &GeneratedBody) -> Vec<f64> {
    let i = b.body.inertia.matrix();
    let (friction, rest) = match b.material {
        ContactMaterial::Nsc(m) => (m.friction, [m.cohesion, 0., 0.]),
        ContactMaterial::Smc(m) => {
            let rest = [m.constant_adhesion, m.young_modulus, m.poisson_ratio];
            (m.friction, rest)
        }
    };
    let p = b.body.frame.position;
    let mut v = vec![f64::from(b.tag), f64::from(b.kind as u8), b.density];
    v.extend([b.size.x, b.size.y, b.size.z, b.body.mass]);
    v.extend([i[0][0], i[1][1], i[2][2], p.x, p.y, p.z]);
    v.extend([b.velocity.x, b.velocity.y, b.velocity.z]);
    let shared = [
        friction.static_friction,
        friction.sliding_friction,
        friction.restitution,
    ];
    v.extend(shared.into_iter().chain(rest).map(f64::from));
    let shapes = b.body.shapes.collision.shape_instances();
    assert_eq!((shapes.len(), b.body.shapes.visuals.len()), (1, 1));
    if b.kind == MixtureType::Cone {
        let offset = Vec3::new(0., 0., b.size.z / 4.);
        assert_eq!(shapes[0].frame.position, offset);
        assert_eq!(b.body.shapes.visuals[0].frame.position, offset);
    }
    v.push(f64::from(shapes[0].shape.kind() as i32));
    v
}

fn create(
    g: &mut Generator,
    system: Option<&mut System>,
    engine: &mut RandomEngine,
    r: &[f64],
    sampler: Option<&mut Sampler>,
) -> Option<Range<usize>> {
    let (pos, size, vel) = (vec3(&r[9..]), vec3(&r[12..]), vec3(&r[15..]));
    let (radius, half) = (r[12] as f32, r[13] as f32);
    let Some(s) = sampler else {
        return g.create_objects_box_grid(system, engine, vec3(&r[5..]), pos, size, vel);
    };
    match r[3] as u8 {
        0 => g.create_objects_box(system, engine, s, pos, size, vel),
        1 => g.create_objects_sphere(system, engine, s, pos, radius, vel),
        2 => g.create_objects_cylinder_x(system, engine, s, pos, radius, half, vel),
        3 => g.create_objects_cylinder_y(system, engine, s, pos, radius, half, vel),
        _ => g.create_objects_cylinder_z(system, engine, s, pos, radius, half, vel),
    }
}

#[test]
fn generator_makes_the_bodies_of_chrono() {
    let all = rows();
    let (mut bodies, mut calls, mut largest) = (0, 0, 0f64);
    let mut close = |a: &[f64], e: &[f64], what: &str| {
        assert_eq!(a.len(), e.len(), "{what}");
        for (i, (a, e)) in a.iter().zip(e).enumerate() {
            let error = (a - e).abs() / e.abs().max(1.);
            assert!(error <= TOLERANCE, "{what} column {i}: {a} {e}");
            largest = largest.max(error);
        }
    };
    for head in all.iter().filter(|r| r.0[0] == 0.) {
        let (id, compiled) = (head.0[1], head.0[3] == 1.);
        let rows: Vec<_> = all.iter().filter(|r| r.0[1] == id && r.0[0] > 0.).collect();
        let kind = |k: f64| rows.iter().filter(move |r| r.0[0] == k).map(|r| &r.0);
        for quirks in [true, false] {
            let method = method(head.0[2]);
            let mut g = Generator::new(method);
            g.set_compiled_quirks(quirks);
            g.set_start_tag(head.0[4] as i32);
            let seen: Vec<_> = kind(1.)
                .map(|_| Rc::new(RefCell::new(Vec::new())))
                .collect();
            for r in kind(1.) {
                let list = seen[r[2] as usize].clone();
                let m = g
                    .add_mixture_ingredient(KINDS[r[3] as usize], r[4])
                    .unwrap();
                assert_eq!((m.kind(), m.ratio()), (KINDS[r[3] as usize], r[4]));
                let note: AddBodyCallback = Box::new(move |b| list.borrow_mut().push(b.tag));
                m.register_add_body_callback(Some(note));
            }
            for r in kind(2.) {
                let m = &mut g.mixture_mut()[r[2] as usize];
                assert!(set(m, method, r[3], &r[4..]), "{r:?}");
            }
            let mut previous = 0;
            for (r, after) in kind(3.).zip(kind(4.)) {
                let x = r[9];
                g.register_create_objects_callback((r[8] == 1.).then(|| {
                    let refuse: CreateObjectsCallback = Box::new(move |points, flags| {
                        for (p, flag) in points.iter().zip(flags) {
                            *flag = *flag && p.x <= x;
                        }
                    });
                    refuse
                }));
                let mut sampler = match r[4] as u8 {
                    0 => Sampler::grid(vec3(&r[5..])),
                    1 => Sampler::hcp(r[5]),
                    2 => Sampler::poisson_disk(r[5], Sampler::POINTS_PER_ITERATION),
                    _ => None,
                };
                if let Some(s) = &mut sampler {
                    s.set_compiled_quirks(quirks);
                }
                let mut engine = RandomEngine::new(r[2] as u32);
                let made = create(&mut g, None, &mut engine, r, sampler.as_mut()).unwrap();
                calls += 1;
                assert_eq!(made.start, previous);
                previous = made.end;
                if compiled && !quirks {
                    // 8 x 5 x 4 points with the spacing of each axis, and a
                    // count of bodies without the refused points.
                    let expected = if id == 8. { 160. } else { after[4] };
                    assert_eq!(g.bodies().len() as f64, expected);
                    assert_eq!(g.total_num_bodies(), g.bodies().len());
                    continue;
                }
                assert_eq!(f64::from(engine.state()), after[2]);
                if quirks {
                    let separation = sampler.as_ref().map_or(0., Sampler::separation);
                    close(&[separation], &after[3..4], "separation");
                }
                let count = [g.bodies().len(), g.total_num_bodies()].map(|n| n as f64);
                assert_eq!(count, after[4..6]);
                close(&[g.total_mass(), g.total_volume()], &after[6..], "totals");
            }
            if compiled && !quirks {
                continue;
            }
            for (b, r) in g.bodies().iter().zip(kind(5.)) {
                let last = r.len() - 1;
                close(&record(b), &r[3..last], &format!("case {id} body {}", r[2]));
                let callbacks = seen.get(b.ingredient).map_or(0, |list| {
                    1 + list.borrow().iter().position(|&t| t == b.tag).unwrap()
                });
                assert_eq!(callbacks as f64, r[last]);
                bodies += 1;
            }
            assert_eq!(g.bodies().len(), kind(5.).count());
            let info = g.object_info(None).unwrap();
            let lines: Vec<_> = rows.iter().filter(|r| r.0[0] == 6.).map(|r| &r.1).collect();
            assert_eq!(info.lines().count(), lines.len());
            // C++ wrote the first line after it moved the body.
            for (a, e) in info.lines().zip(lines).skip(1) {
                assert_eq!(a, format!("{e},"));
            }
        }
    }
    println!("{calls} calls, {bodies} bodies, largest error {largest:e}");
    assert_eq!(calls, 26);
    assert!(bodies > 2900, "{bodies}");
}

#[test]
fn bodies_enter_the_system() {
    let all = rows();
    let nsc = || {
        let mut s = System::new(Vec3::ZERO);
        assert!(s.set_nsc(Some(Nsc::default())));
        s
    };
    let mut system = nsc();
    system.add_body(chrono_rs::physics::Body::new(1., Vec3::ZERO).unwrap());
    // Case 3: boxes and capsules with distributions of everything.
    let rows: Vec<_> = all.iter().filter(|r| r.0[1] == 3.).collect();
    let mut g = Generator::new(ContactMethod::Nsc);
    for r in rows.iter().map(|r| &r.0) {
        match r[0] as u8 {
            1 => assert!(g
                .add_mixture_ingredient(KINDS[r[3] as usize], r[4])
                .is_some()),
            2 => {
                let m = &mut g.mixture_mut()[r[2] as usize];
                assert!(set(m, ContactMethod::Nsc, r[3], &r[4..]));
            }
            _ => (),
        }
    }
    let call = &rows.iter().find(|r| r.0[0] == 3.).unwrap().0;
    let start = RandomEngine::new(5);
    let mut engine = start;
    let mut sampler = Sampler::poisson_disk(call[5], 30).unwrap();
    // The cohesion force needs the step of the system.
    let refused = create(
        &mut g,
        Some(&mut system),
        &mut engine,
        call,
        Some(&mut sampler),
    );
    assert_eq!((refused, engine), (None, start));
    assert_eq!((system.bodies().len(), g.bodies().len()), (1, 0));
    assert!(!g.set_cohesion_step(0.));
    assert!(g.set_cohesion_step(0.01));
    let made = create(
        &mut g,
        Some(&mut system),
        &mut engine,
        call,
        Some(&mut sampler),
    );
    assert_eq!(made, Some(0..42));
    assert_eq!(system.bodies().len(), 43);
    for (i, b) in g.bodies().iter().enumerate() {
        assert_eq!(b.id, Some(i + 1));
        let body = system.body(i + 1).unwrap();
        let ContactMaterial::Nsc(m) = b.material else {
            panic!()
        };
        assert_eq!((body.tag(), body.mass()), (b.tag, b.body.mass));
        assert_eq!(body.position, b.body.frame.position);
        assert_eq!(body.inertia.y, b.body.inertia.matrix()[1][1]);
        assert_eq!(body.cohesion_impulse, f64::from(m.cohesion) * 0.01);
        assert_eq!(
            body.material.friction,
            Some(f64::from(m.friction.sliding_friction))
        );
        match b.kind {
            MixtureType::Box => assert_eq!(body.cuboid.unwrap().lengths(), b.size * 2.),
            _ => {
                let c = body.capsule.unwrap();
                assert_eq!((c.radius(), c.height()), (b.size.x, b.size.z));
            }
        }
    }
    // The file has the present positions.
    system.body_mut(1).unwrap().position = Vec3::new(1., 2., 3.);
    let info = g.object_info(Some(&system)).unwrap();
    let expected = rows.iter().find(|r| r.0[0] == 6.).unwrap();
    assert_eq!(
        info.lines().next(),
        Some(format!("{},", expected.1).as_str())
    );

    // SMC spheres and cylinders with adhesion, and shapes that a system does not hold.
    let mut system = System::new(Vec3::ZERO);
    assert!(system.set_smc(Some(Smc::default())));
    let mut sampler = Sampler::hcp(0.5).unwrap();
    for (kind, held) in [
        (MixtureType::Sphere, true),
        (MixtureType::Cylinder, true),
        (MixtureType::Cone, false),
        (MixtureType::Ellipsoid, false),
    ] {
        let mut g = Generator::new(ContactMethod::Smc);
        let m = g.add_mixture_ingredient(kind, 1.).unwrap();
        assert!(m.set_default_size(Vec3::new(0.1, 0.2, 0.3)));
        assert!(m.set_distribution_cohesion(5., 1., 4., 6.));
        assert!(m.set_distribution_young(1e6, 1e5, 9e5, 2e6));
        let before = system.bodies().len();
        let mut run = |s: Option<&mut System>| {
            let half = Vec3::new(1., 1., 1.);
            let vel = Vec3::ZERO;
            g.create_objects_box(s, &mut engine, &mut sampler, Vec3::ZERO, half, vel)
        };
        assert_eq!(run(Some(&mut system)).is_some(), held);
        assert!(run(None).is_some());
        assert_eq!(system.bodies().len() > before, held);
        if held {
            let (b, r) = (&system.bodies()[before], &g.bodies()[0]);
            let ContactMaterial::Smc(m) = r.material else {
                panic!()
            };
            assert_eq!(b.smc_material.adhesion, f64::from(m.constant_adhesion));
            assert_eq!(b.hertz_material.young, f64::from(m.young_modulus));
        }
    }
    // A generator of the other contact method.
    let mut g = Generator::new(ContactMethod::Nsc);
    let (zero, one) = (Vec3::ZERO, Vec3::new(1., 1., 1.));
    let mut run = |s| g.create_objects_box_grid(s, &mut engine, one, zero, one, zero);
    assert!(run(Some(&mut system)).is_none());
    assert_eq!(run(Some(&mut nsc())), Some(0..27));
}

#[test]
fn rejected_input_changes_nothing() {
    // The unit sphere of an empty mixture does not stay after a refusal.
    let mut g = Generator::new(ContactMethod::Smc);
    let (one, bad) = (Vec3::new(1., 1., 1.), Vec3::new(f64::NAN, 0., 0.));
    let mut engine = RandomEngine::new(4);
    let mut run = |vel| g.create_objects_box_grid(None, &mut engine, one, Vec3::ZERO, one, vel);
    assert_eq!(run(bad), None);
    assert!(g.mixture_mut().is_empty());

    for ratio in [0., -1., f64::NAN, f64::INFINITY] {
        assert!(g.add_mixture_ingredient(MixtureType::Box, ratio).is_none());
    }
    let m = g.add_mixture_ingredient(MixtureType::Box, 1.).unwrap();
    assert!(!m.set_default_density(0.));
    assert!(!m.set_default_size(Vec3::new(1., 0., 1.)));
    assert!(!m.set_default_size(Vec3::new(1., f64::NAN, 1.)));
    assert!(!m.set_default_material(ContactMaterial::default_material(ContactMethod::Nsc)));
    assert!(!m.set_distribution_friction(0.5, 0., 0.1, 0.9));
    assert!(!m.set_distribution_friction(0.5, 0.1, -0.1, 0.9));
    assert!(!m.set_distribution_cohesion(0.5, 0.1, 0.9, 0.1));
    assert!(!m.set_distribution_young(1e6, 1., 0., 2e6));
    assert!(!m.set_distribution_poisson(0.3, 0.1, 0.2, 0.5));
    assert!(!m.set_distribution_restitution(0.3, 0.1, 0.2, 1.5));
    assert!(!m.set_distribution_density(1., 1., 0., 2.));
    let one = Vec3::new(1., 1., 1.);
    assert!(!m.set_distribution_size(1., 1., one, Vec3::new(2., 0.5, 2.)));
    assert!(!m.set_distribution_size(1., 1., Vec3::ZERO, one));
    // No value of the distribution lies in the range: the first bodies are
    // made in vain.
    assert!(m.set_distribution_density(1000., 1., 2000., 2001.));
    let mut engine = RandomEngine::new(4);
    let mut sampler = Sampler::poisson_disk(0.5, 30).unwrap();
    let made = g.create_objects_box(None, &mut engine, &mut sampler, Vec3::ZERO, one, one);
    assert!(made.is_none() && g.bodies().is_empty());
    assert_eq!((engine, sampler.separation()), (RandomEngine::new(4), 0.5));
    assert_eq!((g.total_mass(), g.total_num_bodies()), (0., 0));
    assert!(g.mixture_mut()[0].set_default_density(2.));
    let bad = Vec3::new(f64::NAN, 0., 0.);
    for (pos, vel) in [(bad, one), (one, bad)] {
        assert!(g
            .create_objects_box(None, &mut engine, &mut sampler, pos, one, vel)
            .is_none());
    }
    // One draw in 36000 lies in the range: enough for 8 bodies, too few for
    // 1000 of them.
    let mut rare = Generator::new(ContactMethod::Nsc);
    let m = rare.add_mixture_ingredient(MixtureType::Box, 1.).unwrap();
    assert!(m.set_distribution_density(1000., 100., 1390., 1410.));
    let mut run = |engine: &mut RandomEngine, half| {
        let half = Vec3::new(half, half, half);
        rare.create_objects_box_grid(None, engine, one, Vec3::ZERO, half, one)
    };
    assert_eq!(run(&mut engine, 4.5), None);
    assert_eq!(engine, RandomEngine::new(4));
    assert_eq!(run(&mut engine, 0.5), Some(0..8));
    engine = RandomEngine::new(4);
    // The separation rises to the diagonal of the box and stays there.
    let made = g.create_objects_box(None, &mut engine, &mut sampler, Vec3::ZERO, one, one);
    assert!(made.is_some());
    assert!((sampler.separation() - 2. * 3f64.sqrt()).abs() < 1e-15);
    while g.add_mixture_ingredient(MixtureType::Box, 1.).is_some() {}
    assert_eq!(g.mixture_mut().len(), MAX_INGREDIENTS);
}
