//! Replay of src/tests/rust/system-items.sh: the items of a System as one list (ChAssembly and ChSystem GetLinks, Search,
//! AddBatch, Remove, ShowHierarchy), its hooks (CustomEndOfStep, CustomCollisionCallback) and its update flag.
use chrono_rs::{
    fea::step::Mesh,
    geometry::Contact,
    joints::Joint,
    loads::Modulation,
    math::Vec3,
    multicore_contact::contacts::AddContactCallback,
    physics::{
        contact_material::{ContactMaterial, ContactMaterialNsc, ContactMethod},
        Body, Composite, EndOfStepCallback, Error, ExternalOde, Force, Hit, Item, LinearOde,
        Marker, MotionType, NewItem, System, MAX_BATCH, MAX_COLLISION_CALLBACKS,
    },
    shaft::Shaft,
    timestepper::{ExplicitMethod, ExplicitStepper},
};
use std::sync::{
    atomic::{AtomicUsize, Ordering},
    Arc,
};

/// The bound for the time, the states of the external item and the height of the body: one rounding. Measured: 0.
const TOL: f64 = 2.3e-16;
const DT: f64 = 1. / 1024.;

fn ball(z: f64, name: &str) -> Body {
    let radius: f64 = 0.5;
    let mass = 1000. * 4. / 3. * std::f64::consts::PI * radius.powi(3);
    let mut body = Body::new(mass, Vec3::new(0., 0., z)).unwrap();
    body.radius = radius;
    assert!(body.set_name(name));
    body
}

// y0' = c sin 2t - y0, y1' = -c sin 2t - y1
fn ode(c: f64) -> NewItem {
    let a = [-1., 0., 0., -1.];
    let model = LinearOde::new(&a, &[0.; 2], &[c, -c], 2., &[1., c], (false, false)).unwrap();
    NewItem::Ode(ExternalOde::new(Box::new(model)).unwrap())
}

fn extra() -> Hit {
    Hit {
        a: 0,
        b: 1,
        contact: Contact {
            normal: Vec3::Z,
            point_a: Vec3::ZERO,
            point_b: Vec3::new(0., 0., 0.01),
            depth: 0.01,
            effective_radius: 0.,
        },
    }
}

struct Replay {
    world: System,
    links: Vec<Item>,
    ends: Arc<AtomicUsize>,
    rows: std::vec::IntoIter<Vec<f64>>,
    samples: usize,
    worst: f64,
}

impl Replay {
    fn new() -> Self {
        let mut world = System::new(Vec3::new(0., 0., -10.));
        let ends = Arc::new(AtomicUsize::new(0));
        let count = ends.clone();
        world.set_end_of_step_callback(Some(Arc::new(move |_| {
            count.fetch_add(1, Ordering::Relaxed);
        })));
        let rows = include_str!("system-items.csv").lines();
        let rows: Vec<Vec<f64>> = rows
            .map(|l| l.split(',').map(|x| x.parse().unwrap()).collect())
            .collect();
        assert_eq!(rows.len(), 17);
        assert!(rows.iter().all(|r| r.len() == 46));
        Self {
            world,
            links: Vec::new(),
            ends,
            rows: rows.into_iter(),
            samples: 0,
            worst: 0.,
        }
    }

    fn step(&mut self, count: usize) {
        for _ in 0..count {
            self.world.step(DT).unwrap();
        }
    }

    fn check(&mut self) {
        let w = &mut self.world;
        let (before, updated) = (w.body_list().len(), w.is_updated());
        w.flush_batch().unwrap();
        let (links, others) = (w.links(), w.other_items());
        let mut got = vec![
            before,
            w.body_list().len(),
            w.shaft_ids().len(),
            links.len(),
            w.active_link_count(),
            others.len(),
            others.len(),
            usize::from(updated),
            w.compute_collisions().unwrap(),
            self.ends.load(Ordering::Relaxed),
        ]
        .into_iter()
        .map(|n| n as f64)
        .collect::<Vec<_>>();
        let place = |item: Option<Item>| -> f64 {
            let Some(item) = item else {
                return -1.;
            };
            let find = |list: Vec<Item>, kind: usize| {
                list.iter().position(|&i| i == item).map(|i| 100 * kind + i)
            };
            let shafts = w.shaft_ids().into_iter().map(Item::Shaft).collect();
            let bodies = w.body_list().into_iter().map(Item::Body).collect();
            let found = find(bodies, 0)
                .or_else(|| find(shafts, 1))
                .or_else(|| find(links.clone(), 2))
                .or_else(|| find(others.clone(), 3));
            found.unwrap() as f64
        };
        for name in ["a", "b", "c", "d", "e", "f", "g"] {
            got.push(place(w.search(name)));
            got.push(place(w.search_link(name)));
            got.push(place(w.search_other_item(name)));
        }
        for i in 0..4 {
            let order = links.get(i).map(|l| self.links.iter().position(|k| k == l));
            got.push(order.map_or(-1., |i| i.unwrap() as f64));
        }
        let text = w.show_hierarchy(1);
        for word in [
            "\n    BODY: ",
            "\n      MARKER: ",
            "\n      FORCE: ",
            "\n    SHAFT: ",
            "\n    LINK: ",
            "\n    PHYSICS ITEM: ",
        ] {
            got.push(text.matches(word).count() as f64);
        }
        let mut row = self.rows.next().unwrap();
        // The compiled ChLinkLock adds a marker to each of its bodies (event 3), which stay when it is removed; a joint
        // of this system holds its own frames.
        row[38] -= match row[0] {
            0. ..3. => 0.,
            3. ..16. => 2.,
            _ => 1.,
        };
        assert_eq!(got, row[2..43], "event {}", row[0]);
        let state = match others.last() {
            Some(&Item::External(i)) => w.external_ode(i).unwrap().states().to_vec(),
            _ => vec![0.; 2],
        };
        let height = w
            .body_list()
            .get(1)
            .map_or(0., |&i| w.body(i).unwrap().position.z);
        let reals = [w.time(), state[0], state[1], height];
        for (got, want) in reals.into_iter().zip([row[1], row[43], row[44], row[45]]) {
            let error = (got - want).abs() / want.abs().max(1.);
            assert!(error <= TOL, "event {}: {got} vs {want}", row[0]);
            self.worst = self.worst.max(error);
        }
        self.samples += 45;
    }
}

#[test]
fn edits_match_chsystem() {
    let mut r = Replay::new();
    r.check();
    let mut ground = ball(0., "a");
    ground.fixed = true;
    assert_eq!(
        r.world.add(NewItem::Body(Box::new(ground))),
        Some(Item::Body(0))
    );
    assert!(r.world.add_batch(NewItem::Body(Box::new(ball(3., "b")))));
    assert_eq!(r.world.batch_len(), 1);
    r.check();
    let shaft = Shaft::default();
    assert!(r.world.add_batch(NewItem::Shaft(shaft)));
    assert_eq!(r.world.flush_batch().unwrap(), [Item::Shaft(0)]);
    assert!(r.world.set_item_name(Item::Shaft(0), "c"));
    r.check();
    r.world.add_spring(0, 1, 3., 50., 0.).unwrap();
    let bodies = [ball(0., "a"), ball(3., "b")];
    let slide = Joint::prismatic(1, 0, Vec3::ZERO, Vec3::Z, &bodies).unwrap();
    assert_eq!(
        r.world.add(NewItem::Joint(Box::new(slide))),
        Some(Item::Joint(0))
    );
    r.world.add_torsion(0, 1, Vec3::Z, 1., 0., 0.).unwrap();
    r.links = vec![Item::Spring(0), Item::Joint(0), Item::Torsion(0)];
    assert_eq!(r.world.links(), r.links);
    assert_eq!(r.world.item_name(Item::Spring(0)), None);
    for (item, name) in r.links.clone().into_iter().zip(["d", "e", "e"]) {
        assert!(r.world.set_item_name(item, name));
        assert_eq!(r.world.item_name(item).unwrap(), name);
    }
    r.check();
    r.step(1);
    r.check();
    let first = r.world.add(ode(0.5)).unwrap();
    assert!(r.world.set_item_name(first, "b"));
    r.check();
    // The next step adds it.
    assert!(r.world.add_batch(ode(0.25)));
    r.world.add_marker(1, Marker::new()).unwrap();
    r.world.add_force(1, Force::new()).unwrap();
    r.step(16);
    assert_eq!((r.world.batch_len(), r.world.other_items().len()), (0, 2));
    assert!(r.world.set_item_name(Item::External(1), "f"));
    r.check();
    r.world.force_update();
    r.check();
    let callback = Arc::new(|_: &System| vec![extra()]);
    let handle = r
        .world
        .register_custom_collision_callback(callback)
        .unwrap();
    r.step(1);
    r.check();
    assert!(r.world.unregister_custom_collision_callback(handle));
    assert!(!r.world.unregister_custom_collision_callback(handle));
    r.step(1);
    r.check();
    assert!(r.world.remove(first));
    assert!(!r.world.contains(first) && !r.world.remove(first));
    assert!(!r.world.remove_external(0) && !r.world.remove_external(2));
    assert!(r.world.external_ode(0).is_none() && r.world.external_ode(1).is_some());
    assert_eq!(r.world.external_ids(), [1]);
    r.check();
    r.step(8);
    r.check();
    assert!(r.world.remove(Item::Joint(0)));
    r.check();
    r.world.body_mut(1).unwrap().position = Vec3::new(0., 0., 0.96875);
    r.check();
    assert!(r.world.update(2.5));
    r.check();
    assert_eq!(r.world.remove_all_external(), 1);
    assert!(r.world.remove(Item::Shaft(0)));
    r.check();
    assert!(r.world.remove_all_links());
    assert!(r.world.remove(Item::Body(1)));
    r.check();
    assert!(r.rows.next().is_none());
    println!("{} samples, largest error {:e}", r.samples, r.worst);
}

#[test]
fn refused_items_leave_the_system_unchanged() {
    let mut w = System::new(Vec3::ZERO);
    let joint = |a, b| Joint::DistanceAt {
        a,
        b,
        local_a: Vec3::ZERO,
        local_b: Vec3::ZERO,
        length: 1.,
        mode: chrono_rs::joints::Mode::Rod,
    };
    assert!(w.add(NewItem::Joint(Box::new(joint(0, 1)))).is_none() && w.links().is_empty());
    let mut bad = ball(0., "bad");
    bad.position.x = f64::NAN;
    assert!(w.add(NewItem::Body(Box::new(bad))).is_none() && w.body_list().is_empty());
    // The items before a refused one are added, it comes back, and those after it wait.
    for item in [
        NewItem::Body(Box::new(ball(0., "a"))),
        NewItem::Joint(Box::new(joint(0, 9))),
        NewItem::Body(Box::new(ball(1., "b"))),
        NewItem::Joint(Box::new(joint(0, 1))),
    ] {
        assert!(w.add_batch(item));
    }
    assert!(matches!(*w.flush_batch().unwrap_err(), NewItem::Joint(_)));
    assert_eq!((w.body_list().len(), w.batch_len()), (1, 2));
    assert_eq!(w.flush_batch().unwrap(), [Item::Body(1), Item::Joint(0)]);
    // A step fails on a refused item and keeps it.
    assert!(w.add_batch(NewItem::Joint(Box::new(joint(0, 9)))));
    assert_eq!(w.step(DT), Err(Error::InvalidBody));
    assert_eq!((w.batch_len(), w.links().len(), w.time()), (1, 1, 0.));
    assert!(w.flush_batch().is_err() && w.batch_len() == 0);
    for item in [
        Item::Body(2),
        Item::Shaft(0),
        Item::Joint(1),
        Item::Spring(0),
        Item::Torsion(0),
        Item::Mesh(0),
        Item::External(0),
    ] {
        assert!(!w.contains(item) && !w.remove(item) && !w.set_item_name(item, "x"));
        assert!(w.item_name(item).is_none());
    }
    assert!(!w.set_item_name(Item::Joint(0), &"x".repeat(4097)));
    assert_eq!(w.item_name(Item::Joint(0)), None);
    assert!(!w.update(f64::NAN) && w.time() == 0.);
    for _ in 0..MAX_BATCH {
        assert!(w.add_batch(NewItem::Shaft(Shaft::default())));
    }
    assert!(!w.add_batch(NewItem::Shaft(Shaft::default())));
    let none = Arc::new(|_: &System| Vec::new());
    for _ in 0..MAX_COLLISION_CALLBACKS {
        assert!(w.register_custom_collision_callback(none.clone()).is_some());
    }
    assert!(w.register_custom_collision_callback(none).is_none());
}

#[test]
fn callbacks_see_the_system_of_their_step() {
    let mut w = System::new(Vec3::ZERO);
    w.add_body(ball(0., "a"));
    w.add_body(ball(3., "b"));
    // A penetrating contact of the callback pushes the bodies apart, as the same pending contact does.
    let mut hit = extra();
    hit.contact.depth = -0.01;
    let mut pending = w.clone();
    let seen = Arc::new(AtomicUsize::new(0));
    let times = seen.clone();
    w.set_end_of_step_callback(Some(Arc::new(move |s: &mut System| {
        assert_eq!(
            s.time(),
            DT * (times.fetch_add(1, Ordering::Relaxed) + 1) as f64
        );
        // The callback can change the system, and a step inside it does not call it again.
        s.body_mut(0).unwrap().set_tag(7);
        assert!(s.is_updated());
    })));
    w.register_custom_collision_callback(Arc::new(move |s: &System| {
        assert_eq!(s.body(1).unwrap().position.z, 3.);
        vec![hit]
    }))
    .unwrap();
    assert_eq!(w.compute_collisions().unwrap(), 1);
    assert_eq!(w.body(1).unwrap().position.z, 3.);
    w.step(DT).unwrap();
    assert!(pending.set_custom_contacts(&[hit]));
    pending.step(DT).unwrap();
    assert!(w.body(1).unwrap().velocity.z > 0.);
    assert_eq!(
        w.body(1).unwrap().velocity,
        pending.body(1).unwrap().velocity
    );
    assert_eq!(
        (w.body(0).unwrap().tag(), seen.load(Ordering::Relaxed)),
        (7, 1)
    );
    // A contact that the system refuses fails the step, which keeps the state and calls no hook.
    let mut bad = System::new(Vec3::ZERO);
    bad.add_body(ball(0., "a"));
    bad.register_custom_collision_callback(Arc::new(|_: &System| vec![extra()]))
        .unwrap();
    bad.set_end_of_step_callback(Some(Arc::new(|_: &mut System| panic!())));
    assert_eq!(bad.step(DT), Err(Error::InvalidBody));
    assert_eq!((bad.time(), bad.custom_contacts().len()), (0., 0));
    // An explicit step solves no contacts: it runs the hooks and refuses a contact of the callback.
    let mut free = System::new(Vec3::ZERO);
    for z in [0., 3.] {
        let mut body = ball(z, "");
        body.radius = 0.;
        free.add_body(body);
    }
    assert!(!free.is_updated());
    let stepper = ExplicitStepper {
        method: ExplicitMethod::EulerII,
        penalty: None,
    };
    free.step_explicit(DT, stepper).unwrap();
    assert!(free.is_updated());
    free.register_custom_collision_callback(Arc::new(|_: &System| vec![extra()]))
        .unwrap();
    assert!(free.step_explicit(DT, stepper).is_err() && free.time() == DT);
    assert!(free.custom_contacts().is_empty());
}

/// The contacts of a custom collision callback join those of `add_contact`, which keep their own materials, and the callback
/// of `register_add_contact_callback` sees them. The replay of core_contact_objects holds the step with `add_contact` alone
/// against the compiled containers; here the same contacts give the same bits.
#[test]
fn collision_callbacks_keep_the_added_contacts() {
    let hit = |x: f64| {
        let mut hit = extra();
        hit.contact.depth = -0.01;
        hit.contact.point_a = Vec3::new(x, 0., 0.5);
        hit.contact.point_b = Vec3::new(x, 0., 0.49);
        hit
    };
    let mut material = ContactMaterialNsc::default();
    material.friction.sliding_friction = 0.05;
    material.friction.static_friction = 0.05;
    let own = Some([ContactMaterial::Nsc(material); 2]);
    let world = || {
        let mut w = System::create(ContactMethod::Nsc);
        w.add_body(ball(0., "a"));
        let mut top = ball(3., "b");
        top.velocity = Vec3::new(2., 0., -1.);
        w.add_body(top);
        let seen = Arc::new(AtomicUsize::new(0));
        let count = seen.clone();
        w.register_add_contact_callback(Some(AddContactCallback::new(
            move |hit: &Hit, m: &mut Composite| {
                assert_eq!(hit.contact.point_a.x, 0.25);
                count.fetch_add(1, Ordering::Relaxed);
                if let Composite::Nsc(m) = m {
                    m.static_friction = 0.125;
                    m.sliding_friction = 0.125;
                }
            },
        )));
        (w, seen)
    };
    let state = |w: &System| {
        let b = w.bodies();
        [
            b[0].velocity,
            b[1].velocity,
            b[0].angular_velocity,
            b[1].angular_velocity,
        ]
    };
    let (mut added, _) = world();
    assert!(added.add_contact(hit(0.), own) && added.add_contact(hit(0.25), None));
    let candidates = added.contact_candidates().unwrap();
    added.step(DT).unwrap();

    let (mut called, seen) = world();
    assert!(called.add_contact(hit(0.), own));
    called
        .register_custom_collision_callback(Arc::new(move |_: &System| vec![hit(0.25)]))
        .unwrap();
    assert_eq!(called.contact_candidates().unwrap(), candidates);
    assert_eq!(called.compute_collisions(), Ok(2));
    // A failed step leaves the added contact and its materials for the next one.
    let refused = called
        .register_custom_collision_callback(Arc::new(|_: &System| vec![Hit { b: 7, ..extra() }]))
        .unwrap();
    assert!(called.step(DT).is_err());
    assert!(called.unregister_custom_collision_callback(refused));
    assert_eq!(called.custom_contacts(), [hit(0.)]);
    called.step(DT).unwrap();
    assert_eq!(state(&called), state(&added));
    assert_eq!(seen.load(Ordering::Relaxed), 1);
    assert!(called.custom_contacts().is_empty());

    // The materials matter in this scene.
    let (mut plain, _) = world();
    plain.register_add_contact_callback(None);
    assert!(plain.add_contact(hit(0.), None) && plain.add_contact(hit(0.25), None));
    plain.step(DT).unwrap();
    assert_ne!(state(&plain), state(&added));
}

/// A callback of the end of a step that takes itself out runs once, and one that sets another hands over to it.
#[test]
fn an_end_of_step_callback_can_remove_itself() {
    let mut w = System::new(Vec3::ZERO);
    let (first, second) = (Arc::new(AtomicUsize::new(0)), Arc::new(AtomicUsize::new(0)));
    let counts = || {
        (
            first.load(Ordering::Relaxed),
            second.load(Ordering::Relaxed),
        )
    };
    let count = first.clone();
    let once: EndOfStepCallback = Arc::new(move |s: &mut System| {
        count.fetch_add(1, Ordering::Relaxed);
        s.set_end_of_step_callback(None);
    });
    w.set_end_of_step_callback(Some(once.clone()));
    for _ in 0..3 {
        w.step(DT).unwrap();
    }
    assert_eq!(counts(), (1, 0));
    let count = second.clone();
    w.set_end_of_step_callback(Some(Arc::new(move |s: &mut System| {
        count.fetch_add(1, Ordering::Relaxed);
        s.set_end_of_step_callback(Some(once.clone()));
    })));
    for _ in 0..3 {
        w.step(DT).unwrap();
    }
    assert_eq!(counts(), (2, 1));
}

/// Every removal of an item leaves the system out of date, also when an item of the same kind takes its place
/// (ChAssembly.cpp:146-415 clears `is_updated` in each Add and Remove function).
#[test]
fn an_exchanged_item_leaves_the_system_out_of_date() {
    let mut w = System::new(Vec3::ZERO);
    let mesh = || NewItem::Mesh(Box::new(Mesh::new_mixed([0.; 3]).unwrap()));
    for new in
        [&|| NewItem::Shaft(Shaft::default()), &mesh, &|| ode(0.5)] as [&dyn Fn() -> NewItem; 3]
    {
        let old = w.add(new()).unwrap();
        w.step(DT).unwrap();
        assert!(w.is_updated());
        assert!(w.remove(old));
        assert!(!w.is_updated(), "{old:?} removed");
        w.add(new()).unwrap();
        assert!(!w.is_updated(), "{old:?} exchanged");
        w.step(DT).unwrap();
        assert!(w.is_updated());
    }
    assert_eq!((w.remove_all_shafts(), w.remove_all_meshes()), (1, 1));
    w.add(NewItem::Shaft(Shaft::default())).unwrap();
    w.add(mesh()).unwrap();
    assert!(!w.is_updated());
}

/// `update` evaluates the laws of the markers and forces at the new time, and a refused one leaves the time.
#[test]
fn an_update_moves_the_markers_and_forces() {
    let mut w = System::new(Vec3::ZERO);
    w.add_body(ball(1., "a"));
    let ramp = Modulation::Ramp {
        intercept: 0.5,
        slope: 2.,
    };
    let mut marker = Marker::new();
    marker.set_motion_type(MotionType::Functions);
    assert!(marker.set_motion_law(0, ramp));
    let marker = w.add_marker(0, marker).unwrap();
    let mut force = Force::new();
    assert!(force.set_law(3, ramp));
    let force = w.add_force(0, force).unwrap();
    assert!(w.update(1.5));
    assert_eq!(w.time(), 1.5);
    let place = w.marker(marker).unwrap().abs_frame().frame.position;
    assert_eq!(place, Vec3::new(3.5, 0., 1.));
    assert_eq!(w.force(force).unwrap().state().total_abs, Vec3::X * 3.5);
}

/// `remove` takes out an item of every kind of link.
#[test]
fn a_torsion_link_leaves_the_links() {
    let mut w = System::new(Vec3::ZERO);
    w.add_body(ball(0., "a"));
    w.add_body(ball(3., "b"));
    w.add_torsion(0, 1, Vec3::Z, 1., 0., 0.).unwrap();
    assert!(w.contains(Item::Torsion(0)) && w.remove(Item::Torsion(0)));
    assert!(w.links().is_empty() && !w.remove(Item::Torsion(0)));
}

/// `clear` empties the lists and keeps the callbacks, as ChSystem::Clear empties the assembly alone.
#[test]
fn a_cleared_system_keeps_its_callbacks() {
    let mut w = System::new(Vec3::ZERO);
    w.add_body(ball(0., "a"));
    let count = Arc::new(AtomicUsize::new(0));
    let (ends, contacts) = (count.clone(), count.clone());
    w.set_end_of_step_callback(Some(Arc::new(move |_: &mut System| {
        ends.fetch_add(1, Ordering::Relaxed);
    })));
    w.register_custom_collision_callback(Arc::new(move |_: &System| {
        contacts.fetch_add(100, Ordering::Relaxed);
        Vec::new()
    }))
    .unwrap();
    w.clear();
    w.add_body(ball(0., "b"));
    w.step(DT).unwrap();
    assert_eq!(count.load(Ordering::Relaxed), 101);
}
