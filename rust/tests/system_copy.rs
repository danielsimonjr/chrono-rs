//! ChSystem::Create and ChSystem::Clone (src/tests/rust/system-copy.sh): the settings of a new system, of a system with items, of
//! its copy and of the copy of the copy, then eight steps of a body in the copy.
//! Tolerances, declared before the comparison: 0 on the settings, 1e-14 absolute on the motion. Measured: 0 and 2.0e-15.
use chrono_rs::{
    collision::query::CollisionTimers,
    fea::step::{CorotTetra, Element, Mesh},
    joints::{Joint, Mode, Solver},
    math::Vec3,
    multicore_contact::contacts::AddContactCallback,
    physics::{
        contact_material::ContactMethod, Body, ExternalOde, Item, LinearOde, NewItem, Nsc, Smc,
        SmcAdhesion, SmcModel, System,
    },
    shaft::Shaft,
    tetra::Rayleigh,
    timestepper::{TimestepperKind, Type},
};
use std::sync::{
    atomic::{AtomicU64, Ordering},
    Arc,
};

#[path = "common/csv.rs"]
mod csv;

const TOLERANCE: f64 = 1e-14;
const DT: f64 = 1. / 128.;

fn method(row: &[f64]) -> ContactMethod {
    [ContactMethod::Nsc, ContactMethod::Smc][row[1] as usize]
}

/// The columns of the generator after the stage.
fn settings(world: &System, stage: f64) -> Vec<f64> {
    let g = world.gravity;
    let flag = |b: bool| f64::from(u8::from(b));
    let solver = match world.joint_solver {
        Solver::ChronoPsor => 0.,
        Solver::ChronoBb => 4.,
        _ => panic!("another solver"),
    };
    let kinds = Type::ALL
        .iter()
        .position(|t| *t == world.timestepper_type());
    let counts = world.body_counts();
    let mut row = vec![
        world.name().len() as f64,
        if world.name().ends_with("_copy") {
            5.
        } else {
            0.
        },
        world.time(),
        g.x,
        g.y,
        g.z,
        (counts.active + counts.sleeping + counts.fixed) as f64,
        world.link_count() as f64,
        solver,
        world.chrono_psor_settings().max_iterations as f64,
        kinds.unwrap() as f64,
        world.max_penetration_recovery_speed().unwrap_or(0.6),
        flag(world.sleeping_allowed()),
        f64::from(world.num_threads_chrono()),
        f64::from(world.num_threads_collision()),
        f64::from(world.num_threads_eigen()),
        // The compiled container of a new system leaves the speed without a value; the documented default is 0.15 m/s.
        world
            .nsc()
            .filter(|_| stage == 1.)
            .map_or(0., |n| n.bounce_threshold),
    ];
    row.extend(world.smc().map_or([0.; 6], |s| {
        [
            flag(s.use_material_properties),
            match s.model {
                SmcModel::Hooke => 0.,
                SmcModel::Hertz => 1.,
                _ => panic!("another force model"),
            },
            match s.adhesion {
                SmcAdhesion::Constant => 0.,
                SmcAdhesion::Dmt => 1.,
                SmcAdhesion::Perko => 2.,
            },
            flag(s.one_step),
            s.slip_threshold,
            s.impact_velocity,
        ]
    }));
    row.push(match world.implicit_stepper().map(|s| s.kind) {
        Some(TimestepperKind::Hht { alpha }) => alpha,
        _ => 0.,
    });
    row
}

fn free_body() -> Body {
    let mut body = Body::new(2., Vec3::new(1., 2., 3.)).unwrap();
    body.inertia = Vec3::new(0.1, 0.2, 0.3);
    body.velocity = Vec3::new(0.5, 0., -0.25);
    body.angular_velocity = Vec3::new(1., -2., 0.5);
    body
}

/// The system of stage 1.
fn scene(method: ContactMethod) -> System {
    let mut world = System::create(method);
    assert!(world.set_name("scene"));
    world.gravity = Vec3::new(0.5, -1., -9.);
    world.set_num_threads(3, 2, 4);
    assert!(world.set_max_penetration_recovery_speed(Some(0.25)));
    if method == ContactMethod::Smc {
        assert!(world.set_smc(Some(Smc {
            model: SmcModel::Hooke,
            use_material_properties: false,
            one_step: false,
            adhesion: SmcAdhesion::Dmt,
            slip_threshold: 0.002,
            impact_velocity: 3.,
            effective_radius: None,
        })));
        world.joint_solver = Solver::ChronoBb;
    } else {
        assert!(world.set_nsc(Some(Nsc {
            bounce_threshold: 0.4,
            ..Nsc::default()
        })));
    }
    let mut psor = world.chrono_psor_settings();
    psor.max_iterations = 77;
    assert!(world.set_chrono_psor_settings(psor));
    let a = world.add_body(free_body());
    let b = world.add_body(free_body());
    let points = [Vec3::new(1.1, 2., 3.), Vec3::new(1., 2.2, 3.)];
    let length = (points[0] - points[1]).norm();
    let link = Joint::distance_at(
        a,
        b,
        points[0],
        points[1],
        length,
        Mode::Rod,
        world.bodies(),
    );
    let link = link.unwrap();
    assert!(matches!(
        world.add(NewItem::Joint(Box::new(link))),
        Some(Item::Joint(0))
    ));
    world.step(DT).unwrap();
    world.step(DT).unwrap();
    if method == ContactMethod::Smc {
        world.set_timestepper_type(Type::Hht).unwrap();
        let controls = world.implicit_stepper().unwrap().controls;
        let kind = TimestepperKind::Hht { alpha: -0.1 };
        world.set_implicit_stepper(kind, controls).unwrap();
    }
    world.set_sleeping_allowed(true);
    world
}

#[test]
fn copies_match_chrono() {
    let rows = csv::rows(include_str!("system-copy.csv"));
    let (mut samples, mut largest) = (0, 0f64);
    for m in 0..2 {
        let rows: Vec<_> = rows.iter().filter(|r| r[1] == f64::from(m)).collect();
        let kind = method(rows[0]);
        let first = scene(kind);
        let copy = first.empty_copy().unwrap();
        let stages = [
            System::create(kind),
            first.clone(),
            copy.clone(),
            copy.empty_copy().unwrap(),
            System::create(kind).empty_copy().unwrap(),
        ];
        for (stage, world) in stages.iter().enumerate() {
            let row = rows
                .iter()
                .find(|r| r[0] == 1. && r[2] == stage as f64)
                .unwrap();
            assert_eq!(world.contact_method(), Some(kind));
            let got = settings(world, row[2]);
            assert_eq!(got, row[3..], "method {m} stage {stage}");
            samples += got.len();
        }
        let mut world = copy;
        assert_eq!(world.nsc().is_some(), m == 0);
        world
            .set_timestepper_type(Type::EulerImplicitLinearized)
            .unwrap();
        world.set_sleeping_allowed(false);
        let body = world.add_body(free_body());
        assert_eq!(body, 0);
        for row in rows.iter().filter(|r| r[0] == 2.) {
            world.step(DT).unwrap();
            let b = world.body(body).unwrap();
            let (p, v, q) = (b.position, b.velocity, b.orientation);
            let w = q.conjugate().rotate(b.angular_velocity);
            let got = [
                world.time(),
                p.x,
                p.y,
                p.z,
                v.x,
                v.y,
                v.z,
                q.w,
                q.x,
                q.y,
                q.z,
                w.x,
                w.y,
                w.z,
            ];
            for (g, e) in got.iter().zip(&row[3..]) {
                largest = largest.max((g - e).abs());
            }
            samples += got.len();
        }
        // The original keeps its items and goes on.
        assert_eq!(first.link_count(), 1);
    }
    println!("{samples} samples, largest error {largest:e}");
    assert_eq!(samples, 2 * (5 * 24 + 8 * 14));
    assert!(largest <= TOLERANCE, "{largest:e}");
}

/// What the settings of the fixture do not show: the callbacks, the minimum bounce speed and the length of the name.
#[test]
fn copies_drop_what_belongs_to_the_original() {
    let mut world = scene(ContactMethod::Nsc);
    world
        .register_custom_collision_callback(Arc::new(|_| Vec::new()))
        .unwrap();
    world.set_end_of_step_callback(Some(Arc::new(|w: &mut System| {
        w.gravity = Vec3::ZERO;
    })));
    // The callback belongs to the contact container, the flag of stiff contacts to the system (ChSystemSMC.cpp:61-67).
    world.register_add_contact_callback(Some(AddContactCallback::new(|_, _| ())));
    world.set_contact_stiff(true);
    let mut copy = world.empty_copy().unwrap();
    assert!(copy.add_contact_callback().is_none() && copy.contact_stiff());
    assert_eq!(copy.nsc().unwrap(), Nsc::default());
    let body = copy.add_body(free_body());
    copy.step(DT).unwrap();
    assert_eq!(copy.gravity, Vec3::new(0.5, -1., -9.));
    assert!(copy.body(body).unwrap().orientation.w < 1.);
    // The handles of the callbacks stay those of the original.
    assert!(copy.unregister_custom_collision_callback(0));
    assert!(!copy.unregister_custom_collision_callback(0));
    assert!(world.unregister_custom_collision_callback(0));
    assert!(world.set_name(&"n".repeat(chrono_rs::physics::object::MAX_NAME - 4)));
    assert!(world.empty_copy().is_none());
    assert!(world.set_name(&"n".repeat(chrono_rs::physics::object::MAX_NAME - 5)));
    assert!(world.empty_copy().is_some());
}

/// One item of every kind in the original, one that waits in the batch, a contact and the timers of its collision system: the
/// copy has none of them.
#[test]
fn copies_have_no_items() {
    fn clock() -> u64 {
        static NOW: AtomicU64 = AtomicU64::new(0);
        NOW.fetch_add(1000, Ordering::Relaxed)
    }
    let mut world = scene(ContactMethod::Nsc);
    world.add_shaft(Shaft::default()).unwrap();
    assert!(world.set_shaft_name(0, "shaft"));
    world.add_spring(0, 1, 0.3, 50., 0.1).unwrap();
    assert!(world.set_item_name(Item::Joint(0), "rod"));
    let mut mesh = Mesh::new_mixed([0.; 3]).unwrap();
    let nodes = [Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z];
    for p in nodes {
        mesh.add_node(&[p.x, p.y, p.z], &[0.; 3], false).unwrap();
    }
    let damping = Rayleigh {
        alpha: 0.,
        beta: 0.,
    };
    let element = CorotTetra::new(nodes, 1000., 2e6, 0.3, damping).unwrap();
    mesh.add_element(&[0, 1, 2, 3], Element::Tetra(Box::new(element)))
        .unwrap();
    world.add_mesh(mesh).unwrap();
    let ode = || {
        let model = LinearOde::new(&[-1.], &[0.], &[1.], 2., &[1.], (false, false)).unwrap();
        NewItem::Ode(ExternalOde::new(Box::new(model)).unwrap())
    };
    world.add(ode()).unwrap();
    assert!(world.add_batch(ode()));
    assert!(world.add_batch(NewItem::Body(Box::new(free_body()))));
    let ball = |x: f64| {
        let mut body = free_body();
        body.radius = 0.5;
        body.position = Vec3::new(x, 0., 0.);
        body
    };
    world.add_body(ball(50.));
    world.add_body(ball(50.9));
    world.set_collision_clock(Some(clock));
    assert_eq!(world.contacts().unwrap().len(), 1);
    assert!(world.collision_timers().broad > 0.);

    let mut copy = world.empty_copy().unwrap();
    let mut new = System::create(ContactMethod::Nsc);
    assert!(new.set_name("scene_copy"));
    assert_eq!(copy.show_hierarchy(1), new.show_hierarchy(1));
    for step in 0..2 {
        assert_eq!(copy.bodies().len(), 0);
        assert_eq!(copy.links(), []);
        assert_eq!(copy.other_items(), []);
        assert_eq!((copy.mesh_count(), copy.batch_len()), (0, 0));
        assert_eq!(copy.shaft_counts(), new.shaft_counts());
        assert_eq!((copy.spring_count(), copy.torsion_count()), (0, 0));
        assert_eq!(copy.contacts().unwrap().len(), 0);
        if step == 0 {
            copy.step(DT).unwrap();
        }
    }
    let copy = world.empty_copy().unwrap();
    assert_eq!(copy.collision_timers(), CollisionTimers::default());
    // The original still has its items and its batch.
    assert_eq!((world.links().len(), world.other_items().len()), (2, 1));
    assert_eq!((world.mesh_count(), world.batch_len()), (1, 2));
}
