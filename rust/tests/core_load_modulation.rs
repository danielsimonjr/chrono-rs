//! `SetModulationFunction` of the ChLoadsBody classes with any function (System::set_body_load_function) against 30 steps
//! of compiled C++ (scene and rows: src/tests/rust/core-load-modulation.sh).
use chrono_rs::{
    function_law::{Poly345Function, RampFunction, SineFunction},
    function_operator::{Operator, OperatorFunction},
    functions::{Interpolator, ScalarFunction},
    loads::{BodyLoad, LoadFunction, Modulation},
    math::{Quat, Vec3},
    physics::{Body, System},
};

/// Largest accepted error relative to values above one, over 30 steps without a restart. Measured: 1.4e-14.
const TOLERANCE: f64 = 2e-14;
const DT: f64 = 0.01;

fn rows() -> Vec<Vec<f64>> {
    include_str!("core-load-modulation.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect()
}

fn force(body: usize, vector: Vec3, local: bool, point: Vec3) -> BodyLoad {
    BodyLoad {
        body,
        vector,
        local,
        point: Some(point),
        point_local: true,
        reaction: None,
        modulation: Modulation::Constant(1.),
        compiled_frame: None,
    }
}

fn poly() -> LoadFunction {
    LoadFunction::new(Poly345Function::new(2., 0.2).unwrap())
}

fn scene() -> System {
    let mut world = System::new(Vec3::ZERO);
    let turn = |axis: Vec3, angle| Quat::from_axis_angle(axis * (1. / axis.norm()), angle);
    for (mass, inertia, rotation) in [
        (2., [0.1, 0.2, 0.3], turn(Vec3::new(1., 1., 0.), 0.3)),
        (1.5, [0.05, 0.06, 0.07], Quat::IDENTITY),
        (3., [0.5, 0.4, 0.3], turn(Vec3::new(1., 1., 1.), 0.6)),
        (1., [1.; 3], Quat::IDENTITY),
    ] {
        let id = world.bodies().len();
        let mut body = Body::new(mass, Vec3::X * id as f64).unwrap();
        body.inertia = Vec3::new(inertia[0], inertia[1], inertia[2]);
        body.orientation = rotation;
        body.fixed = id == 3;
        world.add_body(body);
    }
    let lever = Vec3::new(0.1, 0.2, -0.3);
    let torque = BodyLoad {
        point: None,
        ..force(1, Vec3::new(0.3, 0.1, -0.2), false, Vec3::ZERO)
    };
    let one = Modulation::Constant(1.);
    let pair = Vec3::new(0.3, -0.2, 0.5);
    let pair = BodyLoad::body_body_torque(1, 2, pair, true, one, true, world.bodies());
    for (id, load) in [
        force(0, Vec3::new(1., -2., 0.5), true, lever),
        torque,
        pair.unwrap(),
        force(3, Vec3::Z * 3., false, Vec3::ZERO),
    ]
    .into_iter()
    .enumerate()
    {
        assert_eq!(world.add_load(load), Some(id));
    }
    let points = vec![(0., 1.), (0.055, -2.), (0.12, 3.), (0.2, 0.5)];
    let table = Interpolator::new(points, false).unwrap();
    let factors: [Box<dyn ScalarFunction + Send>; 2] = [
        Box::new(SineFunction::new(2., 4., 0.3, 0.).unwrap()),
        Box::new(RampFunction::new(1., 3.).unwrap()),
    ];
    let [first, second] = factors.map(|f| move |t: f64| f.value(t));
    let product = OperatorFunction::new(Operator::Mul, first, Some(second));
    for (id, function) in [
        poly(),
        LoadFunction::new(move |t: f64| table.sample(t)[0]),
        LoadFunction::new(product),
        poly(),
    ]
    .into_iter()
    .enumerate()
    {
        world.set_body_load_function(id, function).unwrap();
    }
    world
}

#[test]
fn loads_with_any_function_match_cpp() {
    let mut world = scene();
    let mut worst = 0.0_f64;
    let rows = rows();
    assert_eq!(rows.len(), 31);
    for (step, row) in rows.iter().enumerate() {
        if step > 0 {
            world.step(DT).unwrap();
        }
        if step == 16 {
            // The compiled setter runs before this step and acts after it.
            let repeat = OperatorFunction::new(
                Operator::Repeat {
                    start: 0.,
                    width: 0.05,
                    shift: 0.,
                },
                Poly345Function::new(4., 0.05).unwrap(),
                None,
            );
            world
                .set_body_load_function(2, LoadFunction::new(repeat))
                .unwrap();
        }
        let mut own = vec![step as f64, world.time()];
        let vectors = [
            world.body_load_force(0),
            world.body_load_torque(1),
            world.body_load_force(3),
        ];
        let mut push = |v: Vec3| own.extend([v.x, v.y, v.z]);
        vectors.into_iter().for_each(|v| push(v.unwrap()));
        for body in &world.bodies()[..3] {
            let (p, q, v, w) = (
                body.position,
                body.orientation,
                body.velocity,
                body.angular_velocity,
            );
            own.extend([p.x, p.y, p.z, q.w, q.x, q.y, q.z]);
            own.extend([v.x, v.y, v.z, w.x, w.y, w.z]);
        }
        assert_eq!(own.len(), row.len());
        for (i, (a, b)) in own.iter().zip(row).enumerate() {
            let error = (a - b).abs() / b.abs().max(1.);
            assert!(error <= TOLERANCE, "step {step} value {i}: {a} {b}");
            worst = worst.max(error);
        }
    }
    println!("largest error {worst:e}");
}

/// With the loads of the last update (CompiledQuirks::cached_loads) a function set between two steps acts one step late.
#[test]
fn held_loads_keep_their_function() {
    let run = |cached: bool| {
        let mut world = scene();
        let mut quirks = world.compiled_quirks();
        quirks.cached_loads = cached;
        world.set_compiled_quirks(quirks);
        world.step(DT).unwrap();
        world
            .set_body_load_function(0, LoadFunction::new(|_: f64| 100.))
            .unwrap();
        world.step(DT).unwrap();
        world.bodies()[0].velocity.norm()
    };
    assert!(run(true) < 1e-3);
    assert!(run(false) > 1.);
}

/// The function of a load is shared: with the held loads a change of it acts one step late too, as `Q` of the last update
/// (ChSystem.cpp:1662-1672) keeps the value of that time.
#[test]
fn held_loads_keep_the_value_of_a_changed_function() {
    let run = |cached: bool| {
        let mut world = scene();
        let mut quirks = world.compiled_quirks();
        quirks.cached_loads = cached;
        world.set_compiled_quirks(quirks);
        // A force in world axes keeps its direction while the body turns.
        world.set_body_load_force(0, Vec3::X, false).unwrap();
        let factor = std::sync::Arc::new(std::sync::Mutex::new(1.));
        let own = factor.clone();
        let law = LoadFunction::new(move |_: f64| *own.lock().unwrap());
        world.set_body_load_function(0, law).unwrap();
        world.step(DT).unwrap();
        let first = world.bodies()[0].velocity.norm();
        *factor.lock().unwrap() = 100.;
        [0; 2].map(|_| {
            world.step(DT).unwrap();
            world.bodies()[0].velocity.norm() / first
        })
    };
    let near = |own: [f64; 2], factors: [f64; 2]| {
        assert!(
            (0..2).all(|i| (own[i] - factors[i]).abs() < 1e-9 * factors[i]),
            "{own:?}"
        );
    };
    near(run(true), [2., 102.]);
    near(run(false), [101., 201.]);
}

#[test]
fn refused_functions_keep_the_load() {
    let mut world = scene();
    let before = world.body_load_force(0);
    let function = |f: fn(f64) -> f64| LoadFunction::new(f);
    assert!(world.set_body_load_function(9, poly()).is_none());
    assert!(world
        .set_body_load_function(0, function(|t| 1. / t))
        .is_none());
    let bad = Modulation::Constant(f64::NAN);
    assert!(world.set_body_load_modulation(0, bad).is_none());
    assert!(world
        .set_body_load_modulation(9, Modulation::Constant(1.))
        .is_none());
    assert!(world.body_load_function(0).is_some());
    assert_eq!(world.body_load_force(0), before);
    // A function that fails later stops the step and leaves the system.
    let late = function(|t| if t > 0.005 { f64::NAN } else { 1. });
    world.set_body_load_function(0, late).unwrap();
    world.step(DT).unwrap();
    let state = world.bodies()[0].velocity;
    assert!(world.step(DT).is_err());
    assert_eq!((world.time(), world.bodies()[0].velocity), (DT, state));
    // A checkpoint cannot hold a function; one of the four laws replaces it.
    assert!(world.checkpoint().is_none());
    for id in 0..4 {
        let law = Modulation::Constant(2.);
        world.set_body_load_modulation(id, law).unwrap();
        assert!(world.body_load_function(id).is_none());
    }
    assert_eq!(world.body_load_force(0), Some(Vec3::new(2., -4., 1.)));
    let saved = world.checkpoint().unwrap();
    world.step(DT).unwrap();
    let mut restored = System::from_checkpoint(&saved).unwrap();
    restored.step(DT).unwrap();
    assert_eq!(restored.bodies()[0].velocity, world.bodies()[0].velocity);
}
