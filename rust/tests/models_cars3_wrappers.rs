//! The wrapper classes Sedan, BMW_E90, ARTcar, G500, Gator and Cherokee with TMeasy tires on a flat road
//! against the compiled wrappers (src/tests/rust/models-cars3-wrappers.sh, models-cars3-wrappers.csv): start at 8 m/s
//! with throttle, one period of steering at 10 Hz, then braking. Each window restarts from the compiled state of a row and
//! runs 20 steps of 1 ms to the next one, with 4096 iterations of the Barzilai-Borwein solver, against 20000 of the compiled one. The
//! vehicles cover shaft brakes, an axle without brakes, an analytical driveline and chassis with
//! products of inertia.
#[path = "common/ci_thread_limit.rs"]
mod ci_thread_limit;

use chrono_rs::{
    coupled::Couplings,
    joints::{Joint, Solver},
    math::{Frame, Quat, Vec3},
    physics::{BbContactSettings, CompiledQuirks, System},
    powertrain::{ConfiguredPowertrain, PowertrainQueries},
    shaft::{checkpoint::Train, Link, SetpointState},
    terrain::Terrain,
    vehicle_core::DriverCommands,
    vehicle_models::{
        car_vehicles::{hardpoint_locations, vehicle_spec},
        car_wrappers::{rear_tire, ArtcarOptions},
        wrapper::{BrakeType, EngineKind, ModelParts, TireKind, TransmissionKind, VehicleModel},
    },
    wheel::TMeasyModel,
    wheeled::{BodyMotion, BrakePart, TireHistory, VehicleState, WheeledVehicle},
};

const NAMES: [&str; 7] = [
    "Sedan", "BMW_E90", "ARTcar", "G500", "Gator", "CityBus", "Cherokee",
];
/// In the order of [Errors]. The largest errors of a window for each vehicle, with the larger of the native and the Wasm errors beside them.
/// The Sedan and the Gator converge to rounding. The others stop at the sweep limit, and their errors are those of the
/// solver: compiled runs with 4096 and with 20000 sweeps differ over the run by errors of the same size (1.1e-4 m, 1.5e-2 m/s and
/// 2.9e-2 rad/s for the Cherokee, 2.2e-6 m, 2.1e-3 m/s and 9.6e-2 rad/s for the ARTcar).
///
/// From each recorded state with 4096 sweeps (the sweeps of the port, where the table was written with 20000) the
/// compiled wrappers themselves leave the table by, in the units of the first five columns:
///   ARTcar   1.8e-7 8.1e-6 1.1e-3 5.5e-2 1.2e-3
///   G500     1.0e-8 5.4e-8 9.6e-6 5.2e-5 4.1e-6
///   CityBus  7.6e-7 2.0e-6 6.2e-4 1.3e-3 5.1e-4
///   Cherokee 1.4e-4 4.0e-4 3.6e-2 6.3e-2 1.7e-2
/// (G500 and CityBus: the largest of ten runs whose steering body starts 1e-13 to 1e-8 m off).
/// tests/models_fleet_wrappers.rs also replays the CityBus wrapper.
/// The solver is slow because a hub brake that slides holds a row with equal bounds, beside the joint rows of the axle, where
/// ChLinkLockBrake adds a torque and no constraint (ChLinkLockBrake.cpp:59). Both reach the same solution.
const BOUNDS: [Errors; 7] = [
    // Sedan: 4.3e-13 1.6e-12 2.4e-11 1.8e-10 5.2e-11 3.1e-14
    [2e-12, 7e-12, 1e-10, 8e-10, 2e-10, 2e-13],
    // BMW_E90: 1.0e-7 6.9e-7 9.2e-5 1.2e-3 1.2e-5 8.9e-8
    [3e-7, 2e-6, 2e-3, 3e-2, 3e-4, 4e-7],
    // ARTcar: 1.1e-7 2.4e-6 1.1e-4 4.9e-3 1.6e-4 7.6e-8
    [3e-7, 8e-6, 3e-4, 1.5e-2, 5e-4, 6e-7],
    // G500, without a powertrain: 6.6e-10 2.1e-9 9.3e-6 5.2e-5 2.2e-7 0
    [3e-9, 9e-9, 3e-5, 1.5e-4, 2e-6, 0.0],
    // Gator: 2.3e-12 1.5e-11 4.8e-10 5.0e-9 4.6e-10 4.4e-13
    [1e-11, 6e-11, 2e-9, 2e-8, 2e-9, 2e-12],
    // CityBus after #633: 1.8e-7 4.0e-7 5.6e-4 1.2e-3 3.9e-4 9.4e-9.
    // The front axle has a separate compiled sweep comparison in errors().
    [3e-6, 3e-6, 3e-3, 6e-3, 2e-4, 3e-8],
    // Cherokee: 5.7e-5 1.8e-4 2.7e-2 4.4e-2 1.8e-2 9.4e-5
    [3e-4, 7e-4, 2e-1, 3e-1, 1e-1, 4e-4],
];
const WINDOWS: usize = 12;
const ROW_STEPS: usize = 20;
const TIME_STEP: f64 = 1e-3;

struct Head {
    counts: [usize; 3],
    height: f64,
    omega: [f64; 2],
    masses: Vec<f64>,
    inertias: Vec<f64>,
}

struct Row {
    step: usize,
    time: f64,
    last_sync: f64,
    setpoint: [f64; 2],
    gear: i32,
    /// GetMotorSpeed, GetOutputMotorshaftTorque, GetOutputMotorshaftSpeed, GetOutputDriveshaftTorque.
    power: [f64; 4],
    driveshaft: f64,
    bodies: Vec<[f64; 13]>,
    shafts: Vec<[f64; 2]>,
    tires: Vec<[f64; 8]>,
    brakes: Vec<f64>,
}

fn reference(variant: usize) -> (Head, Vec<Row>) {
    let mut lines = include_str!("models-cars3-wrappers.csv")
        .lines()
        .map(|l| {
            l.split(',')
                .map(|v| v.parse().unwrap())
                .collect::<Vec<f64>>()
        })
        .filter(|r| r[0] == variant as f64);
    let h = lines.next().unwrap();
    assert_eq!(h[1], -1.);
    let counts = [h[2], h[3], h[4]].map(|n| n as usize);
    let [nb, ns, nt] = counts;
    assert_eq!(h.len(), 10 + nb + ns);
    let head = Head {
        counts,
        height: h[5],
        omega: [h[6], h[7]],
        masses: h[10..10 + nb].to_vec(),
        inertias: h[10 + nb..].to_vec(),
    };
    let rows: Vec<Row> = lines
        .map(|r| {
            assert_eq!(r.len(), 12 + 13 * nb + 2 * ns + 8 * nt + 4);
            let (bodies, rest) = r[12..].split_at(13 * nb);
            let (shafts, rest) = rest.split_at(2 * ns);
            let (tires, brakes) = rest.split_at(8 * nt);
            Row {
                step: r[1] as usize,
                time: r[2],
                last_sync: r[3],
                setpoint: [r[4], r[5]],
                gear: r[6] as i32,
                power: [r[7], r[8], r[9], r[10]],
                driveshaft: r[11],
                bodies: bodies.chunks(13).map(|b| b.try_into().unwrap()).collect(),
                shafts: shafts.chunks(2).map(|b| b.try_into().unwrap()).collect(),
                tires: tires.chunks(8).map(|b| b.try_into().unwrap()).collect(),
                brakes: brakes.to_vec(),
            }
        })
        .collect();
    assert_eq!(rows.len(), WINDOWS + 1);
    (head, rows)
}

#[derive(Clone)]
struct Scene {
    world: System,
    train: Train,
    links: Couplings,
    car: WheeledVehicle,
}

/// The wrapper with the options of the generator.
fn model(name: &str, height: f64) -> VehicleModel {
    let mut m = VehicleModel::new(name).unwrap();
    m.set_tire_type(TireKind::TMeasy);
    if name == "G500" {
        m.set_engine_type(EngineKind::Shafts);
        m.set_transmission_type(TransmissionKind::AutomaticShafts);
    }
    assert!(m.set_init_position(Frame::new(height * Vec3::Z, Quat::IDENTITY)));
    assert!(m.set_init_fwd_vel(8.));
    m
}

/// The vehicle that the wrapper builds, assembled from the classes of [VehicleModel::parts].
fn assembled(parts: ModelParts, head: &Head) -> Scene {
    // The options of the ARTcar constructor leave the classes of the other wrappers as they are.
    let text = |class: &str| ArtcarOptions::default().json(class).unwrap();
    let mut world = System::new(-9.81 * Vec3::Z);
    world.joint_solver = Solver::ChronoBb;
    let (mut train, mut links) = (Train::default(), Couplings::default());
    let [front, rear] = head.omega;
    let mut car = WheeledVehicle::install_model(
        &vehicle_spec(parts.vehicle).unwrap(),
        None,
        (&mut world, &mut train, &mut links),
        Frame::new(head.height * Vec3::Z, Quat::IDENTITY),
        8.,
        [front, front, rear, rear],
        false,
    )
    .unwrap();
    if let Some((engine, box_)) = parts.engine.zip(parts.transmission) {
        let power = ConfiguredPowertrain::from_json(&text(engine), &text(box_));
        car.initialize_simple_powertrain(power.unwrap()).unwrap();
    }
    let wheels = car.car.wheels.iter().map(|w| (w, false));
    let twins = car.car.outer_wheels.iter().flatten().flatten();
    for (i, (&wheel, twin)) in wheels.chain(twins.map(|w| (w, true))).enumerate() {
        let class = if i < 2 {
            parts.tire
        } else {
            rear_tire(parts.tire)
        };
        assert_eq!(twin, i >= 4);
        let tire = TMeasyModel::from_json(&text(class)).unwrap();
        world.fit_tmeasy(wheel, tire).unwrap();
        assert!(world.set_tire_force_lag(wheel, true));
    }
    Scene {
        world,
        train,
        links,
        car,
    }
}

/// G500_Vehicle::Initialize passes the driven indexes [1, 1], so that the compiled front differential turns the rear axle
/// and nothing drives the front axle; the description has the documented [0, 1]. Put the front differential and its lock
/// on the rear axle shafts, as compiled.
fn drive_the_rear_axle_twice(s: &mut Scene) {
    let line = &s.car.car.line;
    let front = [line.differentials[1], line.locks[1]];
    let rear = |id: usize| if id < 2 { id + 2 } else { id };
    for id in front {
        if let Some(([a, b, c], ratios)) = s.train.links[id].planetary_parts() {
            let moved = [a, rear(b), rear(c)];
            s.train.add_phased_planetary(moved, ratios).unwrap();
            s.train.links.swap_remove(id);
            continue;
        }
        match &mut s.train.links[id] {
            Link::Clutch { a, b, .. } => (*a, *b) = (rear(*a), rear(*b)),
            _ => panic!("no differential"),
        }
    }
}

/// The solver, road and lags of the compiled run.
fn converge(s: &mut Scene) {
    assert!(s.world.set_bb_contact_settings(BbContactSettings {
        max_iterations: 4096,
        ..Default::default()
    }));
    assert!(s.world.set_max_penetration_recovery_speed(Some(0.6)));
    s.world.set_compiled_quirks(CompiledQuirks {
        revolute_spherical_jacobian: true,
        ..Default::default()
    });
    *s.world.wheel_terrain_mut() = Terrain::flat(0., f64::from(0.9_f32)).unwrap();
    s.car.set_brake_lag(&mut s.world, true).unwrap();
    let Some(Joint::Drive(drive)) = s.world.joints.get_mut(s.car.car.steering.actuator()) else {
        panic!("no steering drive");
    };
    assert!(drive.set_stale_residual(true));
}

fn inputs(t: f64) -> DriverCommands {
    let mut d = DriverCommands::default();
    let steering = if t > 0.0795 && t < 0.1795 {
        0.4 * (std::f64::consts::TAU * 10. * (t - 0.08)).sin()
    } else {
        0.
    };
    assert!(d.set_throttle(if t < 0.1595 { 0.5 } else { 0. }));
    assert!(d.set_steering(steering));
    assert!(d.set_braking(if t < 0.1595 { 0. } else { 0.5 }));
    d
}

/// The Rust body of each compiled body with the turn from its compiled axes to those of the port, which are principal
/// axes, and the Rust shaft of each compiled shaft.
type Maps = (Vec<(usize, Quat)>, Vec<usize>);

/// The Rust body of each compiled body: the same mass at the same place at the start.
fn body_map(s: &Scene, head: &Head, first: &Row) -> Vec<(usize, Quat)> {
    let bodies = s.world.bodies();
    let mut used = Vec::new();
    for (&mass, b) in head.masses.iter().zip(&first.bodies) {
        let p = Vec3::new(b[0], b[1], b[2]);
        let found = (0..bodies.len()).find(|j| {
            !used.contains(j)
                && (bodies[*j].mass() - mass).abs() <= 1e-12 * mass
                && (bodies[*j].position - p).norm() < 1e-6
        });
        used.push(found.unwrap_or_else(|| panic!("no body of mass {mass} at {p:?}")));
    }
    let turn = |(&id, b): (&usize, &[f64; 13])| {
        let compiled = Quat::new(b[3], b[4], b[5], b[6]);
        (id, compiled.conjugate() * bodies[id].orientation)
    };
    used.iter().zip(&first.bodies).map(turn).collect()
}

/// The Rust shaft of each compiled shaft. An axle of the C++ adds its brake shafts after its axle shafts and before the
/// next axle; the port adds the brakes after the driveline. ChShaftsDriveline4WD adds the rear differential box before
/// the front one.
fn shaft_map(s: &Scene, head: &Head) -> Vec<usize> {
    let line: &[usize] = match head.counts[1] {
        4 => &[],
        6 | 10 => &[4, 5],
        13 => &[4, 5, 6, 8, 7],
        n => panic!("{n} shafts"),
    };
    let brake = 4 + line.len();
    let map: Vec<usize> = if head.counts[1] == brake {
        [&[0, 1, 2, 3], line].concat()
    } else {
        let axles = [0, 1, brake, brake + 1, 2, 3, brake + 2, brake + 3];
        [&axles, line].concat()
    };
    assert_eq!(s.train.shafts.len(), map.len());
    for (&id, inertia) in map.iter().zip(&head.inertias) {
        assert!((s.train.shafts[id].inertia - inertia).abs() <= 1e-12 * inertia);
    }
    map
}

fn restart(s: &mut Scene, maps: &Maps, row: &Row) {
    let v = |b: &[f64], i: usize| Vec3::new(b[i], b[i + 1], b[i + 2]);
    // The port measures the turn or the travel of the chassis relative to the link.
    let value = -row.setpoint[0];
    let bodies = maps.0.iter().zip(&row.bodies).map(|(&(id, turn), b)| {
        let motion = BodyMotion {
            position: v(b, 0),
            rotation: Quat::new(b[3], b[4], b[5], b[6]) * turn,
            velocity: v(b, 7),
            angular_velocity: v(b, 10),
        };
        (id, motion)
    });
    let tires = row.tires.iter().map(|t| TireHistory {
        bristles: [t[0], t[1]],
        lagged: Some([v(t, 2), v(t, 5)]),
    });
    let state = VehicleState {
        bodies: bodies.collect(),
        shafts: maps.1.iter().copied().zip(row.shafts.clone()).collect(),
        tires: tires.collect(),
        brakes: row.brakes.clone(),
        gear: 0,
        shift_elapsed: 0.,
        output_torque: 0.,
        throttle: 0.,
        steering: Some(SetpointState {
            value,
            rate: -row.setpoint[1],
            clock: row.time,
            last_x: row.last_sync,
            updated: (row.step > 0).then_some(value),
        }),
    };
    s.car
        .restart_from(&mut s.world, &mut s.train, &state)
        .unwrap();
    if s.car.simple_powertrain().is_some() {
        let [motor_speed, motorshaft_torque, motorshaft_speed, driveshaft_torque] = row.power;
        let last = PowertrainQueries {
            motor_speed,
            motorshaft_torque,
            motorshaft_speed,
            driveshaft_torque,
            gear: row.gear,
            ..PowertrainQueries::default()
        };
        s.car.set_simple_powertrain_state(row.gear, last).unwrap();
    }
    if s.train.shafts.len() == 4 {
        s.car.set_driveshaft_speed(row.driveshaft).unwrap();
    }
}

/// Largest errors of a window: position (m), rotation, velocity (m/s), angular velocity (rad/s), shaft speed (rad/s) and
/// driveshaft torque relative to its size (at least 1 N m).
type Errors = [f64; 6];

fn show(e: &Errors) -> String {
    e.map(|x| format!("{x:.1e}")).join(" ")
}

fn errors(s: &Scene, maps: &Maps, row: &Row, name: &str) -> Errors {
    let mut e = [0_f64; 6];
    for (&(id, turn), c) in maps.0.iter().zip(&row.bodies) {
        let b = &s.world.bodies()[id];
        let (p, q, u, w) = (
            b.position,
            b.orientation * turn.conjugate(),
            b.velocity,
            b.angular_velocity,
        );
        let ours = [
            p.x, p.y, p.z, q.w, q.x, q.y, q.z, u.x, u.y, u.z, w.x, w.y, w.z,
        ];
        let turned = ours[3..7].iter().zip(&c[3..7]).map(|(a, b)| a * b);
        let sign = turned.sum::<f64>().signum();
        for i in 0..13 {
            let (kind, sign) = match i {
                0..=2 => (0, 1.),
                3..=6 => (1, sign),
                7..=9 => (2, 1.),
                _ => (3, 1.),
            };
            e[kind] = e[kind].max((sign * ours[i] - c[i]).abs());
        }
    }
    for (&id, c) in maps.1.iter().zip(&row.shafts) {
        let delta = (s.train.shafts[id].speed - c[1]).abs();
        // Only the undriven CityBus front axle uses the compiled sensitivity above.
        // Repeating models-cars3-wrappers.sh with 4096 instead of 20000 sweeps
        // changes the right front speed at 60 ms by 5.0093e-4 rad/s. Keep the
        // original limit on the rear axle, differential and driveshaft.
        if name == "CityBus" && id < 2 {
            assert!(
                delta <= 5.1e-4,
                "front shaft {id} at {}: {delta:e}",
                row.step
            );
        } else {
            e[4] = e[4].max(delta);
        }
    }
    if let Some(p) = s.car.simple_powertrain() {
        assert_eq!(p.gear(), row.gear, "gear at step {}", row.step);
        let q = p.queries().driveshaft_torque;
        e[5] = (q - row.power[3]).abs() / row.power[3].abs().max(1.);
    }
    let drive = s.car.driveshaft_speed(&s.train).unwrap();
    e[4] = e[4].max((drive - row.driveshaft).abs());
    e
}

fn replay(variant: usize) {
    let name = NAMES[variant];
    let (head, rows) = reference(variant);
    let model = model(name, head.height);
    let parts = model.parts().unwrap();
    let mut base = assembled(parts, &head);
    let maps: Maps = (body_map(&base, &head, &rows[0]), shaft_map(&base, &head));
    converge(&mut base);
    if name == "G500" {
        drive_the_rear_axle_twice(&mut base);
    }
    let axles = vehicle_spec(parts.vehicle).unwrap().axles;
    let mut limits = axles.iter().flat_map(|a| &a.brakes).map(|b| match b {
        Some(BrakePart::Hub(b)) => Some(b.max_torque),
        Some(BrakePart::Shaft(b)) => Some(b.max_torque),
        None => None,
    });
    let limits: [Option<f64>; 4] = std::array::from_fn(|_| limits.next().unwrap());
    let mut worst = [0_f64; 6];
    for pair in rows.windows(2) {
        let mut s = base.clone();
        restart(&mut s, &maps, &pair[0]);
        let mut t = pair[0].time;
        for _ in 0..ROW_STEPS {
            s.car
                .synchronize(&mut s.world, &mut s.train, &inputs(t))
                .unwrap();
            t += TIME_STEP;
            s.car
                .advance(&mut s.world, &mut s.train, &mut s.links, TIME_STEP)
                .unwrap();
        }
        // GetBrakeTorque over the torque of the class, 0 for a wheel without a brake.
        let torques = s.car.brake_torques(&s.world, &s.train).unwrap();
        let commands = torques.iter().zip(limits).map(|(t, limit)| {
            assert_eq!(t.is_some(), limit.is_some(), "{name}");
            t.unwrap_or(0.) / limit.unwrap_or(1.)
        });
        assert_eq!(commands.collect::<Vec<_>>(), pair[1].brakes, "{name}");
        let e = errors(&s, &maps, &pair[1], name);
        for (w, e) in worst.iter_mut().zip(e) {
            *w = w.max(e);
        }
    }
    println!("{name} {}", show(&worst));
    for (kind, (e, bound)) in worst.iter().zip(BOUNDS[variant]).enumerate() {
        assert!(*e <= bound, "{name} {kind}: {e:e} above {bound:e}");
    }
}

/// `Initialize` of the wrapper gives the vehicle of the replay, to the bit: the replay only adds the wheel speeds and the
/// compiled wiring of the front differential.
#[test]
fn the_g500_wrapper_builds_the_replayed_vehicle() {
    let (mut head, _) = reference(3);
    head.omega = [0.; 2];
    let mut model = model("G500", head.height);
    model.set_brake_type(BrakeType::Shafts);
    let built = model.initialize().unwrap();
    let mut scenes = [
        Scene {
            world: built.world,
            train: built.train,
            links: built.links,
            car: built.vehicle,
        },
        assembled(model.parts().unwrap(), &head),
    ];
    for s in &mut scenes {
        converge(s);
        let line = &mut s.car;
        line.lock_axle_differential(&mut s.train, Some(1), true)
            .unwrap();
        line.lock_central_differential(&mut s.train, Some(0), true)
            .unwrap();
        for t in [0.09, 0.091, 0.092] {
            line.synchronize(&mut s.world, &mut s.train, &inputs(t))
                .unwrap();
            line.advance(&mut s.world, &mut s.train, &mut s.links, TIME_STEP)
                .unwrap();
        }
    }
    let state = |s: &Scene| {
        let bodies = s.world.bodies().iter();
        let motion = bodies.map(|b| (b.position, b.orientation, b.velocity, b.angular_velocity));
        let shafts = s.train.shafts.iter().map(|s| s.speed);
        (motion.collect::<Vec<_>>(), shafts.collect::<Vec<_>>())
    };
    assert_eq!(state(&scenes[0]), state(&scenes[1]));
    // An engine type that the wrapper has no class for leaves the vehicle without a powertrain, not without a gearbox.
    model.set_transmission_type(TransmissionKind::AutomaticSimpleMap);
    assert_eq!(
        model.parts().unwrap().transmission,
        Some("G500_AutomaticTransmissionSimpleMap")
    );
}

/// `LogHardpointLocations` and `DebugLog` of a wrapper are those of its vehicle, which models_cars3_vehicles.rs compares
/// with the compiled logs.
#[test]
fn wrappers_give_the_logs_of_their_vehicle() {
    for name in NAMES.into_iter().chain(["HMMWV_Full"]) {
        let model = model(name, 0.6);
        let built = model.initialize().unwrap();
        let class = model.parts().unwrap().vehicle;
        let mut world = System::new(-9.81 * Vec3::Z);
        let (mut train, mut links) = (Train::default(), Couplings::default());
        let car = WheeledVehicle::install_model(
            &vehicle_spec(class).unwrap(),
            None,
            (&mut world, &mut train, &mut links),
            Frame::new(0.6 * Vec3::Z, Quat::IDENTITY),
            8.,
            [0.; 4],
            false,
        )
        .unwrap();
        for (axle, side) in [(0, 0), (0, 1), (1, 0), (1, 1)] {
            // The front axle of the Gator has one spring damper on each side, reported as the shock
            // (ChSingleWishbone.cpp), and its rigid rear suspension has none.
            let sprung = name != "Gator";
            let damped = sprung || axle == 0;
            let spring = built.vehicle.spring_query(&built.world, axle, side);
            assert_eq!(spring.is_some(), sprung, "{name}");
            assert_eq!(spring, car.spring_query(&world, axle, side));
            let shock = built.vehicle.shock_query(&built.world, axle, side);
            assert_eq!(shock.is_some(), damped, "{name}");
            assert_eq!(shock, car.shock_query(&world, axle, side));
        }
        let joints = built.vehicle.constraint_violations(&built.world).unwrap();
        assert_eq!(joints, car.constraint_violations(&world).unwrap());
        // The rear axle of the Gator has no hardpoints.
        let [front, rear] = hardpoint_locations(class).unwrap();
        assert!(
            front.is_some() && rear.is_none() == (name == "Gator"),
            "{name}"
        );
    }
}

macro_rules! replays {
    ($($test:ident $variant:literal)*) => {$(
        #[test]
        fn $test() {
            replay($variant);
        }
    )*};
}
replays! {
    sedan_follows_the_compiled_wrapper 0
    bmw_e90_follows_the_compiled_wrapper 1
    artcar_follows_the_compiled_wrapper 2
    g500_follows_the_compiled_wrapper 3
    gator_follows_the_compiled_wrapper 4
    citybus_follows_the_compiled_wrapper 5
    cherokee_follows_the_compiled_wrapper 6
}

/// The front and rear tire classes that the wrappers create (`BMW_E90.cpp:142` and `:160`, `Gator.cpp:133` and `:149`,
/// `G500.cpp`): another rear class for the BMW E90 and the Gator only.
#[test]
fn rear_tires_are_those_of_the_compiled_wrappers() {
    for (front, rear) in [
        ("BMW_E90_TMeasyTireFront", "BMW_E90_TMeasyTireRear"),
        ("BMW_E90_TMsimpleTireFront", "BMW_E90_TMsimpleTireRear"),
        ("Gator_RigidTire_Front", "Gator_RigidTire_Rear"),
        ("Gator_TMeasyTire_Front", "Gator_TMeasyTire_Rear"),
        ("G500_TMeasyTireFront", "G500_TMeasyTireFront"),
        ("Sedan_TMeasyTire", "Sedan_TMeasyTire"),
    ] {
        assert_eq!(rear_tire(front), rear);
    }
}
