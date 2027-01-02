//! The wrappers `man::MAN_5t`, `man::MAN_7t` and `man::MAN_10t` of
//! [chrono_rs::vehicle_models::wrapper] against the compiled classes
//! (src/tests/rust/models-man-wrapper.sh, models-man-wrapper.csv: the format
//! stands there): two, three and four axles, the 4WD shaft driveline and the
//! 6WD and 8WD analytical ones, one and two steering mechanisms, simple and
//! shaft brakes, simple-map and simple engines, initial speeds, brake locking,
//! aerodynamic drag, and the tire step, the envelope
//! sampling and SMC contact.
//!
//! The replay restarts from the compiled state of the start row of each window
//! (every body, shaft, tire history, the brake commands, the powertrain, the
//! driveshaft speed and the steering setpoints) and takes 20 steps of 1 ms
//! with 4096 Barzilai-Borwein iterations on both sides, against the row at the
//! end of the window. Each bound is [MARGIN] times the largest error of the
//! column over the windows of the variant ([MEASURED]). The errors are those of
//! the solver, which stops at its iteration limit: for variant 0 they fall with
//! the iterations of the port, 1024, 2048 and 4096 (speed 4.3e-4, 5.3e-4 and
//! 3.7e-5 m/s, spindles 0.10, 0.14 and 0.033 rad/s). One run measures them by
//! chance only, since a change of the start by one unit of rounding moves the
//! result as much. The compiled MAN_5t does the same: with the angular
//! velocities at step 1350 changed by 1 to 4 units it moves by up to 1.1e-4 m/s,
//! 0.023 rad/s (spindles) and 0.021 rad/s (driveshaft) at step 1370. The table
//! holds the largest error of nine runs, the native one and eight of
//! models_man_wrapper.mjs with 0 to 7 units (its second argument).
//! With 65,536 iterations on both sides, beyond the limit of 4096 of the port,
//! the solver converges and the errors go: at most 2.8e-12 m, 1.3e-10 m/s,
//! 2.9e-8 rad/s (spindles) and 5.2e-7 N·m (driveshaft) in eight of the nine
//! windows of variant 0 (that from step 95 was not run).
#[path = "common/ci_thread_limit.rs"]
mod ci_thread_limit;

use chrono_rs::{
    coupled::Couplings,
    joints::Solver,
    math::{Frame, Quat, Vec3},
    physics::{contact_material::ContactMethod, BbContactSettings, System},
    powertrain::PowertrainQueries,
    shaft::{checkpoint::Train, SetpointState},
    terrain::{DiscMethod, Terrain},
    vehicle_core::DriverCommands,
    vehicle_models::{
        self,
        wrapper::{
            BrakeType, DriveKind, EngineKind, ModelError, ModelVehicle, TireKind, TransmissionKind,
            VehicleModel,
        },
    },
    wheeled::{BodyMotion, MultiAxleSpec, TireHistory, VehicleState, WheeledVehicle},
};

const TIME_STEP: f64 = 1e-3;
const WINDOW: usize = 20;

/// The largest errors of nine runs of each variant by the columns of [errors]: position
/// (m), rotation, speed (m/s), spindle speeds (rad/s), motor speed (rad/s),
/// motorshaft torque (N·m), motorshaft speed (rad/s), driveshaft torque (N·m)
/// and driveshaft speed (rad/s).
const MEASURED: [[f64; 9]; 9] = [
    [
        1.2e-06, 1.9e-07, 1.9e-04, 4.1e-02, 2.1e-01, 1.3e-01, 2.1e-01, 9.3e-01, 3.2e-02,
    ],
    [
        2.4e-07, 4.0e-08, 1.8e-05, 4.6e-03, 4.0e-02, 3.2e-01, 2.6e-02, 1.5e+00, 4.7e-03,
    ],
    [
        1.9e-07, 1.1e-07, 6.2e-06, 2.1e-04, 1.4e-04, 6.6e-04, 9.9e-05, 1.2e-02, 6.5e-06,
    ],
    [
        2.8e-07, 6.9e-08, 2.2e-05, 3.3e-03, 2.1e-03, 6.0e-04, 1.9e-03, 2.0e-03, 1.1e-03,
    ],
    [
        8.4e-08, 4.2e-08, 1.1e-05, 1.9e-04, 8.7e-05, 4.2e-04, 7.5e-05, 6.0e-03, 4.8e-06,
    ],
    [
        9.2e-07, 1.8e-07, 1.6e-04, 2.4e-02, 9.7e-02, 2.8e-01, 1.6e-01, 2.0e+00, 2.7e-02,
    ],
    [
        1.4e-07, 8.4e-08, 6.6e-06, 1.6e-04, 3.5e-04, 1.7e-03, 3.4e-04, 2.3e-02, 2.5e-05,
    ],
    [
        7.1e-07, 2.0e-07, 7.0e-05, 1.4e-02, 5.1e-02, 5.5e-02, 4.1e-02, 1.1e+00, 1.0e-02,
    ],
    [
        3.9e-08, 2.0e-08, 4.8e-06, 1.0e-03, 7.4e-04, 1.3e-03, 2.1e-04, 9.6e-03, 6.0e-05,
    ],
];
/// The factor of the bounds over [MEASURED].
const MARGIN: f64 = 4.;

/// The wrapper of a variant with the options that the generator sets.
fn model(variant: usize) -> VehicleModel {
    let name = ["MAN_5t", "MAN_7t", "MAN_7t", "MAN_10t", "MAN_10t"];
    let name = name.get(variant).copied().unwrap_or(match variant {
        6 => "MAN_10t",
        _ => "MAN_5t",
    });
    let mut m = VehicleModel::new(name).unwrap();
    assert!(m.set_init_position(Frame::new(
        Vec3::new(1., 2., 0.65),
        Quat::from_axis_angle(Vec3::Z, 0.3)
    )));
    match variant {
        2 => m.set_drive_type(DriveKind::Awd6),
        4 | 6 => m.set_drive_type(DriveKind::Awd8),
        _ => {}
    }
    if matches!(variant, 5 | 6) {
        m.set_brake_type(BrakeType::Shafts);
    }
    if variant == 7 {
        m.set_engine_type(EngineKind::Simple);
        assert!(m.set_init_fwd_vel(4.));
        assert!(m.set_init_wheel_ang_vels(&[6., 6.5, 7., 7.5]));
        m.enable_brake_locking(true);
        assert!(m.set_aerodynamic_drag(0.5, 50., 1.2));
    }
    if variant == 8 {
        m.set_contact_method(ContactMethod::Smc);
        assert!(m.set_tire_step_size(2e-4));
        m.set_tire_collision_type(DiscMethod::Envelope);
    }
    m.set_compiled_quirks(true);
    m
}

fn scene(variant: usize) -> ModelVehicle {
    let mut m = model(variant).initialize().unwrap();
    assert_eq!(m.world.joint_solver, Solver::ChronoBb);
    assert!(m.world.set_bb_contact_settings(BbContactSettings {
        max_iterations: 4096,
        ..Default::default()
    }));
    *m.world.wheel_terrain_mut() = Terrain::flat(0., f64::from(0.9_f32)).unwrap();
    // The compiled quirks apply the inputs of the last step: the brake lag shows in the braking windows.
    assert!(m.vehicle.load_lag() && m.vehicle.powertrain_lag());
    m
}

/// The driver of the generator at time `t` in s.
fn inputs(t: f64) -> DriverCommands {
    let mut d = DriverCommands::default();
    let throttle = if !(0.1..=1.15).contains(&t) {
        0.
    } else {
        ((t - 0.1) / 0.2).min(1.)
    };
    let steering = if t > 0.3 && t < 0.8 {
        0.6 * (std::f64::consts::TAU * (t - 0.3)).sin()
    } else {
        0.
    };
    let braking = match t {
        t if t < 1.2 => 0.,
        t if t < 1.3 => 0.6,
        _ => 1.,
    };
    assert!(d.set_throttle(throttle) && d.set_steering(steering) && d.set_braking(braking));
    d
}

/// The rows of a variant and kind after these two columns.
fn rows(variant: usize, kind: usize) -> Vec<Vec<f64>> {
    let start = format!("{variant},{kind},");
    include_str!("models-man-wrapper.csv")
        .lines()
        .filter_map(|l| l.strip_prefix(&start))
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect()
}

fn vec3(v: &[f64]) -> Vec3 {
    Vec3::new(v[0], v[1], v[2])
}

/// The first row of a variant and the IDs of the port for its bodies and
/// shafts.
struct Layout {
    mass: f64,
    tire_mass: f64,
    axles: usize,
    motors: usize,
    bodies: Vec<usize>,
    shafts: Vec<usize>,
}

fn layout(variant: usize, m: &ModelVehicle) -> Layout {
    let head = rows(variant, 0).remove(0);
    let [axles, nb, ns, motors] = [3, 4, 5, 6].map(|i| head[i] as usize);
    assert_eq!(head.len(), 7 + nb + ns);
    let first = &rows(variant, 1)[0];
    let at = 11 + 2 * motors;
    let all = m.world.bodies();
    assert_eq!(m.vehicle.body_range(), 0..all.len());
    let bodies: Vec<usize> = (0..nb)
        .map(|i| {
            let (mass, p) = (head[7 + i], vec3(&first[at + 13 * i..]));
            let found: Vec<usize> = (0..all.len())
                .filter(|&j| {
                    (all[j].mass() - mass).abs() <= 1e-12 * mass
                        && (all[j].position - p).norm() < 1e-9
                })
                .collect();
            assert_eq!(found.len(), 1, "body {i} of mass {mass} at {p:?}");
            found[0]
        })
        .collect();
    assert_eq!(all.len(), nb);
    // The compiled order: per axle the two axle shafts and the shafts of its
    // shaft brakes, then the driveline, whose rear differential box is added
    // before the front one.
    let car = &m.vehicle;
    let line = &car.car.line;
    let mut driveline = Vec::new();
    if !line.branches.is_empty() {
        driveline.push(line.drive);
        driveline.extend(&line.branches);
        driveline.extend(line.carriers.iter().rev());
    }
    let axle_shafts: Vec<usize> = car.axles().flat_map(|a| a.shafts()).collect();
    let mut brakes = (0..m.train.shafts.len())
        .filter(|id| !axle_shafts.contains(id) && !driveline.contains(id))
        .collect::<Vec<_>>()
        .into_iter();
    let mut shafts = Vec::new();
    for pair in axle_shafts.chunks(2) {
        shafts.extend(pair);
        shafts.extend(brakes.by_ref().take(2));
    }
    shafts.extend(&driveline);
    assert_eq!(shafts.len(), ns, "variant {variant}");
    for (id, inertia) in shafts.iter().zip(&head[7 + nb..]) {
        assert_eq!(m.train.shafts[*id].inertia, *inertia);
    }
    Layout {
        mass: head[0],
        tire_mass: head[2],
        axles,
        motors,
        bodies,
        shafts,
    }
}

/// Write the compiled state row `r` into the scene.
fn restart(m: &mut ModelVehicle, l: &Layout, r: &[f64]) {
    let (step, time, last_x) = (r[0], r[1], r[2]);
    let mut at = 11;
    let mut take = |n: usize| {
        at += n;
        &r[at - n..at]
    };
    // The port's steering drive turns the other way: its setpoint is the
    // negative of the compiled one.
    let setpoints: Vec<SetpointState> = (0..l.motors)
        .map(|_| {
            let s = take(2);
            SetpointState {
                value: -s[0],
                rate: -s[1],
                clock: time,
                last_x,
                updated: (step > 0.).then_some(-s[0]),
            }
        })
        .collect();
    let bodies = l.bodies.iter().map(|&id| {
        let b = take(13);
        let motion = BodyMotion {
            position: vec3(b),
            rotation: Quat::new(b[3], b[4], b[5], b[6]),
            velocity: vec3(&b[7..]),
            angular_velocity: vec3(&b[10..]),
        };
        (id, motion)
    });
    let bodies = bodies.collect();
    let shafts = l.shafts.iter().map(|&id| {
        let s = take(2);
        (id, [s[0], s[1]])
    });
    let shafts = shafts.collect();
    let tires = (0..2 * l.axles).map(|_| {
        let t = take(8);
        TireHistory {
            bristles: [t[0], t[1]],
            lagged: Some([vec3(&t[2..]), vec3(&t[5..])]),
        }
    });
    let tires = tires.collect();
    let torques = take(2 * l.axles).to_vec();
    assert_eq!(at, r.len());
    let state = VehicleState {
        bodies,
        shafts,
        tires,
        brakes: vec![r[4]; 2 * l.axles],
        gear: 0,
        shift_elapsed: 0.,
        output_torque: 0.,
        throttle: 0.,
        steering: Some(setpoints[0]),
    };
    let car = &mut m.vehicle;
    car.restart_from(&mut m.world, &mut m.train, &state)
        .unwrap();
    for (i, s) in setpoints.iter().enumerate().skip(1) {
        car.set_steering_setpoint(&mut m.world, i, *s).unwrap();
    }
    let gear = r[5] as i32;
    let last = PowertrainQueries {
        motor_speed: r[6],
        motorshaft_torque: r[7],
        motorshaft_speed: r[8],
        driveshaft_torque: r[9],
        gear,
        gear_ratio: 1.,
        ..Default::default()
    };
    car.set_simple_powertrain_state(gear, last).unwrap();
    if car.car.line.branches.is_empty() {
        car.set_driveshaft_speed(r[10]).unwrap();
    }
    for (port, cpp) in car
        .brake_torques(&m.world, &m.train)
        .unwrap()
        .iter()
        .zip(&torques)
    {
        assert!((port.unwrap() - cpp).abs() <= 1e-9 * cpp.max(1.));
    }
}

/// The result row in the CSV order after the step.
fn result(m: &ModelVehicle) -> Vec<f64> {
    let car = &m.vehicle;
    let frame = car.ref_frame(&m.world).unwrap().frame;
    let (x, q) = (frame.position, frame.rotation);
    let mut r = vec![x.x, x.y, x.z, q.w, q.x, q.y, q.z];
    r.push(car.speed(&m.world).unwrap());
    r.extend(car.wheel_omegas(&m.train).unwrap());
    let p = car.simple_powertrain().unwrap().queries();
    r.extend([
        f64::from(p.gear),
        p.motor_speed,
        p.motorshaft_torque,
        p.motorshaft_speed,
        p.driveshaft_torque,
        car.driveshaft_speed(&m.train).unwrap(),
    ]);
    r
}

/// The errors of a result row by group: position, rotation, speed, spindle
/// speeds, motor speed, motorshaft torque, motorshaft speed, driveshaft
/// torque, driveshaft speed. The gear is exact.
fn errors(r: &[f64], c: &[f64]) -> [f64; 9] {
    assert_eq!(r.len(), c.len());
    let w = r.len() - 6;
    assert_eq!(r[w], c[w], "gear");
    let max = |a: usize, b: usize| {
        let d = r[a..b].iter().zip(&c[a..b]).map(|(x, y)| (x - y).abs());
        d.fold(0., f64::max)
    };
    [
        max(0, 3),
        max(3, 7),
        max(7, 8),
        max(8, w),
        max(w + 1, w + 2),
        max(w + 2, w + 3),
        max(w + 3, w + 4),
        max(w + 4, w + 5),
        max(w + 5, w + 6),
    ]
}

/// Take the 20 steps of window `k` from its compiled start row and compare
/// the state with the row at its end.
fn window(base: &ModelVehicle, l: &Layout, variant: usize, k: usize) -> [f64; 9] {
    let (start, end) = (&rows(variant, 1)[k], &rows(variant, 2)[k]);
    let mut m = base.clone();
    restart(&mut m, l, start);
    let mut t = start[1];
    for _ in 0..WINDOW {
        m.synchronize(&inputs(t)).unwrap();
        m.advance(TIME_STEP).unwrap();
        t += TIME_STEP;
    }
    assert_eq!(start[0] + WINDOW as f64, end[0]);
    errors(&result(&m), &end[1..])
}

fn replay(variant: usize) {
    let base = scene(variant);
    let l = layout(variant, &base);
    let count = rows(variant, 1).len();
    assert_eq!(
        count,
        match variant {
            7 => 7,
            8 => 6,
            _ => 9,
        }
    );
    assert_eq!(rows(variant, 2).len(), count);
    let mut worst = [0f64; 9];
    for k in 0..count {
        for (w, e) in worst.iter_mut().zip(window(&base, &l, variant, k)) {
            *w = w.max(e);
        }
    }
    eprintln!("variant {variant}: largest errors {worst:?}");
    for (column, (w, measured)) in worst.iter().zip(MEASURED[variant]).enumerate() {
        assert!(
            *w <= MARGIN * measured,
            "column {column}: {w} of {measured}"
        );
    }
}

#[test]
fn man_5t_matches_the_compiled_wrapper() {
    replay(0);
}

#[test]
fn man_7t_matches_the_compiled_wrapper() {
    replay(1);
}

#[test]
fn man_7t_with_six_driven_wheels_matches_the_compiled_wrapper() {
    replay(2);
}

#[test]
fn man_10t_matches_the_compiled_wrapper() {
    replay(3);
}

#[test]
fn man_10t_with_eight_driven_wheels_matches_the_compiled_wrapper() {
    replay(4);
}

#[test]
fn man_5t_with_shaft_brakes_matches_the_compiled_wrapper() {
    replay(5);
}

#[test]
fn man_10t_with_shaft_brakes_matches_the_compiled_wrapper() {
    replay(6);
}

#[test]
fn man_5t_with_the_simple_engine_matches_the_compiled_wrapper() {
    replay(7);
}

#[test]
fn man_5t_with_the_tire_options_matches_the_compiled_wrapper() {
    let m = scene(8);
    assert_eq!(m.world.contact_method(), Some(ContactMethod::Smc));
    assert_eq!(scene(0).world.contact_method(), Some(ContactMethod::Nsc));
    replay(8);
}

/// The steering onset of variant 8 (window 2): with the tire step of the system or with a single contact point the
/// result leaves the bounds.
#[test]
fn the_tire_options_change_the_replay() {
    let base = scene(8);
    let l = layout(8, &base);
    for (step, method) in [
        (None, DiscMethod::Envelope),
        (Some(2e-4), DiscMethod::Single),
    ] {
        let mut other = base.clone();
        for id in base.vehicle.wheels() {
            assert_eq!(base.world.tire_step(id), Some(Some(2e-4)));
            assert!(other.world.set_tire_step(id, step));
            assert!(other.world.set_wheel_disc_method(id, method));
        }
        let ratios: Vec<Vec<f64>> = (0..6)
            .map(|k| {
                let e = window(&other, &l, 8, k);
                e.iter()
                    .zip(MEASURED[8])
                    .map(|(e, m)| e / (MARGIN * m))
                    .collect()
            })
            .collect();
        let most = ratios.iter().flatten().fold(0., |m: f64, r| m.max(*r));
        eprintln!("{step:?} {method:?}: {most:.1} bounds {ratios:.1?}");
        assert!(most > 2., "{step:?} {method:?}: {most}");
    }
}

/// The state after Initialize against the first state row, before any
/// restart: masses, axle and steering counts, every body and shaft. The
/// position bound is that of [layout]; velocities and speeds agree to 1e-12
/// (measured: 8.9e-16).
#[test]
fn the_initial_state_matches_the_compiled_wrapper() {
    let mut worst = 0f64;
    for variant in 0..9 {
        let m = scene(variant);
        let l = layout(variant, &m);
        assert_eq!(m.vehicle.axle_count(), l.axles);
        assert_eq!(m.vehicle.steerings().count(), l.motors);
        assert!((m.mass().unwrap() - l.mass).abs() <= 1e-12 * l.mass);
        assert_eq!(l.tire_mass, 104.);
        let first = &rows(variant, 1)[0];
        let at = 11 + 2 * l.motors;
        for (i, &id) in l.bodies.iter().enumerate() {
            let c = &first[at + 13 * i..];
            let b = m.world.body(id).unwrap();
            worst = worst.max((b.velocity - vec3(&c[7..])).norm());
            worst = worst.max((b.angular_velocity - vec3(&c[10..])).norm());
        }
        for (i, &id) in l.shafts.iter().enumerate() {
            let c = &first[at + 13 * l.bodies.len() + 2 * i..];
            let s = &m.train.shafts[id];
            worst = worst
                .max((s.angle - c[0]).abs())
                .max((s.speed - c[1]).abs());
        }
    }
    eprintln!("largest error of the initial state {worst:.1e}");
    assert!(worst <= 1e-12, "{worst}");
}

/// Without the compiled quirks the whole vehicle moves at the initial speed
/// and the driveline turns with the wheels.
#[test]
fn the_documented_start_moves_every_body() {
    let mut options = model(7);
    options.set_compiled_quirks(false);
    let m = options.initialize().unwrap();
    assert!(!m.vehicle.load_lag() && !m.vehicle.powertrain_lag());
    let forward = Quat::from_axis_angle(Vec3::Z, 0.3).rotate(Vec3::X) * 4.;
    for body in m.world.bodies() {
        assert!((body.velocity - forward).norm() < 1e-12);
    }
    let omegas = m.vehicle.wheel_omegas(&m.train).unwrap();
    assert_eq!(
        omegas,
        model(7)
            .initialize()
            .unwrap()
            .vehicle
            .wheel_omegas(&m.train)
            .unwrap()
    );
    assert!(m.vehicle.driveshaft_speed(&m.train).unwrap().abs() > 1.);
}

/// The last window of variant 7 locks the hubs and starts at speed: without the
/// brake locking or without the drag it leaves the bounds. The drag area of the
/// variant is 50 m² for that: with the 5 m² of a truck the drag changes the speed
/// by 1.0e-4 m/s in a window, less than the bound of the solver error.
#[test]
fn the_last_window_needs_the_locking_and_the_drag() {
    let base = scene(7);
    let l = layout(7, &base);
    let mut free = base.clone();
    free.vehicle
        .enable_brake_locking_with(&mut free.world, false, true)
        .unwrap();
    let spindles = window(&free, &l, 7, 6)[3];
    eprintln!("without locking {spindles:.1e} rad/s");
    assert!(spindles > 2. * MARGIN * MEASURED[7][3], "{spindles}");
    let mut options = model(7);
    assert!(options.set_aerodynamic_drag(0., 50., 1.2));
    let mut calm = options.initialize().unwrap();
    calm.world
        .set_bb_contact_settings(base.world.bb_contact_settings());
    *calm.world.wheel_terrain_mut() = base.world.wheel_terrain().clone();
    let speed = window(&calm, &l, 7, 6)[2];
    eprintln!("without drag {speed:.1e} m/s");
    assert!(speed > 2. * MARGIN * MEASURED[7][2], "{speed}");
}

#[test]
fn the_options_select_the_compiled_classes() {
    let parts = |name: &str, set: &dyn Fn(&mut VehicleModel)| {
        let mut m = VehicleModel::new(name).unwrap();
        set(&mut m);
        m.parts()
    };
    for (name, power) in [
        ("MAN_5t", "MAN_5t"),
        ("MAN_7t", "MAN_7t"),
        ("MAN_10t", "MAN_7t"),
    ] {
        let p = parts(name, &|_| {}).unwrap();
        assert_eq!(p.vehicle, format!("{name}_Vehicle"));
        assert_eq!(p.engine.unwrap(), format!("{power}_EngineSimpleMap"));
        let map = format!("{power}_AutomaticTransmissionSimpleMap");
        assert_eq!(p.transmission.unwrap(), map);
        assert_eq!(p.tire, "MAN_TMeasyTire");
        // The simple engine brings its own transmission, whatever the type.
        let p = parts(name, &|m| {
            m.set_engine_type(EngineKind::Simple);
            m.set_transmission_type(TransmissionKind::AutomaticShafts);
        });
        let own = format!("{power}_AutomaticTransmissionSimple");
        assert_eq!(p.unwrap().transmission.unwrap(), own);
        // No shaft engine and no shaft transmission: no powertrain.
        let p = parts(name, &|m| m.set_engine_type(EngineKind::Shafts)).unwrap();
        assert_eq!(p.engine, None);
        for (tire, class) in [
            (TireKind::Rigid, "MAN_RigidTire"),
            (TireKind::RigidMesh, "MAN_RigidTire"),
            (TireKind::TMsimple, "MAN_TMsimpleTire"),
        ] {
            assert_eq!(parts(name, &|m| m.set_tire_type(tire)).unwrap().tire, class);
        }
        let p = parts(name, &|m| m.set_tire_type(TireKind::Pac02));
        assert_eq!(p, Err(ModelError::NoTireClass));
        let p = parts(name, &|m| m.set_drive_type(DriveKind::Fwd));
        assert_eq!(p, Err(ModelError::NoVehicleClass));
        let mut m = VehicleModel::new(name).unwrap();
        m.set_engine_type(EngineKind::Shafts);
        m.set_tire_type(TireKind::TMsimple);
        m.set_chassis_fixed(true);
        let car = m.initialize().unwrap();
        assert!(car.vehicle.simple_powertrain().is_none() && car.vehicle.power.is_none());
        assert!(car.world.body(car.chassis_body()).unwrap().fixed);
        let frame = car.ref_frame().unwrap().frame;
        assert_eq!(frame.position, Vec3::Z);
    }
}

/// `SetInitWheelAngVel` takes one value per wheel; another number is refused
/// at Initialize with the systems unchanged, and the extra axles take theirs.
#[test]
fn initial_wheel_speeds_cover_every_axle() {
    let mut m = VehicleModel::new("MAN_10t").unwrap();
    let omega: Vec<f64> = (1..=8).map(f64::from).collect();
    let (mut world, mut train, mut links) = (
        System::new(-9.81 * Vec3::Z),
        Train::default(),
        Couplings::default(),
    );
    let before = format!("{world:?}{train:?}{links:?}");
    for n in [4, 6] {
        assert!(m.set_init_wheel_ang_vels(&omega[..n]));
        let error = m.initialize_in(&mut world, &mut train, &mut links).err();
        assert_eq!(error, Some(ModelError::Invalid));
        assert_eq!(format!("{world:?}{train:?}{links:?}"), before);
    }
    let unchanged = m;
    assert!(!m.set_init_wheel_ang_vels(&omega[..5]));
    assert!(!m.set_init_wheel_ang_vels(&[f64::NAN; 8]));
    assert_eq!(m, unchanged);
    assert!(m.set_init_wheel_ang_vels(&omega));
    let car = m.initialize_in(&mut world, &mut train, &mut links).unwrap();
    let speeds = car.wheel_omegas(&train).unwrap();
    let sizes: Vec<f64> = speeds.iter().map(|w| w.abs()).collect();
    assert_eq!(sizes, omega);
}

/// The vehicle calls reach the third and the fourth axle and the second
/// steering, and a restored state continues bit for bit.
#[test]
fn the_vehicle_calls_reach_every_axle() {
    let mut m = VehicleModel::new("MAN_10t").unwrap().initialize().unwrap();
    let mut d = DriverCommands::default();
    assert!(d.set_steering(1.) && d.set_braking(0.5));
    for _ in 0..40 {
        m.synchronize(&d).unwrap();
        m.advance(TIME_STEP).unwrap();
    }
    let car = &m.vehicle;
    let torques = car.brake_torques(&m.world, &m.train).unwrap();
    assert_eq!(torques.len(), 8);
    assert!(torques.iter().all(|t| t.unwrap() > 0. && *t == torques[0]));
    // Both steered axles have turned, the others not.
    use chrono_rs::wheel::Side;
    let angle = |axle| {
        car.steering_angle(&m.world, axle, Side::Left)
            .unwrap()
            .abs()
    };
    assert!(
        angle(0) > 0.005 && angle(1) > 0.005,
        "{} {}",
        angle(0),
        angle(1)
    );
    assert!(angle(2) < 1e-3 && angle(3) < 1e-3);
    assert!(car.spindle(&m.world, 4, Side::Left).is_none());
    // The differentials are those of the axles 2 and 3.
    let mut train = m.train.clone();
    assert!(car
        .lock_axle_differential(&mut train, Some(3), true)
        .is_some());
    assert!(car
        .lock_axle_differential(&mut train, Some(0), true)
        .is_none());
    // A setpoint only for a steering that exists.
    let mut world = m.world.clone();
    let s = SetpointState::default();
    assert!(car.set_steering_setpoint(&mut world, 1, s).is_some());
    assert!(car.set_steering_setpoint(&mut world, 2, s).is_none());
    let bytes = car.save_state().unwrap();
    let mut other = m.clone();
    other
        .vehicle
        .restore_state(&bytes, &other.world, &other.train)
        .unwrap();
    for m in [&mut m, &mut other] {
        m.synchronize(&d).unwrap();
        m.advance(TIME_STEP).unwrap();
    }
    assert_eq!(format!("{:?}", m.world), format!("{:?}", other.world));
    // The parking brake holds the four hubs of the axles without steering.
    let mut parked = m.clone();
    parked
        .vehicle
        .apply_parking_brake(&mut parked.world, true)
        .unwrap();
    let changed = m.world.joints.iter().zip(parked.world.joints.iter());
    let locked = changed.filter(|(a, b)| format!("{a:?}") != format!("{b:?}"));
    assert_eq!(locked.count(), 4);
}

/// The calls of an analytical driveline, whose driveshaft speed the vehicle holds: a restored state brings it back,
/// LockAxleDifferential has no clutch to lock, and Disconnect frees the wheels (ChSimpleDrivelineXWD.cpp:137 leaves the
/// last loads on them).
#[test]
fn the_analytical_driveline_is_saved_and_disconnected() {
    let mut options = VehicleModel::new("MAN_7t").unwrap();
    options.set_drive_type(DriveKind::Awd6);
    assert!(options.set_init_wheel_ang_vels(&[2.; 6]));
    let mut m = options.initialize().unwrap();
    let mut d = DriverCommands::default();
    assert!(d.set_throttle(1.));
    for _ in 0..5 {
        m.synchronize(&d).unwrap();
        m.advance(TIME_STEP).unwrap();
    }
    let speed = m.vehicle.driveshaft_speed(&m.train).unwrap();
    assert!(speed.abs() > 0.1, "{speed}");
    let bytes = m.vehicle.save_state().unwrap();
    let mut other = m.clone();
    assert!(other.vehicle.set_driveshaft_speed(speed + 9.).is_some());
    assert!(other.vehicle.set_driveshaft_speed(f64::NAN).is_none());
    assert_eq!(
        other.vehicle.driveshaft_speed(&other.train),
        Some(speed + 9.)
    );
    other
        .vehicle
        .restore_state(&bytes, &other.world, &other.train)
        .unwrap();
    assert_eq!(other.vehicle.driveshaft_speed(&other.train), Some(speed));
    let before = format!("{:?}", m.train);
    for axle in [Some(0), Some(2), None] {
        assert!(m
            .vehicle
            .lock_axle_differential(&mut m.train, axle, true)
            .is_none());
    }
    assert_eq!(format!("{:?}", m.train), before);
    let torques = |m: &ModelVehicle| -> Vec<f64> {
        let ids = m.vehicle.axles().flat_map(|a| a.shafts());
        ids.map(|id| m.train.shafts[id].torque).collect()
    };
    m.synchronize(&d).unwrap();
    assert!(
        torques(&m).iter().all(|t| t.abs() > 1.),
        "{:?}",
        torques(&m)
    );
    m.vehicle.disconnect_driveline(&mut m.train).unwrap();
    assert_eq!(torques(&m), [0.; 6]);
    m.synchronize(&d).unwrap();
    assert_eq!(torques(&m), [0.; 6]);
}

/// SetWheelCollide reaches the spindles of every axle, and the brake shafts start at rest under spinning wheels.
#[test]
fn wheel_contacts_and_brake_shafts_cover_every_axle() {
    let mut options = VehicleModel::new("MAN_10t").unwrap();
    options.set_brake_type(BrakeType::Shafts);
    options.set_compiled_quirks(true);
    assert!(options.set_init_wheel_ang_vels(&[3.; 8]));
    let mut m = options.initialize().unwrap();
    let axles: Vec<usize> = m.vehicle.axles().flat_map(|a| a.shafts()).collect();
    let l = &m.vehicle.car.line;
    let line = [&[l.drive], &l.branches[..], &l.carriers, &l.groups].concat();
    let resting: Vec<usize> = (0..m.train.shafts.len())
        .filter(|id| !axles.contains(id) && !line.contains(id))
        .collect();
    assert_eq!(resting.len(), 8);
    assert!(resting.iter().all(|&id| m.train.shafts[id].speed == 0.));
    assert!(axles.iter().all(|&id| m.train.shafts[id].speed.abs() == 3.));
    let masks = |m: &ModelVehicle| -> Vec<u16> {
        let spindles = m.vehicle.axles().flat_map(|a| a.spindles());
        spindles.map(|id| m.world.bodies()[id].mask).collect()
    };
    let car = m.vehicle.clone();
    car.set_wheel_collide(&mut m.world, false).unwrap();
    assert_eq!(masks(&m), [0; 8]);
    car.set_wheel_collide(&mut m.world, true).unwrap();
    assert_eq!(masks(&m), [u16::MAX; 8]);
}

/// ChAxle.cpp:59-62 on the second and third axle: the Kraz tractor has twin wheels half the wheel separation inside and
/// outside of each spindle.
#[test]
fn twin_wheels_of_the_further_axles_are_listed() {
    let files = vehicle_models::input_files("Kraz_tractor").unwrap();
    let parts = files.iter().map(|(k, v)| (*k, v.as_str())).collect();
    let text = vehicle_models::json("Kraz_tractor").unwrap();
    let spec = MultiAxleSpec::from_json(&text, &parts).unwrap();
    let mut world = System::new(-9.81 * Vec3::Z);
    let (mut train, mut links) = (Train::default(), Couplings::default());
    let car = WheeledVehicle::install_multi_axle(
        &spec,
        None,
        (&mut world, &mut train, &mut links),
        Frame::new(Vec3::Z, Quat::IDENTITY),
        0.,
        &[0.; 6],
        false,
    )
    .unwrap();
    let y = |id: usize| world.wheel_state(id).unwrap().position.y;
    let spindles: Vec<f64> = car
        .axles()
        .flat_map(|a| a.spindles())
        .map(|id| world.bodies()[id].position.y)
        .collect();
    let (inner, outer): (Vec<usize>, Vec<usize>) =
        (car.wheels().collect(), car.outer_wheels().collect());
    assert_eq!((inner.len(), outer.len()), (6, 4));
    for (i, spindle) in spindles.iter().enumerate() {
        let side = if i % 2 == 0 { 1. } else { -1. };
        let half = if i < 2 { 0. } else { 0.33528 / 2. };
        assert!((y(inner[i]) - (spindle - side * half)).abs() < 1e-12);
        if i >= 2 {
            assert!((y(outer[i - 2]) - (spindle + side * half)).abs() < 1e-12);
        }
    }
}
