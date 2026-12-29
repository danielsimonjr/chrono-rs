//! The wrapper classes of chrono_models/vehicle but for the HMMWV, the MAN and the FEDA, stepped by `Synchronize` and `Advance`
//! against the compiled wrappers (src/tests/rust/models-fleet-wrappers.sh, models-fleet-wrappers.csv: the format and
//! the inputs stand there): each with its constructor defaults and TMeasy tires, and with every option that it has.
//!
//! A replay builds the wrapper by [VehicleModel::initialize], restarts it from the compiled state of the start row of
//! each window ([WheeledVehicle::restart_from]) and takes 20 steps of 1 ms through the start, the throttle, the
//! steering and the braking onset. It compares every body, every shaft, the gear, the powertrain torque and the brake
//! torques with the row at the end of the window.
//!
//! [WheeledVehicle::restart_from]: chrono_rs::wheeled::WheeledVehicle::restart_from
use chrono_rs::{
    coupled::Couplings,
    joints::Solver,
    math::{Frame, Quat, Vec3},
    physics::{
        contact_material::ContactMethod, BbContactSettings, Body, CompiledQuirks, Smc, System,
    },
    powertrain::PowertrainQueries,
    shaft::{checkpoint::Train, SetpointState},
    solver::ChronoPsor,
    terrain::{DiscMethod, Terrain},
    vehicle_core::DriverCommands,
    vehicle_models::wrapper::{
        ArtcarOptions, BrakeType, DriveKind, EngineKind, ModelError, ModelVehicle, TireKind,
        TransmissionKind, VehicleModel,
    },
    wheeled::{BodyMotion, ChassisLoad, TireHistory, VehicleState},
};

/// The wrappers in the order of the generator; variant 2 i has the defaults and 2 i + 1 the options of wrapper i.
const NAMES: [&str; 14] = [
    "Sedan",
    "BMW_E90",
    "ARTcar",
    "G500",
    "Gator",
    "CityBus",
    "Cherokee",
    "U401",
    "UAZBUS",
    "UAZBUS_SAE",
    "Duro",
    "LMTV",
    "mrole_Reduced",
    "mrole_Full",
];
/// A variant after those of [NAMES]: the wrapper, whether it has the options of the odd variants, and its setting.
type Setting = (&'static str, bool, fn(&mut VehicleModel));
const SETTINGS: [Setting; 17] = [
    ("mrole_Reduced", true, |m| {
        m.set_drive_type(DriveKind::Fwd);
        m.set_brake_type(BrakeType::Shafts);
    }),
    ("mrole_Reduced", true, |m| m.set_drive_type(DriveKind::Rwd)),
    ("mrole_Reduced", false, |m| {
        m.set_drive_type(DriveKind::Simple)
    }),
    ("mrole_Full", true, |m| m.set_drive_type(DriveKind::Fwd)),
    ("mrole_Full", false, |m| m.set_drive_type(DriveKind::Rwd)),
    ("mrole_Full", true, |m| m.set_drive_type(DriveKind::Awd6)),
    ("mrole_Full", true, |m| m.set_drive_type(DriveKind::Awd8)),
    ("mrole_Full", true, |m| m.set_drive_type(DriveKind::Simple)),
    ("mrole_Full", false, |m| {
        m.set_drive_type(DriveKind::SimpleXwd)
    }),
    ("MTV", false, |_| ()),
    ("MTV", true, |_| ()),
    ("MTV", false, |m| {
        assert!(m.use_walking_beam_rear_suspension(true))
    }),
    ("MTV", true, |m| {
        assert!(m.use_walking_beam_rear_suspension(true))
    }),
    ("ARTcar", true, |m| assert!(m.set_artcar_options(ARTCAR))),
    ("Kraz", false, |_| ()),
    ("Kraz", true, |_| ()),
    ("U401", true, |m| m.set_tire_type(TireKind::Fiala)),
];
const ARTCAR: ArtcarOptions = ArtcarOptions {
    voltage_ratio: 0.6,
    stall_torque: 0.8,
    rolling_resistance: 0.02,
};
const VARIANTS: usize = 2 * NAMES.len() + SETTINGS.len();
const WINDOWS: usize = 4;
const ROW_STEPS: usize = 20;
const TIME_STEP: f64 = 1e-3;

/// The largest errors of a window: position (m), rotation, velocity (m/s), angular velocity (rad/s), shaft speed
/// (rad/s), powertrain output torque relative to its size (at least 1 N·m).
type Errors = [f64; 6];
/// The larger of the native and the Wasm errors measured in a window of a variant; the Wasm test reads them too.
fn measured(variant: usize, window: usize) -> Errors {
    let row = include_str!("models-fleet-wrappers-measured.tsv")
        .lines()
        .filter_map(|l| l.strip_prefix(&format!("{variant}\t{window}\t")))
        .map(|l| l.split('\t').map(|v| v.parse().unwrap()))
        .map(Iterator::collect::<Vec<f64>>)
        .next();
    row.unwrap().try_into().unwrap()
}
/// The factor of the bounds over [measured].
const MARGIN: f64 = 4.;
/// The least bounds: the rounding of positions of metres and of speeds that the solver reaches from forces of kN.
const ROUNDING: Errors = [1e-14, 1e-14, 1e-11, 1e-10, 1e-11, 1e-13];

fn name(variant: usize) -> &'static str {
    match variant.checked_sub(2 * NAMES.len()) {
        Some(i) => SETTINGS[i].0,
        None => NAMES[variant / 2],
    }
}

/// Whether the variant has the options of the odd variants.
fn with_options(variant: usize) -> bool {
    match variant.checked_sub(2 * NAMES.len()) {
        Some(i) => SETTINGS[i].1,
        None => variant % 2 == 1,
    }
}

/// ChSolverPSOR with this relaxation converges below 1e-7 rad/s in most windows, where the 4096 Barzilai-Borwein
/// iterations of the port leave up to 2 rad/s (ARTcar). The four others converge better with Barzilai-Borwein: the
/// relaxation is too high for the shaft brakes of the BMW and the Duro and for the eight wheels of mrole_Full.
const RELAXATION: f64 = 1.95;
const SWEEPS: usize = 10_000;
fn projected_sweeps(name: &str) -> bool {
    !matches!(name, "Sedan" | "BMW_E90" | "Duro") && !name.starts_with("mrole")
}

/// An option of the odd variants.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Choice {
    TireStep,
    Drag,
    Envelope,
    BrakeLocking,
    Brake,
    SimpleMap,
    AxleLock,
    CentralLock,
    Motor,
}

/// The wrapper with the options that the generator sets except `without`, at the start height `z`.
fn model(variant: usize, z: f64, without: Option<Choice>) -> VehicleModel {
    let has = |c| without != Some(c);
    let name = name(variant);
    let mut m = VehicleModel::new(name).unwrap();
    m.set_tire_type(TireKind::TMeasy);
    let yaw = if matches!(name, "Sedan" | "Gator") {
        0.
    } else {
        0.3
    };
    let turned = Quat::from_axis_angle(Vec3::Z, yaw);
    assert!(m.set_init_position(Frame::new(Vec3::new(1., 2., z), turned)));
    if name == "Duro" {
        m.set_engine_type(EngineKind::Shafts);
        m.set_transmission_type(TransmissionKind::AutomaticShafts);
    }
    if !with_options(variant) && has(Choice::TireStep) {
        assert!(m.set_tire_step_size(2e-4));
    }
    if with_options(variant) {
        m.set_contact_method(ContactMethod::Smc);
        assert!(m.set_init_fwd_vel(4.));
        let omega = [6., 6.5, 7., 7.5, 8., 8.5];
        let count = if matches!(name, "MTV" | "Kraz") { 6 } else { 4 };
        assert!(m.set_init_wheel_ang_vels(&omega[..count]));
        if name != "Kraz" && has(Choice::Drag) {
            assert!(m.set_aerodynamic_drag(0.5, 50., 1.2));
        }
        if name != "Sedan" && has(Choice::Envelope) {
            m.set_tire_collision_type(DiscMethod::Envelope);
        }
        if !matches!(name, "ARTcar" | "UAZBUS_SAE" | "mrole_Reduced" | "Kraz") && has(Choice::Brake)
        {
            m.set_brake_type(match m.options().brake {
                BrakeType::Simple => BrakeType::Shafts,
                BrakeType::Shafts => BrakeType::Simple,
            });
        }
        if (name.starts_with("mrole") || name.ends_with("MTV")) && has(Choice::SimpleMap) {
            m.set_engine_type(EngineKind::SimpleMap);
            m.set_transmission_type(TransmissionKind::AutomaticSimpleMap);
        }
    }
    if let Some(i) = variant.checked_sub(2 * NAMES.len()) {
        if has(Choice::Motor) {
            SETTINGS[i].2(&mut m);
        }
    }
    // The shaft brakes ignore the flag; ARTcar, UAZBUS_SAE and Kraz do not have it.
    let locks =
        m.options().brake == BrakeType::Simple && !matches!(name, "ARTcar" | "UAZBUS_SAE" | "Kraz");
    m.enable_brake_locking(locks && has(Choice::BrakeLocking));
    m.set_compiled_quirks(true);
    m
}

fn scene(variant: usize, z: f64, without: Option<Choice>) -> ModelVehicle {
    let mut m = model(variant, z, without).initialize().unwrap();
    // Without contacts both laws give one motion, so the replay alone does not see SetContactMethod.
    assert_eq!(m.world.smc().is_some(), with_options(variant));
    assert!(m.world.set_bb_contact_settings(BbContactSettings {
        max_iterations: 4096,
        ..Default::default()
    }));
    if projected_sweeps(name(variant)) {
        m.world.joint_solver = Solver::ChronoPsor;
        assert!(m.world.set_chrono_psor_settings(ChronoPsor {
            max_iterations: SWEEPS,
            omega: RELAXATION,
            tolerance: 0.,
            ..ChronoPsor::default()
        }));
    }
    m.world.set_compiled_quirks(CompiledQuirks {
        revolute_spherical_jacobian: true,
        ..Default::default()
    });
    *m.world.wheel_terrain_mut() = Terrain::flat(0., f64::from(0.9_f32)).unwrap();
    let locks = |c| with_options(variant) && without != Some(c);
    // CityBus and Kraz have no LockAxleDifferential; the simple driveline of the Gator has no clutch.
    if locks(Choice::AxleLock) && !matches!(name(variant), "CityBus" | "Kraz") {
        let clutches = !m.vehicle.car.line.locks.is_empty();
        assert_eq!(
            m.lock_axle_differential(None, true).is_some(),
            clutches,
            "{}",
            name(variant)
        );
    }
    // ARTcar, Cherokee and Kraz have no LockCentralDifferential.
    if locks(Choice::CentralLock)
        && !matches!(name(variant), "ARTcar" | "Cherokee" | "Kraz")
        && m.vehicle.car.line.locks.len() > 2
    {
        m.lock_central_differential(Some(0), true).unwrap();
    }
    if with_options(variant) && projected_sweeps(name(variant)) {
        for id in shared_differentials(&m) {
            assert!(m.train.set_phase_correction(id, false));
        }
    }
    m
}

/// The axle differentials that turn the same two axle shafts as another one. G500, U401, UAZBUS, UAZBUS_SAE, Duro and LMTV
/// pass the driven axles 1 and 1 to ChShaftsDriveline4WD (LMTV_Vehicle.cpp:141). With every clutch locked their rows depend on
/// each other, and the phase recovery of ChShaftsPlanetary, which the clutches and gears do not have, contradicts them by
/// the rounding of the angles. The projected sweeps of the replay enlarge that contradiction about 15 times in each step,
/// up to 3e-4 rad/s. The replay with sweeps leaves the recovery out: it is zero in the compiled run ([Maps::violation]).
fn shared_differentials(m: &ModelVehicle) -> Vec<usize> {
    let outputs = |id: usize| m.train.links[id].planetary_parts().unwrap().0[1..].to_vec();
    let all = &m.vehicle.car.line.differentials;
    let shared = |id: &usize| all.iter().any(|j| j != id && outputs(*j) == outputs(*id));
    all.iter().copied().filter(shared).collect()
}

/// The driver of the generator at time `t` in s.
fn inputs(t: f64) -> DriverCommands {
    let mut d = DriverCommands::default();
    let throttle = if !(0.05..=0.26).contains(&t) {
        0.
    } else {
        ((t - 0.05) / 0.05).min(1.)
    };
    let steering = if t > 0.155 {
        let angle = std::f64::consts::TAU * 5. * (t - 0.155);
        let sine = angle.sin();
        0.6 * match chrono_rs::math::ANGLE_PROBE.get() {
            None => sine,
            Some(probe) => probe(
                "driver",
                angle,
                t,
                sine,
                chrono_rs::math::turn_sin_cos(angle).0,
            ),
        }
    } else {
        0.
    };
    let braking = match t {
        t if t < 0.275 => 0.,
        _ => 1.,
    };
    assert!(d.set_throttle(throttle) && d.set_steering(steering) && d.set_braking(braking));
    d
}

fn vec3(v: &[f64]) -> Vec3 {
    Vec3::new(v[0], v[1], v[2])
}

/// A state row of the table.
struct Row {
    step: usize,
    time: f64,
    last_sync: f64,
    throttle: f64,
    gear: i32,
    shift_elapsed: f64,
    output_torque: f64,
    /// GetMotorSpeed, GetOutputMotorshaftTorque, GetOutputMotorshaftSpeed, GetOutputDriveshaftTorque.
    power: [f64; 4],
    driveshaft: f64,
    /// The force of the last Synchronize along the X axis of the chassis COM frame (N).
    drag: f64,
    steering: Vec<[f64; 2]>,
    bodies: Vec<[f64; 13]>,
    shafts: Vec<[f64; 2]>,
    tires: Vec<[f64; 8]>,
    brakes: Vec<f64>,
}

/// The rows of a variant.
struct Reference {
    mass: f64,
    tire_mass: f64,
    height: f64,
    axles: usize,
    masses: Vec<f64>,
    inertias: Vec<f64>,
    starts: Vec<Row>,
    ends: Vec<Row>,
}

fn reference(variant: usize) -> Reference {
    let prefix = format!("{variant},");
    let mut lines = include_str!("models-fleet-wrappers.csv")
        .lines()
        .filter_map(|l| l.strip_prefix(&prefix))
        .map(|l| l.split(',').map(|v| v.parse().unwrap()))
        .map(Iterator::collect::<Vec<f64>>);
    let h = lines.next().unwrap();
    let [nb, ns, nt, nl, axles] = [4, 5, 6, 7, 8].map(|i| h[i] as usize);
    assert_eq!((h[0], h.len()), (0., 9 + nb + ns));
    let (mut starts, mut ends) = (Vec::new(), Vec::new());
    for r in lines {
        let mut at = 14;
        let mut take = |n: usize| {
            at += n;
            r[at - n..at].to_vec()
        };
        let steering = take(2 * nl);
        let (bodies, shafts) = (take(13 * nb), take(2 * ns));
        let tires = take(8 * nt);
        let brakes = r[at..].to_vec();
        let row = Row {
            step: r[1] as usize,
            time: r[2],
            last_sync: r[3],
            throttle: r[4],
            gear: r[5] as i32,
            shift_elapsed: r[6],
            output_torque: r[7],
            power: [r[8], r[9], r[10], r[11]],
            driveshaft: r[12],
            drag: r[13],
            steering: steering.as_chunks().0.to_vec(),
            bodies: bodies.as_chunks().0.to_vec(),
            shafts: shafts.as_chunks().0.to_vec(),
            tires: tires.as_chunks().0.to_vec(),
            brakes,
        };
        if r[0] == 1. {
            starts.push(row);
        } else {
            ends.push(row);
        }
    }
    assert_eq!((starts.len(), ends.len()), (WINDOWS, WINDOWS));
    Reference {
        mass: h[1],
        tire_mass: h[2],
        height: h[3],
        axles,
        masses: h[9..9 + nb].to_vec(),
        inertias: h[9 + nb..].to_vec(),
        starts,
        ends,
    }
}

/// The body of the port for each compiled body with the turn from its compiled axes to those of the port, which are
/// principal axes, and the shaft of the port for each compiled shaft.
struct Maps {
    bodies: Vec<(usize, Quat)>,
    shafts: Vec<usize>,
}

impl Maps {
    fn new(m: &ModelVehicle, r: &Reference) -> Self {
        let all = m.world.bodies();
        let mut used: Vec<usize> = Vec::new();
        for (&mass, b) in r.masses.iter().zip(&r.starts[0].bodies) {
            let near = |j: &usize| {
                !used.contains(j)
                    && (all[*j].mass() - mass).abs() <= 1e-12 * mass
                    && (all[*j].position - vec3(b)).norm() < 1e-9
            };
            let found = (0..all.len()).find(near);
            used.push(found.unwrap_or_else(|| panic!("no body of mass {mass} at {:?}", vec3(b))));
        }
        assert_eq!(all.len(), used.len());
        assert_eq!(m.vehicle.body_range(), 0..all.len());
        let turn = |(&id, b): (&usize, &[f64; 13])| {
            let compiled = Quat::new(b[3], b[4], b[5], b[6]);
            (id, compiled.conjugate() * all[id].orientation)
        };
        let bodies = used.iter().zip(&r.starts[0].bodies).map(turn).collect();
        // The compiled order: per axle the two axle shafts and the shafts of its shaft brakes, then the driveline,
        // whose rear differential box is added before the front one, then the powertrain. The port adds the brakes
        // after the driveline.
        let car = &m.vehicle;
        let line = &car.car.line;
        let axle_shafts: Vec<usize> = car.axles().flat_map(|a| a.shafts()).collect();
        let mut driveline = Vec::new();
        if !line.locks.is_empty() {
            driveline.push(line.drive);
            let (inputs, boxes) = (&line.branches, &line.carriers);
            match boxes.len() {
                1 => driveline.push(boxes[0]),
                2 => driveline.extend([inputs[0], inputs[1], boxes[1], boxes[0]]),
                // ChShaftsDriveline6WD.cpp:118, 161 and 197: the boxes of the front, the last and the first rear axle.
                3 => {
                    driveline.extend(inputs);
                    driveline.extend([boxes[0], boxes[2], boxes[1]]);
                }
                _ => {
                    driveline.extend(inputs.iter().zip(boxes).flat_map(|(a, b)| [a, b]));
                    driveline.extend(&line.groups);
                }
            }
        }
        let known = |id: &usize| axle_shafts.contains(id) || driveline.contains(id);
        let mut rest: Vec<usize> = (0..m.train.shafts.len()).filter(|id| !known(id)).collect();
        let brakes = rest.len() - if car.power.is_some() { 6 } else { 0 };
        let power = rest.split_off(brakes);
        let mut rest = rest.into_iter();
        let mut shafts = Vec::new();
        let brakes = car.brake_torques(&m.world, &m.train).unwrap();
        // The axles of a trailer come after the driveline of the vehicle.
        let own = car
            .trailer()
            .map_or(axle_shafts.len(), |t| 2 * t.first_axle);
        for (pair, brakes) in axle_shafts[..own].chunks(2).zip(brakes.chunks(2)) {
            shafts.extend(pair);
            shafts.extend(rest.by_ref().take(brakes.iter().flatten().count()));
        }
        assert_eq!(rest.next(), None);
        shafts.extend(driveline);
        shafts.extend(&axle_shafts[own..]);
        shafts.extend(power);
        assert_eq!(shafts.len(), r.inertias.len());
        for (&id, inertia) in shafts.iter().zip(&r.inertias) {
            let ours = m.train.shafts[id].inertia;
            assert!((ours - inertia).abs() <= 1e-12 * inertia, "shaft {id}");
        }
        Self { bodies, shafts }
    }

    /// The violation of the planetary link `id` of the port at the compiled shaft angles, which start at 0.
    fn violation(&self, m: &ModelVehicle, id: usize, r: &Row) -> f64 {
        let (shafts, ratios) = m.train.links[id].planetary_parts().unwrap();
        let angle = |id| r.shafts[self.shafts.iter().position(|s| *s == id).unwrap()][0];
        shafts.iter().zip(ratios).map(|(&s, k)| k * angle(s)).sum()
    }
}

/// Write the compiled state `r` into the scene.
fn restart(m: &mut ModelVehicle, maps: &Maps, r: &Row) {
    // The port measures the turn or the travel of the chassis relative to the link.
    let setpoints: Vec<SetpointState> = r
        .steering
        .iter()
        .map(|s| SetpointState {
            value: -s[0],
            rate: -s[1],
            clock: r.time,
            last_x: r.last_sync,
            updated: (r.step > 0).then_some(-s[0]),
        })
        .collect();
    let bodies = maps.bodies.iter().zip(&r.bodies).map(|(&(id, turn), b)| {
        let motion = BodyMotion {
            position: vec3(b),
            rotation: Quat::new(b[3], b[4], b[5], b[6]) * turn,
            velocity: vec3(&b[7..]),
            angular_velocity: vec3(&b[10..]),
        };
        (id, motion)
    });
    // The outside wheels of the Kraz come after all inside ones; the compiled order goes from axle to axle.
    let order: Vec<usize> = if m.vehicle.trailer().is_some() {
        [0..4, 6..8, 10..16, 4..6, 8..10]
            .into_iter()
            .flatten()
            .collect()
    } else {
        (0..r.tires.len()).collect()
    };
    let tires = order.iter().map(|&i| r.tires[i]).map(|t| TireHistory {
        bristles: [t[0], t[1]],
        lagged: Some([vec3(&t[2..]), vec3(&t[5..])]),
    });
    let shafts = m.vehicle.power.is_some();
    let of_shafts = |x: f64| if shafts { x } else { 0. };
    let state = VehicleState {
        bodies: bodies.collect(),
        shafts: maps.shafts.iter().copied().zip(r.shafts.clone()).collect(),
        tires: tires.collect(),
        brakes: r.brakes.clone(),
        gear: if shafts { r.gear } else { 0 },
        shift_elapsed: of_shafts(r.shift_elapsed),
        output_torque: of_shafts(r.output_torque),
        throttle: of_shafts(r.throttle),
        steering: Some(setpoints[0]),
    };
    let car = &mut m.vehicle;
    car.restart_from(&mut m.world, &mut m.train, &state)
        .unwrap();
    for (i, s) in setpoints.iter().enumerate().skip(1) {
        car.set_steering_setpoint(&mut m.world, i, *s).unwrap();
    }
    // The first step takes the drag of its own state.
    if r.step > 0 && r.drag != 0. {
        let force = r.drag * Vec3::X;
        let drag = ChassisLoad {
            force,
            ..Default::default()
        };
        car.set_held_load(0, drag).unwrap();
    }
    if car.simple_powertrain().is_some() {
        let [motor_speed, motorshaft_torque, motorshaft_speed, driveshaft_torque] = r.power;
        let last = PowertrainQueries {
            motor_speed,
            motorshaft_torque,
            motorshaft_speed,
            driveshaft_torque,
            gear: r.gear,
            gear_ratio: 1.,
            ..Default::default()
        };
        car.set_simple_powertrain_state(r.gear, last).unwrap();
    }
    if car.car.line.locks.is_empty() {
        car.set_driveshaft_speed(r.driveshaft).unwrap();
    }
}

/// The errors of the scene against the compiled state `r`.
fn errors(m: &ModelVehicle, maps: &Maps, r: &Row) -> Errors {
    let mut e = [0_f64; 6];
    let mut note = |kind: usize, x: f64| {
        assert!(x.is_finite());
        e[kind] = e[kind].max(x.abs());
    };
    for (&(id, turn), c) in maps.bodies.iter().zip(&r.bodies) {
        let b = &m.world.bodies()[id];
        let q = b.orientation * turn.conjugate();
        let sign = (q.w * c[3] + q.x * c[4] + q.y * c[5] + q.z * c[6]).signum();
        for (kind, d) in [
            (0, b.position - vec3(c)),
            (1, sign * Vec3::new(q.x, q.y, q.z) - vec3(&c[4..])),
            (2, b.velocity - vec3(&c[7..])),
            (3, b.angular_velocity - vec3(&c[10..])),
        ] {
            [d.x, d.y, d.z].into_iter().for_each(|x| note(kind, x));
        }
        note(1, sign * q.w - c[3]);
    }
    for (&id, c) in maps.shafts.iter().zip(&r.shafts) {
        note(4, m.train.shafts[id].speed - c[1]);
    }
    let car = &m.vehicle;
    note(4, car.driveshaft_speed(&m.train).unwrap() - r.driveshaft);
    let gear = match car.simple_powertrain() {
        Some(p) => p.gear(),
        None => car.gear(&m.train).unwrap(),
    };
    if gear != r.gear {
        e[5] = f64::INFINITY;
        return e;
    }
    let torque = car.powertrain_output_torque(&m.train).unwrap();
    note(
        5,
        (torque - r.output_torque) / r.output_torque.abs().max(1.),
    );
    e
}

/// Take the 20 steps of a window from its compiled start row and compare the state with the row at its end.
fn window(mut m: ModelVehicle, maps: &Maps, r: &Reference, k: usize) -> Errors {
    let (start, end) = (&r.starts[k], &r.ends[k]);
    assert_eq!(start.step + ROW_STEPS, end.step);
    restart(&mut m, maps, start);
    let mut t = start.time;
    for _ in 0..ROW_STEPS {
        m.synchronize(&inputs(t)).unwrap();
        m.advance(TIME_STEP).unwrap();
        if chrono_rs::math::ANGLE_PROBE.get().is_some() {
            TRACE.with_borrow_mut(|trace| {
                for &id in &maps.shafts {
                    trace.push(format!(
                        "shaft {t:.17} {id} {:.17e}",
                        m.train.shafts[id].speed
                    ));
                }
                for &(id, _) in &maps.bodies {
                    let body = &m.world.bodies()[id];
                    trace.push(format!(
                        "body {t:.17} {id} {:?} {:?} {:?} {:?}",
                        body.position, body.orientation, body.velocity, body.angular_velocity
                    ));
                }
            });
        }
        t += TIME_STEP;
    }
    // GetBrakeTorque over the largest torque of the class, 0 for a wheel without a brake. Every brake of a vehicle has
    // the same command.
    let torques = m.vehicle.brake_torques(&m.world, &m.train).unwrap();
    assert_eq!(torques.len(), end.brakes.len());
    let command = end.brakes.iter().fold(0., |a: f64, b| a.max(*b));
    for (torque, ratio) in torques.iter().zip(&end.brakes) {
        assert_eq!(torque.unwrap_or(0.) > 0., *ratio > 0.);
        assert!(*ratio == command || torque.is_none());
    }
    errors(&m, maps, end)
}

/// The errors of every window of a variant without one of its options.
fn windows(variant: usize, without: Option<Choice>) -> [Errors; WINDOWS] {
    let mut r = reference(variant);
    if without == Some(Choice::Drag) {
        r.starts.iter_mut().for_each(|s| s.drag = 0.);
    }
    let base = scene(variant, r.height, without);
    let maps = Maps::new(&base, &r);
    // A replay leaves out only a recovery that is zero in the compiled run.
    let recovers = |id: &usize| {
        base.train
            .phased_planetary_state(*id)
            .unwrap()
            .avoid_phase_drift
    };
    let differentials = base.vehicle.car.line.differentials.iter().copied();
    for id in differentials.filter(|id| !recovers(id)) {
        for row in r.starts.iter().chain(&r.ends) {
            let violation = maps.violation(&base, id, row);
            assert!(violation.abs() < 1e-14, "{}: {violation:e}", name(variant));
        }
    }
    let mut out = [[0.; 6]; WINDOWS];
    std::thread::scope(|scope| {
        for (k, out) in out.iter_mut().enumerate() {
            let (base, maps, r) = (base.clone(), &maps, &r);
            scope.spawn(move || *out = window(base, maps, r, k));
        }
    });
    out
}

fn show(e: &Errors) -> String {
    e.map(|x| format!("{x:.1e}")).join(", ")
}

fn exceeds(k: usize, variant: usize, e: &Errors) -> bool {
    let bounds = measured(variant, k).into_iter().zip(ROUNDING);
    e.iter()
        .zip(bounds)
        .any(|(e, (m, r))| *e > (MARGIN * m).max(r))
}

fn replay(variant: usize) {
    for (k, e) in windows(variant, None).iter().enumerate() {
        println!("{variant} {} window {k}: [{}]", name(variant), show(e));
        assert!(
            !exceeds(k, variant, e),
            "{} window {k}: {}",
            name(variant),
            show(e)
        );
    }
}

/// With the solver of the compiled run (Barzilai-Borwein) the phase recovery of two locked differentials on one axle stays:
/// the shaft speeds follow the compiled ones, where the projected sweeps end up to 3e-4 rad/s away.
#[test]
fn the_recovery_of_locked_differentials_on_one_axle_follows_the_compiled_solver() {
    // The Duro replays with this solver in any case.
    let swept = (0..VARIANTS).filter(|&v| with_options(v) && projected_sweeps(name(v)));
    let shared: Vec<_> = swept
        .map(|v| (v, scene(v, reference(v).height, None)))
        .filter(|(_, m)| !shared_differentials(m).is_empty())
        .collect();
    let names: Vec<_> = shared.iter().map(|(v, _)| name(*v)).collect();
    let wrappers = ["G500", "U401", "UAZBUS", "UAZBUS_SAE", "LMTV", "U401"];
    assert_eq!(names, wrappers);
    std::thread::scope(|scope| {
        for (variant, mut m) in shared {
            scope.spawn(move || {
                for id in shared_differentials(&m) {
                    assert!(m.train.set_phase_correction(id, true));
                }
                m.world.joint_solver = Solver::ChronoBb;
                let r = reference(variant);
                let maps = Maps::new(&m, &r);
                let e = window(m, &maps, &r, 0);
                println!("{variant} {} with recovery: [{}]", name(variant), show(&e));
                assert!(e[4] < 1e-6, "{}: {}", name(variant), show(&e));
            });
        }
    });
}

/// The number of bodies and shafts that the wrapper of a variant builds without one of its options.
fn counts(variant: usize, without: Option<Choice>) -> [usize; 2] {
    let m = scene(variant, 1., without);
    [m.world.bodies().len(), m.train.shafts.len()]
}

/// A replay without an option of its variant leaves the bounds, so that each option reaches the vehicle; the other
/// brake type and the simple-map powertrain change the shafts of the vehicle.
#[test]
fn each_option_is_needed() {
    use Choice::*;
    let needed = |variant: usize, option: Choice| {
        let missed = windows(variant, Some(option));
        let left = (0..WINDOWS).any(|k| exceeds(k, variant, &missed[k]));
        assert!(left, "{} without {option:?}", name(variant));
    };
    needed(41, Motor);
    needed(42, TireStep);
    needed(43, Envelope);
    for (i, name) in NAMES.iter().enumerate() {
        let (defaults, options) = (2 * i, 2 * i + 1);
        needed(defaults, TireStep);
        needed(options, Drag);
        if *name != "Sedan" {
            needed(options, Envelope);
        }
        // The Gator has the simple driveline without a clutch and CityBus no LockAxleDifferential.
        if !matches!(*name, "Gator" | "CityBus") {
            needed(options, AxleLock);
        }
        // Both axle differentials of the other shaft drivelines turn the rear axle at one speed.
        if name.starts_with("mrole") {
            needed(options, CentralLock);
        }
        // BMW_E90, Cherokee, U401 and Duro build shaft brakes for both types; those ignore the flag.
        match *name {
            "Sedan" | "Gator" | "CityBus" | "LMTV" | "mrole_Full" => needed(defaults, BrakeLocking),
            "G500" | "UAZBUS" => needed(options, BrakeLocking),
            "mrole_Reduced" => {
                needed(defaults, BrakeLocking);
                needed(options, BrakeLocking);
            }
            _ => {}
        }
        let all = counts(options, None);
        let brakes = [
            "Sedan",
            "G500",
            "Gator",
            "CityBus",
            "UAZBUS",
            "LMTV",
            "mrole_Full",
        ];
        assert_eq!(counts(options, Some(Brake)) != all, brakes.contains(name));
        let powered = name.starts_with("mrole") || *name == "LMTV";
        assert_eq!(counts(options, Some(SimpleMap)) != all, powered);
    }
    // The hang-on clutch of the 6WD and the front group clutch of the 8WD driveline are not the other central clutches.
    for variant in [33, 34] {
        needed(variant, CentralLock);
    }
    // MTV with leaf springs and with the walking beam axles.
    for defaults in [37, 39] {
        needed(defaults, TireStep);
        needed(defaults, BrakeLocking);
        for option in [Drag, Envelope, AxleLock] {
            needed(defaults + 1, option);
        }
    }
}

/// The drive type and the rear suspension select the shafts, the clutches and the bodies of the vehicle: a wrapper
/// without its setting differs from the compiled one in their numbers, except for the two 2WD drivelines, which turn
/// another axle, and the simple drivelines, which have other driven axles.
#[test]
fn each_setting_changes_the_vehicle() {
    let size = |m: &VehicleModel| {
        let v = m.initialize().unwrap();
        (
            v.world.bodies().len(),
            v.train.shafts.len(),
            v.vehicle.car.driven.clone(),
        )
    };
    for (i, (name, _, set)) in SETTINGS.into_iter().enumerate() {
        let mut m = VehicleModel::new(name).unwrap();
        m.set_tire_type(TireKind::TMeasy);
        let before = size(&m);
        set(&mut m);
        // The MTV and the Kraz with their defaults, the values of the ARTcar and the tires of the U401.
        let same = matches!(i, 9 | 10 | 13..=16);
        assert_eq!(before != size(&m), !same, "{name} {i}");
    }
    let mut m = VehicleModel::new("LMTV").unwrap();
    assert!(!m.use_walking_beam_rear_suspension(true));
}

macro_rules! replays {
    ($($defaults:ident $options:ident $wrapper:literal)*) => {$(
        #[test]
        fn $defaults() {
            replay(2 * $wrapper);
        }
        #[test]
        fn $options() {
            replay(2 * $wrapper + 1);
        }
    )*};
    ($($test:ident = $variant:literal)*) => {$(
        #[test]
        fn $test() {
            replay($variant);
        }
    )*};
}
replays! {
    mrole_reduced_fwd_with_shaft_brakes_follows_the_compiled_wrapper = 28
    mrole_reduced_rwd_follows_the_compiled_wrapper = 29
    mrole_reduced_simple_driveline_follows_the_compiled_wrapper = 30
    mrole_full_fwd_follows_the_compiled_wrapper = 31
    mrole_full_rwd_follows_the_compiled_wrapper = 32
    mrole_full_awd6_follows_the_compiled_wrapper = 33
    mrole_full_awd8_follows_the_compiled_wrapper = 34
    mrole_full_simple_driveline_follows_the_compiled_wrapper = 35
    mrole_full_simple_xwd_follows_the_compiled_wrapper = 36
    mtv_follows_the_compiled_wrapper = 37
    mtv_with_options_follows_the_compiled_wrapper = 38
    mtv_walking_beam_follows_the_compiled_wrapper = 39
    mtv_walking_beam_with_options_follows_the_compiled_wrapper = 40
    artcar_with_motor_and_tire_options_follows_the_compiled_wrapper = 41
    kraz_follows_the_compiled_wrapper = 42
    kraz_with_options_follows_the_compiled_wrapper = 43
    u401_with_fiala_tires_follows_the_compiled_wrapper = 44
}
replays! {
    sedan_follows_the_compiled_wrapper sedan_with_options_follows_the_compiled_wrapper 0
    bmw_e90_follows_the_compiled_wrapper bmw_e90_with_options_follows_the_compiled_wrapper 1
    artcar_follows_the_compiled_wrapper artcar_with_options_follows_the_compiled_wrapper 2
    g500_follows_the_compiled_wrapper g500_with_options_follows_the_compiled_wrapper 3
    gator_follows_the_compiled_wrapper gator_with_options_follows_the_compiled_wrapper 4
    citybus_follows_the_compiled_wrapper citybus_with_options_follows_the_compiled_wrapper 5
    cherokee_follows_the_compiled_wrapper cherokee_with_options_follows_the_compiled_wrapper 6
    u401_follows_the_compiled_wrapper u401_with_options_follows_the_compiled_wrapper 7
    uazbus_follows_the_compiled_wrapper uazbus_with_options_follows_the_compiled_wrapper 8
    uazbus_sae_follows_the_compiled_wrapper uazbus_sae_with_options_follows_the_compiled_wrapper 9
    duro_follows_the_compiled_wrapper duro_with_options_follows_the_compiled_wrapper 10
    lmtv_follows_the_compiled_wrapper lmtv_with_options_follows_the_compiled_wrapper 11
    mrole_reduced_follows_the_compiled_wrapper mrole_reduced_with_options_follows_the_compiled_wrapper 12
    mrole_full_follows_the_compiled_wrapper mrole_full_with_options_follows_the_compiled_wrapper 13
}

/// The constructor with a ChSystem*: the vehicle goes after the bodies of the given system, whose contact law stays,
/// and has the masses, places and velocities of the compiled vehicle bit for bit as in a system of its own.
#[test]
fn a_wrapper_in_a_given_system_has_the_compiled_bodies() {
    for variant in 0..VARIANTS {
        let r = reference(variant);
        let own = scene(variant, r.height, None);
        Maps::new(&own, &r);
        let mut world = System::new(Vec3::new(0., 0., -9.81));
        assert!(world.set_smc(Some(Smc::default())));
        world.add_body(Body::new(2., Vec3::new(-50., 0., 5.)).unwrap());
        let (mut train, mut links) = (Train::default(), Couplings::default());
        let vehicle = model(variant, r.height, None)
            .initialize_in(&mut world, &mut train, &mut links)
            .unwrap();
        assert!(world.smc().is_some(), "{}", name(variant));
        assert_eq!(vehicle.body_range(), 1..own.world.bodies().len() + 1);
        for (a, b) in own.world.bodies().iter().zip(&world.bodies()[1..]) {
            assert_eq!(a.mass(), b.mass());
            assert_eq!((a.position, a.orientation), (b.position, b.orientation));
            assert_eq!(
                (a.velocity, a.angular_velocity),
                (b.velocity, b.angular_velocity)
            );
        }
    }
}

/// The compiled Kraz starts its trailer at rest (ChChassis.cpp:294-330) and ignores the wheel speeds of
/// `SetInitWheelAngVel` (Kraz.cpp:93), which the variant 43 shows. As documented the whole road train moves with
/// `SetInitFwdVel` and every wheel has its speed, those of the trailer that of the last axle of the tractor.
#[test]
fn the_kraz_starts_as_one_road_train() {
    let mut m = VehicleModel::new("Kraz").unwrap();
    assert!(m.set_init_fwd_vel(4.));
    assert!(m.set_init_wheel_ang_vels(&[6., 6.5, 7., 7.5, 8., 8.5]));
    for quirks in [false, true] {
        m.set_compiled_quirks(quirks);
        let v = m.initialize().unwrap();
        assert!(v.vehicle.trailer().is_some());
        for (id, body) in v.world.bodies().iter().enumerate() {
            let moving = !quirks || id == v.chassis_body();
            let expected = if moving { 4. * Vec3::X } else { Vec3::ZERO };
            assert!((body.velocity - expected).norm() < 1e-12, "{quirks} {id}");
        }
        let speeds = v.vehicle.wheel_omegas(&v.train).unwrap();
        let expected = [6., 6.5, 7., 7.5, 8., 8.5, 8., 8.5, 8., 8.5, 8., 8.5];
        let factor = if quirks { 0. } else { -1. };
        assert_eq!(speeds, expected.map(|x| factor * x));
    }
    // Four speeds are not those of three axles; the trailer has no other tire, brake or engine class.
    m.set_compiled_quirks(false);
    assert!(m.set_init_wheel_ang_vels(&[6.; 4]));
    assert_eq!(m.initialize().err(), Some(ModelError::Invalid));
    let mut m = VehicleModel::new("Kraz").unwrap();
    m.set_tire_type(TireKind::Rigid);
    assert_eq!(m.initialize().err(), Some(ModelError::NoTireClass));
}

/// `SetMaxMotorVoltageRatio`, `SetStallTorque` and `SetTireRollingResistance` belong to the ARTcar; values that are not
/// positive and finite are refused and leave the options.
#[test]
fn other_wrappers_and_values_refuse_the_artcar_options() {
    assert!(!VehicleModel::new("Sedan")
        .unwrap()
        .set_artcar_options(ARTCAR));
    let mut m = VehicleModel::new("ARTcar").unwrap();
    assert!(m.set_artcar_options(ARTCAR));
    let own = m;
    for bad in [0., -1., f64::NAN, f64::INFINITY] {
        for i in 0..3 {
            let mut o = ARTCAR;
            *[
                &mut o.voltage_ratio,
                &mut o.stall_torque,
                &mut o.rolling_resistance,
            ][i] = bad;
            // No rolling resistance is a value.
            assert_eq!(m.set_artcar_options(o), i == 2 && bad == 0.);
        }
    }
    assert!(m.set_artcar_options(ARTCAR));
    assert_eq!(m, own);
}

/// The state after Initialize against the first state row, before any restart: masses, axle and steering counts, and
/// the speeds of all bodies and shafts, which hold `SetInitFwdVel` and `SetInitWheelAngVel`. The positions are compared
/// by [Maps::new].
#[test]
fn the_initial_state_matches_the_compiled_wrapper() {
    for variant in 0..VARIANTS {
        let r = reference(variant);
        let m = scene(variant, r.height, None);
        let maps = Maps::new(&m, &r);
        let e = errors(&m, &maps, &r.starts[0]);
        println!("{variant} {} start: {}", name(variant), show(&e));
        // mrole_Vehicle.h:43 returns 4 for the two axles of mrole_VehicleReduced too.
        let axles = if name(variant) == "mrole_Reduced" {
            2
        } else {
            r.axles
        };
        let trailer = m.vehicle.trailer();
        let trailing = if trailer.is_some() { 3 } else { 0 };
        assert_eq!(m.vehicle.axle_count(), axles + trailing);
        // GetChassis()->GetBody()->GetFrameRefToAbs is the frame of SetInitPosition here, turned about Z by the start
        // angle, with the speed of SetInitFwdVel along its X axis.
        let frame = m.ref_frame().unwrap();
        let start = model(variant, r.height, None);
        let o = start.options();
        let gap = (frame.frame.position - o.init_position.position).norm();
        let turn = frame.frame.rotation.conjugate() * o.init_position.rotation;
        let speed = o.init_position.rotation.rotate(Vec3::X * o.init_fwd_vel) - frame.velocity;
        assert!(gap <= 1e-12 && turn.vector().norm() <= 1e-12 && speed.norm() <= 1e-11);
        assert_eq!(m.vehicle.steerings().count(), r.starts[0].steering.len());
        let own = trailer.map_or(r.masses.len(), |t| t.first_body);
        let mut sum: f64 = r.masses[..own].iter().sum();
        assert!((m.mass().unwrap() - sum).abs() <= 1e-12 * sum);
        if name(variant) == "Duro" {
            // Duro_Vehicle adds the two rockers and the four rods of its roll stabilizer to the system only.
            sum -= r.masses[r.masses.len() - 6..].iter().sum::<f64>();
        }
        // GetMass of some suspension classes miscounts bodies: Axle::compiled_mass names them.
        let miscounted: f64 = (0..axles)
            .map(|i| {
                let a = m.vehicle.suspension(i).unwrap();
                a.compiled_mass(&m.world).unwrap() - a.mass(&m.world).unwrap()
            })
            .sum();
        assert!(
            (sum + miscounted - r.mass).abs() <= 1e-12 * sum,
            "{}",
            name(variant)
        );
        assert!(r.tire_mass > 0.);
        assert!(e[2..].iter().all(|x| *x <= 1e-11), "{}", name(variant));
    }
}

// Disposable hosted comparison. The normal BMW replay still runs unchanged.
thread_local! {
    static TRACE: std::cell::RefCell<Vec<String>> = const { std::cell::RefCell::new(Vec::new()) };
    static CONTROL: std::cell::Cell<&'static str> = const { std::cell::Cell::new("baseline") };
}

fn record_angle(name: &str, y: f64, x: f64, native: f64, portable: f64) -> f64 {
    let control = CONTROL.get();
    let family = name.split('-').next().unwrap();
    let replace = control == "all"
        || control == family
        || (control == "inputs" && matches!(family, "driver" | "pose"))
        || (control == "mechanics" && matches!(family, "joint" | "torsion"));
    let chosen = if replace { portable } else { native };
    TRACE.with_borrow_mut(|trace| {
        trace.push(format!(
            "{name} {y:.17e} {x:.17e} {chosen:.17e} {native:.17e} {portable:.17e}"
        ));
    });
    chosen
}

#[test]
fn bmw_angle_controls() {
    let Some(dir) = std::env::var_os("CHRONO_PORTABILITY_DIR") else {
        return;
    };
    let dir = std::path::PathBuf::from(dir);
    let r = reference(2);
    for control in [
        "baseline",
        "driver",
        "pose",
        "inputs",
        "torsion",
        "joint",
        "mechanics",
        "all",
    ] {
        CONTROL.set(control);
        chrono_rs::math::ANGLE_PROBE.set(Some(record_angle));
        let car = scene(2, r.height, None);
        let maps = Maps::new(&car, &r);
        let error = window(car, &maps, &r, 3);
        chrono_rs::math::ANGLE_PROBE.set(None);
        let mut trace = TRACE.take();
        trace.push(format!(
            "errors {error:?} exceeds={}",
            exceeds(3, 2, &error)
        ));
        std::fs::write(dir.join(format!("bmw-{control}.txt")), trace.join("\n")).unwrap();
    }
}
