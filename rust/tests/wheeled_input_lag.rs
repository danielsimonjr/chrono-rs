//! `WheeledVehicle::set_steering_lag` and `set_load_lag`: the rack input and the chassis loads that the compiled
//! ChWheeledVehicle applies one step late in a system without contacts (src/tests/rust/wheeled-input-lag.sh,
//! wheeled-input-lag.csv: the format and the scene stand there). Variant 0 is the compiled order, which the two
//! switches give; variant 1 updates the system between Synchronize and Advance, so that no input is late, which is the
//! default of the port.
//!
//! A free run of 30 steps from Initialize with 4096 iterations on both sides. Bounds, declared before the comparison:
//! 1e-9 in m, m/s and rad/s for each column.
use chrono_rs::{
    coupled::Couplings,
    joints::Solver,
    math::{Frame, Quat, Vec3},
    physics::{BbContactSettings, System},
    shaft::checkpoint::Train,
    vehicle_core::DriverCommands,
    wheeled::{ChassisLoad, VehicleSpec, WheeledVehicle},
};
use std::collections::BTreeMap;

const BOUND: f64 = 1e-9;
const STEPS: usize = 30;

fn data(path: &str) -> String {
    let root = env!("CARGO_MANIFEST_DIR");
    std::fs::read_to_string(format!("{root}/../data/vehicle/hmmwv/{path}.json")).unwrap()
}

#[derive(Clone)]
struct Scene {
    world: System,
    train: Train,
    links: Couplings,
    car: WheeledVehicle,
}

fn scene(lag: bool) -> Scene {
    let texts = [
        "chassis/HMMWV_Chassis",
        "steering/HMMWV_RackPinion",
        "suspension/HMMWV_DoubleWishboneFront",
        "suspension/HMMWV_DoubleWishboneRear",
        "wheel/HMMWV_Wheel",
        "brake/HMMWV_BrakeSimple_Front",
        "brake/HMMWV_BrakeSimple_Rear",
        "driveline/HMMWV_Driveline2WD",
    ]
    .map(|p| (format!("hmmwv/{p}.json"), data(p)));
    let parts: BTreeMap<&str, &str> = texts.iter().map(|(k, v)| (&**k, &**v)).collect();
    let text = data("vehicle/HMMWV_Vehicle").replace("HMMWV_PitmanArm", "HMMWV_RackPinion");
    let spec = VehicleSpec::from_json(&text, &parts).unwrap();
    let mut world = System::new(-9.81 * Vec3::Z);
    world.joint_solver = Solver::ChronoBb;
    assert!(world.set_bb_contact_settings(BbContactSettings {
        max_iterations: 4096,
        ..Default::default()
    }));
    assert!(world.set_max_penetration_recovery_speed(Some(0.6)));
    let (mut train, mut links) = (Train::default(), Couplings::default());
    let frame = Frame::new(Vec3::new(0., 0., 5.), Quat::IDENTITY);
    let systems = (&mut world, &mut train, &mut links);
    let mut car = WheeledVehicle::install(&spec, None, systems, frame, 20.).unwrap();
    car.set_aerodynamic_drag(&mut world, 0.6, 50., 1.2).unwrap();
    car.set_steering_lag(&mut world, lag).unwrap();
    car.set_load_lag(lag);
    Scene {
        world,
        train,
        links,
        car,
    }
}

fn row(s: &Scene) -> Vec<f64> {
    let chassis = s.world.body(s.car.car.chassis.body).unwrap();
    let k = s.car.car.chassis.kinematics(&s.world).unwrap();
    let Some(chrono_rs::joints::Joint::Drive(rack)) =
        s.world.joints.get(s.car.car.steering.actuator())
    else {
        panic!("no rack")
    };
    let rack = rack.steering_state(s.world.bodies()).unwrap();
    let (x, v, w) = (chassis.position, chassis.velocity, k.rates());
    vec![
        rack.displacement,
        rack.velocity,
        x.x,
        x.y,
        x.z,
        v.x,
        v.y,
        v.z,
        w.x,
        w.y,
        w.z,
    ]
}

/// Take step `i` of the generator.
fn step(s: &mut Scene, i: usize) {
    let load = ChassisLoad {
        force: Vec3::new(0., 1e4 * i as f64, 0.),
        point: Vec3::new(1., 0., 0.3),
        torque: Vec3::new(0., 0., 400. * i as f64),
    };
    match i {
        0..15 => {}
        15 => assert_eq!(s.car.add_external_load(&mut s.world, load), Some(1)),
        _ => s.car.set_external_load(1, load).unwrap(),
    }
    let mut d = DriverCommands::default();
    assert!(d.set_steering(match i {
        0..3 => 0.,
        3..11 => 0.4,
        _ => -0.2,
    }));
    s.car.synchronize(&mut s.world, &mut s.train, &d).unwrap();
    s.car
        .advance(&mut s.world, &mut s.train, &mut s.links, 1e-3)
        .unwrap();
}

/// The largest error over the steps of each column against a variant of the table.
fn errors(lag: bool, variant: usize) -> Vec<f64> {
    let table: Vec<Vec<f64>> = include_str!("wheeled-input-lag.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .filter(|r: &Vec<f64>| r[0] == variant as f64)
        .collect();
    assert_eq!(table.len(), STEPS + 1);
    let mut s = scene(lag);
    let mut worst = vec![0f64; 11];
    for (i, c) in table.iter().enumerate() {
        assert_eq!(c[1], i as f64);
        let r = row(&s);
        assert_eq!(r.len() + 2, c.len());
        for (w, (r, c)) in worst.iter_mut().zip(r.iter().zip(&c[2..])) {
            *w = w.max((r - c).abs());
        }
        if i < STEPS {
            step(&mut s, i);
        }
    }
    worst
}

#[test]
fn the_switches_give_the_compiled_order() {
    let e = errors(true, 0);
    eprintln!("with the lags {e:?}");
    assert!(e.iter().all(|e| *e <= BOUND), "{e:?}");
}

#[test]
fn the_default_applies_each_input_at_once() {
    let e = errors(false, 1);
    eprintln!("without the lags {e:?}");
    assert!(e.iter().all(|e| *e <= BOUND), "{e:?}");
}

/// Each switch alone leaves the compiled motion: the rack by the speed of a steering step, the loads by the speed.
#[test]
fn each_switch_is_needed() {
    let (late, now) = (errors(false, 0), errors(true, 1));
    for e in [late, now] {
        assert!(e[1] > 0.1 && e[6] > 1e-3 && e[5] > 1e-7, "{e:?}");
    }
}

/// A saved vehicle continues with its lagged inputs, bit for bit, also between Synchronize and Advance.
#[test]
fn a_saved_vehicle_keeps_its_late_inputs() {
    for lag in [false, true] {
        let mut s = scene(lag);
        for i in 0..17 {
            step(&mut s, i);
        }
        assert_eq!(s.car.load_lag(), lag);
        let bytes = s.car.save_state().unwrap();
        let mut other = scene(!lag);
        for i in 0..16 {
            step(&mut other, i);
        }
        other.world = s.world.clone();
        other.train = s.train.clone();
        other
            .car
            .restore_state(&bytes, &other.world, &other.train)
            .unwrap();
        assert_eq!(other.car, s.car);
        for cut in 1..bytes.len() {
            let before = other.car.clone();
            assert!(other
                .car
                .restore_state(&bytes[..cut], &s.world, &s.train)
                .is_none());
            assert_eq!(other.car, before);
        }
        for i in 17..20 {
            step(&mut s, i);
            step(&mut other, i);
        }
        assert_eq!(row(&s), row(&other));
    }
}

/// A restart forgets the inputs of the motion before it: the next step takes the present ones.
#[test]
fn a_restart_takes_the_present_inputs() {
    use chrono_rs::wheeled::{BodyMotion, VehicleState};
    let mut late = scene(true);
    for i in 0..12 {
        step(&mut late, i);
    }
    let body = |(id, b): (usize, &chrono_rs::physics::Body)| {
        let motion = BodyMotion {
            position: b.position,
            rotation: b.orientation,
            velocity: b.velocity,
            angular_velocity: b.angular_velocity,
        };
        (id, motion)
    };
    let state = VehicleState {
        bodies: late.world.bodies().iter().enumerate().map(body).collect(),
        shafts: Vec::new(),
        tires: Vec::new(),
        brakes: Vec::new(),
        gear: 0,
        shift_elapsed: 0.,
        output_torque: 0.,
        throttle: 0.,
        steering: None,
    };
    let mut now = late.clone();
    now.car.set_steering_lag(&mut now.world, false).unwrap();
    now.car.set_load_lag(false);
    for s in [&mut late, &mut now] {
        s.car
            .restart_from(&mut s.world, &mut s.train, &state)
            .unwrap();
        // A steering step: the lagged rack would hold the input of step 11.
        step(s, 5);
    }
    assert_eq!(row(&late), row(&now));
}

/// [WheeledVehicle::set_held_load] gives a restart the drag of the synchronization before, so that it goes on as the
/// motion without a restart; without it the first step takes the present drag. At 20 m/s the drag of 7200 N slows the
/// 2.5 t vehicle by a = 3 m/s², so that the drag of one step h later changes the speed by 2 a² h² / v = 9e-7 m/s
/// (measured: 0 with the held load and 9.8e-7 without).
#[test]
fn a_restart_with_the_held_load_continues_the_motion() {
    use chrono_rs::wheeled::{BodyMotion, VehicleState};
    let mut s = scene(true);
    for i in 0..13 {
        step(&mut s, i);
    }
    let motion = s.car.car.chassis.kinematics(&s.world).unwrap();
    let force = motion.drag_force(0.6, 50., 1.2).unwrap();
    step(&mut s, 13);
    let body = |(id, b): (usize, &chrono_rs::physics::Body)| {
        let motion = BodyMotion {
            position: b.position,
            rotation: b.orientation,
            velocity: b.velocity,
            angular_velocity: b.angular_velocity,
        };
        (id, motion)
    };
    let state = VehicleState {
        bodies: s.world.bodies().iter().enumerate().map(body).collect(),
        shafts: Vec::new(),
        tires: Vec::new(),
        brakes: Vec::new(),
        gear: 0,
        shift_elapsed: 0.,
        output_torque: 0.,
        throttle: 0.,
        steering: None,
    };
    let drag = ChassisLoad {
        force,
        ..Default::default()
    };
    let end = |held: Option<ChassisLoad>, restart: bool| {
        let mut s = s.clone();
        if restart {
            s.car
                .restart_from(&mut s.world, &mut s.train, &state)
                .unwrap();
        }
        if let Some(load) = held {
            s.car.set_held_load(0, load).unwrap();
        }
        step(&mut s, 14);
        row(&s)
    };
    let largest = |a: Vec<f64>| {
        let b = end(None, false);
        a.iter()
            .zip(b)
            .map(|(a, b)| (a - b).abs())
            .fold(0., f64::max)
    };
    let (kept, lost) = (largest(end(Some(drag), true)), largest(end(None, true)));
    println!("with the held load {kept:e}, without {lost:e}");
    assert!(kept <= 1e-12 && lost > 5e-7);
    // Refused without a change: another index, a value that is not finite, a vehicle without the lag.
    let mut car = s.car.clone();
    let nan = ChassisLoad {
        torque: Vec3::new(0., f64::NAN, 0.),
        ..drag
    };
    assert_eq!(car.set_held_load(1, drag), None);
    assert_eq!(car.set_held_load(0, nan), None);
    assert_eq!(car, s.car);
    car.set_load_lag(false);
    assert_eq!(car.set_held_load(0, drag), None);
}
