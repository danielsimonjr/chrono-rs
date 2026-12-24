//! A free HMMWV chassis carries both reduced wishbones with bare rims or HMMWV Fiala or TMeasy tires.
//! Compare pre-step tire loads and post-step motion on a split-friction road.
use chrono_rs::{
    controller::PathSteering,
    coupled::Couplings,
    curve::BezierCurve,
    driveline::{differential_power, ShaftSpec},
    driver::ClosedLoopDriver,
    math::{Frame, Quat, Vec3},
    physics::System,
    steering::{set_rack_speed_limit, set_steering, steering_state},
    wheel::{FialaTire, WheelSpec},
};

const DT: f64 = 0.0005;
#[path = "common/vehicle_bench.rs"]
mod vehicle_bench;
use vehicle_bench::{vehicle_bench, Bench, FIALA, RIM};

const DRIVE: &str = include_str!("../../data/vehicle/hmmwv/driveline/HMMWV_Driveline2WD.json");

fn xyz(v: Vec3) -> [f64; 3] {
    [v.x, v.y, v.z]
}
fn momentum(world: &System) -> Vec3 {
    world
        .bodies()
        .iter()
        .fold(Vec3::ZERO, |p, b| p + b.velocity * b.mass())
}

#[test]
fn free_chassis_and_both_axles() {
    sweep(0.05, None, Drive::Bare, include_str!("vehicle-free.csv"));
    sweep(
        0.08,
        Some(0.6),
        Drive::Bare,
        include_str!("vehicle-limited.csv"),
    );
}

#[test]
fn split_friction_with_mounted_tires() {
    sweep(0.05, None, Drive::Tires, include_str!("vehicle-road.csv"));
}

#[test]
fn powered_rear_differential_under_acceleration_and_braking() {
    sweep(0.05, None, Drive::Rear, include_str!("vehicle-powered.csv"));
}

#[test]
fn locking_differential_captures_and_releases_under_load() {
    sweep(
        0.05,
        None,
        Drive::Locking,
        include_str!("vehicle-locking.csv"),
    );
}

const PATH: &str = "3 9
0 0.6 0 0 0.6 0 1 0.6 0
5.125 0.025 0 4.125 0.525 0 6.125 -0.475 0
10 -0.7 0 9 -0.7 0 10 -0.7 0";

fn controller() -> ClosedLoopDriver {
    let path = BezierCurve::parse(PATH, false).unwrap();
    let steering = PathSteering::new(path, 5., [0.5, 0.025, 0.001], false).unwrap();
    ClosedLoopDriver::new(steering, 4.5, [0.4, 0.125, 0.00005], 0.002, 0.03).unwrap()
}

#[test]
fn closed_loop_reference_feedback_on_split_friction() {
    sweep(0., None, Drive::Driver, include_str!("vehicle-driver.csv"));
}

#[test]
fn failed_feedback_preserves_pedals_tracker_and_pid_history() {
    let mut driver = controller();
    let mut frame = chrono_rs::kinematics::MovingFrame {
        velocity: Vec3::X * 3.,
        ..Default::default()
    };
    driver.reset(frame.frame).unwrap();
    driver.advance(frame, 1., DT).unwrap();
    let mut copy = driver.clone();
    assert!(!driver.set_target_speed(f64::NAN));
    assert!(driver.advance(frame, f64::INFINITY, DT).is_none());
    assert!(driver.advance(frame, 1., 0.).is_none());
    let mut bad = frame;
    bad.frame.rotation = Quat::new(2., 0., 0., 0.);
    assert!(driver.reset(bad.frame).is_none());
    assert!(driver.advance(bad, 1., DT).is_none());
    bad = frame;
    bad.frame.position.x = f64::MAX;
    assert!(driver.advance(bad, 1., DT).is_none());
    frame.velocity = Vec3::X * 4.;
    assert_eq!(
        driver.advance(frame, 1. + DT, DT).unwrap(),
        copy.advance(frame, 1. + DT, DT).unwrap()
    );
}

enum Drive {
    Bare,
    Tires,
    Rear,
    Locking,
    Driver,
}

fn sweep(amplitude: f64, limit: Option<f64>, drive: Drive, csv: &str) {
    let road = !matches!(drive, Drive::Bare);
    let Bench {
        mut world,
        mut train,
        mut couplings,
        base,
        rack,
        corners,
    } = vehicle_bench(road);
    let locking = matches!(drive, Drive::Locking);
    let mut driver = matches!(drive, Drive::Driver).then(controller);
    if let Some(d) = &mut driver {
        d.reset(world.body(base).unwrap().reference_moving_frame().frame)
            .unwrap();
    }
    let line = matches!(drive, Drive::Rear | Drive::Locking | Drive::Driver).then(|| {
        ShaftSpec::from_json(DRIVE)
            .unwrap()
            .install(
                &world,
                &mut train,
                &mut couplings,
                base,
                &[corners[2].4, corners[3].4],
            )
            .unwrap()
    });
    if locking {
        let id = line.as_ref().unwrap().locks[0];
        assert!(train.set_linear_clutch(id, true));
        assert!(train.linear_clutch_state(id).is_none());
    }
    let mut work = 0.;
    let loads = [6200., 5500., 5200., 5900.];
    let mass = world.bodies().iter().map(|b| b.mass()).sum::<f64>();

    // Explicit removal restores the original unbounded drive archive.
    let original = couplings.checkpoint(&world, &train).unwrap();
    assert!(set_rack_speed_limit(&mut world, rack.actuator, Some(0.6)));
    let limited = couplings.checkpoint(&world, &train).unwrap();
    assert_eq!(limited.len(), original.len() + 8);
    for bad in [0., -1., f64::INFINITY, f64::NAN] {
        assert!(!set_rack_speed_limit(&mut world, rack.actuator, Some(bad)));
    }
    assert!(!set_rack_speed_limit(&mut world, rack.guide, Some(1.)));
    assert_eq!(limited, couplings.checkpoint(&world, &train).unwrap());
    assert!(set_rack_speed_limit(&mut world, rack.actuator, None));
    assert_eq!(original, couplings.checkpoint(&world, &train).unwrap());
    assert!(set_rack_speed_limit(&mut world, rack.actuator, limit));
    let mut rows = csv.lines();
    for step in 1..=160 {
        let u = (std::f64::consts::TAU * f64::from(step) / 160.).sin();
        let desired = match step {
            1..=80 => 4.5,
            81..=120 => 0.5,
            _ => 3.75,
        };
        let feedback = driver.as_mut().map(|d| {
            assert!(d.set_target_speed(desired));
            let s = d
                .advance(
                    world.body(base).unwrap().reference_moving_frame(),
                    world.time(),
                    DT,
                )
                .unwrap();
            match step {
                1..=4 => assert!(s.tracking.is_none() && s.inputs.brake == 1.),
                80 => assert!(s.inputs.throttle > 0.6 && s.inputs.steering > 0.),
                81 => assert!(s.inputs.throttle == 0. && s.inputs.brake == 0.),
                82 => assert!(s.inputs.brake > 0.99),
                121 => assert!(s.inputs.throttle > 0.6 && s.inputs.steering < 0.),
                _ => {}
            }
            s
        });
        let input = feedback.map_or(amplitude * u * u * u, |s| s.inputs.steering);
        assert!(set_steering(&mut world, rack.actuator, input));
        let torques = if step <= 80 {
            [-30., -50., -40., -45.]
        } else {
            [10., 20., 15., 12.]
        };
        let mut applied = -9.81 * mass * Vec3::Z;
        let mut incoming = Vec::new();
        for (i, &(wheel, spindle, _, _, shaft, _)) in corners.iter().enumerate() {
            if road {
                let k = world.fiala_kinematics(wheel).unwrap();
                let s = world.wheel_state(wheel).unwrap();
                assert!(k.in_contact);
                if step == 1 {
                    assert!(k.longitudinal_slip > 0. && k.internal_slip < 0.);
                }
                applied += s.force;
                incoming.push((k, s));
            } else {
                let force = Vec3::Z * loads[i];
                world.body_mut(spindle).unwrap().apply_force(force);
                applied += force;
            }
            if line.is_none() {
                train.shafts[shaft].torque = torques[i];
            }
        }
        let modulation = match step {
            17..=48 => 0.125,
            49..=128 => 1.,
            _ => 0.,
        };
        if let Some(line) = &line {
            if locking {
                assert!(train.set_modulation(line.locks[0], modulation));
            }
            train.shafts[line.drive].torque = feedback
                .map_or(if step <= 80 { 350. } else { -250. }, |s| {
                    500. * s.inputs.throttle - 250. * s.inputs.brake
                });
        }
        let old = momentum(&world);
        couplings.step(&mut world, &mut train, DT).unwrap();
        assert!((momentum(&world) - old - applied * DT).norm() < 1e-8);
        if !locking
            && step != 1
            && step % 8 != 0
            && !(feedback.is_some() && matches!(step, 2..=6 | 81 | 82 | 121))
        {
            continue;
        }
        let motion = steering_state(&world, rack.actuator).unwrap();
        let rack_y = motion.displacement;
        if [24, 56, 104, 136].contains(&step) {
            assert_eq!((rack_y - motion.target).abs() > 1e-5, limit.is_some());
        }
        let mut values = vec![f64::from(step), world.time(), input, rack_y];
        let body = world.body(base).unwrap();
        let q = body.orientation;
        values.extend(xyz(body.position));
        values.extend([q.w, q.x, q.y, q.z]);
        values.extend(xyz(body.velocity));
        values.extend(xyz(body.angular_velocity));
        for (i, &(wheel, _, shock, tie, shaft, coupling)) in corners.iter().enumerate() {
            let state = world.wheel_alignment(wheel, base).unwrap();
            let link = world.spring_state(shock).unwrap();
            values.extend(xyz(state.position));
            values.extend(xyz(state.velocity));
            values.extend([
                state.yaw,
                state.camber,
                link.length,
                link.force,
                world.distance_reaction(tie).unwrap(),
                train.shafts[shaft].speed,
                -couplings.reactions[coupling],
            ]);
            if road {
                let (k, s) = incoming[i];
                values.extend([
                    k.longitudinal_slip,
                    k.slip_angle,
                    k.camber,
                    k.internal_slip,
                    k.internal_angle,
                    s.depth,
                ]);
                values.extend(xyz(s.force));
                values.extend(xyz(s.moment));
            }
        }
        if let Some(line) = &line {
            let (input, output, housing) = couplings.gearbox_reactions(line.gears[0]).unwrap();
            let shaft = train.shafts[line.drive];
            let torques = line.spindle_torques(&train).unwrap();
            let power = differential_power(&train, line.differentials[0], line.locks[0]).unwrap();
            // The open differential splits torque equally, but differing rear
            // wheel speeds make the two power flows unequal.
            if !locking {
                assert_eq!(torques[0], torques[1]);
                assert_eq!(power.lock_loss, 0.);
                if step == 80 {
                    assert!((power.outputs[0] - power.outputs[1]).abs() > 20.);
                }
            }
            if feedback.is_some() && step == 6 {
                // The coasting differential still returns power at throttle pickup.
                assert!(power.input < 0. && shaft.torque > 0.);
            } else if shaft.torque != 0. {
                assert_eq!(power.input.signum(), shaft.torque.signum());
            }
            assert!(
                (power.input - power.outputs.iter().sum::<f64>() - power.lock_loss).abs() < 1e-7
            );
            values.extend([shaft.torque, shaft.speed, input, output]);
            values.extend(xyz(housing));
            values.push(train.shafts[line.carriers[0]].speed);
            values.extend(torques);
            values.push(power.input);
            values.extend(power.outputs);
            values.push(power.lock_loss);
            if locking {
                let lock = train.linear_clutch_state(line.locks[0]).unwrap();
                assert_eq!(lock.slipping, !matches!(step, 40 | 41 | 119 | 120));
                if lock.slipping {
                    assert_eq!(lock.reaction.abs(), 100. * modulation);
                } else {
                    assert!(lock.reaction.abs() > 100. * modulation);
                    assert!(lock.speed.abs() < 1e-8);
                }
                work -= power.lock_loss * DT;
                values.extend([
                    modulation,
                    f64::from(lock.slipping),
                    lock.angle,
                    lock.speed,
                    lock.reaction,
                    work,
                ]);
            }
        }
        if let Some(s) = feedback {
            values.extend([desired, s.forward_speed, s.inputs.throttle, s.inputs.brake]);
            values.extend(xyz(s.tracking.map_or(Vec3::ZERO, |x| x.sentinel)));
            values.extend(xyz(s.tracking.map_or(Vec3::ZERO, |x| x.target)));
        }
        let expected: Vec<f64> = rows
            .next()
            .unwrap()
            .split(',')
            .map(|x| x.parse().unwrap())
            .collect();
        assert_eq!(values.len(), expected.len());
        for (i, (x, y)) in values.into_iter().zip(expected).enumerate() {
            let tolerance = match i.checked_sub(17).map(|k| k % if road { 25 } else { 13 }) {
                _ if i >= 131 && (!locking || i != 135) => 1e-9, // locking state except torque
                _ if i >= 117 => 1e-6,                           // powered driveline
                Some(9) => 1e-4,                                 // shock force
                Some(10) => 1e-3,                                // tie force
                Some(12) => 1e-7,                                // shaft torque
                Some(19..=24) => 1e-4,
                _ => 1e-9,
            };
            assert!(
                (x - y).abs() < tolerance,
                "sweep {amplitude} step {step}, field {i}: {x} vs {y}"
            );
        }
        if step == 80 || locking && matches!(step, 39..=41 | 119 | 120) {
            let bytes = couplings.checkpoint(&world, &train).unwrap();
            (couplings, world, train) = Couplings::restore(&bytes).unwrap();
            assert!(world.distance_reaction(corners[0].3).is_none());
        }
    }

    assert!(rows.next().is_none());
    if locking {
        assert!(work < -0.27);
    }
}

#[test]
fn offset_rim_and_rotating_reference() {
    use chrono_rs::physics::Body;
    let mut world = System::new(Vec3::ZERO);
    let mut base = Body::new(10., Vec3::ZERO).unwrap();
    base.angular_velocity = Vec3::Z;
    base.set_reference_to_com(Frame::new(
        Vec3::X,
        Quat::from_axis_angle(Vec3::Z, core::f64::consts::FRAC_PI_2),
    ))
    .unwrap();
    let mount = world.add_body(base);
    let mut hub = Body::new(1., Vec3::X).unwrap();
    hub.angular_velocity = 2. * Vec3::Z + 5. * Vec3::Y;
    hub.velocity = Vec3::Y;
    let spindle = world.add_body(hub);
    let wheel = world
        .add_wheel(spindle, WheelSpec::from_json(RIM).unwrap(), 0.25, None)
        .unwrap();
    let state = world.wheel_alignment(wheel, mount).unwrap();
    assert!((state.position - Vec3::X * 0.25).norm() < 1e-12);
    assert!((state.velocity - Vec3::Y * 0.25).norm() < 1e-12);
    assert!((state.yaw + core::f64::consts::FRAC_PI_2).abs() < 1e-12);
    assert_eq!(state.camber, 0.);
    assert!(world.wheel_alignment(wheel, usize::MAX).is_none());
    assert!(world.wheel_alignment(usize::MAX, mount).is_none());
    world.body_mut(spindle).unwrap().orientation =
        Quat::from_axis_angle(Vec3::X, core::f64::consts::FRAC_PI_2);
    assert!(world.wheel_alignment(wheel, mount).is_none());
}

#[test]
fn nominal_and_patch_slip_use_different_speed_thresholds() {
    use chrono_rs::physics::Body;
    let mut world = System::new(Vec3::ZERO);
    let spindle = world.add_body(Body::new(1., Vec3::Z).unwrap());
    let rim = WheelSpec::from_json(RIM).unwrap();
    let wheel = world
        .add_wheel(spindle, rim, 0., Some(FialaTire::from_json(FIALA).unwrap()))
        .unwrap();
    assert!(world.fiala_kinematics(7).is_none());
    assert_eq!(world.fiala_kinematics(wheel), Some(Default::default()));
    let body = world.body_mut(spindle).unwrap();
    body.position.z = 0.44;
    body.velocity = Vec3::new(-0.0001, 0.0001, 0.);
    let k = world.fiala_kinematics(wheel).unwrap();
    assert!(k.in_contact);
    assert_eq!([k.longitudinal_slip, k.slip_angle], [0.; 2]);
    assert_eq!(k.internal_slip, 1.);
    assert!((k.internal_angle - core::f64::consts::FRAC_PI_4).abs() < 1e-12);
    world.body_mut(spindle).unwrap().velocity.x = 0.;
    let k = world.fiala_kinematics(wheel).unwrap();
    assert_eq!([k.internal_slip, k.internal_angle], [0.; 2]);
    let bare = world.add_wheel(spindle, rim, 0., None).unwrap();
    assert!(world.fiala_kinematics(bare).is_none());
}

/// vehicle-steering.sh --lane. Drive from the current simulated pose and
/// shaft speed, never the reference samples. The brake acts at each hub.
#[test]
fn lane_change_with_map_powertrain_and_four_brakes() {
    drive_with_brakes(Maneuver::Lane);
}

/// vehicle-steering.sh --stop. Hold the brake through standstill on split
/// traction. All state, including tire bristle deflection, carries through
/// to the subsequent launch.
#[test]
fn stop_and_restart_with_four_locking_hubs() {
    drive_with_brakes(Maneuver::Stop);
}

/// vehicle-steering.sh --ramp. The left front climbs a low-grip ramp
/// during an emergency stop. Both left wheels lose and regain contact.
#[test]
fn braking_over_ramp_with_four_locking_hubs() {
    drive_with_brakes(Maneuver::Ramp);
}

enum Maneuver {
    Lane,
    Stop,
    Ramp,
}

fn drive_with_brakes(maneuver: Maneuver) {
    use chrono_rs::{
        brake::{brake_speed, brake_state, set_braking, SimpleBrakeSpec},
        powertrain::{ConfiguredPowertrain, DriveMode},
    };
    let locking = !matches!(maneuver, Maneuver::Lane);
    let ramp = matches!(maneuver, Maneuver::Ramp);
    let (
        Bench {
            mut world,
            mut train,
            mut couplings,
            base,
            rack,
            corners,
        },
        hubs,
    ) = vehicle_bench::vehicle_bench_with_hubs(true, locking);
    if ramp {
        world
            .wheel_terrain_mut()
            .add_heightfield(
                Vec3::new(2.25, 1., -0.466),
                0.75,
                2.,
                3,
                vec![0., 0.09375, 0.09375, 0., 0.09375, 0.09375],
                0.375,
            )
            .unwrap();
    }
    let dt = 0.002;
    let knots = [(0., 0.), (8., 0.), (24., 3.5), (60., 3.5)].map(|(x, y)| {
        let p = Vec3::new(x, y, 0.);
        [p, p - 5. * Vec3::X, p + 5. * Vec3::X]
    });
    let path = BezierCurve::with_controls(knots.to_vec(), false).unwrap();
    let steering = PathSteering::new(path, 5., [0.5, 0.025, 0.001], false).unwrap();
    let mut driver = ClosedLoopDriver::new(
        steering,
        7.5,
        [0.4, 0.125, 0.00005],
        if locking { 0. } else { dt },
        0.03,
    )
    .unwrap();
    driver
        .reset(world.body(base).unwrap().reference_moving_frame().frame)
        .unwrap();
    let line = ShaftSpec::from_json(DRIVE)
        .unwrap()
        .install(
            &world,
            &mut train,
            &mut couplings,
            base,
            &[corners[2].4, corners[3].4],
        )
        .unwrap();
    let mut engine = ConfiguredPowertrain::from_json(
        include_str!("../../data/vehicle/hmmwv/powertrain/HMMWV_EngineSimpleMap.json"),
        include_str!(
            "../../data/vehicle/hmmwv/powertrain/HMMWV_AutomaticTransmissionSimpleMap.json"
        ),
    )
    .unwrap();
    let front = SimpleBrakeSpec::from_json(include_str!(
        "../../data/vehicle/hmmwv/brake/HMMWV_BrakeSimple_Front.json"
    ))
    .unwrap();
    let rear = SimpleBrakeSpec::from_json(include_str!(
        "../../data/vehicle/hmmwv/brake/HMMWV_BrakeSimple_Rear.json"
    ))
    .unwrap();
    let brakes: Vec<_> = hubs
        .into_iter()
        .enumerate()
        .map(|(i, hub)| {
            let spec = if i < 2 { front } else { rear };
            spec.install(&mut world, hub, locking).unwrap()
        })
        .collect();
    let (steps, width, table) = if ramp {
        (380, 19, include_str!("vehicle-ramp.csv"))
    } else if locking {
        (1400, 9, include_str!("vehicle-stop.csv"))
    } else {
        (3200, 5, include_str!("vehicle-lane.csv"))
    };
    let mut rows = table.lines();
    let mut gears = std::collections::BTreeSet::new();
    let mut steering_range = [0_f64; 2];
    let mut last_torque = 0.;
    let mut peaks = [0_f64; 5];
    let engagement = if ramp { 111 } else { 251 };
    for step in 1..=steps {
        if ramp && matches!(step, 110 | 131 | 165 | 193) {
            // Restore the mechanical system under compression and while airborne.
            // Keep driver and engine histories outside the mechanical checkpoint.
            let saved = couplings.checkpoint(&world, &train).unwrap();
            (couplings, world, train) = Couplings::restore(&saved).unwrap();
            assert_eq!(saved, couplings.checkpoint(&world, &train).unwrap());
        }
        let hold = if ramp {
            (engagement..=200).contains(&step)
        } else {
            locking && (engagement..=900).contains(&step)
        };
        let desired = match (locking, step) {
            (true, _) if hold => 0.,
            (true, _) => 6.,
            (false, 1..=2000) => 7.5,
            (false, 2001..=2400) => 5.5,
            _ => 7.,
        };
        assert!(driver.set_target_speed(desired));
        let frame = world.body(base).unwrap().reference_moving_frame();
        let sample = driver.advance(frame, world.time(), dt).unwrap();
        let mut u = sample.inputs;
        if hold {
            u.throttle = 0.;
            u.brake = 1.;
        }
        let engine_state = engine
            .synchronize(
                train.shafts[line.drive].speed,
                u.throttle,
                DriveMode::Forward,
            )
            .unwrap();
        // ChPowertrainAssembly exchanges the previous motor torque.
        assert!((engine_state.shaft_torque * engine_state.ratio - last_torque).abs() < 1e-10);
        last_torque = engine_state.motor_torque;
        gears.insert(engine.gear());
        steering_range[0] = steering_range[0].min(u.steering);
        steering_range[1] = steering_range[1].max(u.steering);
        assert!(set_steering(&mut world, rack.actuator, u.steering));
        train.shafts[line.drive].torque = engine_state.shaft_torque;
        for &brake in &brakes {
            assert!(set_braking(&mut world, brake, u.brake));
        }
        let states: Vec<_> = corners
            .iter()
            .map(|c| world.wheel_state(c.0).unwrap())
            .collect();
        let incoming: Vec<_> = if ramp {
            corners
                .iter()
                .map(|c| world.tmeasy_kinematics(c.0).unwrap())
                .collect()
        } else {
            Vec::new()
        };
        let old = momentum(&world);
        couplings.step(&mut world, &mut train, dt).unwrap();
        let external = states.iter().fold(Vec3::ZERO, |v, state| v + state.force)
            - 9.81 * Vec3::Z * world.bodies().iter().map(|b| b.mass()).sum::<f64>();
        assert!((momentum(&world) - old - external * dt).norm() < 1e-7);
        if locking {
            for &brake in &brakes {
                assert_eq!(brake_state(&world, brake).unwrap().locked, hold);
                if hold {
                    assert!(brake_speed(&world, brake).unwrap() < 1e-9);
                }
            }
            if ramp {
                for (i, k) in incoming.iter().enumerate() {
                    let airborne = match i {
                        0 => (156..=192).contains(&step),
                        2 => (122..=182).contains(&step),
                        _ => false,
                    };
                    assert_eq!(k.in_contact, !airborne, "step {step} corner {i}");
                    if airborne {
                        assert_eq!(world.tmeasy_bristles(corners[i].0).unwrap(), [0.; 2]);
                    }
                }
                if step % 10 != 0
                    && !matches!(step, 1 | 111 | 112 | 122 | 156 | 183 | 193 | 201 | 202)
                {
                    continue;
                }
            } else if step > 4 && step % 20 != 0 && !matches!(step, 250..=252 | 901 | 902) {
                continue;
            }
        } else if step > 4 && step % 40 != 0 && !matches!(step, 2001 | 2002 | 2401) {
            continue;
        }
        let body = world.body(base).unwrap();
        let q = body.orientation;
        let mut data = vec![
            f64::from(step),
            world.time(),
            desired,
            sample.forward_speed,
            u.steering,
            u.throttle,
            u.brake,
        ];
        data.extend(xyz(sample.tracking.map_or(Vec3::ZERO, |x| x.sentinel)));
        data.extend(xyz(sample.tracking.map_or(Vec3::ZERO, |x| x.target)));
        data.push(steering_state(&world, rack.actuator).unwrap().displacement);
        data.extend(xyz(body.position));
        data.extend([q.w, q.x, q.y, q.z]);
        data.extend(xyz(body.velocity));
        data.extend(xyz(body.angular_velocity));
        data.extend([
            f64::from(engine.gear()),
            engine_state.motor_speed,
            engine_state.motor_torque,
            engine_state.shaft_torque,
            train.shafts[line.drive].speed,
        ]);
        for (i, c) in corners.iter().enumerate() {
            let capacity = brake_state(&world, brakes[i]).unwrap().capacity;
            let torque = world.drive_reaction(brakes[i]).unwrap();
            if !hold {
                assert!((torque.abs() - capacity).abs() < 1e-10);
            } else if step == engagement {
                // The new lock supplies the initial angular impulse.
                assert!(torque.abs() > capacity);
            }
            data.extend([train.shafts[c.4].speed, capacity]);
            data.extend(xyz(states[i].force));
            if locking {
                data.push(f64::from(hold));
                data.push(brake_speed(&world, brakes[i]).unwrap());
                data.extend(world.tmeasy_bristles(c.0).unwrap());
            }
            if ramp {
                let k = &incoming[i];
                let shock = world.spring_state(c.2).unwrap();
                let spindle = world.body(c.1).unwrap();
                let shaft = couplings.reactions[c.5];
                let spin = spindle
                    .angular_velocity
                    .dot(spindle.orientation.rotate(Vec3::Y));
                // Isolate the complete hub torque including the lock impulse.
                // HMMWV spindle, rim and tire have equal transverse inertias.
                let hub = spindle.inertia.y * (spin - states[i].omega) / dt
                    - states[i].moment.dot(states[i].orientation.rotate(Vec3::Y))
                    - shaft;
                data.extend([
                    f64::from(k.in_contact),
                    k.depth,
                    k.effective_radius,
                    k.longitudinal_slip,
                    k.internal_slip,
                    shock.length,
                    shock.force,
                    spindle.position.z,
                    shaft,
                    hub,
                ]);
            }
        }
        let expected: Vec<f64> = rows
            .next()
            .unwrap()
            .split(',')
            .map(|s| s.parse::<f64>().unwrap())
            .collect();
        assert_eq!(expected.len(), 32 + 4 * width);
        assert_eq!(data.len(), expected.len());
        for (i, (&got, &target)) in data.iter().zip(&expected).enumerate() {
            let group = match i {
                0..=13 => 0,
                14..=27 => 1,
                j if j >= 32 && matches!((j - 32) % width, 2..=4 | 15) => 3,
                // Near wheel lock, TMeasy's internal slip exceeds 100.
                j if j >= 32 && (j - 32) % width == 13 => 4,
                j if j >= 32 && matches!((j - 32) % width, 5..=14 | 16) => 1,
                _ => 2,
            };
            let error = (got - target).abs();
            peaks[group] = peaks[group].max(error);
            assert!(
                error < [1e-9, 1e-9, 1e-6, 1e-4, 1e-9 + target.abs() * 1e-10][group],
                "step {step} field {i} got {got} expected {target}"
            );
        }
        match (&maneuver, step) {
            (Maneuver::Stop, 251) => assert!(sample.forward_speed > 3.8),
            (Maneuver::Stop, 252) => assert!(states[0].force.x < states[1].force.x - 1000.),
            (Maneuver::Stop, 700) => assert!(sample.forward_speed < 0.),
            (Maneuver::Stop, 900) => assert!(sample.forward_speed.abs() < 0.03),
            (Maneuver::Stop, 901) => assert!(engine.gear() == 1 && u.throttle == 1.),
            (Maneuver::Stop, 902) => assert!(engine_state.shaft_torque > 1800.),
            (Maneuver::Ramp, 201) => {
                assert!((incoming[0].longitudinal_slip + 1.).abs() < 0.01);
                assert!(incoming[0].internal_slip < -80.);
            }
            (Maneuver::Lane, 2001) => assert!(u.brake > 0.7 && u.throttle == 0.),
            (Maneuver::Lane, 2401) => assert!(u.brake == 0. && u.throttle > 0.6),
            _ => {}
        }
    }
    assert!(rows.next().is_none());
    if locking {
        assert!(world.body(base).unwrap().velocity.x > 2.9);
    } else {
        assert_eq!(gears.into_iter().collect::<Vec<_>>(), [1, 2, 3, 4, 5, 6]);
        assert!(steering_range[0] < -0.15 && steering_range[1] > 0.15);
        let end = world.body(base).unwrap().position;
        assert!(end.x > 42. && (end.y - 3.5).abs() < 0.01);
    }
    println!("vehicle errors for controls, state, torques, forces and internal slip: {peaks:?}");
}
