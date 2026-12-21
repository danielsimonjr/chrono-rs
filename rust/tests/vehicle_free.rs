//! A free HMMWV chassis carries both reduced wishbones with bare rims or HMMWV Fiala tires.
//! Compare pre-step tire loads and post-step motion on a split-friction road.
use chrono_rs::{
    axle::ReducedSpec,
    chassis::ChassisSpec,
    coupled::Couplings,
    driveline::{differential_power, ShaftSpec},
    joints::Solver,
    math::{Frame, Quat, Vec3},
    physics::System,
    shaft::checkpoint::Train,
    steering::{set_rack_speed_limit, set_steering, steering_state, RackSpec},
    terrain::Terrain,
    wheel::{FialaTire, WheelSpec},
};

const DT: f64 = 0.0005;
const CHASSIS: &str = include_str!("../../data/vehicle/hmmwv/chassis/HMMWV_Chassis.json");
const RACK: &str = include_str!("../../data/vehicle/hmmwv/steering/HMMWV_RackPinion.json");
const FRONT: &str =
    include_str!("../../data/vehicle/hmmwv/suspension/HMMWV_DoubleWishboneReducedFront.json");
const REAR: &str =
    include_str!("../../data/vehicle/hmmwv/suspension/HMMWV_DoubleWishboneReducedRear.json");
const FIALA: &str = include_str!("../../data/vehicle/hmmwv/tire/HMMWV_FialaTire.json");
const DRIVE: &str = include_str!("../../data/vehicle/hmmwv/driveline/HMMWV_Driveline2WD.json");
const RIM: &str = include_str!("../../data/vehicle/hmmwv/wheel/HMMWV_Wheel.json");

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

enum Drive {
    Bare,
    Tires,
    Rear,
    Locking,
}

fn sweep(amplitude: f64, limit: Option<f64>, drive: Drive, csv: &str) {
    let road = !matches!(drive, Drive::Bare);
    let mut world = System::new(-9.81 * Vec3::Z);
    world.joint_solver = Solver::BarzilaiBorwein;
    let mut train = Train::default();
    let mut couplings = Couplings::default();
    let chassis = ChassisSpec::from_json(CHASSIS)
        .unwrap()
        .install(&mut world, Frame::IDENTITY, 3., false)
        .unwrap();
    let base = chassis.body;
    let mount =
        chassis.reference * Frame::new(Vec3::new(1.688965 - 0.25, 0., 0.054), Quat::IDENTITY);
    let rack = RackSpec::from_json(RACK)
        .unwrap()
        .install(&mut world, base, mount)
        .unwrap();
    let rim = WheelSpec::from_json(RIM).unwrap();
    let mut corners = Vec::new();
    let spin = if road { 6.8 } else { 0. };
    if road {
        *world.wheel_terrain_mut() = Terrain::flat(-0.466, 0.5).unwrap();
        world
            .wheel_terrain_mut()
            .add_patch(
                Frame::new(Vec3::new(0., 2., -0.466), Quat::IDENTITY),
                10.,
                4.,
                0.75,
            )
            .unwrap();
    }
    for (source, offset, steering) in [(FRONT, 1.688965, Some(rack.link)), (REAR, -1.688965, None)]
    {
        let axle = ReducedSpec::from_json(source)
            .unwrap()
            .install(
                &mut world,
                &mut train,
                &mut couplings,
                base,
                chassis.reference.transform_point(Vec3::X * offset),
                [spin; 2],
                steering,
            )
            .unwrap();
        for i in 0..2 {
            let spindle = axle.spindles[i];
            let tire = road.then(|| FialaTire::from_json(FIALA).unwrap());
            let wheel = world.add_wheel(spindle, rim, 0., tire).unwrap();
            corners.push((
                wheel,
                spindle,
                axle.shocks[i],
                axle.rods[i][4],
                axle.shafts[i],
                axle.couplings[i],
            ));
        }
    }
    let locking = matches!(drive, Drive::Locking);
    let line = matches!(drive, Drive::Rear | Drive::Locking).then(|| {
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
        let input = amplitude * u * u * u;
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
            train.shafts[line.drive].torque = if step <= 80 { 350. } else { -250. };
        }
        let old = momentum(&world);
        couplings.step(&mut world, &mut train, DT).unwrap();
        assert!((momentum(&world) - old - applied * DT).norm() < 1e-8);
        if !locking && step != 1 && step % 8 != 0 {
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
            assert_eq!(power.input.signum(), shaft.torque.signum());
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
        let expected: Vec<f64> = rows
            .next()
            .unwrap()
            .split(',')
            .map(|x| x.parse().unwrap())
            .collect();
        assert_eq!(values.len(), expected.len());
        for (i, (x, y)) in values.into_iter().zip(expected).enumerate() {
            let tolerance = match i.checked_sub(17).map(|k| k % if road { 25 } else { 13 }) {
                _ if i >= 131 && i != 135 => 1e-9, // locking state except torque
                _ if i >= 117 => 1e-6,             // powered driveline
                Some(9) => 1e-4,                   // shock force
                Some(10) => 1e-3,                  // tie force
                Some(12) => 1e-7,                  // shaft torque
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
