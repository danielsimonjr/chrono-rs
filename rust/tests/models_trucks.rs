//! The truck vehicle classes against the compiled C++ (src/tests/rust/models-trucks.sh):
//! the roll stabilizer of Duro_Vehicle::Initialize (models-trucks-stabilizer.csv) and the
//! spring and shock queries of Duro_Vehicle, U401_Vehicle, Kraz_tractor, Kraz_trailer and
//! MTV_Vehicle after Initialize and a roll of every chassis body (models-trucks-springs.csv).
use chrono_rs::{
    axle::DoubleSpec,
    coupled::Couplings,
    joints::{Joint, Rotation},
    math::{Frame, Quat, Vec3},
    physics::contact_material::ContactMethod,
    physics::System,
    shaft::checkpoint::Train,
    vehicle_models::{
        self,
        trucks::{self, RollStabilizer},
        wrapper::{
            BrakeType, ChassisCollision, EngineKind, ModelError, TireKind, TransmissionKind,
            VehicleModel,
        },
    },
    wheeled::{Axle, MultiAxleSpec, ShaftVehicle, ShaftVehicleSpec, TrailerSpec, WalkingBeamSpec},
};
use std::collections::BTreeMap;

// Positions are sums of the chassis frame and the hardpoints [m]; rotations and
// axes one quaternion product [-]; masses and inertias are copied [kg, kg.m2].
const POSITION: f64 = 1e-12;
const VALUE: f64 = 1e-15;
// Spring and shock lengths are distances of installed hardpoints [m] and speeds in m/s; the forces
// [N] are about 1e4 N from a stiffness or a curve: 1e-9 N, a few ulps of the force.
const LENGTH: f64 = 1e-12;
const FORCE: f64 = 1e-9;

fn table(text: &str) -> Vec<Vec<f64>> {
    text.lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect()
}

fn catalog() -> Vec<(&'static str, String)> {
    vehicle_models::classes()
        .into_iter()
        .map(|(_, c)| (c, vehicle_models::json(c).unwrap()))
        .collect()
}

fn parts<'a>(list: &'a [(&'static str, String)]) -> BTreeMap<&'static str, &'a str> {
    list.iter().map(|(k, v)| (*k, v.as_str())).collect()
}

fn spec(name: &str) -> ShaftVehicleSpec {
    let list = catalog();
    ShaftVehicleSpec::from_json(&vehicle_models::json(name).unwrap(), &parts(&list)).unwrap()
}

struct Scene {
    world: System,
    train: Train,
    links: Couplings,
}

fn scene() -> Scene {
    Scene {
        world: System::new(Vec3::ZERO),
        train: Train::default(),
        links: Couplings::default(),
    }
}

fn duro(s: &mut Scene, frame: Frame) -> (ShaftVehicle, RollStabilizer) {
    trucks::install_duro(
        &spec("Duro_Vehicle"),
        (&mut s.world, &mut s.train, &mut s.links),
        frame,
        0.,
        [0.; 4],
    )
    .unwrap()
}

fn turned() -> Frame {
    Frame::new(Vec3::new(1., 2., 0.5), Quat::from_axis_angle(Vec3::Z, 0.3))
}

#[test]
fn duro_roll_stabilizer_matches_cpp() {
    let rows = table(include_str!("models-trucks-stabilizer.csv"));
    let mut s = scene();
    let before = s.world.bodies().len();
    let (car, st) = duro(&mut s, turned());
    let bodies = st.bodies();
    // The compiled Duro has 24 bodies after Initialize (models-trucks-configs.csv), 6 of them the stabilizer.
    assert_eq!(s.world.bodies().len() - before, 24);
    let mut worst = 0f64;
    let mut seen = [0; 2];
    for r in &rows {
        let k = r[1] as usize;
        if r[0] == 0. {
            seen[0] += 1;
            let b = s.world.body(bodies[k]).unwrap();
            assert_eq!(b.mass(), r[2]);
            let e = (b.position - Vec3::new(r[3], r[4], r[5])).norm();
            assert!(e <= POSITION, "body {k} {e:e}");
            let q = b.orientation;
            let eq = [q.w - r[6], q.x - r[7], q.y - r[8], q.z - r[9]]
                .iter()
                .fold(0f64, |m, d| m.max(d.abs()));
            assert!(eq <= VALUE, "body {k} rotation {eq:e}");
            assert_eq!(b.inertia, Vec3::new(r[10], r[11], r[12]));
            worst = worst.max(e).max(eq);
        } else {
            seen[1] += 1;
            let id = st.joints()[k];
            let joint = s.world.joints.get(id).unwrap();
            let Joint::Anchored {
                b,
                local_b,
                rotation,
                ..
            } = *joint
            else {
                panic!("joint {k}");
            };
            let body = s.world.body(b).unwrap();
            let point = body.position + body.orientation.rotate(local_b);
            let e = (point - Vec3::new(r[3], r[4], r[5])).norm();
            assert!(e <= POSITION, "joint {k} {e:e}");
            worst = worst.max(e);
            // The bodies: 0 chassis, 4 front tube, 14 rear tube, 18.. stabilizer bodies in the C++ system.
            let map = |c: f64| match c as usize {
                0 => car.chassis.body,
                4 => {
                    trucks::dedion_connectors(
                        &spec("Duro_Vehicle").axles[0],
                        &car.front,
                        Frame::IDENTITY,
                    )
                    .unwrap()
                    .1
                }
                14 => {
                    trucks::dedion_connectors(
                        &spec("Duro_Vehicle").axles[1],
                        &car.rear,
                        Frame::IDENTITY,
                    )
                    .unwrap()
                    .1
                }
                i => bodies[i - 18],
            };
            assert_eq!(joint.bodies(), [map(r[9]), map(r[10])], "joint {k}");
            match (r[2], rotation) {
                (0., Rotation::Hinge { axis_b, .. }) => {
                    let axis = body.orientation.rotate(axis_b);
                    let e = (axis - Vec3::new(r[6], r[7], r[8])).norm();
                    assert!(e <= VALUE * 10., "joint {k} axis {e:e}");
                    worst = worst.max(e);
                }
                (1., Rotation::Free) => {}
                _ => panic!("joint {k} kind"),
            }
        }
    }
    assert_eq!(seen, [6, 10]);
    println!("roll stabilizer: 6 bodies, 10 joints, largest error {worst:.2e}");
}

// `disturb` of models-trucks.sh: rolls a chassis body 0.02 rad about the world X axis through its center of mass and
// gives it a roll rate of 0.3 rad/s about that axis, so that the left and right springs and shocks differ. The
// rotation multiplies from the left: the port body turns its principal axes, which differ from the C++ body axes
// where the chassis has products of inertia (MTV).
fn disturb(world: &mut System, id: usize) {
    let b = world.body_mut(id).unwrap();
    b.orientation = Quat::from_axis_angle(Vec3::X, 0.02) * b.orientation;
    b.angular_velocity = Vec3::new(0.3, 0., 0.);
}

// Compares the rows of one variant with trucks::spring_query and shock_query on its axles and
// checks the rejection of an axle or side out of range; returns the largest error.
fn compare_queries(rows: &[Vec<f64>], variant: usize, axles: &[&Axle], world: &System) -> f64 {
    let mut worst = 0f64;
    let mut seen = 0;
    for r in rows.iter().filter(|r| r[0] == variant as f64) {
        let (axle, side) = (r[1] as usize, r[2] as usize);
        let spring = trucks::spring_query(axles, world, axle, side).unwrap();
        let shock = trucks::shock_query(axles, world, axle, side).unwrap();
        let port = [
            spring.length,
            spring.deformation,
            spring.force,
            shock.length,
            shock.velocity,
            shock.force,
        ];
        for (k, (a, b)) in port.iter().zip(&r[3..]).enumerate() {
            let e = (a - b).abs();
            let bound = if k == 2 || k == 5 { FORCE } else { LENGTH };
            assert!(
                e <= bound,
                "variant {variant} axle {axle} side {side} column {k}: {a} against {b}"
            );
            worst = worst.max(e);
        }
        seen += 1;
    }
    assert_eq!(seen, 2 * axles.len(), "variant {variant}");
    assert!(trucks::spring_query(axles, world, axles.len(), 0).is_none());
    assert!(trucks::shock_query(axles, world, 0, 2).is_none());
    worst
}

#[test]
fn truck_spring_and_shock_queries_match_cpp() {
    let rows = table(include_str!("models-trucks-springs.csv"));
    assert_eq!(rows.len(), 26);
    // The roll makes the shock velocities of the two sides of every axle differ (left row, then right row), and the
    // spring lengths of every axle but the MTV rear axles, so that a swap of the sides fails.
    for pair in rows.chunks(2) {
        assert_eq!([pair[0][2], pair[1][2]], [0., 1.]);
        assert_ne!(pair[0][7], pair[1][7]);
        assert!(pair[0][3] != pair[1][3] || (pair[0][0] == 4. && pair[0][1] > 0.));
    }
    let mut worst = 0f64;
    for variant in 0..2 {
        let mut s = scene();
        let origin = Frame::new(Vec3::new(0., 0., 0.5), Quat::IDENTITY);
        let car = if variant == 0 {
            duro(&mut s, origin).0
        } else {
            spec("U401_Vehicle")
                .install(
                    &mut s.world,
                    &mut s.train,
                    &mut s.links,
                    origin,
                    0.,
                    [0.; 4],
                )
                .unwrap()
        };
        disturb(&mut s.world, car.chassis.body);
        let axles = [&car.front, &car.rear];
        worst = worst.max(compare_queries(&rows, variant, &axles, &s.world));
    }
    // Kraz_tractor (2) with the Kraz_trailer on its chassis (3), and MTV_Vehicle (4).
    let list = catalog();
    let parts = parts(&list);
    let origin = Frame::new(Vec3::new(0., 0., 0.5), Quat::IDENTITY);
    let mut s = scene();
    let tractor = MultiAxleSpec::from_json(&vehicle_models::json("Kraz_tractor").unwrap(), &parts)
        .unwrap()
        .install(
            &mut s.world,
            &mut s.train,
            &mut s.links,
            origin,
            0.,
            &[0.; 6],
        )
        .unwrap();
    let hitched = TrailerSpec::from_json(&vehicle_models::json("Kraz_trailer").unwrap(), &parts)
        .unwrap()
        .install(
            &mut s.world,
            &mut s.train,
            &mut s.links,
            &tractor.chassis,
            [0.; 2],
        )
        .unwrap();
    disturb(&mut s.world, tractor.chassis.body);
    disturb(&mut s.world, hitched.chassis.body);
    let axles: Vec<&Axle> = tractor.axles.iter().collect();
    worst = worst.max(compare_queries(&rows, 2, &axles, &s.world));
    let axles: Vec<&Axle> = hitched.axles.iter().collect();
    worst = worst.max(compare_queries(&rows, 3, &axles, &s.world));
    assert!(trucks::spring_query(&axles, &s.world, 3, 0).is_none());
    let mut s = scene();
    let truck = WalkingBeamSpec::from_json(&vehicle_models::json("MTV_Vehicle").unwrap(), &parts)
        .unwrap()
        .install(
            &mut s.world,
            &mut s.train,
            &mut s.links,
            origin,
            0.,
            &[0.; 6],
        )
        .unwrap();
    disturb(&mut s.world, truck.vehicle.chassis.body);
    disturb(&mut s.world, truck.rear.chassis.body);
    let axles: Vec<&Axle> = truck.vehicle.axles.iter().collect();
    worst = worst.max(compare_queries(&rows, 4, &axles, &s.world));

    println!("spring and shock queries: 26 rows, largest error {worst:.2e}");
}

#[test]
fn the_stabilizer_is_refused_without_de_dion_axles_and_leaves_the_scene_unchanged() {
    let mut s = scene();
    let origin = Frame::new(Vec3::new(0., 0., 0.5), Quat::IDENTITY);
    // U401_Vehicle has push pipe axles: no connector points.
    let snapshot = |s: &Scene| format!("{:?} {:?} {:?}", s.world, s.train, s.links);
    let before = snapshot(&s);
    assert!(trucks::install_duro(
        &spec("U401_Vehicle"),
        (&mut s.world, &mut s.train, &mut s.links),
        origin,
        0.,
        [0.; 4],
    )
    .is_none());
    assert_eq!(snapshot(&s), before);
    // A chassis ID or a point that does not fit.
    let (car, _) = duro(&mut s, origin);
    let world = snapshot(&s);
    let p = ([Vec3::ZERO; 2], car.chassis.body);
    let bad = ([Vec3::new(f64::NAN, 0., 0.); 2], car.chassis.body);
    assert!(RollStabilizer::install(&mut s.world, usize::MAX, origin, p, p).is_none());
    assert!(RollStabilizer::install(&mut s.world, car.chassis.body, origin, bad, p).is_none());
    assert!(
        RollStabilizer::install(&mut s.world, car.chassis.body, origin, p, (p.0, usize::MAX))
            .is_none()
    );
    assert_eq!(snapshot(&s), world);
}

// The double wishbone classes of the mrole (models-wishbones.sh trucks): mrole_DoubleWishboneFront and Rear read
// by DoubleSpec from their descriptions. models-trucks-wishbones.csv: variant, then the 88 geometry and inertia
// values of models_wishbones.rs; models-trucks-wishbones-forces.csv: variant, element (0 spring, 1 shock), length,
// velocity, force of the class functor, force of the C++ JSON template functor (not compared: the template takes
// one damping coefficient, the class one per stroke). Geometry exact (copied numbers); forces 1e-12 relative to
// max(1, |force|), for the stop curve interpolation.
const WISHBONES: [&str; 2] = ["mrole_DoubleWishboneFront", "mrole_DoubleWishboneRear"];
const RELATIVE: f64 = 1e-12;

fn wishbone(variant: usize) -> DoubleSpec {
    DoubleSpec::from_json(&vehicle_models::json(WISHBONES[variant]).unwrap()).unwrap()
}

fn wishbone_values(s: &DoubleSpec) -> Vec<f64> {
    let xyz = |v: &mut Vec<f64>, x: Vec3| v.extend([x.x, x.y, x.z]);
    let mut v = vec![s.spindle.mass];
    xyz(&mut v, s.spindle.com);
    xyz(&mut v, s.spindle.inertia);
    v.extend([s.spindle.radius, s.spindle.width, s.upright.mass]);
    xyz(&mut v, s.upright.com);
    xyz(&mut v, s.upright.inertia);
    xyz(&mut v, s.upright_products);
    v.push(s.upright.radius);
    for arm in [&s.upper, &s.lower] {
        assert_eq!(arm.bushing, None);
        v.push(arm.mass);
        xyz(&mut v, arm.com);
        xyz(&mut v, arm.inertia);
        xyz(&mut v, arm.products);
        v.push(arm.radius);
        for p in [arm.points.front, arm.points.back, arm.points.upright] {
            xyz(&mut v, p);
        }
    }
    match s.tierod_body {
        Some(t) => {
            v.extend([1., t.mass, t.radius]);
            xyz(&mut v, t.inertia);
        }
        None => v.extend([0.; 6]),
    }
    for p in [
        s.tierod[0],
        s.tierod[1],
        s.spring.chassis,
        s.spring.arm,
        s.shock.chassis,
        s.shock.arm,
    ] {
        xyz(&mut v, p);
    }
    v.extend([s.axle_inertia, s.camber, s.toe, s.spring.law.rest_length]);
    v
}

#[test]
fn mrole_wishbones_match_cpp() {
    let rows = table(include_str!("models-trucks-wishbones.csv"));
    assert_eq!(rows.len(), WISHBONES.len());
    for (n, row) in rows.iter().enumerate() {
        assert_eq!(row.len(), 89);
        assert_eq!(row[0] as usize, n);
        let actual = wishbone_values(&wishbone(n));
        assert_eq!(actual.len(), 88);
        for (i, a) in actual.iter().enumerate() {
            assert_eq!(*a, row[1 + i], "{} value {i}", WISHBONES[n]);
        }
    }
}

#[test]
fn mrole_wishbone_forces_match_cpp() {
    let rows = table(include_str!("models-trucks-wishbones-forces.csv"));
    let specs: Vec<DoubleSpec> = (0..WISHBONES.len()).map(wishbone).collect();
    let (mut worst, mut gaps) = (0f64, 0);
    for r in &rows {
        let (variant, element) = (r[0] as usize, r[1] as usize);
        let law = if element == 0 {
            &specs[variant].spring.law
        } else {
            &specs[variant].shock.law
        };
        let force = law.force(r[2], r[3]);
        let e = (force - r[4]).abs() / r[4].abs().max(1.);
        assert!(
            e < RELATIVE,
            "{} element {element} at {} m, {} m/s: {force} against {}",
            WISHBONES[variant],
            r[2],
            r[3],
            r[4]
        );
        worst = worst.max(e);
        gaps += usize::from((r[4] - r[5]).abs() > RELATIVE * r[4].abs().max(1.));
    }
    assert_eq!(rows.len(), 120);
    // The split coefficients: the template, with one coefficient, differs in expansion.
    assert!(gaps > 0);
    println!(
        "mrole wishbone forces: {} samples, largest error {worst:.2e}, template differs at {gaps}",
        rows.len()
    );
}

// The central differential box inertia of mrole_Driveline6WD reaches no shaft (ChShaftsDriveline6WD never calls
// GetCentralDifferentialBoxInertia), so models_drivelines.rs fills its column from the reference; here the value of
// the description is compared with the compiled getter (models-drivelines.csv, variant 29, column 11).
#[test]
fn mrole_6wd_central_box_inertia_matches_cpp() {
    let row = table(include_str!("models-drivelines.csv"))
        .into_iter()
        .find(|r| r[0] == 29.)
        .unwrap();
    assert_eq!(row[1], 4.);
    let text = vehicle_models::json("mrole_Driveline6WD").unwrap();
    let key = "\"Central Differential Box\":";
    let tail = &text[text.find(key).unwrap() + key.len()..];
    let value: f64 = tail[..tail.find([',', '}']).unwrap()].parse().unwrap();
    assert_eq!(value, row[11]);
}

// The value of each wrapper option in the C++ enums (ChSubsysDefs.h, ChVehicleModelDefs.h), as
// models-trucks-defaults.csv writes them.
fn tire_code(t: TireKind) -> f64 {
    use TireKind::*;
    match t {
        Rigid => 0.,
        RigidMesh => 1.,
        Fiala => 2.,
        Ancf => 3.,
        Ancf4Lumped => 4.,
        Reissner => 5.,
        Pac89 => 7.,
        TMeasy => 8.,
        Pac02 => 9.,
        TMsimple => 10.,
    }
}

// The template code of models-trucks-configs.csv of a class name, from its suffix.
fn template_code(class: &str) -> f64 {
    let codes = [
        ("EngineSimpleMap", 2.),
        ("EngineSimple", 3.),
        ("EngineShafts", 1.),
        ("AutomaticTransmissionShafts", 1.),
        ("AutomaticTransmissionSimpleMap", 2.),
        ("RigidTire", 1.),
        ("TMeasyTire", 2.),
        ("TMsimpleTire", 3.),
        ("FialaTire", 4.),
    ];
    codes
        .iter()
        .find(|(suffix, _)| class.ends_with(suffix))
        .map_or(-1., |c| c.1)
}

// The option set `c` of `configure` in models-trucks.sh through the setters of the wrapper.
fn configure(m: &mut VehicleModel, c: usize) {
    match c {
        1 => m.set_tire_type(TireKind::TMeasy),
        2 => m.set_tire_type(TireKind::TMsimple),
        3 => m.set_tire_type(TireKind::Fiala),
        4 => m.set_tire_type(TireKind::RigidMesh),
        5 | 6 => {
            m.set_engine_type(EngineKind::Shafts);
            m.set_transmission_type(if c == 5 {
                TransmissionKind::AutomaticShafts
            } else {
                TransmissionKind::AutomaticSimpleMap
            });
        }
        7 => m.set_engine_type(EngineKind::Simple),
        8 => m.set_brake_type(BrakeType::Shafts),
        9 => m.set_chassis_fixed(true),
        10 => {
            let frame = Frame::new(Vec3::new(1., 2., 0.8), Quat::from_axis_angle(Vec3::Z, 0.3));
            assert!(m.set_init_position(frame));
            assert!(m.set_init_fwd_vel(2.5));
            assert!(m.set_init_wheel_ang_vel([1., 2., 3., 4.]));
        }
        11 => {
            assert!(m.set_tire_step_size(1e-4));
            m.enable_brake_locking(true);
            m.set_tire_type(TireKind::TMeasy);
        }
        12 => m.set_contact_method(ContactMethod::Smc),
        13 => assert!(m.set_aerodynamic_drag(0.5, 5., 1.2)),
        14 | 15 => {
            m.set_engine_type(EngineKind::SimpleMap);
            m.set_transmission_type(if c == 14 {
                TransmissionKind::ManualShafts
            } else {
                TransmissionKind::AutomaticShafts
            });
        }
        16 => m.set_tire_type(TireKind::Pac02),
        _ => {}
    }
}

#[test]
fn duro_and_u401_wrappers_choose_the_compiled_classes() {
    let defaults = table(include_str!("models-trucks-defaults.csv"));
    let configs = table(include_str!("models-trucks-configs.csv"));
    assert_eq!((defaults.len(), configs.len()), (2, 34));
    let mut built = Vec::new();
    for (w, name) in ["Duro", "U401"].into_iter().enumerate() {
        // The wrapper finds the entry of trucks::WRAPPERS by name.
        let classes = vehicle_models::wrapper::model_classes(name).unwrap();
        assert_eq!(*classes, trucks::WRAPPERS[w]);
        let model = VehicleModel::new(name).unwrap();
        assert_eq!(model.name(), name);
        let o = model.options();
        let r = &defaults[w];
        let p = o.init_position;
        let q = p.rotation;
        let port = [
            w as f64,
            (o.contact_method == ContactMethod::Smc) as u8 as f64,
            r[2], // the collision system type, which the port does not choose
            (o.chassis_collision != ChassisCollision::None) as u8 as f64,
            o.chassis_fixed as u8 as f64,
            o.engine as u8 as f64,
            o.transmission as u8 as f64,
            o.brake_locking as u8 as f64,
            (o.brake == BrakeType::Simple) as u8 as f64,
            tire_code(o.tire),
            r[10], // the tire collision type, which the wrapper does not hold
            o.tire_step_size,
            o.steering as u8 as f64,
            p.position.x,
            p.position.y,
            p.position.z,
            q.w,
            q.x,
            q.y,
            q.z,
            o.init_fwd_vel,
        ];
        assert_eq!(port[..], r[..21], "{name} defaults");
        assert_eq!(o.init_wheel_ang_vel[..], r[21..25]);
        assert_eq!(o.aerodynamic_drag.is_some() as u8 as f64, r[25]);
        for row in configs.iter().filter(|row| row[0] == w as f64) {
            let c = row[1] as usize;
            let mut m = VehicleModel::new(name).unwrap();
            configure(&mut m, c);
            let parts = m.parts().unwrap();
            let power = parts.engine.zip(parts.transmission);
            assert_eq!(
                power.is_some() as u8 as f64,
                row[13],
                "{name} option set {c}"
            );
            let (engine, transmission) =
                power.map_or((0., 0.), |(e, t)| (template_code(e), template_code(t)));
            assert_eq!([engine, transmission], row[14..16], "{name} option set {c}");
            assert!(
                row[16..20].iter().all(|&t| t == template_code(parts.tire)),
                "{name} option set {c}"
            );
            assert_eq!(parts.vehicle, format!("{name}_Vehicle"));
            // Option set 16 (PAC02) reaches the `default:` case of the tire switch of the wrapper; every other type
            // that the wrapper does not handle reaches the same case and builds the same class.
            if c == 16 {
                let unhandled = [
                    TireKind::Pac89,
                    TireKind::Ancf,
                    TireKind::Ancf4Lumped,
                    TireKind::Reissner,
                ];
                for t in unhandled
                    .into_iter()
                    .chain((w == 0).then_some(TireKind::Fiala))
                {
                    m.set_tire_type(t);
                    assert_eq!(m.parts().unwrap().tire, parts.tire, "{name} {t:?}");
                }
            }
            // Both brake types build shaft brakes (code 2).
            assert!(row[23..27].iter().all(|&b| b == 2.));
            // Both are built with their four shaft brakes and their powertrain unless the tires need a contact mesh.
            // A refused call leaves a given system unchanged.
            let mut s = scene();
            let before = format!("{:?}", (&s.world, &s.train, &s.links));
            match m.initialize_in(&mut s.world, &mut s.train, &mut s.links) {
                Ok(car) => {
                    built.push((w, c));
                    let simple = power.is_some_and(|(e, _)| e.contains("SimpleMap"));
                    assert_eq!(car.simple_powertrain().is_some(), simple);
                    assert_eq!(car.power.is_some(), power.is_some() && !simple);
                    let torques = car.brake_torques(&s.world, &s.train).unwrap();
                    assert!(torques.iter().all(|t| *t == Some(0.)));
                    assert!(car.hub_brake_ids().all(|id| id.is_none()));
                }
                Err(e) => {
                    // The rigid tires with a contact mesh need its file, which this call does not give.
                    let file = ["duro/Duro_Tire.obj", "unimog/U401_Tire.obj"][w];
                    assert_eq!(m.contact_files().unwrap(), [file]);
                    assert_eq!(e, ModelError::MissingFile(file));
                    assert_eq!(format!("{:?}", (&s.world, &s.train, &s.links)), before);
                }
            }
        }
    }
    // Only the contact mesh of the rigid tire (option set 4) is not built.
    let all = (0..2).flat_map(|w| (0..17).map(move |c| (w, c)));
    assert_eq!(built, all.filter(|b| b.1 != 4).collect::<Vec<_>>());
    // Without a powertrain both have the bodies and the mass of the compiled wrapper (option set 1, whose powertrain has
    // no bodies). GetMass leaves out the six bodies of the roll stabilizer, the last ones of the Duro.
    for (w, name, outside) in [(0., "Duro", 6), (1., "U401", 0)] {
        let mut m = VehicleModel::new(name).unwrap();
        m.set_engine_type(EngineKind::Simple);
        m.set_tire_type(TireKind::TMeasy);
        let mut s = scene();
        let car = m
            .initialize_in(&mut s.world, &mut s.train, &mut s.links)
            .unwrap();
        // GetMass of some suspension classes miscounts bodies: Axle::compiled_mass names them.
        let mut mass = car.mass(&s.world).unwrap();
        for axle in [0, 1] {
            let axle = car.suspension(axle).unwrap();
            mass += axle.compiled_mass(&s.world).unwrap() - axle.mass(&s.world).unwrap();
        }
        let bodies = s.world.bodies();
        mass -= bodies[bodies.len() - outside..]
            .iter()
            .map(|b| b.mass())
            .sum::<f64>();
        let row = configs.iter().find(|r| r[..2] == [w, 1.]).unwrap();
        assert_eq!(bodies.len() as f64, row[2]);
        assert!((mass / row[3] - 1.).abs() <= 1e-15, "{mass}");
    }
}
