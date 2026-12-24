//! The wrapper classes `m113::M113` and `marder::Marder`
//! ([chrono_rs::vehicle_models::tracked_model::TrackedModel]) against the
//! compiled wrappers after `Initialize`. Generator:
//! src/tests/rust/models-tracked-wrapper.sh, which sets the options of seven
//! cases, calls `Initialize` and prints, per case, the classes that the options
//! selected (driveline, brakes, engine, transmission, track bushings and RSDA,
//! double-pin connectors), the shoe counts, the chassis fixed flag and velocity,
//! the drag force at the initial velocity and the sum of the body masses, then
//! the mass, centre of mass and orientation of the chassis, the sprocket gears,
//! idler carriers and wheels, suspension arms, road wheels, rollers, the first
//! two and the last shoe of each side with their connectors, and the web
//! segments of the first band shoe.
//!
//! The compiled assemblies build the brake of their class whatever
//! `SetBrakeType` asks (cases 1 and 6): the replay sets `compiled_quirks`, and
//! [documented_brakes_follow_set_brake_type] checks the documented default.
//!
//! Tolerance, declared before the comparison: 1e-12 relative to max(1, |value|)
//! for positions, velocities, the drag force and masses (one frame transform of
//! copied parameters; the port shifts the assembly locations by the chassis
//! centre of mass), 1e-12 for the quaternion components; flags and counts
//! exactly.
use chrono_rs::{
    driveline::track::{DoublePinTopology, TrackDriveline, TrackShoe},
    math::{Frame, Quat, Vec3},
    physics::contact_material::ContactMethod,
    vehicle_models::{
        tracked_model::{
            DrivelineTypeTv, TrackShoeType, TrackedModel, TrackedModelError, TrackedVehicle,
        },
        wrapper::{ChassisCollision, EngineKind, TransmissionKind},
        BrakeType,
    },
};

const TOLERANCE: f64 = 1e-12;

fn pose() -> Frame {
    Frame::new(
        Vec3::new(1.5, -2., 0.75),
        Quat::from_axis_angle(Vec3::Z, 0.4),
    )
}

/// The wrapper of a case of the generator.
fn case(index: usize) -> TrackedModel {
    let mut m = TrackedModel::new(if index < 5 { "M113" } else { "Marder" }).unwrap();
    m.set_compiled_quirks(true);
    match index {
        1 => {
            assert!(m.set_track_shoe_type(TrackShoeType::DoublePin));
            assert!(m.set_driveline_type(DrivelineTypeTv::Bds));
            m.set_brake_type(BrakeType::Shafts);
            assert!(m.set_init_position(pose()));
            assert!(m.set_init_fwd_vel(2.5));
        }
        2 => {
            assert!(m.set_track_shoe_type(TrackShoeType::DoublePin));
            assert!(m.set_double_pin_track_shoe_type(DoublePinTopology::TwoConnectors));
            assert!(m.set_track_bushings(true));
            assert!(m.set_track_stiffness(true));
            m.set_engine_type(EngineKind::Simple);
            m.set_chassis_fixed(true);
            assert!(m.set_init_fwd_vel(1.5));
        }
        3 => {
            assert!(m.set_track_shoe_type(TrackShoeType::BandBushing));
            m.set_engine_type(EngineKind::SimpleMap);
            m.set_transmission_type(TransmissionKind::AutomaticSimpleMap);
            assert!(m.set_gyration_mode(true));
            assert!(m.set_aerodynamic_drag(0.5, 5., 1.2));
            assert!(m.set_init_fwd_vel(3.));
        }
        4 => {
            assert!(m.set_track_bushings(true));
            m.create_track(false);
            m.set_transmission_type(TransmissionKind::ManualShafts);
        }
        6 => {
            m.set_brake_type(BrakeType::Simple);
            m.create_track(false);
            m.set_engine_type(EngineKind::Simple);
            assert!(m.set_init_position(pose()));
        }
        _ => {}
    }
    m
}

/// The body of `side`, `kind` and `index` (the codes of the generator).
fn body(v: &TrackedVehicle, side: i64, kind: i64, index: usize) -> usize {
    if side < 0 {
        return v.chassis_body();
    }
    let a = &v.installed.tracks[side as usize];
    match kind {
        1 => a.sprocket,
        2 => a.carrier,
        3 => a.idler_wheel,
        4 => a.arms[index],
        5 => a.road_wheels[index],
        6 => a.rollers[index],
        7 => a.shoes[index],
        8 => a.connectors[index][0],
        9 => a.connectors[index][1],
        10 => a.connectors[index / 1000][index % 1000],
        _ => panic!("kind {kind}"),
    }
}

fn near(what: &str, got: f64, want: f64) -> f64 {
    let e = (got - want).abs() / want.abs().max(1.);
    assert!(e <= TOLERANCE, "{what}: {got} against {want}");
    e
}

#[test]
fn initialize_matches_the_compiled_wrappers() {
    let rows: Vec<Vec<f64>> = include_str!("models-tracked-wrapper.csv")
        .lines()
        .map(|l| l.split(',').map(|x| x.parse().unwrap()).collect())
        .collect();
    let mut worst = 0f64;
    let mut cases = 0;
    let mut bodies = 0;
    for r in rows.iter().filter(|r| r[0] == 0.) {
        let c = r[1] as usize;
        let model = case(c);
        let v = model.initialize().unwrap();
        let w = &v.world;
        let tracks = &v.installed.tracks;
        let p = &v.installed.vehicle;
        let what = format!("case {c}");
        let count = |s: usize| tracks[s].shoes.len() as f64;
        assert_eq!([count(0), count(1)], [r[3], r[4]], "{what}");
        let chassis = w.body(v.chassis_body()).unwrap();
        assert_eq!(f64::from(chassis.fixed), r[5], "{what}");
        for (k, x) in [chassis.velocity.x, chassis.velocity.y, chassis.velocity.z]
            .into_iter()
            .enumerate()
        {
            worst = worst.max(near(&what, x, r[6 + k]));
        }
        let (driveline, gyration) = v.driveline();
        let bds = matches!(driveline, TrackDriveline::Bds(_));
        assert_eq!(
            [f64::from(bds), f64::from(gyration)],
            [r[9], r[10]],
            "{what}"
        );
        let brake = |s: usize| match p.tracks[s].brake.template_name() {
            "TrackBrakeShafts" => 1.,
            _ => 0.,
        };
        assert_eq!([brake(0), brake(1)], [r[11], r[12]], "{what}");
        let parts = &v.installed.parts;
        let engine = parts.engine.map_or(-1., |e| {
            [
                ("EngineShafts", 0.),
                ("EngineSimpleMap", 1.),
                ("EngineSimple", 2.),
            ]
            .into_iter()
            .find(|(n, _)| e.ends_with(n))
            .unwrap()
            .1
        });
        let transmission = parts.transmission.map_or(-1., |t| {
            [
                ("TransmissionShafts", 0.),
                ("TransmissionSimpleMap", 1.),
                ("TransmissionSimple", 2.),
            ]
            .into_iter()
            .find(|(n, _)| t.ends_with(n))
            .unwrap()
            .1
        });
        assert_eq!([engine, transmission], [r[13], r[14]], "{what}");
        assert_eq!(v.powertrain().is_some(), r[13] >= 0., "{what}");
        let shoes = &p.tracks[0].description.shoes;
        assert_eq!(
            [
                f64::from(shoes.bushing.is_some()),
                f64::from(shoes.rsda.is_some())
            ],
            [r[15], r[16]],
            "{what}"
        );
        let connectors = match &p.tracks[0].shoe {
            TrackShoe::DoublePin(s) => match s.shoe.topology {
                DoublePinTopology::OneConnector => 1.,
                DoublePinTopology::TwoConnectors => 2.,
            },
            _ => 0.,
        };
        assert_eq!(connectors, r[17], "{what}");
        let drag = v.drag_force().map_or(0., |f| f.x);
        worst = worst.max(near(&format!("{what} drag"), drag, r[18]));
        // The bodies of this case.
        let list: Vec<&Vec<f64>> = rows
            .iter()
            .filter(|b| b[0] == 1. && b[1] as usize == c)
            .collect();
        assert_eq!(list.len() as f64, r[2], "{what}");
        let mut mass = 0.;
        for b in list {
            let id = body(&v, b[2] as i64, b[3] as i64, b[4] as usize);
            let body = w.body(id).unwrap();
            let at = format!("{what} body {:?}", &b[2..5]);
            mass += body.mass();
            worst = worst.max(near(&at, body.mass(), b[5]));
            let q = body.orientation;
            for (k, x) in [body.position.x, body.position.y, body.position.z]
                .into_iter()
                .enumerate()
            {
                worst = worst.max(near(&at, x, b[6 + k]));
            }
            // A quaternion and its negative are one rotation.
            let s = if q.w * b[9] + q.x * b[10] + q.y * b[11] + q.z * b[12] < 0. {
                -1.
            } else {
                1.
            };
            for (k, x) in [q.w, q.x, q.y, q.z].into_iter().enumerate() {
                worst = worst.max(near(&at, s * x, b[9 + k]));
            }
            bodies += 1;
        }
        worst = worst.max(near(&format!("{what} mass"), mass, r[19]));
        assert_eq!(tracks[0].shoes.is_empty(), !model.options().create_track);
        cases += 1;
    }
    println!("{cases} cases, {bodies} bodies, largest error {worst:e}");
    assert_eq!(cases, 7);
}

#[test]
fn documented_brakes_follow_set_brake_type() {
    for (name, brake, class) in [
        ("M113", BrakeType::Shafts, "M113_BrakeShafts"),
        ("M113", BrakeType::Simple, "M113_BrakeSimple"),
        ("Marder", BrakeType::Simple, "Marder_BrakeSimple"),
        ("Marder", BrakeType::Shafts, "Marder_BrakeShafts"),
    ] {
        let mut m = TrackedModel::new(name).unwrap();
        m.set_brake_type(brake);
        assert_eq!(m.parts().unwrap().brake, class);
        let v = m.initialize().unwrap();
        let template = v.installed.vehicle.tracks[1].brake.template_name();
        assert_eq!(template.ends_with("Shafts"), class.ends_with("Shafts"));
        m.set_compiled_quirks(true);
        let compiled = if name == "M113" {
            "M113_BrakeSimple"
        } else {
            "Marder_BrakeShafts"
        };
        assert_eq!(m.parts().unwrap().brake, compiled);
    }
}

#[test]
fn defaults_follow_the_constructors() {
    for name in ["M113", "Marder"] {
        let m = TrackedModel::new(name).unwrap();
        let o = m.options();
        assert_eq!(o.contact_method, ContactMethod::Nsc);
        assert_eq!(o.chassis_collision, ChassisCollision::None);
        assert_eq!(o.brake, BrakeType::Simple);
        assert_eq!(o.shoe, TrackShoeType::SinglePin);
        assert_eq!(o.engine, EngineKind::Shafts);
        assert_eq!(o.transmission, TransmissionKind::AutomaticShafts);
        assert_eq!(o.init_position.position, Vec3::new(0., 0., 1.));
        assert!(o.create_track && !o.chassis_fixed && o.aerodynamic_drag.is_none());
        assert_eq!(o.ancf_elements, [3, 4]);
    }
    assert!(TrackedModel::new("Sedan").is_none());
}

#[test]
fn refused_options_leave_the_model_unchanged() {
    // The Marder wrapper has no M113 setters.
    let mut marder = TrackedModel::new("Marder").unwrap();
    let before = marder;
    assert!(!marder.set_track_shoe_type(TrackShoeType::DoublePin));
    assert!(!marder.set_driveline_type(DrivelineTypeTv::Bds));
    assert!(!marder.set_track_bushings(true));
    assert!(!marder.set_gyration_mode(true));
    assert!(!marder.set_ancf_num_elements(2, 2));
    assert_eq!(marder, before);
    // Invalid values.
    let mut m = TrackedModel::new("M113").unwrap();
    let before = m;
    assert!(!m.set_init_fwd_vel(f64::NAN));
    assert!(!m.set_init_position(Frame::new(Vec3::ZERO, Quat::new(f64::NAN, 0., 0., 0.))));
    assert!(!m.set_init_position(Frame::new(Vec3::new(f64::INFINITY, 0., 0.), Quat::IDENTITY)));
    assert!(!m.set_aerodynamic_drag(1e300, 1e300, 1e300));
    assert!(!m.set_ancf_num_elements(0, 4));
    assert!(!m.set_ancf_num_elements(3, 65));
    assert_eq!(m, before);
    assert!(m.set_ancf_num_elements(64, 1));
    // Options that the port does not build: the system stays unchanged.
    let refused: [fn(&mut TrackedModel); 5] = [
        |m| m.set_contact_method(ContactMethod::Smc),
        |m| m.set_chassis_collision_type(ChassisCollision::Primitives),
        |m| {
            m.set_suspension_bushings(true);
        },
        |m| {
            m.set_track_shoe_type(TrackShoeType::BandAncf);
        },
        |m| {
            m.set_track_shoe_type(TrackShoeType::DoublePin);
            m.set_double_pin_track_shoe_type(DoublePinTopology::TwoConnectors);
        },
    ];
    let base = TrackedModel::new("M113").unwrap().initialize().unwrap();
    for set in refused {
        let mut m = TrackedModel::new("M113").unwrap();
        set(&mut m);
        let (mut w, mut t, mut l) = (base.world.clone(), base.train.clone(), base.links.clone());
        let err = m.initialize_in(&mut w, &mut t, &mut l).unwrap_err();
        assert!(matches!(err, TrackedModelError::Unsupported(_)), "{err:?}");
        assert_eq!(w.bodies().len(), base.world.bodies().len());
        assert_eq!(t.shafts.len(), base.train.shafts.len());
    }
}

#[test]
fn a_second_vehicle_joins_a_given_system() {
    let first = TrackedModel::new("M113").unwrap().initialize().unwrap();
    let n = first.world.bodies().len();
    let (mut w, mut t, mut l) = (first.world, first.train, first.links);
    let mut m = TrackedModel::new("Marder").unwrap();
    assert!(m.set_init_position(pose()));
    let second = m.initialize_in(&mut w, &mut t, &mut l).unwrap();
    assert_eq!(second.chassis.body, n);
    assert_eq!(t.shafts.len(), 4);
    assert!(w.bodies().len() > 2 * n);
}
