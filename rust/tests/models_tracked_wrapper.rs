//! The wrapper classes `m113::M113` and `marder::Marder`
//! ([chrono_rs::vehicle_models::tracked_model::TrackedModel]) against the
//! compiled wrappers after `Initialize`. Generator:
//! src/tests/rust/models-tracked-wrapper.sh, which sets the options of eleven
//! cases, calls `Initialize` and prints, per case, the classes that the options
//! selected (driveline, brakes, engine, transmission, track bushings and RSDA,
//! double-pin connectors), the shoe counts, the chassis fixed flag and velocity,
//! the drag force at the initial velocity, the sum of the body masses and the
//! solver, gravity and recovery speed of the system that the wrapper made, then
//! the mass, centre of mass and orientation of the chassis, the sprocket gears,
//! idler carriers and wheels, suspension arms, road wheels, rollers, the first
//! two and the last shoe of each side with their connectors, and the web
//! segments of the first band shoe.
//!
//! The brake columns are historical: before #996 the assemblies built the brake
//! of their class whatever `SetBrakeType` asked, which differs from the option in
//! cases 1, 5 and 6. The replay sets `compiled_quirks`, and
//! [documented_brakes_follow_set_brake_type] checks the default, which is that of the current C++.
//!
//! Tolerance, declared before the comparison: 1e-12 relative to max(1, |value|)
//! for positions, velocities, the drag force and masses (one frame transform of
//! copied parameters; the port shifts the assembly locations by the chassis
//! centre of mass), 1e-12 for the quaternion components; flags and counts
//! exactly.
#[path = "common/ci_thread_limit.rs"]
mod ci_thread_limit;

use chrono_rs::{
    driveline::track::{
        AncfElementType, BodyKind, DoublePinTopology, TrackDriveline, TrackShoe, VisualShape,
    },
    joints::Solver,
    math::{Frame, Quat, Vec3},
    mbs_yaml::utils::VisualizationType,
    physics::contact_material::ContactMethod,
    surface::ObjReport,
    tire_fea::links::ContactSurface,
    vehicle_models::{
        tracked::ModelShape,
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
    let marder = matches!(index, 5 | 6 | 8);
    let mut m = TrackedModel::new(if marder { "Marder" } else { "M113" }).unwrap();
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
        7 => {
            assert!(m.set_track_shoe_type(TrackShoeType::BandBushing));
            assert!(m.set_track_bushings(true));
            assert!(m.set_track_stiffness(true));
            m.set_transmission_type(TransmissionKind::AutomaticSimpleCvt);
            m.set_chassis_fixed(true);
        }
        8 => {
            m.set_brake_type(BrakeType::Shafts);
            m.set_engine_type(EngineKind::SimpleMap);
            m.set_transmission_type(TransmissionKind::AutomaticSimpleMap);
            assert!(m.set_aerodynamic_drag(0.6, 6., 1.25));
            assert!(m.set_init_position(pose()));
            assert!(m.set_init_fwd_vel(4.));
        }
        9 => {
            assert!(m.set_track_shoe_type(TrackShoeType::DoublePin));
            assert!(m.set_track_bushings(true));
            assert!(m.set_track_stiffness(true));
            assert!(m.set_driveline_type(DrivelineTypeTv::Bds));
            assert!(m.set_gyration_mode(true));
            m.set_engine_type(EngineKind::SimpleMap);
        }
        10 => {
            assert!(m.set_track_stiffness(true));
            m.set_transmission_type(TransmissionKind::AutomaticSimpleMap);
            assert!(m.set_init_fwd_vel(-2.));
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
            // The contact material, in the single precision of Chrono.
            let m = body.material;
            let got = [m.friction, m.restitution].map(|x| x.unwrap_or(-1.));
            assert_eq!(got, b[13..], "{at} material");
            bodies += 1;
        }
        worst = worst.max(near(&format!("{what} mass"), mass, r[19]));
        // The system of ChVehicle: ChSolverBB with 150 iterations, gravity and the
        // recovery speed of ChSystem.
        let bb = f64::from(w.joint_solver == Solver::ChronoBb);
        let iterations = w.bb_contact_settings().max_iterations as f64;
        assert_eq!([bb, iterations], [r[20], r[21]], "{what}");
        worst = worst.max(near(&format!("{what} gravity"), w.gravity.z, r[22]));
        let recovery = w.max_penetration_recovery_speed().unwrap_or(f64::INFINITY);
        worst = worst.max(near(&format!("{what} recovery"), recovery, r[23]));
        assert_eq!(tracks[0].shoes.is_empty(), !model.options().create_track);
        cases += 1;
    }
    println!("{cases} cases, {bodies} bodies, largest error {worst:e}");
    assert_eq!(cases, 11);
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

/// The M113 with an ANCF band track of a case of models-tracked-wrapper-ancf.csv.
fn ancf_case(index: usize) -> TrackedModel {
    let mut m = TrackedModel::new("M113").unwrap();
    assert!(m.set_track_shoe_type(TrackShoeType::BandAncf));
    let tilt = |axis, angle| Quat::from_axis_angle(axis, angle);
    let (element, elements, curvature, frame) = match index {
        0 => return m,
        1 => (AncfElementType::Ancf8, [2, 1], true, pose()),
        _ => (
            AncfElementType::Ancf8,
            [1, 3],
            false,
            Frame::new(
                Vec3::new(-0.5, 0.25, 2.),
                tilt(Vec3::Y, 0.2) * tilt(Vec3::X, -0.1),
            ),
        ),
    };
    assert!(m.set_ancf_element_type(element));
    assert!(m.set_ancf_num_elements(elements[0], elements[1]));
    assert!(m.set_ancf_curvature_constraints(curvature));
    m.set_contact_method(ContactMethod::Smc);
    if index == 2 {
        m.set_brake_type(BrakeType::Shafts);
    }
    assert!(m.set_init_position(frame));
    m
}

/// The belts and bodies that the M113 initializes for `BAND_ANCF`
/// (models-tracked-wrapper-ancf.csv, groups in the generator). Tolerance,
/// declared before the comparison: 2e-13 (m, and slopes without unit; the
/// largest error is 2.2e-14) for the treads and web nodes, 2e-13 times the sum of the weights for the weighted sums over all nodes,
/// 1e-12 relative to max(1, |value|) for the other bodies; counts exactly.
#[test]
fn ancf_band_vehicle_matches_the_compiled_wrapper() {
    const BELT: f64 = 2e-13;
    let rows: Vec<Vec<f64>> = include_str!("models-tracked-wrapper-ancf.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect();
    let mut compared = [0; 5];
    let mut worst = [0_f64; 5];
    for c in 0..3 {
        let m = ancf_case(c);
        let vehicle = m.vehicle_parts().unwrap();
        let belts = [m.ancf_belt(0).unwrap(), m.ancf_belt(1).unwrap()];
        let frame = m.options().init_position;
        let bodies: Vec<_> = vehicle.bodies(frame).unwrap();
        let mut rest = bodies.iter().filter(|b| b.kind != BodyKind::Shoe);
        for row in rows.iter().filter(|r| r[1] == c as f64) {
            let (group, want) = (row[0] as usize, &row[3..]);
            let belt = belts.get(row[2] as usize);
            let v3 = |v: Vec3| [v.x, v.y, v.z];
            let mut check = |got: &[f64], want: &[f64], tolerance: f64| {
                assert_eq!(got.len(), want.len());
                for (g, w) in got.iter().zip(want) {
                    let e = (g - w).abs() / if group == 4 { w.abs().max(1.) } else { 1. };
                    assert!(e <= tolerance, "case {c} {row:?}: {g} against {w}");
                    worst[group] = worst[group].max(e);
                }
                compared[group] += 1;
            };
            // The quaternion with the sign of the reference.
            let q4 = |q: Quat, w: &[f64]| {
                let q = [q.w, q.x, q.y, q.z];
                let dot: f64 = q.iter().zip(w).map(|(a, b)| a * b).sum();
                q.map(|x| x * dot.signum())
            };
            match group {
                0 => {
                    let belt = belt.unwrap();
                    let web = belt.shoe().ancf().unwrap();
                    let (faces, radius) = match belt.contact() {
                        Some(ContactSurface::Faces(faces, radius)) => (faces.len(), *radius),
                        Some(ContactSurface::Nodes(_)) => panic!("a node cloud"),
                        None => (0, 0.),
                    };
                    let [elements, nodes, _, constraints] = belt.counts();
                    let got = [
                        f64::from(web.element == AncfElementType::Ancf8),
                        web.elements[0] as f64,
                        web.elements[1] as f64,
                        f64::from(web.constrain_curvature),
                        belt.shoe_count() as f64,
                        elements as f64,
                        nodes as f64,
                        constraints as f64,
                        faces as f64,
                        radius,
                    ];
                    check(&got, want, 0.);
                }
                1 => {
                    let tread = belt.unwrap().treads()[want[0] as usize];
                    let q = q4(tread.rotation, &want[4..]);
                    check(&[&v3(tread.position)[..], &q].concat(), &want[1..], BELT);
                }
                2 => {
                    let belt = belt.unwrap();
                    let per = belt.nodes().len() / belt.shoe_count();
                    let n = &belt.nodes()[want[0] as usize * per + want[1] as usize];
                    let got = [v3(n.position), v3(n.slope), v3(n.curvature)].concat();
                    check(&got, &want[2..], BELT);
                }
                3 => {
                    let nodes = belt.unwrap().nodes();
                    let mut sums = [Vec3::ZERO; 2];
                    for (i, n) in nodes.iter().enumerate() {
                        sums[0] += i as f64 * n.position;
                        sums[1] += i as f64 * n.slope;
                    }
                    let weights = (nodes.len() * (nodes.len() - 1) / 2) as f64;
                    let got = sums.map(|v| v3(v * (1. / weights))).concat();
                    let want: Vec<f64> = want[1..].iter().map(|x| x / weights).collect();
                    check(&got, &want, BELT);
                }
                _ => {
                    let b = rest.next().unwrap();
                    let side = b.side.map_or(-1., |s| s as f64);
                    assert_eq!([side, b.kind as usize as f64, b.index as f64], row[2..5]);
                    let q = q4(b.frame.rotation, &want[9..]);
                    let got = [&[b.mass][..], &v3(b.com), &v3(b.frame.position), &q].concat();
                    check(&got, &want[2..], TOLERANCE);
                }
            }
        }
        assert!(rest.next().is_none());
    }
    assert_eq!(compared.iter().sum::<usize>(), rows.len());
    eprintln!("rows {compared:?}, largest errors {worst:?}");
}

/// Without the band, without tracks and for a third side there is no belt;
/// `ancf_belt` takes the options of the setters alone.
#[test]
fn ancf_belts_are_refused_without_their_track() {
    let m = ancf_case(0);
    assert_eq!(m.parts().unwrap().vehicle, "M113_Vehicle_BandANCF");
    assert_eq!(m.ancf_belt(2).err(), Some(TrackedModelError::Invalid));
    let mut bare = m.clone();
    bare.create_track(false);
    assert_eq!(bare.ancf_belt(0).err(), Some(TrackedModelError::Invalid));
    let mut bushing = m.clone();
    assert!(bushing.set_track_shoe_type(TrackShoeType::BandBushing));
    assert_eq!(bushing.ancf_belt(0).err(), Some(TrackedModelError::Invalid));
    let marder = TrackedModel::new("Marder").unwrap();
    assert_eq!(marder.ancf_belt(0).err(), Some(TrackedModelError::Invalid));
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
    let before = marder.clone();
    assert!(!marder.set_track_shoe_type(TrackShoeType::DoublePin));
    assert!(!marder.set_driveline_type(DrivelineTypeTv::Bds));
    assert!(!marder.set_track_bushings(true));
    assert!(!marder.set_gyration_mode(true));
    assert!(!marder.set_ancf_num_elements(2, 2));
    assert_eq!(marder, before);
    // Invalid values.
    let mut m = TrackedModel::new("M113").unwrap();
    let before = m.clone();
    assert!(!m.set_init_fwd_vel(f64::NAN));
    assert!(!m.set_init_position(Frame::new(Vec3::ZERO, Quat::new(f64::NAN, 0., 0., 0.))));
    assert!(!m.set_init_position(Frame::new(Vec3::new(f64::INFINITY, 0., 0.), Quat::IDENTITY)));
    // A rotation that is not a unit quaternion (Frame::new would normalize it).
    for rotation in [Quat::new(2., 0., 0., 0.), Quat::new(0., 0., 0., 0.)] {
        let position = Vec3::ZERO;
        assert!(!m.set_init_position(Frame { position, rotation }));
    }
    assert!(!m.set_aerodynamic_drag(1e300, 1e300, 1e300));
    assert!(!m.set_ancf_num_elements(0, 4));
    assert!(!m.set_ancf_num_elements(3, 65));
    assert_eq!(m, before);
    assert!(m.set_ancf_num_elements(64, 1));
    // Options that the port does not build: the system stays unchanged.
    let refused: [fn(&mut TrackedModel); 2] = [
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

/// The columns of models-tracked-wrapper-visual.csv of a shape: type code,
/// mesh vertex and face counts, size, centre and z axis.
fn shape_numbers(shape: &ModelShape) -> [f64; 12] {
    let numbers = |kind: f64, counts: [f64; 2], size: Vec3, at: Vec3, z: Vec3| {
        let mut n = [0.; 12];
        n[..3].copy_from_slice(&[kind, counts[0], counts[1]]);
        for (k, v) in [size, at, z].into_iter().enumerate() {
            n[3 + 3 * k..6 + 3 * k].copy_from_slice(&[v.x, v.y, v.z]);
        }
        n
    };
    let plain = |kind, counts| numbers(kind, counts, Vec3::ZERO, Vec3::ZERO, Vec3::ZERO);
    match shape {
        ModelShape::MeshFile { file, .. } => {
            let path = format!("{}/../data/vehicle/{file}", env!("CARGO_MANIFEST_DIR"));
            let text = std::fs::read_to_string(path).unwrap();
            let mesh = ObjReport::from_obj(&text, false, false).unwrap();
            plain(0., [mesh.vertices.len() as f64, mesh.indices.len() as f64])
        }
        // The gear mesh of ChSprocket::CreateVisualizationMesh is not built: its
        // counts are not compared (NaN).
        ModelShape::GearMesh { .. } => plain(0., [f64::NAN; 2]),
        ModelShape::Primitive { shape, .. } => match shape {
            VisualShape::Mesh { vertices, faces } => {
                plain(0., [vertices.len() as f64, faces.len() as f64])
            }
            VisualShape::Cylinder { ends, radius } => {
                let span = ends[1] - ends[0];
                let size = Vec3::new(*radius, span.norm(), 0.);
                let center = (ends[0] + ends[1]) * 0.5;
                numbers(1., [0.; 2], size, center, span * (1. / span.norm()))
            }
            VisualShape::Box { frame, size } => {
                let z = frame.rotation.rotate(Vec3::Z);
                numbers(2., [0.; 2], *size, frame.position, z)
            }
            VisualShape::Outline { .. } => plain(3., [0.; 2]),
            VisualShape::Sphere { .. } => plain(4., [0.; 2]),
        },
    }
}

/// The wrapper of a vehicle of the visual rows with the visualization types
/// of a run: subsystem k gets type (k + run) % 4; shoes whose mesh file is
/// missing get NONE for MESH.
fn visual_case(vehicle: usize, run: usize) -> TrackedVehicle {
    let mut m = TrackedModel::new(if vehicle == 2 { "Marder" } else { "M113" }).unwrap();
    if vehicle == 1 {
        assert!(m.set_track_shoe_type(TrackShoeType::BandBushing));
    }
    if vehicle > 2 {
        assert!(m.set_track_shoe_type(TrackShoeType::DoublePin));
    }
    if vehicle == 4 {
        assert!(m.set_double_pin_track_shoe_type(DoublePinTopology::TwoConnectors));
        assert!(m.set_track_bushings(true));
    }
    // The compiled class shows nothing for a chassis without collision shapes.
    m.set_compiled_quirks(true);
    let mut v = m.initialize().unwrap();
    let types = [
        VisualizationType::None,
        VisualizationType::Primitives,
        VisualizationType::Mesh,
        VisualizationType::Collision,
    ];
    let vis = |k: usize| types[(k + run) % 4];
    let i = &mut v.installed;
    i.set_chassis_visualization_type(vis(7));
    i.set_sprocket_visualization_type(vis(0));
    i.set_idler_visualization_type(vis(1));
    i.set_suspension_visualization_type(vis(2));
    i.set_idler_wheel_visualization_type(vis(3));
    i.set_road_wheel_visualization_type(vis(4));
    if vehicle == 2 {
        i.set_roller_visualization_type(vis(5));
    }
    i.set_track_shoe_visualization_type(match vis(6) {
        VisualizationType::Mesh if vehicle > 1 => VisualizationType::None,
        vis => vis,
    });
    v
}

#[test]
fn visualization_types_match_the_compiled_wrappers() {
    let rows: Vec<Vec<f64>> = include_str!("models-tracked-wrapper-visual.csv")
        .lines()
        .map(|l| l.split(',').map(|x| x.parse().unwrap()).collect())
        .collect();
    let mut shapes = 0;
    for vehicle in 0..5 {
        for run in 0..4 {
            let v = visual_case(vehicle, run);
            let port = v.installed.visual_shapes().unwrap();
            let mut bodies = std::collections::BTreeSet::new();
            let mine: Vec<&Vec<f64>> = rows
                .iter()
                .filter(|r| r[0] == vehicle as f64 && r[1] == run as f64)
                .collect();
            assert!(!mine.is_empty());
            for r in &mine {
                let (side, kind, index) = (r[2] as i64, r[3] as i64, r[4] as usize);
                let id = match kind {
                    0 => v.installed.chassis.body,
                    8 | 9 => v.installed.tracks[side as usize].connectors[0][kind as usize - 8],
                    10 => v.installed.tracks[side as usize].connectors[0][index],
                    _ => body(&v, side, kind, index),
                };
                if !bodies.insert(id) {
                    continue;
                }
                let want: Vec<&[f64]> = mine
                    .iter()
                    .filter(|b| b[2..5] == r[2..5] && b[5] >= 0.)
                    .map(|b| &b[6..])
                    .collect();
                let got: Vec<[f64; 12]> = port
                    .iter()
                    .filter(|(b, _)| *b == id)
                    .map(|(_, s)| shape_numbers(s))
                    .collect();
                let at = format!("vehicle {vehicle} run {run} body {:?}", &r[2..5]);
                assert_eq!(got.len(), want.len(), "{at}: {got:?} against {want:?}");
                for (g, w) in got.iter().zip(&want) {
                    assert_eq!(g[0], w[0], "{at}");
                    if !g[1].is_nan() {
                        assert_eq!([g[1], g[2]], [w[1], w[2]], "{at}");
                    }
                    // A cylinder is the same with its axis turned round.
                    let dot: f64 = (9..12).map(|k| g[k] * w[k]).sum();
                    let turned = g[0] == 1. && dot < 0.;
                    for k in 3..12 {
                        let sign = if turned && k > 8 { -1. } else { 1. };
                        near(&at, sign * g[k], w[k]);
                    }
                }
                shapes += want.len();
            }
            // Every shape of the port is on a compared body or on a shoe past
            // the first (with its web segments), which takes the shapes of the first.
            let later: Vec<usize> = v
                .installed
                .tracks
                .iter()
                .flat_map(|a| {
                    let webs = a.connectors.iter().skip(1).flatten().copied();
                    a.shoes.iter().skip(1).copied().chain(webs)
                })
                .collect();
            assert!(port
                .iter()
                .all(|(b, _)| bodies.contains(b) || later.contains(b)));
        }
    }
    println!("visual: {shapes} shapes");
}

/// The double-pin shoe and the Marder shoe name mesh files that data/vehicle
/// does not hold; the compiled classes crash, the port names the file.
#[test]
fn missing_shoe_meshes_name_their_file() {
    for (vehicle, file) in [
        (3, "M113/meshes/TrackShoeDoublePin.obj"),
        (2, "vehicle/M113/TrackShoe.obj"),
    ] {
        let mut v = visual_case(vehicle, 1);
        v.installed.visualization = Default::default();
        assert!(v.installed.visual_shapes().unwrap().is_empty());
        v.installed
            .set_track_shoe_visualization_type(VisualizationType::Mesh);
        let shapes = v.installed.visual_shapes().unwrap();
        let shoe = v.installed.tracks[1].shoes[0];
        let mine: Vec<_> = shapes.iter().filter(|(b, _)| *b == shoe).collect();
        let [(_, ModelShape::MeshFile { file: named, .. })] = mine[..] else {
            panic!("{mine:?}");
        };
        assert_eq!(named, file);
        let root = env!("CARGO_MANIFEST_DIR");
        assert!(!std::path::Path::new(&format!("{root}/../data/vehicle/{file}")).exists());
    }
}
