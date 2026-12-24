//! The tube axle classes of chrono_models/vehicle against their descriptions
//! in [chrono_rs::vehicle_models], read by the existing LeafSpec, GuidedSpec
//! and TruckSpec readers: CityBus_LeafspringAxle, then the leaf spring,
//! toe-bar leaf spring, De Dion, push pipe and solid three-link axles of the
//! Duro, Kraz, MTV (FMTV, LMTV, MTV) and Unimog U401 models, then
//! UAZBUS_LeafspringAxle, CityBus_ToeBarLeafspringAxle,
//! UAZBUS_ToeBarLeafspringAxle, UAZBUS_SAELeafspringAxle and
//! UAZBUS_SAEToeBarLeafspringAxle (both read by SaeSpec, whose base is a
//! LeafSpec).
//! Generator: src/tests/rust/models-leafsprings.sh. models-leafsprings.csv:
//! variant, then 33 values of the tube, spindle, spring and shock (see the
//! generator). models-leafsprings-steering.csv: variant, then 33 values of the
//! knuckle, tie rod and drag link of the toe-bar axles, the drag link point of
//! the knuckle signed by the actuated side. models-leafsprings-guides.csv:
//! variant, kind (0 push pipe, 1 De Dion, 2 three-link), then 24 values, zero
//! padded. models-leafsprings-forces.csv: variant, element (0 spring, 1
//! shock), length, velocity, force of the class functor and force of the
//! functor that the C++ JSON template builds from the description.
//! models-leafsprings-sae.csv: variant, then the five leaf points, and the
//! mass and inertia of the front and rear leaves, the half clamp and the
//! shackle of the SAE class. models-leafsprings-sae-torques.csv: variant,
//! spring (0 lateral A, 1 lateral B, 2 vertical A, 3 vertical B), angle
//! [rad], rate [rad/s], torque of the class functor and of the functor that
//! the C++ template builds [N.m]; the port torque is read from the rotational
//! spring that SaeSpec installs on the left side. The toe-bar class damps its
//! rear lateral spring with the front stiffness: the class torque is that of
//! the compiled description, and the default one has the documented factor.
//!
//! The port force law must give the class force at every sample. The stop
//! curves of the spring functors, which end at 12500 N for 0.05 m, are in the
//! port keys "Bump Stop Curve Data" and "Rebound Stop Curve Data" of
//! [chrono_rs::tsda]; the C++ JSON templates ignore them and apply their
//! default curve, which rises to 125000 N at 0.06 m. The template force,
//! column 6, is reported where it differs; it is not compared.
//!
//! Tolerance, declared before the comparison: geometry exact (the numbers are
//! copied); forces and torques 1e-12 relative to max(1, |value|).
use chrono_rs::{
    axle::{
        GuidanceSpec, GuidedSpec, LeafElement, LeafSpec, PanhardSupport, SaeSpec, Spindle,
        ToeBarSpec, TruckSpec, Upright,
    },
    coupled::Couplings,
    math::{Quat, Vec3},
    physics::{Body, System},
    shaft::checkpoint::Train,
    vehicle_models,
};

const TOLERANCE: f64 = 1e-12;
/// Classes in the order of the generator.
const CLASSES: [&str; 19] = [
    "CityBus_LeafspringAxle",
    "Kraz_tractor_FrontSuspension",
    "Kraz_tractor_RearSuspension",
    "Kraz_trailer_Suspension",
    "FMTV_ToebarLeafspringAxle",
    "LMTV_LeafspringAxle",
    "MTV_LeafspringAxle1",
    "MTV_LeafspringAxle2",
    "Duro_DeDionAxle",
    "Duro_ToeBarDeDionAxle",
    "U401_PushPipeAxle",
    "U401_ToeBarPushPipeAxle",
    "MTV_Solid3LinkAxle1",
    "MTV_Solid3LinkAxle2",
    "UAZBUS_LeafspringAxle",
    "CityBus_ToeBarLeafspringAxle",
    "UAZBUS_ToeBarLeafspringAxle",
    "UAZBUS_SAELeafspringAxle",
    "UAZBUS_SAEToeBarLeafspringAxle",
];
/// The SAE variants, read by SaeSpec.
const SAE: [usize; 2] = [17, 18];

fn sae(variant: usize) -> SaeSpec {
    SaeSpec::from_json(&vehicle_models::json(CLASSES[variant]).unwrap()).unwrap()
}

/// The parts of a description that the CSVs compare.
struct Tube {
    spindle: Spindle,
    tube: Upright,
    spring: LeafElement,
    shock: LeafElement,
    axle_inertia: f64,
    camber: f64,
    toe: f64,
    steering: Option<ToeBarSpec>,
    /// Kind and values of models-leafsprings-guides.csv.
    guide: Option<(usize, Vec<f64>)>,
}

fn xyz(v: &mut Vec<f64>, x: Vec3) {
    v.extend([x.x, x.y, x.z]);
}

fn from_leaf(s: LeafSpec, guide: Option<(usize, Vec<f64>)>) -> Tube {
    Tube {
        spindle: s.spindle,
        tube: s.tube,
        spring: s.spring,
        shock: s.shock,
        axle_inertia: s.axle_inertia,
        camber: s.camber,
        toe: s.toe,
        steering: s.steering,
        guide,
    }
}

fn read(class: &str) -> Tube {
    if let Some(&n) = SAE.iter().find(|&&n| class == CLASSES[n]) {
        return from_leaf(sae(n).base, None);
    }
    let text = vehicle_models::json(class).unwrap();
    if let Some(s) = LeafSpec::from_json(&text) {
        return from_leaf(s, None);
    }
    if let Some(g) = GuidedSpec::from_json(&text) {
        let mut v = Vec::new();
        let kind = match &g.guidance {
            GuidanceSpec::Panhard(p) => {
                let PanhardSupport::PushPipe {
                    pivot,
                    portal_offset,
                } = p.support
                else {
                    panic!("{class}: not a push pipe")
                };
                v.push(portal_offset);
                xyz(&mut v, pivot);
                v.push(p.rod.mass);
                xyz(&mut v, p.rod.inertia);
                v.push(p.rod.radius);
                xyz(&mut v, p.chassis);
                xyz(&mut v, p.axle);
                0
            }
            GuidanceSpec::DeDion(d) => {
                assert_eq!(d.steered, g.base.steering.is_some(), "{class}");
                xyz(&mut v, d.connector);
                v.extend([d.center_mass, d.side_mass, d.radius]);
                xyz(&mut v, d.center_inertia);
                xyz(&mut v, d.side_inertia);
                for p in d.center_points.iter().chain(&d.chassis_points) {
                    xyz(&mut v, *p);
                }
                1
            }
        };
        return from_leaf(g.base, Some((kind, v)));
    }
    let t = TruckSpec::from_json(&text).unwrap_or_else(|| panic!("{class}: no reader"));
    assert!(t.steering.is_none());
    let mut v = Vec::new();
    for link in [t.triangle, t.link] {
        v.push(link.body.mass);
        xyz(&mut v, link.body.inertia);
        xyz(&mut v, link.chassis);
        xyz(&mut v, link.axle);
    }
    Tube {
        spindle: t.spindle,
        tube: t.tube,
        spring: t.spring,
        shock: t.shock,
        axle_inertia: t.axle_inertia,
        camber: t.camber,
        toe: t.toe,
        steering: None,
        guide: Some((2, v)),
    }
}

fn values(s: &Tube) -> Vec<f64> {
    let mut v = vec![s.spindle.mass];
    xyz(&mut v, s.spindle.com);
    xyz(&mut v, s.spindle.inertia);
    v.extend([s.spindle.radius, s.spindle.width, s.tube.mass]);
    xyz(&mut v, s.tube.com);
    xyz(&mut v, s.tube.inertia);
    v.push(s.tube.radius);
    for p in [
        s.spring.chassis,
        s.spring.axle,
        s.shock.chassis,
        s.shock.axle,
    ] {
        xyz(&mut v, p);
    }
    v.extend([s.axle_inertia, s.camber, s.toe, s.spring.law.rest_length]);
    v
}

fn steering_values(t: &ToeBarSpec) -> Vec<f64> {
    let mut v = vec![t.knuckle.mass];
    xyz(&mut v, t.knuckle.com);
    xyz(&mut v, t.knuckle.inertia);
    v.push(t.knuckle.radius);
    for p in [t.lower, t.upper, t.drag_knuckle, t.tierod_knuckle] {
        xyz(&mut v, p);
    }
    v.push(t.tierod.mass);
    xyz(&mut v, t.tierod.inertia);
    v.push(t.tierod.radius);
    xyz(&mut v, t.drag_chassis);
    v.push(t.draglink.mass);
    xyz(&mut v, t.draglink.inertia);
    v.push(t.draglink.radius);
    v
}

fn rows(text: &str) -> Vec<Vec<f64>> {
    text.lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect()
}

#[test]
fn model_leafsprings_match_cpp() {
    let base = rows(include_str!("models-leafsprings.csv"));
    let steering = rows(include_str!("models-leafsprings-steering.csv"));
    let guides = rows(include_str!("models-leafsprings-guides.csv"));
    assert_eq!(base.len(), CLASSES.len());
    let (mut steered, mut guided) = (0, 0);
    for (n, class) in CLASSES.iter().enumerate() {
        let s = read(class);
        let row = &base[n];
        assert_eq!((row.len(), row[0]), (34, n as f64), "{class}");
        let actual = values(&s);
        for (i, a) in actual.iter().enumerate() {
            assert_eq!(*a, row[1 + i], "{class} value {i}");
        }
        // A toe-bar axle has a row of models-leafsprings-steering.csv.
        match &s.steering {
            Some(t) => {
                let row = &steering[steered];
                assert_eq!((row.len(), row[0]), (34, n as f64), "{class}");
                for (i, a) in steering_values(t).iter().enumerate() {
                    assert_eq!(*a, row[1 + i], "{class} steering value {i}");
                }
                steered += 1;
            }
            None => assert!(steering.iter().all(|r| r[0] != n as f64), "{class}"),
        }
        match &s.guide {
            Some((kind, v)) => {
                let row = &guides[guided];
                assert_eq!(
                    (row.len(), row[0], row[1]),
                    (26, n as f64, *kind as f64),
                    "{class}"
                );
                for (i, a) in v.iter().enumerate() {
                    assert_eq!(*a, row[2 + i], "{class} guide value {i}");
                }
                assert!(row[2 + v.len()..].iter().all(|&x| x == 0.), "{class}");
                guided += 1;
            }
            None => assert!(guides.iter().all(|r| r[0] != n as f64), "{class}"),
        }
    }
    assert_eq!((steered, guided), (steering.len(), guides.len()));
    assert_eq!((steered, guided), (7, 6));
}

#[test]
fn model_leafspring_forces_match_cpp() {
    let specs: Vec<Tube> = CLASSES.iter().map(|c| read(c)).collect();
    let text = include_str!("models-leafsprings-forces.csv");
    let (mut worst, mut gaps) = (0_f64, 0);
    let mut seen = Vec::new();
    for line in text.lines() {
        let row: Vec<f64> = line.split(',').map(|v| v.parse().unwrap()).collect();
        assert_eq!(row.len(), 6);
        let variant = row[0] as usize;
        if seen.last() != Some(&variant) {
            seen.push(variant);
        }
        let [length, velocity, class, template] = [row[2], row[3], row[4], row[5]];
        let s = &specs[variant];
        let law = if row[1] == 0. {
            &s.spring.law
        } else {
            &s.shock.law
        };
        let force = law.force(length, velocity);
        let err = (force - class).abs() / class.abs().max(1.);
        worst = worst.max(err);
        assert!(
            err < TOLERANCE,
            "{} element {} at {length} m, {velocity} m/s: {force} against {class}",
            CLASSES[variant],
            row[1]
        );
        gaps += usize::from((class - template).abs() > TOLERANCE * class.abs().max(1.));
    }
    assert_eq!(seen, (0..CLASSES.len()).collect::<Vec<_>>());
    assert_eq!(text.lines().count(), 65 * CLASSES.len());
    eprintln!(
        "{} forces, largest relative error {worst:e}; the C++ template differs at {gaps} samples",
        text.lines().count()
    );
}

#[test]
fn draglink_side_follows_the_actuated_knuckle() {
    // Duro_ToeBarDeDionAxle actuates the right knuckle; the description gives
    // its draglink point a negative Y, as the C++ template reads it.
    for (class, sign) in [
        ("Kraz_tractor_FrontSuspension", 1.),
        ("FMTV_ToebarLeafspringAxle", 1.),
        ("Duro_ToeBarDeDionAxle", -1.),
        ("U401_ToeBarPushPipeAxle", 1.),
        ("CityBus_ToeBarLeafspringAxle", 1.),
        ("UAZBUS_ToeBarLeafspringAxle", 1.),
    ] {
        let t = read(class).steering.unwrap();
        assert_eq!(t.drag_knuckle.y.signum(), sign, "{class}");
    }
}

#[test]
fn model_sae_parts_and_torques_match_cpp() {
    for (i, variant) in SAE.into_iter().enumerate() {
        sae_parts_and_torques(i, variant);
    }
}

fn sae_parts_and_torques(index: usize, variant: usize) {
    let compiled = vehicle_models::compiled_json(CLASSES[variant], true).unwrap();
    let s = SaeSpec::from_json(&compiled).unwrap();
    let rows = rows(include_str!("models-leafsprings-sae.csv"));
    assert_eq!(rows.len(), SAE.len());
    let row = &rows[index];
    assert_eq!((row.len(), row[0]), (32, variant as f64));
    // The documented factor holds for all four springs; the compiled one of
    // the rear lateral spring is that of the front stiffness.
    let factor = [SaeSpec::DAMPING_FACTOR, 0.05][index];
    let documented = sae(variant);
    assert_eq!(documented.damping_factor, factor);
    assert_eq!(
        documented.rear_lateral_damping_factor,
        [None, Some(0.05)][index]
    );
    if index == 1 {
        let arm = |a: Vec3, b: Vec3| (a - b).dot(a - b);
        let front = arm(s.clamps[0], s.front_hanger) / arm(s.clamps[1], s.shackle);
        let rear = s.rear_lateral_damping_factor.unwrap();
        assert!((rear - factor * front).abs() < 1e-15 && rear != factor);
    } else {
        assert_eq!(s, documented);
    }
    let mut v = Vec::new();
    for p in [
        s.front_hanger,
        s.rear_hanger,
        s.clamps[0],
        s.clamps[1],
        s.shackle,
    ] {
        xyz(&mut v, p);
    }
    for part in [s.leaves[0], s.leaves[1], s.half_clamp, s.shackle_body] {
        v.push(part.mass);
        xyz(&mut v, part.inertia);
    }
    assert_eq!(v, row[1..]);
    // The SAE reader rejects a description without its leaf.
    let text = vehicle_models::json(CLASSES[variant]).unwrap();
    assert!(SaeSpec::from_json(&text.replace("\"Leafspring\"", "\"Leaf\"")).is_none());
    // A negative damping factor is refused.
    let key = "\"Vertical Stiffness\"";
    let negative = text.replace(key, &format!("\"Rear Lateral Damping Factor\":-1,{key}"));
    assert!(SaeSpec::from_json(&negative).is_none());

    let mut world = System::new(Vec3::ZERO);
    let mut chassis = Body::new(1500., Vec3::ZERO).unwrap();
    chassis.fixed = true;
    world.add_body(chassis);
    let (mut train, mut links) = (Train::default(), Couplings::default());
    let steering = s
        .base
        .steering
        .as_ref()
        .map(|t| world.add_body(Body::new(1., t.drag_chassis).unwrap()));
    let axle = s
        .install(
            &mut world,
            &mut train,
            &mut links,
            0,
            Vec3::ZERO,
            [0.; 2],
            steering,
        )
        .unwrap();
    let side = axle.sides[0];
    let springs = [
        (side.lateral[0], axle.base.tube, Vec3::Z),
        (side.lateral[1], axle.base.tube, Vec3::Z),
        (side.vertical[0], side.leaves[0], -Vec3::Y),
        (side.vertical[1], side.leaves[1], -Vec3::Y),
    ];
    let text = include_str!("models-leafsprings-sae-torques.csv");
    let mut worst = 0_f64;
    let mut count = 0;
    for row in self::rows(text) {
        assert_eq!(row.len(), 6);
        if row[0] != variant as f64 {
            continue;
        }
        count += 1;
        let [angle, rate, class] = [row[2], row[3], row[4]];
        // The C++ template damps both classes at 0.01.
        let gap = (class - row[5]).abs() / class.abs().max(1.);
        assert_eq!(
            gap > TOLERANCE,
            index == 1 && rate != 0.,
            "template gap {gap}"
        );
        let (id, other, axis) = springs[row[1] as usize];
        let body = world.body_mut(other).unwrap();
        body.orientation = Quat::from_axis_angle(axis, angle);
        body.angular_velocity = rate * axis;
        let spring = *world.torsion(id).unwrap();
        let torque = spring.loads(world.bodies()).unwrap()[1].2.dot(axis);
        let err = (torque - class).abs() / class.abs().max(1.);
        worst = worst.max(err);
        assert!(
            err < TOLERANCE,
            "spring {} at {angle} rad, {rate} rad/s: {torque} against {class}",
            row[1]
        );
        let body = world.body_mut(other).unwrap();
        body.orientation = Quat::IDENTITY;
        body.angular_velocity = Vec3::ZERO;
    }
    assert_eq!(count, 48);
    eprintln!("48 SAE torques, largest relative error {worst:e}");
}
