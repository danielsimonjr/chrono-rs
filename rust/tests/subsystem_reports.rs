//! PopulateComponentList, LogConstraintViolations, GetMass, GetCOMFrame, GetInertia, GetTransform, AddVisualizationAssets
//! and RemoveVisualizationAssets of the steerings, the anti-roll bar, the balancer and the wheel brakes of chrono_vehicle,
//! and the swing of a balancer on compliant pins. Row layout: see src/tests/rust/subsystem-reports.sh.
#[path = "common/assembly.rs"]
#[allow(dead_code, unused_imports)]
mod assembly;
use chrono_rs::{
    antiroll::{AntirollBar, AntirollBarSpec},
    axle::{LinkShape, PartInertia, VisualLink},
    brake::{BrakeSpec, ShaftBrake, SimpleBrakeSpec},
    chassis::Chassis,
    coupled::Couplings,
    joints::{Joint, Solver},
    math::{Frame, Quat, Vec3},
    physics::{Body, System},
    shaft::checkpoint::Train,
    steering::{
        set_steering, ColumnSpec, PitmanArm, PitmanColumn, PitmanSpec, Rack, RackSpec, RotaryArm,
        RotarySpec, Subsystem,
    },
    vehicle_models,
    wheeled::{Balancer, BalancerSpec, SuspensionSpec},
};

// Tolerances, declared before the comparison: closed form from the hardpoints (lengths in m, inertia in kg·m² of parts of
// up to 100 kg). The swing runs 60 steps of 1 ms with another solver, as the load phases of suspension_queries.rs.
const TOLERANCE: f64 = 1e-9;
const SWING: [f64; 2] = [1e-7, 1e-5];

/// The case order of subsystem-reports.sh.
const CASES: [&str; 14] = [
    "generic/steering/RackPinion.json",
    "hmmwv/steering/HMMWV_RackPinion.json",
    "generic/steering/PitmanArm.json",
    "hmmwv/steering/HMMWV_PitmanArm.json",
    "variant:pitman-frame",
    "MAN/steering/MAN_5t_RotaryArm.json",
    "variant:rotary-frame",
    "model:hmmwv-rigid",
    "model:hmmwv-compliant",
    "generic/antirollbar/AntirollBarRSD.json",
    "mtv/chassis/MTV_Balancer.json",
    "variant:balancer-bushing",
    "generic/brake/BrakeShafts.json",
    "generic/brake/BrakeSimple.json",
];

fn data(path: &str) -> String {
    let replace = |source, old: &str, new| {
        let text = data(source);
        assert!(text.contains(old));
        text.replace(old, new)
    };
    match path {
        "variant:pitman-frame" => replace(
            "generic/steering/PitmanArm.json",
            "\"Steering Link\":",
            "\"Vehicle-Frame Inertia\": true, \"Steering Link\":",
        ),
        "variant:rotary-frame" => replace(
            "MAN/steering/MAN_5t_RotaryArm.json",
            "\"Pitman Arm\":",
            "\"Vehicle-Frame Inertia\": true, \"Pitman Arm\":",
        ),
        "variant:balancer-bushing" => replace(
            "mtv/chassis/MTV_Balancer.json",
            "\"Pin Direction\":  [0, 1, 0]",
            r#""Pin Direction": [1, 4, 0.5], "Bushing Data": { "Stiffness Linear": 7e6, "Stiffness Rotational": 1e5, "Damping Linear": 3e3, "Damping Rotational": 1e2, "DOF": { "Stiffness Linear": 0, "Stiffness Rotational": 500, "Damping Linear": 0, "Damping Rotational": 20 } }"#,
        ),
        "model:hmmwv-rigid" | "model:hmmwv-compliant" => {
            vehicle_models::json("HMMWV_PitmanArmShafts").unwrap()
        }
        _ => {
            let file = format!("{}/../data/vehicle/{path}", env!("CARGO_MANIFEST_DIR"));
            std::fs::read_to_string(&file).unwrap_or_else(|e| panic!("{file}: {e}"))
        }
    }
}

enum Part {
    Rack(RackSpec, Rack),
    Pitman(PitmanSpec, PitmanArm),
    Column(PitmanSpec, PitmanColumn),
    Rotary(RotarySpec, RotaryArm),
    Antiroll(AntirollBarSpec, AntirollBar),
    Balancer(BalancerSpec, Balancer),
    BrakeShafts(ShaftBrake),
    BrakeSimple(usize),
}

impl Part {
    fn subsystem(&self) -> Subsystem<'_> {
        match self {
            Self::Rack(s, a) => Subsystem::Rack(s, a),
            Self::Pitman(s, a) => Subsystem::Pitman(s, a),
            Self::Column(s, a) => Subsystem::Column(s, a),
            Self::Rotary(s, a) => Subsystem::Rotary(s, a),
            Self::Antiroll(s, a) => Subsystem::Antiroll(s, a),
            Self::Balancer(s, a) => Subsystem::Balancer(s, a),
            Self::BrakeShafts(a) => Subsystem::BrakeShafts(a),
            Self::BrakeSimple(id) => Subsystem::BrakeSimple(*id),
        }
    }
}

struct Stand {
    world: System,
    train: Train,
    links: Couplings,
    part: Part,
    chassis: Frame,
    mount: Frame,
}

fn stand(case: usize) -> Stand {
    let (position, orientation) = assembly::pose();
    let mut world = System::new(Vec3::new(0., 0., -9.81));
    world.joint_solver = Solver::BarzilaiBorwein;
    let mut body = Body::new(2000., position).unwrap();
    body.orientation = orientation;
    body.fixed = true;
    let chassis = world.add_body(body);
    let (mut train, mut links) = (Train::default(), Couplings::default());
    let text = data(CASES[case]);
    let location = Vec3::new(1.3, 0., 0.05);
    let mut mount = Frame::new(location, Quat::IDENTITY);
    if case < 9 {
        mount = Frame::new(
            Vec3::new(0.9, 0.1, -0.05),
            Quat::from_axis_angle(Vec3::Z, 0.2),
        );
    }
    let axle = |world: &mut System, train: &mut Train, links: &mut Couplings| {
        SuspensionSpec::from_json(&data("generic/suspension/DoubleWishbone.json"))
            .unwrap()
            .install(world, train, links, chassis, location, [0.; 2], None)
            .unwrap()
    };
    let part = match case {
        0 | 1 => {
            let s = RackSpec::from_json(&text).unwrap();
            Part::Rack(s, s.install(&mut world, chassis, mount).unwrap())
        }
        2..=4 => {
            let s = PitmanSpec::from_json(&text).unwrap();
            Part::Pitman(s, s.install(&mut world, chassis, mount).unwrap())
        }
        5 | 6 => {
            let s = RotarySpec::from_json(&text).unwrap();
            Part::Rotary(s, s.install(&mut world, chassis, mount).unwrap())
        }
        7 | 8 => {
            let s = PitmanSpec::from_json(&text).unwrap();
            let column = ColumnSpec {
                ratio: 26.,
                inertia: 0.05,
                stiffness: (case == 8).then_some(1000.),
            };
            let systems = (&mut world, &mut train, &mut links);
            Part::Column(s, column.install(&s, systems, chassis, mount).unwrap())
        }
        9 => {
            let s = AntirollBarSpec::from_json(&text).unwrap();
            let supports = axle(&mut world, &mut train, &mut links)
                .antiroll_supports()
                .unwrap();
            Part::Antiroll(
                s,
                s.install(&mut world, chassis, supports, location).unwrap(),
            )
        }
        10 | 11 => {
            let s = BalancerSpec::from_json(&text).unwrap();
            let chassis = Chassis {
                body: chassis,
                reference: Frame::IDENTITY,
                driver: None,
                front: None,
                rear: Vec3::ZERO,
            };
            Part::Balancer(
                s,
                s.install_with(&mut world, chassis, location, true).unwrap(),
            )
        }
        12 => {
            let shaft = axle(&mut world, &mut train, &mut links).shafts()[0];
            let brake = BrakeSpec::from_json(&text)
                .unwrap()
                .install(&world, &mut train, &mut links, chassis, shaft)
                .unwrap();
            Part::BrakeShafts(brake)
        }
        _ => {
            let hub = axle(&mut world, &mut train, &mut links).hubs()[0];
            let spec = SimpleBrakeSpec::from_json(&text).unwrap();
            Part::BrakeSimple(spec.install(&mut world, hub, false).unwrap())
        }
    };
    Stand {
        world,
        train,
        links,
        part,
        chassis: Frame::new(position, orientation),
        mount,
    }
}

fn rows(case: usize, kind: &str) -> Vec<Vec<&'static str>> {
    include_str!("subsystem-reports.csv")
        .lines()
        .map(|l| l.split(',').collect::<Vec<_>>())
        .filter(|r| r[0] == case.to_string() && r[1] == kind)
        .collect()
}

fn numbers(row: &[&str]) -> Vec<f64> {
    row.iter().map(|v| v.parse().unwrap()).collect()
}

fn point(v: &[f64]) -> Vec3 {
    Vec3::new(v[0], v[1], v[2])
}

fn norm(v: &[f64]) -> f64 {
    v.iter().map(|x| x * x).sum::<f64>().sqrt()
}

/// The displacement of the generator: a function of the center and mass of each free body.
fn displace(world: &mut System) {
    for id in 0..world.bodies().len() {
        let body = world.body_mut(id).unwrap();
        if body.fixed {
            continue;
        }
        let p = body.position;
        let a = 37. * p.x + 11. * p.y + 5. * p.z + body.mass();
        let turn = 1e-2 * Vec3::new(a.cos(), (2. * a + 1.).cos(), (3. * a + 2.).cos());
        body.position = p + 1e-3 * Vec3::new(a.sin(), (2. * a + 1.).sin(), (3. * a + 2.).sin());
        body.orientation = Quat::from_axis_angle(turn, turn.norm()) * body.orientation;
    }
}

fn inertia_error(p: &PartInertia, row: &[&str]) -> f64 {
    let e = numbers(&row[3..]);
    let mut worst = (p.mass - e[0])
        .abs()
        .max((p.com - point(&e[1..])).norm())
        .max((p.transform.position - point(&e[13..])).norm());
    for (k, v) in p.inertia.iter().flatten().enumerate() {
        worst = worst.max((v - e[4 + k]).abs());
    }
    let q = p.transform.rotation;
    for (a, b) in [q.w, q.x, q.y, q.z].iter().zip(&e[16..20]) {
        worst = worst.max((a - b).abs());
    }
    worst
}

#[test]
fn component_lists_match_chrono() {
    for (case, name) in CASES.iter().enumerate() {
        let s = stand(case);
        let c = s.part.subsystem().components();
        let ours = [&c.bodies, &c.shafts].map(Vec::len);
        let counts = [
            ours[0],
            ours[1],
            c.joints.len(),
            c.couples.len(),
            c.bushings.len(),
        ];
        assert_eq!(
            counts.map(|n| n as f64)[..],
            numbers(&rows(case, "0")[0][2..]),
            "{}",
            name
        );
        assert!(c.bodies.iter().all(|&id| s.world.body(id).is_some()));
        assert!(c.shafts.iter().all(|&id| id < s.train.shafts.len()));
        assert!(c.couples.iter().all(|&id| id < s.train.links.len()));
        assert!(c.joints.iter().all(|&(_, id)| id < s.world.joints.len()));
        assert!(c.bushings.iter().all(|&id| s.world.bushing(id).is_some()));
    }
}

#[test]
fn mass_properties_and_violations_match_chrono() {
    let (mut largest, mut logged) = ([0_f64; 2], 0);
    for (case, file) in CASES[..12].iter().enumerate() {
        let mut s = stand(case);
        for phase in 0..2 {
            if phase == 1 {
                displace(&mut s.world);
            }
            let part = s.part.subsystem();
            let properties = |quirks| {
                part.inertia_properties(&s.world, s.chassis, s.mount, quirks)
                    .unwrap()
            };
            let row = &rows(case, "1")[phase];
            let error = inertia_error(&properties(true), row);
            assert!(error <= TOLERANCE, "{} phase {phase}: {error:e}", file);
            largest[0] = largest[0].max(error);
            // The compiled rack and rotary arm keep the center and inertia of the installation.
            let moved = inertia_error(&properties(false), row);
            let fixed = phase == 1 && matches!(case, 0 | 1 | 5 | 6);
            assert_eq!(moved > TOLERANCE, fixed, "{}: {moved:e}", file);
        }
        let ours = s.part.subsystem().constraint_violations(&s.world).unwrap();
        for row in rows(case, "6") {
            let (name, c) = (row[2], numbers(&row[3..]));
            let v = ours.iter().find(|v| v.name == name).unwrap().violation;
            let split = match name {
                "Prismatic" => 2,
                "Universal" | "Revolute" | "Chassis revolute" | "Central revolute" => 3,
                _ => 1,
            };
            let errors = [
                v.position - norm(&c[..split]),
                v.rotation - norm(&c[split..]),
            ];
            assert!(
                errors.iter().all(|e| e.abs() <= TOLERANCE),
                "{} {name}: {v:?} against {c:?}",
                file
            );
            largest[1] = errors.iter().fold(largest[1], |m, e| m.max(e.abs()));
            logged += 1;
        }
    }
    assert_eq!(logged, 20);
    eprintln!(
        "mass properties {:.2e}, violations {:.2e}",
        largest[0], largest[1]
    );
}

fn same_ends(a: [Vec3; 2], b: [Vec3; 2]) -> f64 {
    let gap = |i: usize, j: usize| (a[0] - b[i]).norm().max((a[1] - b[j]).norm());
    gap(0, 1).min(gap(1, 0))
}

#[test]
fn shapes_match_chrono() {
    let (mut largest, mut count) = (0_f64, 0);
    for (case, name) in CASES.iter().enumerate() {
        let s = stand(case);
        let world = &s.world;
        let part = s.part.subsystem();
        let shapes = part.visual_shapes(world, s.chassis, s.mount, true).unwrap();
        let mut cylinders: Vec<_> = shapes
            .cylinders
            .iter()
            .map(|c| {
                let b = world.body(c.body).unwrap();
                (b.position, c.ends.map(|p| b.point_to_world(p)), c.radius)
            })
            .collect();
        for row in rows(case, "2") {
            let v = numbers(&row[2..]);
            let at = cylinders
                .iter()
                .position(|(p, ends, r)| {
                    (*p - point(&v)).norm() <= TOLERANCE
                        && same_ends(*ends, [point(&v[3..]), point(&v[6..])]) <= TOLERANCE
                        && (r - v[9]).abs() <= TOLERANCE
                })
                .unwrap_or_else(|| panic!("{}: no cylinder {row:?}", name));
            let (_, ends, _) = cylinders.swap_remove(at);
            largest = largest.max(same_ends(ends, [point(&v[3..]), point(&v[6..])]));
            count += 1;
        }
        assert!(cylinders.is_empty(), "{}: extra {cylinders:?}", name);
        let boxes = rows(case, "3");
        assert_eq!(boxes.len(), shapes.boxes.len());
        for (row, b) in boxes.iter().zip(&shapes.boxes) {
            let v = numbers(&row[2..]);
            let body = world.body(b.body).unwrap();
            let q = body.orientation;
            assert!((body.position - point(&v)).norm() <= TOLERANCE);
            let same = q.w * v[3] + q.x * v[4] + q.y * v[5] + q.z * v[6];
            assert!((same.abs() - 1.).abs() <= TOLERANCE);
            assert_eq!(b.size, point(&v[7..]));
            count += 1;
        }
        let segments = rows(case, "4");
        assert_eq!(segments.len(), shapes.links.len());
        for (row, link) in segments.iter().zip(&shapes.links) {
            let VisualLink::Distance(id, LinkShape::Segment) = *link else {
                panic!("not a segment")
            };
            let Joint::RevoluteSpherical {
                a,
                b,
                local_a,
                local_b,
                ..
            } = world.joints[id]
            else {
                panic!("not a revolute-spherical link")
            };
            let at = |id: usize, p| world.body(id).unwrap().point_to_world(p);
            let v = numbers(&row[2..]);
            assert!(
                same_ends(
                    [at(a, local_a), at(b, local_b)],
                    [point(&v), point(&v[3..])]
                ) <= TOLERANCE
            );
            count += 1;
        }
        // RemoveVisualizationAssets. ChAntirollBarRSD draws its arms in Initialize and never removes them.
        assert_eq!(
            part.visual_shapes(world, s.chassis, s.mount, false)
                .unwrap(),
            Default::default()
        );
        if case < 12 {
            assert_eq!(rows(case, "5")[0][2], if case == 9 { "6" } else { "0" });
        }
    }
    assert_eq!(count, 43);
    eprintln!("{count} shapes, largest error {largest:.2e} m");
}

#[test]
fn a_balancer_on_compliant_pins_swings_as_chrono() {
    let mut s = stand(11);
    let Part::Balancer(_, placed) = &s.part else {
        panic!("not a balancer")
    };
    let beams = placed.beams;
    for id in beams {
        s.world.body_mut(id).unwrap().angular_velocity = Vec3::new(0.4, 1.5, -0.3);
    }
    let mut largest = [0_f64; 2];
    let mut expected = rows(11, "7").into_iter();
    for step in 1..=60 {
        s.links.step(&mut s.world, &mut s.train, 1e-3).unwrap();
        for (side, &id) in beams.iter().enumerate().filter(|_| step % 10 == 0) {
            let v = numbers(&expected.next().unwrap()[2..]);
            assert_eq!([v[0], v[1]], [f64::from(step), side as f64]);
            let b = s.world.body(id).unwrap();
            let q = b.orientation;
            let turn: f64 = [q.w, q.x, q.y, q.z]
                .iter()
                .zip(&v[5..9])
                .map(|(a, e)| (a - e).abs())
                .fold(0., f64::max);
            let errors = [
                (b.position - point(&v[2..])).norm().max(turn),
                (b.velocity - point(&v[9..]))
                    .norm()
                    .max((b.angular_velocity - point(&v[12..])).norm()),
            ];
            assert!(
                errors[0] <= SWING[0] && errors[1] <= SWING[1],
                "step {step} side {side}: {errors:?}"
            );
            for k in 0..2 {
                largest[k] = largest[k].max(errors[k]);
            }
        }
    }
    assert!(expected.next().is_none());
    eprintln!(
        "largest errors: pose {:.2e}, speed {:.2e}",
        largest[0], largest[1]
    );
}

/// The actuator holds a steered rack at its target, which is on the negative Y side of the mount for a positive input
/// (ChRackPinion::Synchronize), and reports the distance of a rack from there.
#[test]
fn a_steered_rack_has_the_violation_of_its_distance_from_the_target() {
    let mut s = stand(0);
    let Part::Rack(spec, rack) = s.part else {
        panic!("case 0 is a rack")
    };
    let axis = s.world.body(rack.link).unwrap().orientation.rotate(Vec3::Y);
    let start = s.world.body(rack.link).unwrap().position;
    assert!(set_steering(&mut s.world, rack.actuator, 0.5));
    let travel = 0.5 * spec.pinion_radius * spec.max_angle;
    for (offset, expected) in [(-travel, 0.), (-travel + 3e-3, 3e-3), (0., travel)] {
        s.world.body_mut(rack.link).unwrap().position = start + offset * axis;
        let rows = Subsystem::Rack(&spec, &rack).constraint_violations(&s.world);
        let rows = rows.unwrap();
        let actuator = rows.iter().find(|v| v.name == "Actuator").unwrap();
        assert!((actuator.violation.position - expected).abs() < 1e-14);
    }
}

#[test]
fn foreign_worlds_and_bad_frames_are_refused() {
    let empty = System::new(Vec3::ZERO);
    for case in 0..12 {
        let s = stand(case);
        let part = s.part.subsystem();
        let i = |w, f| part.inertia_properties(w, f, s.mount, false);
        assert!(i(&empty, s.chassis).is_none());
        assert!(i(
            &s.world,
            Frame::new(Vec3::new(f64::NAN, 0., 0.), Quat::IDENTITY)
        )
        .is_none());
        assert!(part
            .visual_shapes(&empty, s.chassis, s.mount, true)
            .is_none());
        if case != 11 {
            assert!(part.constraint_violations(&empty).is_none());
        }
    }
    let bushing = data(CASES[11]);
    for (old, new) in [
        ("\"Stiffness Linear\": 7e6", "\"Stiffness Linear\": -1"),
        ("\"Damping Rotational\": 1e2,", ""),
    ] {
        assert!(BalancerSpec::from_json(&bushing.replace(old, new)).is_none());
    }
    let rotary = data(CASES[6]);
    assert!(RotarySpec::from_json(&rotary.replace("Inertia\": true", "Inertia\": 1")).is_none());
}
