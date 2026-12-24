//! ChGenericWheeledSuspension and GenericWheeledSuspension with a real steering and subchassis: the HMMWV and UAZBUS
//! replicas and tests/generic-suspension.json, which uses every definition (bushings, an unmirrored body, named sides,
//! products of inertia, camber, toe and a spring on a balancer beam). Assembly, reports, shapes, violations and four load
//! phases against chrono_vehicle. Row layout: see src/tests/rust/generic-suspension.sh.
#[path = "common/assembly.rs"]
#[allow(dead_code, unused_imports)]
mod assembly;
use chrono_rs::{
    axle::{Getter, LinkShape, VisualLink},
    chassis::Chassis,
    coupled::Couplings,
    joints::{Joint, Solver},
    math::{Frame, Quat, Vec3},
    physics::{Body, System},
    shaft::checkpoint::Train,
    steering::{PitmanSpec, RotarySpec},
    wheeled::{Axle, BalancerSpec, SuspensionSpec},
};

// Tolerances, declared before the comparison, as in suspension_queries.rs: closed form at assembly. After the load phases
// the largest errors, native and Wasm, are 4.8e-8 m, 1.3e-7 rad, 6.9e-6 m/s, 3.4e-2 N, 5.7e-7 kg·m² and 2.7e-4 N·m (rotational
// springs of up to 1e5 N·m/rad): the bounds are about five times the measured errors, three times for the force.
const ASSEMBLY: f64 = 1e-9;
const ASSEMBLY_FORCE: f64 = 1e-6;
const POSITION: f64 = 3e-7;
const VELOCITY: f64 = 5e-5;
const FORCE: f64 = 0.1;
const TORQUE: f64 = 1.5e-3;
const INERTIA: f64 = 2e-5;
const LOADS: [f64; 4] = [0., 2000., -1000., 3500.];
const LOCATION: Vec3 = Vec3 {
    x: 1.3,
    y: 0.,
    z: 0.05,
};
/// Suspension and steering of each case.
const CASES: [[&str; 2]; 3] = [
    [
        "hmmwv/suspension/HMMWV_DoubleWishboneFront_replica.json",
        "hmmwv/steering/HMMWV_PitmanArm.json",
    ],
    [
        "uaz/suspension/UAZBUS_FrontSAELeafspringAxle_replica.json",
        "uaz/steering/UAZBUS_RotaryArm.json",
    ],
    [
        "generic-suspension.json",
        "hmmwv/steering/HMMWV_PitmanArm.json",
    ],
];

fn data(path: &str) -> String {
    let folder = if path.contains('/') {
        "../data/vehicle"
    } else {
        "tests"
    };
    let file = format!("{}/{folder}/{path}", env!("CARGO_MANIFEST_DIR"));
    std::fs::read_to_string(&file).unwrap_or_else(|e| panic!("{file}: {e}"))
}

fn balancer() -> BalancerSpec {
    let text = data("mtv/chassis/MTV_Balancer.json");
    let old = "\"Pin Direction\":  [0, 1, 0]";
    assert!(text.contains(old));
    let pins = r#""Pin Direction": [1, 4, 0.5], "Bushing Data": { "Stiffness Linear": 7e6, "Stiffness Rotational": 1e5, "Damping Linear": 3e3, "Damping Rotational": 1e2, "DOF": { "Stiffness Linear": 0, "Stiffness Rotational": 500, "Damping Linear": 0, "Damping Rotational": 20 } }"#;
    BalancerSpec::from_json(&text.replace(old, pins)).unwrap()
}

struct Stand {
    world: System,
    train: Train,
    links: Couplings,
    spec: SuspensionSpec,
    axle: Axle,
    chassis: Frame,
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
    let mount = Frame::new(Vec3::new(1.5, 0.1, 0.1), Quat::IDENTITY);
    let steering = data(CASES[case][1]);
    let link = if case == 1 {
        let s = RotarySpec::from_json(&steering).unwrap();
        s.install(&mut world, chassis, mount).unwrap().link
    } else {
        let s = PitmanSpec::from_json(&steering).unwrap();
        s.install(&mut world, chassis, mount).unwrap().link
    };
    let beams = (case == 2).then(|| {
        let chassis = Chassis {
            body: chassis,
            reference: Frame::IDENTITY,
            driver: None,
            front: None,
            rear: Vec3::ZERO,
        };
        let location = Vec3::new(1.3, 0., 0.4);
        let placed = balancer().install_with(&mut world, chassis, location, true);
        placed.unwrap().beams
    });
    let spec = SuspensionSpec::from_json(&data(CASES[case][0])).unwrap();
    let SuspensionSpec::Generic(generic) = &spec else {
        panic!("not a generic suspension")
    };
    assert_eq!(generic.requires_subchassis(), case == 2);
    let axle = generic
        .install_on(
            (&mut world, &mut train, &mut links),
            chassis,
            LOCATION,
            [4., -6.],
            Some(link),
            beams,
        )
        .unwrap();
    Stand {
        world,
        train,
        links,
        axle: Axle::Generic(Box::new(axle)),
        spec,
        chassis: Frame::new(position, orientation),
    }
}

fn rows(case: usize, kind: &str) -> Vec<Vec<&'static str>> {
    include_str!("generic-suspension.csv")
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

/// The side of the port: 0 left, 1 right, 2 unmirrored.
fn side(text: &str) -> usize {
    match text {
        "-1" => 2,
        s => s.parse().unwrap(),
    }
}

fn check(largest: &mut f64, error: f64, bound: f64, label: &str) {
    assert!(error <= bound, "{label}: {error:e} above {bound:e}");
    *largest = largest.max(error);
}

#[test]
fn assembly_matches_chrono() {
    let mut largest = 0.;
    for (case, [file, _]) in CASES.iter().enumerate() {
        let s = stand(case);
        let Axle::Generic(a) = &s.axle else {
            unreachable!()
        };
        let head = &rows(case, "0")[0];
        assert_eq!(s.axle.template().name(), head[2]);
        assert_eq!(
            [s.axle.is_steerable(), s.axle.is_independent()],
            [head[3] == "1", head[4] == "1"]
        );
        let v = numbers(&head[5..]);
        check(
            &mut largest,
            (s.axle.mass(&s.world).unwrap() - v[0]).abs(),
            ASSEMBLY,
            "GetMass",
        );
        check(
            &mut largest,
            (s.axle.track() - v[1]).abs(),
            ASSEMBLY,
            "GetTrack",
        );
        let getter = |name: &str| s.spec.getter(name).unwrap();
        for (name, value) in [
            ("getSpindleMass", v[2]),
            ("getSpindleRadius", v[6]),
            ("getSpindleWidth", v[7]),
            ("getAxleInertia", v[11]),
            ("getCamberAngle", v[12]),
            ("getToeAngle", v[13]),
        ] {
            assert_eq!(getter(name), Getter::Number(value), "{file} {name}");
        }
        assert_eq!(getter("getSpindleInertia"), Getter::Vector(point(&v[8..])));
        let SuspensionSpec::Generic(generic) = &s.spec else {
            unreachable!()
        };
        // getSpindlePos.
        assert_eq!(generic.spindle.com, point(&v[3..]));

        let bodies = rows(case, "1");
        assert_eq!(bodies.len(), 2 + a.bodies.len());
        for row in bodies {
            let (name, at) = (row[2], side(row[3]));
            let id = if name == "spindle" {
                a.spindles[at]
            } else {
                let i = a.body_names.iter().position(|(n, s)| n == name && *s == at);
                a.bodies[i.unwrap()]
            };
            let b = s.world.body(id).unwrap();
            let e = numbers(&row[4..]);
            check(&mut largest, (b.mass() - e[0]).abs(), ASSEMBLY, name);
            check(
                &mut largest,
                (b.position - point(&e[1..])).norm(),
                ASSEMBLY,
                name,
            );
            let total = chrono_rs::composite::aggregate(std::slice::from_ref(b)).unwrap();
            let t = total.inertia;
            let ours = [t[0][0], t[1][1], t[2][2], t[0][1], t[0][2], t[1][2]];
            for (x, y) in ours.iter().zip(&e[4..]) {
                check(&mut largest, (x - y).abs(), ASSEMBLY, name);
            }
        }
        // PopulateComponentList: the spindles, their hinges and shafts and every definition.
        let ours = [
            2 + a.bodies.len(),
            a.shafts.len(),
            2 + a.joints.len() + a.distances.len(),
            a.bushings.len(),
            a.springs.len(),
            a.torsions.len(),
        ];
        assert_eq!(
            ours.map(|n| n as f64)[..],
            numbers(&rows(case, "13")[0][2..]),
            "{file}"
        );
        for (id, (name, _)) in a.bushings.iter().zip(&a.bushing_names) {
            assert!(s.world.bushing(*id).is_some() && !name.is_empty());
        }
        for row in rows(case, "6") {
            let id = s.axle.antiroll_supports().unwrap()[side(row[2])];
            let p = s.world.body(id).unwrap().position;
            check(
                &mut largest,
                (p - point(&numbers(&row[3..]))).norm(),
                ASSEMBLY,
                "GetAntirollBody",
            );
        }
    }
    eprintln!("largest error at assembly {largest:.2e}");
}

fn compare_step(case: usize, step: usize, s: &Stand, largest: &mut [f64; 6]) {
    let label = format!("{} step {step}", CASES[case][0]);
    let [tol, tol_force, tol_torque, tol_velocity] = if step == 0 {
        [ASSEMBLY, ASSEMBLY_FORCE, ASSEMBLY_FORCE, ASSEMBLY]
    } else {
        [POSITION, FORCE, TORQUE, VELOCITY]
    };
    let at = |kind| {
        rows(case, kind)
            .into_iter()
            .filter(|r| r[2] == step.to_string())
            .collect::<Vec<_>>()
    };
    for row in at("2") {
        let e = numbers(&row[3..]);
        let p = s
            .axle
            .inertia_properties(&s.world, s.chassis, LOCATION)
            .unwrap();
        check(&mut largest[0], (p.com - point(&e)).norm(), tol, &label);
        for (x, y) in p.inertia.iter().flatten().zip(&e[3..]) {
            check(
                &mut largest[1],
                (x - y).abs(),
                if step == 0 { ASSEMBLY } else { INERTIA },
                &label,
            );
        }
    }
    let (forces, torques) = (at("3"), at("4"));
    for k in 0..3 {
        let ours = s.axle.report_suspension_force(&s.world, k).unwrap();
        assert_eq!(
            ours.len(),
            forces.iter().filter(|r| side(r[4]) == k).count()
        );
        for row in forces.iter().filter(|r| side(r[4]) == k) {
            let f = ours.iter().find(|f| f.name == row[3]).unwrap();
            let e = numbers(&row[5..]);
            check(&mut largest[2], (f.force - e[0]).abs(), tol_force, &label);
            check(&mut largest[0], (f.length - e[1]).abs(), tol, &label);
            check(
                &mut largest[3],
                (f.velocity - e[2]).abs(),
                tol_velocity,
                &label,
            );
        }
        let ours = s.axle.report_suspension_torque(&s.world, k).unwrap();
        assert_eq!(
            ours.len(),
            torques.iter().filter(|r| side(r[4]) == k).count()
        );
        for row in torques.iter().filter(|r| side(r[4]) == k) {
            let f = ours.iter().find(|f| f.name == row[3]).unwrap();
            let e = numbers(&row[5..]);
            let label = format!("{label} {}", row[3]);
            check(&mut largest[4], (f.torque - e[0]).abs(), tol_torque, &label);
            check(&mut largest[5], (f.angle - e[1]).abs(), tol, &label);
            check(
                &mut largest[3],
                (f.velocity - e[2]).abs(),
                tol_velocity,
                &label,
            );
        }
    }
    for row in at("5") {
        let b = s.world.body(s.axle.spindles()[side(row[3])]).unwrap();
        let e = numbers(&row[4..]);
        let q = b.orientation;
        let dot = q.w * e[3] + q.x * e[4] + q.y * e[5] + q.z * e[6];
        check(
            &mut largest[0],
            (b.position - point(&e)).norm(),
            tol,
            &label,
        );
        check(&mut largest[0], 1. - dot.abs(), tol, &label);
        check(
            &mut largest[3],
            (b.velocity - point(&e[7..])).norm(),
            tol_velocity,
            &label,
        );
        // The free spin of the wheels in rad/s.
        check(
            &mut largest[3],
            (b.angular_velocity - point(&e[10..])).norm(),
            tol_velocity,
            &label,
        );
    }
}

#[test]
fn load_phases_match_chrono() {
    let mut largest = [0.; 6];
    for case in 0..CASES.len() {
        let mut s = stand(case);
        compare_step(case, 0, &s, &mut largest);
        let mut step = 0;
        for load in LOADS {
            for _ in 0..40 {
                for id in s.axle.spindles() {
                    s.world
                        .body_mut(id)
                        .unwrap()
                        .apply_force(Vec3::new(0., 0., load));
                }
                s.links.step(&mut s.world, &mut s.train, 1e-3).unwrap();
                step += 1;
            }
            compare_step(case, step, &s, &mut largest);
        }
    }
    let [length, inertia, force, velocity, torque, angle] = largest;
    eprintln!("largest errors: length {length:.2e}, inertia {inertia:.2e}, force {force:.2e}, velocity {velocity:.2e}, torque {torque:.2e}, angle {angle:.2e}");
}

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

#[test]
fn violations_match_chrono() {
    let (mut largest, mut count) = (0., 0);
    for case in 0..CASES.len() {
        let mut s = stand(case);
        displace(&mut s.world);
        for k in 0..2 {
            let ours = s.axle.constraint_violations(&s.world, k).unwrap();
            let expected: Vec<_> = rows(case, "12")
                .into_iter()
                .filter(|r| side(r[2]) == k)
                .collect();
            // The C++ logs an unmirrored joint on neither side; the port gives it on both.
            let Axle::Generic(a) = &s.axle else {
                unreachable!()
            };
            let shared = a.joint_names.iter().chain(&a.distance_names);
            let shared = shared.filter(|(_, s)| *s == 2).count();
            assert_eq!(ours.len(), expected.len() + shared);
            for row in expected {
                let v = ours.iter().find(|v| v.name == row[3]).unwrap().violation;
                let e = numbers(&row[5..]);
                let split = match row[4] {
                    "distance" => 1,
                    // ChLinkLockCylindrical and ChLinkLockPrismatic free the third position.
                    "Prismatic" | "Cylindrical" => 2,
                    _ => 3,
                };
                check(
                    &mut largest,
                    (v.position - norm(&e[..split])).abs(),
                    ASSEMBLY,
                    row[3],
                );
                check(
                    &mut largest,
                    (v.rotation - norm(&e[split..])).abs(),
                    ASSEMBLY,
                    row[3],
                );
                count += 1;
            }
        }
    }
    assert_eq!(count, 38);
    eprintln!("{count} violations, largest error {largest:.2e}");
}

fn same_ends(a: [Vec3; 2], b: [Vec3; 2]) -> f64 {
    let gap = |i: usize, j: usize| (a[0] - b[i]).norm().max((a[1] - b[j]).norm());
    gap(0, 1).min(gap(1, 0))
}

#[test]
fn shapes_match_chrono() {
    let mut count = 0;
    for (case, [file, _]) in CASES.iter().enumerate() {
        let s = stand(case);
        let world = &s.world;
        let frame = s.chassis * Frame::new(LOCATION, Quat::IDENTITY);
        let shapes = |primitives| {
            s.spec
                .visual_shapes(world, &s.axle, frame, primitives, false)
                .unwrap()
        };
        let drawn = shapes(true);
        let at = |id: usize, p| world.body(id).unwrap().point_to_world(p);
        let mut cylinders = drawn.cylinders.clone();
        for row in rows(case, "7") {
            let v = numbers(&row[2..]);
            let i = cylinders.iter().position(|c| {
                (world.body(c.body).unwrap().position - point(&v)).norm() <= ASSEMBLY
                    && same_ends(
                        c.ends.map(|p| at(c.body, p)),
                        [point(&v[3..]), point(&v[6..])],
                    ) <= ASSEMBLY
                    && c.radius == v[9]
            });
            cylinders.swap_remove(i.unwrap_or_else(|| panic!("{file}: no cylinder {row:?}")));
            count += 1;
        }
        assert!(cylinders.is_empty(), "{file}: extra {cylinders:?}");
        let spheres = rows(case, "8");
        assert_eq!(spheres.len(), drawn.spheres.len());
        for (row, c) in spheres.iter().zip(&drawn.spheres) {
            let v = numbers(&row[2..]);
            assert!((at(c.body, c.center) - point(&v[3..])).norm() <= ASSEMBLY && c.radius == v[6]);
            count += 1;
        }
        let mut boxes = drawn.boxes.clone();
        for row in rows(case, "9") {
            let v = numbers(&row[2..]);
            let i = boxes.iter().position(|b| {
                let q = world.body(b.body).unwrap().orientation * b.frame.rotation;
                let dot = q.w * v[6] + q.x * v[7] + q.y * v[8] + q.z * v[9];
                (at(b.body, b.frame.position) - point(&v[3..])).norm() <= ASSEMBLY
                    && (dot.abs() - 1.).abs() <= ASSEMBLY
                    && b.size == point(&v[10..])
            });
            boxes.swap_remove(i.unwrap_or_else(|| panic!("{file}: no box {row:?}")));
            count += 1;
        }
        assert!(boxes.is_empty());
        let mut links: Vec<([Vec3; 2], LinkShape)> = drawn
            .links
            .iter()
            .map(|link| match *link {
                VisualLink::Tsda(id, shape) => {
                    let t = world.spring(id).unwrap();
                    ([at(t.a, t.local_a), at(t.b, t.local_b)], shape)
                }
                VisualLink::Distance(id, shape) => {
                    let Joint::DistanceAt {
                        a,
                        b,
                        local_a,
                        local_b,
                        ..
                    } = world.joints[id]
                    else {
                        panic!("not a rod")
                    };
                    ([at(a, local_a), at(b, local_b)], shape)
                }
            })
            .collect();
        for row in rows(case, "10") {
            let v = numbers(&row[3..]);
            let shape = if row[2] == "1" {
                LinkShape::Segment
            } else {
                LinkShape::Spring {
                    radius: v[6],
                    resolution: v[7] as usize,
                    turns: v[8],
                }
            };
            let ends = [point(&v), point(&v[3..])];
            let i = links
                .iter()
                .position(|(e, s)| *s == shape && same_ends(*e, ends) <= ASSEMBLY)
                .unwrap_or_else(|| panic!("{file}: no link shape {row:?}"));
            links.swap_remove(i);
            count += 1;
        }
        assert!(links.is_empty(), "{file}: extra {links:?}");
        assert_eq!(shapes(false), Default::default());
        assert_eq!(rows(case, "11")[0][2], "0");
    }
    assert_eq!(count, 65);
}

#[test]
fn bad_definitions_are_refused() {
    let text = data(CASES[2][0]);
    assert!(SuspensionSpec::from_json(&text).is_some());
    for (old, new) in [
        ("\"Type\": \"Lock\"", "\"Type\": \"Prismatic\""),
        ("\"Type\": \"SPHERE\"", "\"Type\": \"CONE\""),
        ("\"Radius\": 0.04", "\"Radius\": -0.04"),
        ("\"Type\": \"SPRING\"", "\"Type\": \"COIL\""),
        (
            "\"Stiffness Rotational\": 500",
            "\"Stiffness Rotational\": -500",
        ),
        ("\"Left\"", "\"Middle\""),
        (
            "\"Attachment Body\": \"Upright\"",
            "\"Attachment Body\": \"Subchassis\"",
        ),
    ] {
        assert!(text.contains(old), "{old}");
        assert!(
            SuspensionSpec::from_json(&text.replace(old, new)).is_none(),
            "{new}"
        );
    }
    // The spring needs the beams of a subchassis.
    let mut s = stand(2);
    let before = s.world.bodies().len();
    let SuspensionSpec::Generic(spec) = &s.spec else {
        unreachable!()
    };
    let link = Some(1);
    assert!(spec
        .install(
            &mut s.world,
            &mut s.train,
            &mut s.links,
            0,
            LOCATION,
            [0.; 2],
            link
        )
        .is_none());
    let systems = (&mut s.world, &mut s.train, &mut s.links);
    assert!(spec
        .install_on(systems, 0, LOCATION, [0.; 2], link, Some([3, 999]))
        .is_none());
    assert_eq!(s.world.bodies().len(), before);
    assert!(s.axle.report_suspension_torque(&s.world, 3).is_none());
}
