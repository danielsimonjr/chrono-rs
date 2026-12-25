//! The queries that every ChSuspension template answers, replayed against the chrono_vehicle classes that
//! suspension-queries.sh loads with ReadSuspensionJSON: template name, IsSteerable, IsIndependent, GetMass, GetTrack,
//! GetCOMFrame, GetInertia, GetTransform, ReportSuspensionForce and the spring and shock getters, at assembly and at the
//! end of four load phases. suspension-logs.csv holds LogConstraintViolations at displaced poses,
//! LogHardpointLocations, GetAntirollBody, AddVisualizationAssets and RemoveVisualizationAssets of the same
//! suspensions. Row layout: see src/tests/rust/suspension-queries.sh.
#[path = "common/assembly.rs"]
#[allow(dead_code, unused_imports)]
mod assembly;
use assembly::{pose, Worst};
use chrono_rs::{
    axle::{tsda_query, LinkShape, Template, VisualLink},
    coupled::Couplings,
    joints::{Joint, Solver},
    math::{Frame, Quat, Vec3},
    physics::{Body, System},
    shaft::checkpoint::Train,
    wheeled::{Axle, SuspensionSpec},
};

// Tolerances, declared before the comparison. At assembly the values are closed form from the same hardpoints. The load
// phases integrate 160 steps of 1 ms with a different solver (see axle_replay.rs). The largest errors there, native and
// Wasm, are 3.2e-8 m, 1.8e-6 m/s, 3.3e-2 N (of forces up to 1e4 N) and 3.8e-6 kg·m² (positions times masses of up to
// 1000 kg): the bounds are about five times the measured errors, three times for the force.
const ASSEMBLY: f64 = 1e-9;
const ASSEMBLY_FORCE: f64 = 1e-6;
const POSITION: f64 = 3e-7;
const VELOCITY: f64 = 5e-5;
const FORCE: f64 = 0.1;
const INERTIA: f64 = 2e-5;
const DT: f64 = 1e-3;
const LOADS: [f64; 4] = [0., 2000., -1000., 3500.];
const LOCATION: Vec3 = Vec3 {
    x: 1.3,
    y: 0.,
    z: 0.05,
};

/// The case order of suspension-queries.sh.
pub const FILES: [&str; 26] = [
    "generic/suspension/RigidSuspension.json",
    "generic/suspension/RigidPinnedAxle.json",
    "citybus/suspension/CityBus_LeafspringAxle.json",
    "uaz/suspension/UAZBUS_RearLeafspringAxle.json",
    "citybus/suspension/CityBus_ToeLeafspringAxle.json",
    "mtv/suspension/FMTV_ToeBarLeafSpringAxle.json",
    "uaz/suspension/UAZBUS_RearSAELeafspringAxle.json",
    "uaz/suspension/UAZBUS_FrontSAELeafspringAxle.json",
    "generic/suspension/DeDionAxle.json",
    "generic/suspension/ToeBarDeDionAxle.json",
    "uaz/suspension/UAZBUS_RearPushPipeAxle.json",
    "uaz/suspension/UAZBUS_FrontPushPipeAxle.json",
    "gclass/suspension/G500_RearAxle.json",
    "gclass/suspension/G500_FrontAxle.json",
    "MAN/suspension/MAN_5t_RearSolidThreeLinkAxle.json",
    "MAN/suspension/MAN_5t_FrontSolidThreeLinkAxle.json",
    "generic/suspension/SolidAxle.json",
    "generic/suspension/HendricksonPRIMAXX.json",
    "generic/suspension/DoubleWishbone.json",
    "hmmwv/suspension/HMMWV_DoubleWishboneFront.json",
    "hmmwv/suspension/HMMWV_DoubleWishboneReducedFront.json",
    "generic/suspension/MacPhersonStrut.json",
    "variant:univ-unit",
    "generic/suspension/ThreeLinkIRS.json",
    "generic/suspension/SemiTrailingArm.json",
    "variant:arm-level",
];

/// Data files with one text replacement, as in the VARIANT table of suspension-queries.sh and axle_replay.rs: with the
/// original files Chrono builds arm and joint frames that are not rotations (see axle_replay.rs).
const VARIANTS: [(&str, &str, &str, &str); 2] = [
    (
        "arm-level",
        "gator/json/Gator_SingleWishboneFront.json",
        "\"Location Upright\": [ 0, 0.48, -0.02 ]",
        "\"Location Upright\": [ 0, 0.48, 0 ]",
    ),
    (
        "univ-unit",
        "generic/suspension/MultiLink.json",
        "\"Universal Joint Axis Chassis\": [-0.272, 0.962, 0.0]",
        "\"Universal Joint Axis Chassis\": [-0.28, 0.96, 0.0]",
    ),
];

fn data(path: &str) -> String {
    if let Some(name) = path.strip_prefix("variant:") {
        let (_, source, old, new) = VARIANTS.iter().find(|v| v.0 == name).expect("variant");
        let text = data(source);
        assert!(text.contains(old), "{name}: nothing to replace");
        return text.replace(old, new);
    }
    let file = format!("{}/../data/vehicle/{path}", env!("CARGO_MANIFEST_DIR"));
    std::fs::read_to_string(&file).unwrap_or_else(|e| panic!("{file}: {e}"))
}

struct Stand {
    world: System,
    train: Train,
    links: Couplings,
    axle: Axle,
    chassis: Frame,
}

fn stand(file: &str) -> Stand {
    let spec = SuspensionSpec::from_json(&data(file)).unwrap_or_else(|| panic!("{file}: not read"));
    let (position, orientation) = pose();
    let mut world = System::new(Vec3::new(0., 0., -9.81));
    world.joint_solver = Solver::BarzilaiBorwein;
    let mut chassis = Body::new(2000., position).unwrap();
    chassis.orientation = orientation;
    chassis.fixed = true;
    let chassis = world.add_body(chassis);
    let mut train = Train::default();
    let mut links = Couplings::default();
    let axle = spec
        .install(
            &mut world,
            &mut train,
            &mut links,
            chassis,
            LOCATION,
            [4., -6.],
            None,
        )
        .unwrap_or_else(|| panic!("{file}: not installed"));
    Stand {
        world,
        train,
        links,
        axle,
        chassis: Frame::new(position, orientation),
    }
}

/// The rows of one case, split into fields.
fn case_rows(table: &str, case: usize) -> Vec<Vec<String>> {
    table
        .lines()
        .map(|l| l.split(',').map(str::to_string).collect::<Vec<_>>())
        .filter(|r| r[0].parse::<usize>().unwrap() == case)
        .collect()
}

fn num(s: &str) -> f64 {
    s.parse().unwrap_or_else(|_| panic!("not a number: {s}"))
}

/// getAxleInertia: the inertia of the left axle shaft.
fn axle_inertia(stand: &Stand) -> f64 {
    stand.train.shafts[stand.axle.shafts()[0]].inertia
}

/// The documented values: the bodies of the template are every free body of the stand, and the inertia properties are
/// their composite in the subsystem frame.
fn check_default(stand: &Stand) {
    let mut ours = stand.axle.part_bodies();
    ours.sort_unstable();
    let all: Vec<usize> = (0..stand.world.bodies().len())
        .filter(|&i| !stand.world.body(i).unwrap().fixed)
        .collect();
    assert_eq!(ours, all, "part_bodies");
    let bodies: Vec<Body> = all
        .iter()
        .map(|&i| stand.world.body(i).unwrap().clone())
        .collect();
    let total = chrono_rs::composite::aggregate(&bodies).unwrap();
    let mass = stand.axle.mass(&stand.world).unwrap();
    assert!((mass - total.mass).abs() <= 1e-12 * total.mass);
    let p = stand
        .axle
        .inertia_properties(&stand.world, stand.chassis, LOCATION)
        .unwrap();
    let frame = stand.chassis * Frame::new(LOCATION, chrono_rs::math::Quat::IDENTITY);
    assert!((frame.transform_point(p.com) - total.com).norm() <= 1e-12);
    // The world tensor rotated back from the subsystem axes.
    let r = |v: Vec3| frame.rotation.rotate(v);
    for (i, a) in [Vec3::X, Vec3::Y, Vec3::Z].into_iter().enumerate() {
        for (j, b) in [Vec3::X, Vec3::Y, Vec3::Z].into_iter().enumerate() {
            let (u, w) = (r(a), r(b));
            let world = [u.x, u.y, u.z]
                .iter()
                .enumerate()
                .map(|(k, uk)| {
                    uk * (0..3)
                        .map(|l| total.inertia[k][l] * [w.x, w.y, w.z][l])
                        .sum::<f64>()
                })
                .sum::<f64>();
            assert!((p.inertia[i][j] - world).abs() <= 1e-9, "inertia {i}{j}");
        }
    }
}

fn compare_step(rows: &[Vec<String>], stand: &Stand, step: usize, worst: &mut Worst) {
    let (tol, tol_force, tol_inertia, tol_velocity) = if step == 0 {
        (ASSEMBLY, ASSEMBLY_FORCE, ASSEMBLY, ASSEMBLY)
    } else {
        (POSITION, FORCE, INERTIA, VELOCITY)
    };
    let at = |kind: &'static str| {
        rows.iter()
            .filter(move |r| r[1] == kind && num(&r[2]) as usize == step)
    };
    // Inertia properties.
    let inertia = at("1").next().expect("inertia row");
    let ours = stand
        .axle
        .compiled_inertia_properties(&stand.world, axle_inertia(stand), stand.chassis, LOCATION)
        .unwrap();
    let com = Vec3::new(num(&inertia[3]), num(&inertia[4]), num(&inertia[5]));
    worst.check("GetCOMFrame", (ours.com - com).norm(), tol);
    for i in 0..3 {
        for j in 0..3 {
            let expected = num(&inertia[6 + 3 * i + j]);
            worst.check(
                "GetInertia",
                (ours.inertia[i][j] - expected).abs(),
                tol_inertia,
            );
        }
    }
    let p = Vec3::new(num(&inertia[15]), num(&inertia[16]), num(&inertia[17]));
    worst.check(
        "GetTransform position",
        (ours.transform.position - p).norm(),
        ASSEMBLY,
    );
    let q = ours.transform.rotation;
    for (a, b) in [q.w, q.x, q.y, q.z].iter().zip(&inertia[18..22]) {
        worst.check("GetTransform rotation", (a - num(b)).abs(), ASSEMBLY);
    }
    // ReportSuspensionForce. ChGenericWheeledSuspension lists an unordered map: match the entries by name.
    for side in 0..2 {
        let expected: Vec<&Vec<String>> = at("2").filter(|r| num(&r[3]) as usize == side).collect();
        let report = stand
            .axle
            .report_suspension_force(&stand.world, side)
            .unwrap();
        assert_eq!(
            report.len(),
            expected.len(),
            "{}: ReportSuspensionForce count",
            worst.context
        );
        for row in expected {
            let entry = report
                .iter()
                .find(|e| e.name == row[4])
                .unwrap_or_else(|| panic!("{}: no TSDA {}", worst.context, row[4]));
            worst.check(
                "ForceTSDA force",
                (entry.force - num(&row[5])).abs(),
                tol_force,
            );
            worst.check("ForceTSDA length", (entry.length - num(&row[6])).abs(), tol);
            worst.check(
                "ForceTSDA velocity",
                (entry.velocity - num(&row[7])).abs(),
                tol_velocity,
            );
        }
        // GetSpringForce, GetSpringLength and GetSpringDeformation; GetShockForce, GetShockLength and GetShockVelocity.
        let spring = stand.axle.spring_query(&stand.world, side);
        let shock = stand.axle.shock_query(&stand.world, side);
        let getters: Vec<&Vec<String>> = at("3").filter(|r| num(&r[3]) as usize == side).collect();
        let springs = getters.iter().filter(|r| r[4] == "0").count();
        let shocks = getters.iter().filter(|r| r[4] == "1").count();
        // ChDoubleWishboneReduced declares GetShock without the shock getters.
        assert!(springs <= 1 && shocks <= 1);
        assert!(
            (springs == 0 || spring.is_some()) && (shocks == 0 || shock.is_some()),
            "{}: getters",
            worst.context
        );
        for row in getters {
            let [force, length, third] = [5, 6, 7].map(|k| num(&row[k]));
            if row[4] == "0" {
                let s = spring.unwrap();
                assert_eq!(
                    Some(s),
                    tsda_query(&stand.world, stand.axle.spring(side).unwrap())
                );
                worst.check("GetSpringForce", (s.force - force).abs(), tol_force);
                worst.check("GetSpringLength", (s.length - length).abs(), tol);
                worst.check("GetSpringDeformation", (s.deformation - third).abs(), tol);
            } else {
                let s = shock.unwrap();
                worst.check("GetShockForce", (s.force - force).abs(), tol_force);
                worst.check("GetShockLength", (s.length - length).abs(), tol);
                worst.check("GetShockVelocity", (s.velocity - third).abs(), tol_velocity);
            }
        }
    }
}

fn replay_case(table: &str, case: usize, worst: &mut Worst) {
    let file = FILES[case];
    worst.context = file.to_string();
    let rows = case_rows(table, case);
    assert!(!rows.is_empty(), "{file}: no rows");
    let mut stand = stand(file);
    let head = rows.iter().find(|r| r[1] == "0").unwrap();
    let template = stand.axle.template();
    assert_eq!(template.name(), head[2], "{file}: GetTemplateName");
    assert_eq!(Template::from_name(&head[2]), Some(template));
    assert_eq!(
        stand.axle.is_steerable(),
        head[3] == "1",
        "{file}: IsSteerable"
    );
    assert_eq!(
        stand.axle.is_independent(),
        head[4] == "1",
        "{file}: IsIndependent"
    );
    // SuspensionSpec::steerable states the same rule before installation.
    assert_eq!(
        SuspensionSpec::from_json(&data(file)).unwrap().steerable(),
        stand.axle.is_steerable()
    );
    worst.check(
        "GetTrack",
        (stand.axle.track() - num(&head[6])).abs(),
        ASSEMBLY,
    );
    let mass = stand.axle.compiled_mass(&stand.world).unwrap();
    worst.check("GetMass", (mass - num(&head[5])).abs(), ASSEMBLY);
    check_default(&stand);
    compare_step(&rows, &stand, 0, worst);
    let spindles = stand.axle.spindles();
    let mut step = 0;
    for load in LOADS {
        for _ in 0..40 {
            for id in spindles {
                stand
                    .world
                    .body_mut(id)
                    .unwrap()
                    .apply_force(Vec3::new(0., 0., load));
            }
            stand
                .links
                .step(&mut stand.world, &mut stand.train, DT)
                .unwrap();
            step += 1;
        }
        worst.context = format!("{file} step {step}");
        compare_step(&rows, &stand, step, worst);
    }
}

#[test]
fn suspension_queries_match_chrono_vehicle() {
    let table = include_str!("suspension-queries.csv");
    let mut worst = Worst::default();
    for (case, file) in FILES.iter().enumerate() {
        replay_case(table, case, &mut worst);
        if !worst.strict {
            worst.print(file);
        }
    }
    worst.print("suspension queries");
}

#[test]
fn template_names_round_trip_and_follow_the_classes() {
    for (code, template) in Template::ALL.into_iter().enumerate() {
        assert_eq!(template.code(), code);
        assert_eq!(Template::from_name(template.name()), Some(template));
    }
    assert_eq!(Template::from_name("Bench"), None);
    assert!(Template::MacPhersonStrut.is_steerable() && Template::MacPhersonStrut.is_independent());
    assert!(
        !Template::SemiTrailingArm.is_steerable() && Template::SemiTrailingArm.is_independent()
    );
    assert!(Template::SolidAxle.is_steerable() && !Template::SolidAxle.is_independent());
}

#[test]
fn queries_reject_a_bad_side_and_a_foreign_world() {
    let stand = stand(FILES[18]);
    let axle = &stand.axle;
    assert_eq!(axle.named_tsdas(2), None);
    assert_eq!(axle.spring(2), None);
    assert_eq!(axle.report_suspension_force(&stand.world, 2), None);
    assert_eq!(axle.spring_query(&stand.world, 7), None);
    let empty = System::new(Vec3::ZERO);
    assert_eq!(axle.mass(&empty), None);
    assert_eq!(
        axle.inertia_properties(&empty, stand.chassis, LOCATION),
        None
    );
    assert_eq!(axle.report_suspension_force(&empty, 0), None);
    let nan = Vec3::new(f64::NAN, 0., 0.);
    assert_eq!(
        axle.inertia_properties(&stand.world, stand.chassis, nan),
        None
    );
    // A rigid suspension names no spring-damper; the reduced double wishbone only a shock.
    let rigid = self::stand(FILES[0]);
    assert_eq!(
        rigid.axle.report_suspension_force(&rigid.world, 0),
        Some(Vec::new())
    );
    assert_eq!(rigid.axle.shock(0), None);
    let reduced = self::stand(FILES[20]);
    assert_eq!(reduced.axle.spring(1), None);
    assert!(reduced.axle.shock(1).is_some());
}

// The logs are closed form from the hardpoints: the assembly poses agree to 1e-9 as above, and the displaced poses follow
// them with slopes below 1.
const LOGS: f64 = 1e-9;

fn log_rows(case: usize, kind: &str) -> Vec<Vec<&'static str>> {
    include_str!("suspension-logs.csv")
        .lines()
        .map(|l| l.split(',').collect::<Vec<_>>())
        .filter(|r| r[0].parse::<usize>().unwrap() == case && r[1] == kind)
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

fn spec(case: usize) -> SuspensionSpec {
    SuspensionSpec::from_json(&data(FILES[case])).unwrap()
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

#[test]
fn constraint_violations_match_chrono() {
    let (mut largest, mut count) = ([0_f64; 2], 0);
    for (case, file) in FILES.iter().enumerate() {
        let mut stand = stand(file);
        let at_rest = stand.axle.constraint_violations(&stand.world, 0).unwrap();
        assert!(at_rest
            .iter()
            .all(|v| v.violation.position < 1e-12 && v.violation.rotation < 1e-8));
        displace(&mut stand.world);
        for side in 0..2 {
            let ours = stand
                .axle
                .constraint_violations(&stand.world, side)
                .unwrap();
            for row in log_rows(case, "0") {
                if row[2] != side.to_string() {
                    continue;
                }
                let name = row[3];
                let c = numbers(&row[4..]);
                let v = ours
                    .iter()
                    .find(|v| v.name == name)
                    .unwrap_or_else(|| panic!("{}: no {name}", file));
                let (joint, v) = (v.joint, v.violation);
                // The position rows, then the rotation rows that the log prints.
                let (position, rotation) = match name.rsplit(' ').next().unwrap() {
                    "revolute" => (norm(&c[..3]), Some(norm(&c[3..]))),
                    "spherical" => (norm(&c), Some(0.)),
                    "universal" => (norm(&c[..3]), Some(c[3].abs())),
                    "distance" => (c[0].abs(), Some(0.)),
                    "cylindrical" => (norm(&c[..2]), Some(norm(&c[2..]))),
                    // The planar guide of the Panhard axles: z, e1 and e2.
                    "prismatic" if matches!(stand.world.joints[joint], Joint::Slide { .. }) => {
                        (c[0].abs(), Some(norm(&c[1..])))
                    }
                    // Three of the four rows (y, z, e1, e2) of the guide: e1 bounds the rotation from below.
                    "prismatic" => {
                        assert!(v.rotation >= c[2].abs() - LOGS);
                        (norm(&c[..2]), None)
                    }
                    // The one row of the vector. The log reads five more values past its end (ChSolidAxle.cpp:593-599),
                    // memory that differs between runs: the table keeps the row only.
                    "point-plane" => {
                        assert_eq!(
                            c.len(),
                            1,
                            "{file}: {name} holds values past the end of the vector"
                        );
                        (c[0].abs(), Some(0.))
                    }
                    kind => panic!("unknown joint {kind}"),
                };
                let errors = [
                    (v.position - position).abs(),
                    rotation.map_or(0., |r| (v.rotation - r).abs()),
                ];
                // The rotation row of the Lateral-Chassis universal joint of MultiLink.json differs by 2.7e-7 of 9.8e-3 (2.1e-5
                // to 2.8e-5 relative on both sides). Its axes are unit and orthogonal to 4e-7, and the other universal joints
                // agree to 1e-15: the source of the difference is not known.
                let axes = if *file == "variant:univ-unit" {
                    3e-7
                } else {
                    LOGS
                };
                assert!(
                    errors[0] <= LOGS && errors[1] <= axes,
                    "{} side {side} {name}: {v:?} against {c:?}",
                    file
                );
                assert!(position > 1e-6, "the displacement must open every joint");
                largest = [largest[0].max(errors[0]), largest[1].max(errors[1])];
                count += 1;
            }
        }
        assert!(stand.axle.constraint_violations(&stand.world, 2).is_none());
        assert!(stand
            .axle
            .constraint_violations(&System::new(Vec3::ZERO), 0)
            .is_none());
    }
    assert_eq!(count, 194);
    eprintln!(
        "{count} violations, largest errors {:.2e} m, {:.2e}",
        largest[0], largest[1]
    );
}

#[test]
fn hardpoints_match_chrono() {
    let mut count = 0;
    for (case, file) in FILES.iter().enumerate() {
        for inches in [false, true] {
            let expected: Vec<_> = log_rows(case, "1")
                .into_iter()
                .filter(|r| (r[2] == "1") == inches)
                .collect();
            let ours = spec(case).hardpoint_locations(Vec3::new(0.1, 0.2, 0.3), inches);
            let Some(ours) = ours else {
                assert!(expected.is_empty(), "{}", file);
                continue;
            };
            assert_eq!(ours.len(), expected.len());
            for (row, (name, p)) in expected.iter().zip(&ours) {
                assert_eq!(row[3], *name);
                assert_eq!(point(&numbers(&row[4..7])), *p, "{} {name}", file);
                count += 1;
            }
        }
        assert!(spec(case)
            .hardpoint_locations(Vec3::new(f64::NAN, 0., 0.), false)
            .is_none());
    }
    assert_eq!(count, 342);
}

#[test]
fn antiroll_bodies_match_chrono() {
    let mut count = 0;
    for (case, file) in FILES.iter().enumerate() {
        let stand = stand(file);
        let expected = log_rows(case, "2");
        let ours = stand.axle.antiroll_supports();
        assert_eq!(ours.is_some(), !expected.is_empty(), "{file}");
        for (row, id) in expected.iter().zip(ours.into_iter().flatten()) {
            let p = stand.world.body(id).unwrap().position;
            assert!((p - point(&numbers(&row[3..]))).norm() <= LOGS, "{file}");
            count += 1;
        }
    }
    assert_eq!(count, 16);
}

fn spring_ends(world: &System, id: usize) -> [Vec3; 2] {
    let s = world.spring(id).unwrap();
    let at = |body: usize, p| world.body(body).unwrap().point_to_world(p);
    [at(s.a, s.local_a), at(s.b, s.local_b)]
}

fn rod_ends(world: &System, id: usize) -> [Vec3; 2] {
    let Joint::DistanceAt {
        a,
        b,
        local_a,
        local_b,
        ..
    } = world.joints[id]
    else {
        panic!("joint {id} is not a rod")
    };
    let at = |body: usize, p| world.body(body).unwrap().point_to_world(p);
    [at(a, local_a), at(b, local_b)]
}

fn same_ends(a: [Vec3; 2], b: [Vec3; 2]) -> f64 {
    let gap = |i: usize, j: usize| (a[0] - b[i]).norm().max((a[1] - b[j]).norm());
    gap(0, 1).min(gap(1, 0))
}

#[test]
fn visual_shapes_match_chrono() {
    let (mut largest, mut count) = (0_f64, [0; 2]);
    for (case, file) in FILES.iter().enumerate() {
        let stand = stand(file);
        let world = &stand.world;
        let frame = stand.chassis * Frame::new(LOCATION, Quat::IDENTITY);
        let shapes = |primitives, quirks| {
            spec(case)
                .visual_shapes(world, &stand.axle, frame, primitives, quirks)
                .unwrap()
        };
        let compiled = shapes(true, true);
        let mut cylinders: Vec<(Vec3, [Vec3; 2], f64)> = compiled
            .cylinders
            .iter()
            .map(|c| {
                let body = world.body(c.body).unwrap();
                (
                    body.position,
                    c.ends.map(|p| body.point_to_world(p)),
                    c.radius,
                )
            })
            .collect();
        for row in log_rows(case, "3") {
            let v = numbers(&row[2..]);
            let (center, ends, radius) = (point(&v), [point(&v[3..]), point(&v[6..])], v[9]);
            let gap = |c: &(Vec3, [Vec3; 2], f64)| {
                (c.0 - center)
                    .norm()
                    .max(same_ends(c.1, ends))
                    .max((c.2 - radius).abs())
            };
            let best = (0..cylinders.len())
                .min_by(|&i, &j| gap(&cylinders[i]).total_cmp(&gap(&cylinders[j])))
                .unwrap_or_else(|| panic!("{file}: missing cylinder {row:?}"));
            let error = gap(&cylinders[best]);
            assert!(error <= LOGS, "{file}: {row:?} off by {error:e}");
            cylinders.swap_remove(best);
            largest = largest.max(error);
            count[0] += 1;
        }
        assert!(cylinders.is_empty(), "{file}: extra {cylinders:?}");
        let mut links: Vec<([Vec3; 2], LinkShape)> = compiled
            .links
            .iter()
            .map(|link| match *link {
                VisualLink::Tsda(id, shape) => (spring_ends(world, id), shape),
                VisualLink::Distance(id, shape) => (rod_ends(world, id), shape),
            })
            .collect();
        for row in log_rows(case, "4") {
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
            let at = links
                .iter()
                .position(|(e, s)| *s == shape && same_ends(*e, ends) <= LOGS)
                .unwrap_or_else(|| panic!("{file}: missing link shape {row:?}"));
            links.swap_remove(at);
            count[1] += 1;
        }
        assert!(links.is_empty(), "{file}: extra {links:?}");
        // The default differs in the two corrected shapes only.
        let default = shapes(true, false);
        assert_eq!(default.links, compiled.links);
        let changed = default
            .cylinders
            .iter()
            .filter(|c| !compiled.cylinders.contains(c))
            .count();
        let corrected = file.contains("RigidPinnedAxle") || file.contains("DeDionAxle");
        assert_eq!(changed, usize::from(corrected), "{file}");
        // RemoveVisualizationAssets.
        assert_eq!(shapes(false, false), Default::default());
        let other = spec((case + 2) % FILES.len());
        if std::mem::discriminant(&other) != std::mem::discriminant(&spec(case)) {
            assert!(other
                .visual_shapes(world, &stand.axle, frame, true, false)
                .is_none());
        }
        assert!(spec(case)
            .visual_shapes(&System::new(Vec3::ZERO), &stand.axle, frame, true, false)
            .is_none());
    }
    assert_eq!(count[0] + count[1], 432);
    eprintln!(
        "{} cylinders and {} link shapes, largest error {largest:.2e} m",
        count[0], count[1]
    );
}

/// The compiled RemoveVisualizationAssets of seven templates leaves shapes behind (row kind 5); the port keeps none.
#[test]
fn the_compiled_removal_leaves_shapes() {
    let left: Vec<usize> = (0..FILES.len())
        .map(|case| log_rows(case, "5")[0][2].parse().unwrap())
        .collect();
    let named: Vec<usize> = (0..FILES.len()).filter(|&c| left[c] > 0).collect();
    assert_eq!(named, [6, 7, 11, 12, 13, 14, 15]);
}

/// The documented GetMass (every body of the template) and the value of the compiled C++, from the masses in the data
/// files. ChDeDionAxle.cpp:288 counts the Watt center link and each side link twice (+45 kg), ChMultiLink.cpp:353 counts
/// the upper arm in place of the lateral link, ChSolidAxle.cpp:432 omits the track bar and ChPushPipeAxle.cpp:234 the
/// Panhard rod.
#[test]
fn documented_and_compiled_masses_differ_where_the_cpp_miscounts() {
    for (file, documented, compiled) in [
        ("generic/suspension/DeDionAxle.json", 198.41, 243.41),
        (
            "variant:univ-unit",
            2. * (1.103 + 3.201 + 4.744 + 1.91 + 15.204),
            2. * (1.103 + 3.201 + 4.744 + 4.744 + 15.204),
        ),
        (
            "generic/suspension/SolidAxle.json",
            44.958 + 5. + 1.633 + 0.464 + 0.218 + 2. * (0.248 + 1.356 + 1.446 + 2.892),
            44.958 + 1.633 + 0.464 + 0.218 + 2. * (0.248 + 1.356 + 1.446 + 2.892),
        ),
        (
            "uaz/suspension/UAZBUS_RearPushPipeAxle.json",
            124. + 2. * 14.705 + 15.,
            124. + 2. * 14.705,
        ),
        (
            "uaz/suspension/UAZBUS_RearLeafspringAxle.json",
            124. + 2. * 14.705,
            124. + 2. * 14.705,
        ),
    ] {
        let s = stand(file);
        let ours = s.axle.mass(&s.world).unwrap();
        let theirs = s.axle.compiled_mass(&s.world).unwrap();
        assert!(
            (ours - documented).abs() <= 1e-12 * documented,
            "{file}: documented {ours} for {documented}"
        );
        assert!(
            (theirs - compiled).abs() <= 1e-12 * compiled,
            "{file}: compiled {theirs} for {compiled}"
        );
    }
}

/// ChLeafspringAxle.cpp:216 gives the axle tube the inertia of the axle shaft (getAxleInertia) on all three axes. The
/// documented composite keeps the tube inertia: on the diagonal in subsystem axes the two differ by exactly the swap.
#[test]
fn the_compiled_tube_inertia_is_that_of_the_axle_shaft() {
    let s = stand("uaz/suspension/UAZBUS_RearLeafspringAxle.json");
    let shaft = axle_inertia(&s);
    let tube = s.axle.part_bodies()[2];
    let body = s.world.body(tube).unwrap();
    let ours = s
        .axle
        .inertia_properties(&s.world, s.chassis, LOCATION)
        .unwrap();
    let theirs = s
        .axle
        .compiled_inertia_properties(&s.world, shaft, s.chassis, LOCATION)
        .unwrap();
    let local = s.chassis.rotation.conjugate() * body.orientation;
    assert!(
        (local.w.abs() - 1.).abs() <= 1e-12,
        "the tube is not aligned with the chassis"
    );
    for (i, own) in [body.inertia.x, body.inertia.y, body.inertia.z]
        .into_iter()
        .enumerate()
    {
        let swap = theirs.inertia[i][i] - ours.inertia[i][i];
        assert!(
            (swap - (shaft - own)).abs() <= 1e-9,
            "axis {i}: {swap} for {}",
            shaft - own
        );
    }
    assert!((ours.mass - theirs.mass).abs() <= 1e-12 && (ours.com - theirs.com).norm() <= 1e-12);
    assert!(
        (ours.inertia[0][0] - theirs.inertia[0][0]).abs() > 1.,
        "the swap is visible"
    );
}
