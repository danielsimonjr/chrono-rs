//! The queries that every ChSuspension template answers, replayed against the chrono_vehicle classes that
//! suspension-queries.sh loads with ReadSuspensionJSON: template name, IsSteerable, IsIndependent, GetMass, GetTrack,
//! GetCOMFrame, GetInertia, GetTransform, ReportSuspensionForce and the spring and shock getters, at assembly and at the
//! end of four load phases. Row layout: see src/tests/rust/suspension-queries.sh.
#[path = "common/assembly.rs"]
#[allow(dead_code, unused_imports)]
mod assembly;
use assembly::{pose, Worst};
use chrono_rs::{
    axle::{tsda_query, Template},
    coupled::Couplings,
    joints::Solver,
    math::{Frame, Vec3},
    physics::{Body, System},
    shaft::checkpoint::Train,
    wheeled::{Axle, SuspensionSpec},
};

// Tolerances, declared before the comparison. At assembly the values are closed form from the same hardpoints. The load
// phases integrate 160 steps of 1 ms with a different solver (see axle_replay.rs): the bounds there are 1e-6 m, 1e-3 m/s
// and 0.1 N, which the composite tensor inherits through positions times masses of up to 1000 kg (1e-3 kg·m²).
const ASSEMBLY: f64 = 1e-9;
const ASSEMBLY_FORCE: f64 = 1e-6;
const POSITION: f64 = 1e-6;
const VELOCITY: f64 = 1e-3;
const FORCE: f64 = 0.1;
const INERTIA: f64 = 1e-3;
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
