//! ChPart inertia properties of the parts of the rig track assembly (src/tests/rust/track-rig-inertia.sh):
//! `GetMass`, `GetTransform`, `GetCOMFrame` and `GetInertia` of the sprocket, brake, idler, idler wheel,
//! suspensions, road wheels, rollers, shoes and the track assembly after Initialize, for the M113
//! single-pin assembly, the M113_RS assembly with a distance idler, the assembly with rotational damper
//! suspensions and the assembly with rollers.
//!
//! Tolerances, declared before the comparison: masses to 1e-12 relative; transform and COM positions to
//! 1e-14 m and rotations to 1e-15; inertias of the parts to 1e-12 kg·m² (the C++ composite sums the
//! tensors about the world origin, up to 4 m away, and subtracts the parallel-axis term: 110 kg at 4 m is
//! 1.8e3 kg·m², whose rounding is 4e-13). The compiled assembly inertia (`compiled_quirks`) is of the
//! order of 1e7 kg·m² and is held to 1e-13 of its largest entry.
use chrono_rs::{
    driveline::track::{
        PartInertia, RigDynamics, SinglePinAssembly, TrackAssemblyDescription, TrackTestRig,
    },
    math::{Frame, Quat, Vec3},
    physics::{Body, System},
};

fn data(path: &str) -> Option<String> {
    std::fs::read_to_string(format!(
        "{}/../data/vehicle/{path}",
        env!("CARGO_MANIFEST_DIR")
    ))
    .ok()
}

fn rows() -> Vec<Vec<f64>> {
    include_str!("track-rig-inertia.csv")
        .lines()
        .map(|l| l.split(',').map(|s| s.parse().unwrap()).collect())
        .collect()
}

const ASSEMBLIES: [&str; 4] = [
    "M113/track_assembly/M113_TrackAssemblySinglePin_Left.json",
    "M113_RS/track_assembly/M113_TrackAssemblySinglePin_Distance_Left.json",
    "../../rust/tests/track-rig-rotational.json",
    "../../rust/tests/track-rig-rollers.json",
];

fn build(case: usize) -> RigDynamics {
    let parts = TrackAssemblyDescription::from_json(&data(ASSEMBLIES[case]).unwrap())
        .unwrap()
        .load(data)
        .unwrap();
    let mut rig = TrackTestRig::new(&parts, true).unwrap();
    rig.compiled_quirks = true;
    rig.set_initial_ride_height(0.55).unwrap();
    rig.set_displacement_limit(0.15).unwrap();
    rig.set_displacement_delay(0.02).unwrap();
    rig.set_max_torque(5000.).unwrap();
    RigDynamics::new(&parts, rig, true).unwrap()
}

fn part(rig: &RigDynamics, kind: usize, index: usize, quirks: bool) -> PartInertia {
    let (a, w) = (&rig.assembly, &rig.world);
    match kind {
        0 => a.sprocket_inertia(w),
        1 => Some(a.brake_inertia()),
        2 => a.idler_inertia(w),
        3 => a.idler_wheel_inertia(w),
        4 => a.suspension_inertia(w, index),
        5 => a.road_wheel_inertia(w, index),
        6 => a.roller_inertia(w, index),
        7 => a.shoe_inertia(w, index),
        8 => a.inertia(w, quirks),
        _ => None,
    }
    .unwrap()
}

fn quat(r: &[f64]) -> Quat {
    Quat::new(r[0], r[1], r[2], r[3])
}

fn v3(r: &[f64]) -> Vec3 {
    Vec3::new(r[0], r[1], r[2])
}

/// Largest errors: mass (relative), position, rotation, inertia (absolute and relative to the
/// largest entry).
fn errors(p: &PartInertia, r: &[f64]) -> [f64; 5] {
    let mass = (p.mass - r[3]).abs() / r[3].abs().max(1.);
    let position = (p.transform.position - v3(&r[4..7]))
        .norm()
        .max((p.com.position - v3(&r[11..14])).norm());
    let turn = |q: Quat, r: Quat| (q - r).norm().min((q + r).norm());
    let rotation =
        turn(p.transform.rotation, quat(&r[7..11])).max(turn(p.com.rotation, quat(&r[14..18])));
    let want = &r[18..27];
    let got = p.inertia.as_flattened();
    let inertia = got
        .iter()
        .zip(want)
        .map(|(a, b)| (a - b).abs())
        .fold(0., f64::max);
    let scale = want.iter().map(|v| v.abs()).fold(0., f64::max);
    [mass, position, rotation, inertia, inertia / scale.max(1.)]
}

#[test]
fn part_inertia_matches_the_real_assembly() {
    let rows = rows();
    let mut worst = [0f64; 5];
    for case in 0..ASSEMBLIES.len() {
        let rig = build(case);
        let mine: Vec<_> = rows.iter().filter(|r| r[0] == case as f64).collect();
        assert!(mine.len() > 70, "case {case}");
        for r in mine {
            let (kind, index) = (r[1] as usize, r[2] as usize);
            let e = errors(&part(&rig, kind, index, true), r);
            let label = format!("case {case} kind {kind} index {index}: {e:?}");
            assert!(e[0] <= 1e-12 && e[1] <= 1e-14 && e[2] <= 1e-15, "{label}");
            if kind == 8 {
                assert!(e[4] <= 1e-13, "{label}");
            } else {
                assert!(e[3] <= 1e-12, "{label}");
            }
            for (w, e) in worst.iter_mut().zip(e) {
                *w = w.max(e);
            }
        }
    }
    eprintln!("worst {worst:?}");
}

// RigDynamics::mass without compiled_quirks is the mass that ChTrackAssembly::GetMass reports after
// InitializeInertiaProperties (the assembly row, kind 8, of the table), for each assembly, the rollers
// included. With compiled_quirks it is the 0 of ChTrackTestRig::GetMass. Tolerance 1e-12 relative,
// declared before the comparison.
#[test]
fn the_rig_mass_is_the_assembly_mass() {
    let rows = rows();
    for case in 0..ASSEMBLIES.len() {
        let mut rig = build(case);
        assert_eq!(rig.mass(), 0.);
        rig.rig.compiled_quirks = false;
        let want = rows
            .iter()
            .find(|r| r[0] == case as f64 && r[1] == 8.)
            .unwrap()[3];
        let got = rig.mass();
        assert!(
            (got - want).abs() <= 1e-12 * want,
            "case {case}: {got} {want}"
        );
    }
}

// The documented assembly inertia is about the assembly centre: the sum of the part inertias
// shifted to that centre, positive definite, and it differs from the compiled value by
// (M² - M) S(c) in world axes.
#[test]
fn the_documented_assembly_inertia_is_about_its_centre() {
    let rig = build(0);
    let (a, w) = (&rig.assembly, &rig.world);
    let doc = a.inertia(w, false).unwrap();
    let compiled = a.inertia(w, true).unwrap();
    assert_eq!(doc.mass, compiled.mass);
    assert_eq!(doc.com.position, compiled.com.position);
    assert_eq!(doc.com.rotation, Quat::IDENTITY);
    let j = doc.inertia;
    assert!(j[0][0] > 0. && j[1][1] > 0. && j[2][2] > 0.);
    assert!(j[0][0] * j[1][1] > j[0][1] * j[0][1]);
    // A track of 1.75 t, 4.6 m long and 0.9 m high: Iyy is near M (L² + H²) / 12 for a thin
    // loop, between 2.5e3 and 4e3 kg·m².
    assert!((2.5e3..4e3).contains(&j[1][1]), "{j:?}");
    let c = doc.com_in_world().position;
    let m = doc.mass;
    let s = (c.y * c.y + c.z * c.z) * m * (m - 1.);
    assert!(
        (j[0][0] - compiled.inertia[0][0] - s).abs() < 1e-13 * s,
        "{} {}",
        j[0][0],
        compiled.inertia[0][0]
    );
}

fn installed(position: Vec3, rotation: Quat) -> (System, SinglePinAssembly) {
    let parts = TrackAssemblyDescription::from_json(&data(ASSEMBLIES[0]).unwrap())
        .unwrap()
        .load(data)
        .unwrap();
    let mut world = System::new(Vec3::new(0., 0., -9.81));
    let mut chassis = Body::new(1., position).unwrap();
    chassis.orientation = rotation;
    chassis.fixed = true;
    let chassis = world.add_body(chassis);
    let offset = Vec3::new(0.2, 0.5, -0.1);
    let a = SinglePinAssembly::install(&mut world, &parts, chassis, offset, true, 0).unwrap();
    (world, a)
}

// On a moved and turned chassis the transforms follow the chassis, and the COM frames and
// inertias, in the part axes, stay as on the chassis at the origin.
#[test]
fn part_inertia_follows_the_chassis() {
    let (w0, a0) = installed(Vec3::ZERO, Quat::IDENTITY);
    let q = Quat::from_axis_angle(Vec3::new(0.3, -0.2, 1.).normalized(), 0.8);
    let p = Vec3::new(10., -4., 2.);
    let (w1, a1) = installed(p, q);
    let chassis = Frame::new(p, q);
    let pairs = [
        (a0.idler_inertia(&w0), a1.idler_inertia(&w1)),
        (a0.suspension_inertia(&w0, 3), a1.suspension_inertia(&w1, 3)),
        (a0.sprocket_inertia(&w0), a1.sprocket_inertia(&w1)),
        (a0.shoe_inertia(&w0, 7), a1.shoe_inertia(&w1, 7)),
        (a0.inertia(&w0, false), a1.inertia(&w1, false)),
    ];
    for (k, (a, b)) in pairs.into_iter().enumerate() {
        let (a, b) = (a.unwrap(), b.unwrap());
        assert_eq!(a.mass, b.mass);
        let at = chassis.transform_point(a.transform.position);
        assert!((b.transform.position - at).norm() < 1e-13, "part {k}");
        assert!((b.com.position - a.com.position).norm() < 1e-13, "part {k}");
        let scale = a
            .inertia
            .as_flattened()
            .iter()
            .fold(1f64, |m, v| m.max(v.abs()));
        for (x, y) in a
            .inertia
            .as_flattened()
            .iter()
            .zip(b.inertia.as_flattened())
        {
            assert!((x - y).abs() < 1e-12 * scale, "part {k}: {x} {y}");
        }
    }
    // The compiled COM frame of the assembly turns with the chassis.
    let compiled = a1.inertia(&w1, true).unwrap();
    assert!((compiled.com.rotation - q).norm() < 1e-15);
}

// Parts out of range are refused.
#[test]
fn unknown_parts_are_refused() {
    let (w, a) = installed(Vec3::ZERO, Quat::IDENTITY);
    assert!(a.suspension_inertia(&w, 5).is_none());
    assert!(a.road_wheel_inertia(&w, 5).is_none());
    assert!(a.roller_inertia(&w, 0).is_none());
    assert!(a.shoe_inertia(&w, a.shoes.len()).is_none());
    assert!(a.shoe_inertia(&w, a.shoes.len() - 1).is_some());
}
