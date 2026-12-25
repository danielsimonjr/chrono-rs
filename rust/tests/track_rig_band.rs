//! The solved ChTrackTestRig with a band track (ChTrackAssemblyBandBushing, ChTrackShoeBandBushing;
//! src/tests/rust/track-rig-band.sh): 105 shoes of the M113, each a tread body and a web segment,
//! with a ChLoadBodyBodyBushingGeneric of 7e7 N/m and 3.5e6 N s/m at each of the 210 pins. The first
//! tread and one web segment start with a velocity, so the belt whips. Four steps of 2 ms without
//! contacts, solved in C++ by ChSolverSparseLU because ChSolverBB throws for the matrices of bushings.
//!
//! Tolerances, declared before the comparison, per step (m, m/s, rad/s): step 0 2e-7, 1e-4, 2.5e-3;
//! steps 1 to 3 5e-7, 3e-4, 8e-3. ChLoadCustomMultiple takes the matrices of the bushings by
//! differences of 1e-8, which magnify rounding: changes of one unit in the last place of the
//! positions and quaternions of the shoes move the compiled steps by up to 2.2e-5, 3.7e-5, 5.8e-5 and
//! 5.9e-5 m/s, and by up to 1.7e-3 rad/s. The tolerances are about five times that.
//! The tension of a shoe is held to the bushing damping times the velocity tolerance plus the
//! stiffness times the position tolerance: 400 N in step 0 and 1100 N later, of up to 6.9 MN.
//!
//! As in track_rig_double.rs, the post motors of the compiled rig without a collision system hold the
//! setpoint of the step before.
use chrono_rs::{
    driveline::track::{
        BandShoe, BandWeb, RigCommand, RigDynamics, TrackAssembly, TrackAssemblyDescription,
        TrackShoe, TrackTestRig,
    },
    joints::Solver,
    math::{Quat, Vec3},
    physics::{Body, System},
};

const FILE: &str = "M113/track_assembly/M113_TrackAssemblyBandBushing_Left.json";
const TOLERANCE: [[f64; 3]; 4] = [
    [2e-7, 1e-4, 2.5e-3],
    [5e-7, 3e-4, 8e-3],
    [5e-7, 3e-4, 8e-3],
    [5e-7, 3e-4, 8e-3],
];

fn data(path: &str) -> Option<String> {
    let root = concat!(env!("CARGO_MANIFEST_DIR"), "/../data/vehicle/");
    std::fs::read_to_string(format!("{root}{path}")).ok()
}

fn rows() -> Vec<Vec<f64>> {
    include_str!("track-rig-band.csv")
        .lines()
        .map(|l| l.split(',').map(|s| s.parse().unwrap()).collect())
        .collect()
}

fn v3(r: &[f64]) -> Vec3 {
    Vec3::new(r[0], r[1], r[2])
}

fn set_segments(shoe: &mut BandShoe, count: usize) {
    let BandWeb::Bushing { segments, .. } = &mut shoe.web else {
        panic!("no web of bushings")
    };
    *segments = count;
}

/// The rig with the velocities of the C++ bodies after Initialize.
fn build(rows: &[Vec<f64>], segments: usize) -> RigDynamics {
    let mut parts = TrackAssemblyDescription::from_json(&data(FILE).unwrap())
        .unwrap()
        .load(data)
        .unwrap();
    if let TrackShoe::Band(shoe) = &mut parts.shoe {
        set_segments(shoe, segments);
    }
    let mut rig = TrackTestRig::new(&parts, true).unwrap();
    rig.compiled_quirks = true;
    rig.set_initial_ride_height(0.55).unwrap();
    rig.set_displacement_limit(0.15).unwrap();
    rig.set_displacement_delay(0.02).unwrap();
    rig.set_max_torque(5000.).unwrap();
    let mut rig = RigDynamics::new(&parts, rig, true).unwrap();
    rig.world.joint_solver = Solver::default();
    for r in rows.iter().filter(|r| r[0] == 1. && r[1] == -1.) {
        if let Some(b) = rig.world.body_mut(r[2] as usize) {
            b.velocity = v3(&r[20..23]);
            b.angular_velocity = v3(&r[23..26]);
        }
    }
    rig
}

#[test]
fn the_belt_is_laid_as_in_the_real_rig() {
    let rows = rows();
    let rig = build(&rows, 1);
    let bodies: Vec<_> = rows.iter().filter(|r| r[0] == 1. && r[1] == -1.).collect();
    assert_eq!(bodies.len(), rig.world.bodies().len());
    assert_eq!(rig.assembly.shoes.len(), 105);
    assert!(rig.assembly.connectors.iter().all(|c| c.len() == 1));
    let mut worst = 0f64;
    for r in bodies.into_iter().filter(|r| r[10] == 0.) {
        let b = rig.world.body(r[2] as usize).unwrap();
        assert_eq!(b.mass(), r[3], "mass of body {}", r[2]);
        assert!((b.inertia - v3(&r[4..7])).norm() <= 1e-15, "body {}", r[2]);
        let q = Quat::new(r[16], r[17], r[18], r[19]);
        let turn = (b.orientation - q).norm().min((b.orientation + q).norm());
        worst = worst.max((b.position - v3(&r[13..16])).norm()).max(turn);
    }
    eprintln!("construction {worst:e}");
    assert!(worst < 1e-12, "{worst}");
}

#[test]
fn four_steps_of_the_belt_match_the_real_rig() {
    let rows = rows();
    let mut rig = build(&rows, 1);
    for (step, tol) in TOLERANCE.iter().enumerate() {
        let s = step as f64;
        let info = rows.iter().find(|r| r[0] == 2. && r[1] == s).unwrap();
        let before = rows.iter().find(|r| r[0] == 2. && r[1] == s - 1.);
        let posts = rig.posts.len();
        let command = RigCommand {
            setpoint: (0..posts)
                .map(|i| before.map_or(0., |r| r[12 + 3 * i]))
                .collect(),
            setpoint_speed: (0..posts).map(|i| info[13 + 3 * i]).collect(),
            displacement: vec![0.; posts],
            throttle: info[3],
            axle_load: info[4],
        };
        rig.advance(2e-3, &command, &[]).unwrap();
        let mut e = [0f64; 3];
        for r in rows.iter().filter(|r| r[0] == 1. && r[1] == s) {
            let b = rig.world.body(r[2] as usize).unwrap();
            e[0] = e[0].max((b.position - v3(&r[13..16])).norm());
            e[1] = e[1].max((b.velocity - v3(&r[20..23])).norm());
            e[2] = e[2].max((b.angular_velocity - v3(&r[23..26])).norm());
        }
        let (mut worst, mut largest) = (0f64, 0f64);
        let list = rows.iter().filter(|r| r[0] == 6. && r[1] == s);
        for (i, r) in list.enumerate() {
            let pull = rig.tension(i).unwrap();
            worst = worst.max((pull - v3(&r[3..6])).norm());
            largest = largest.max(pull.norm());
        }
        eprintln!("step {step}: {e:?}, tension {worst:e} of {largest:e} N");
        assert!(e.iter().zip(tol).all(|(e, t)| e <= t), "{step}: {e:?}");
        assert!(largest > 1e6 && worst <= if step == 0 { 400. } else { 1100. });
    }
}

// GetMass, GetCOMFrame and GetInertia of every shoe with its web segment.
#[test]
fn shoe_inertia_matches_the_real_rig() {
    let rows = rows();
    let rig = build(&rows, 1);
    let list: Vec<_> = rows.iter().filter(|r| r[0] == 5. && r[2] == 7.).collect();
    assert_eq!(list.len(), 105);
    for r in list {
        let p = rig.assembly.shoe_inertia(&rig.world, r[3] as usize);
        let p = p.unwrap();
        assert!((p.mass - r[4]).abs() <= 1e-15 * 4.);
        assert!((p.com.position - v3(&r[12..15])).norm() <= 1e-12);
        for (a, b) in p.inertia.as_flattened().iter().zip(&r[19..28]) {
            assert!((a - b).abs() <= 1e-12, "{r:?}: {a} {b}");
        }
    }
}

// Three web segments: the bodies follow the tread, the pins meet, and one step keeps the belt closed.
#[test]
fn a_web_of_three_segments_is_a_closed_chain() {
    let rows = rows();
    let mut rig = build(&rows[..1], 3);
    let a = rig.assembly.clone();
    assert!(a.connectors.iter().all(|c| c.len() == 3));
    // ChTrackShoeBandBushing::Construct gives each segment a third of the web mass and length
    // (BandShoe::web_segment), and the inertia of the whole web.
    let parts = TrackAssemblyDescription::from_json(&data(FILE).unwrap())
        .unwrap()
        .load(data)
        .unwrap();
    let TrackShoe::Band(mut shoe) = parts.shoe else {
        panic!()
    };
    set_segments(&mut shoe, 3);
    let (mass, inertia, length) = shoe.web_segment();
    assert_eq!((mass, length), (shoe.web_mass / 3., shoe.web_length / 3.));
    assert_eq!(inertia, shoe.web_inertia);
    for &segment in &a.connectors[0] {
        let b = rig.world.body(segment).unwrap();
        assert_eq!((b.mass(), b.inertia), (mass, inertia));
    }
    let count = a.shoes.len() * 4;
    assert!(rig.world.bushing(count - 1).is_some() && rig.world.bushing(count).is_none());
    let gap = |rig: &RigDynamics| {
        (0..count)
            .map(|i| {
                let b = rig.world.bushing(i).unwrap();
                let [x, y, z, ..] = b.response(rig.world.bodies()).unwrap().displacement;
                Vec3::new(x, y, z).norm()
            })
            .fold(0., f64::max)
    };
    assert!(gap(&rig) < 1e-11, "{}", gap(&rig));
    let zero = vec![0.; rig.posts.len()];
    let command = RigCommand {
        setpoint: zero.clone(),
        setpoint_speed: zero.clone(),
        displacement: zero,
        throttle: 0.,
        axle_load: 0.,
    };
    rig.advance(2e-3, &command, &[]).unwrap();
    assert!(gap(&rig) < 1e-6, "{}", gap(&rig));
}

// ChTrackAssemblyBand::FindAssemblyPoints (BandSpec::assemble) wraps the belt around the grown
// wheels: FindCircleTangentPoints gives the straight runs, CheckCircleCircle the points on an arc
// and CheckCircleLine those on a run. ChTrackAssemblyBandBushing::Assemble and
// TrackAssembly::install then place each tread body on that layout.
#[test]
fn the_belt_layout_lies_on_the_grown_wheels_and_places_the_installed_shoes() {
    let parts = TrackAssemblyDescription::from_json(&data(FILE).unwrap())
        .unwrap()
        .load(data)
        .unwrap();
    let location = Vec3::new(0.3, 0.6, -0.1);
    let spec = parts.band_spec(location).unwrap();
    let layout = spec.assemble().unwrap();
    assert_eq!(layout.shoes.len(), 105);
    assert!(layout.closure_error() < 1e-9, "{}", layout.closure_error());
    let circles: Vec<_> = [&spec.sprocket, &spec.idler]
        .into_iter()
        .chain(&spec.road_wheels)
        .map(|w| {
            (
                [w.position.x, w.position.z],
                w.radius + layout.radius_offset,
            )
        })
        .collect();
    let (mut on_arc, mut on_run) = (0, 0);
    for p in &layout.points {
        let gap = circles
            .iter()
            .map(|(c, r)| Vec3::new(p[0] - c[0], 0., p[1] - c[1]).norm() - r)
            .fold(f64::INFINITY, f64::min);
        assert!(gap > -1e-9, "point {p:?} inside a wheel by {gap}");
        if gap < 1e-9 {
            on_arc += 1;
        } else {
            on_run += 1;
        }
    }
    assert!(on_arc > 0 && on_run > 0, "{on_arc} {on_run}");

    let mut world = System::new(Vec3::new(0., 0., -9.81));
    let mut chassis = Body::new(1., Vec3::ZERO).unwrap();
    chassis.fixed = true;
    let chassis = world.add_body(chassis);
    let assembly = TrackAssembly::install(&mut world, &parts, chassis, location, true, 0).unwrap();
    assert_eq!(assembly.shoes.len(), layout.shoes.len());
    for (&shoe, frames) in assembly.shoes.iter().zip(&layout.shoes) {
        let b = world.body(shoe).unwrap();
        assert!((b.position - frames[0].position).norm() < 1e-12);
    }
    assert!(TrackAssembly::install(
        &mut world,
        &parts,
        chassis,
        Vec3::new(f64::NAN, 0., 0.),
        true,
        0
    )
    .is_none());
}
