//! Check the orbital motion and first resumed reaction of offset rotor assemblies.
use chrono_rs::chrono_archive::SystemArchive;
use chrono_rs::math::Vec3;
#[path = "common/archive_angle.rs"]
pub mod fixture;
#[path = "common/archive_restart.rs"]
mod replay;

const MODELS: [&str; 4] = [
    include_str!("archive-anchor-0.json"),
    include_str!("archive-anchor-1.json"),
    include_str!("archive-anchor-2.json"),
    include_str!("archive-anchor-3.json"),
];

const SAVED: [&str; 4] = [
    include_str!("archive-anchor-restart-0.json"),
    include_str!("archive-anchor-restart-1.json"),
    include_str!("archive-anchor-restart-2.json"),
    include_str!("archive-anchor-restart-3.json"),
];

#[test]
fn resume_displaced_angle_speed_and_mixed_motors() {
    replay::check_series(MODELS, SAVED, include_str!("archive-anchor-restart.csv"));
}

#[test]
fn saved_gap_is_retained_instead_of_snapping_the_markers_together() {
    let archive = SystemArchive::from_checkpoint(SAVED[1]).unwrap();
    let mut sim = archive.simulation().unwrap();
    let rotor = &sim.bodies()[0];
    let pivot = Vec3::new(0.25, -0.5, 0.75);
    let marker = rotor.position + rotor.orientation.rotate(Vec3::new(-0.25, 0.125, 0.));
    assert!((marker - pivot).norm() > 1e-3);
    assert!(rotor.velocity.norm() > 7.);
    assert!(rotor.acceleration.norm() > 180.);
    // Variable time steps must use the duration of the last accepted step.
    sim.step(fixture::DT / 2.).unwrap();
    let mut resumed = SystemArchive::from_checkpoint(&sim.checkpoint_json().unwrap())
        .unwrap()
        .simulation()
        .unwrap();
    for state in [&mut sim, &mut resumed] {
        state.step(fixture::DT).unwrap();
    }
    assert!((sim.torque(0).unwrap() - resumed.torque(0).unwrap()).abs() < 1e-10);
}

#[test]
fn reject_corrupt_orbit_and_missing_speed_phase() {
    let compact = SAVED[1].split_whitespace().collect::<String>();
    for (old, new) in [
        (r#""y":7.681659560789814"#, r#""y":0"#),
        (r#""x":-0.25"#, r#""x":-0.5"#),
        (r#""mrot":-10.828125"#, r#""mrot":0"#),
        (r#""rot_offset":0"#, r#""rot_offset":-1"#),
    ] {
        let altered = compact.replacen(old, new, 1);
        assert_ne!(altered, compact);
        assert!(
            SystemArchive::from_checkpoint(&altered).is_none(),
            "accepted {new}"
        );
    }
}
