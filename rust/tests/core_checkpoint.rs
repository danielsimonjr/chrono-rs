//! ChCheckpointASCII reference from src/tests/rust/core-checkpoint.sh.
use chrono_rs::{
    chrono_checkpoint::{BodyState, ComponentCheckpoint},
    math::{Quat, Vec3},
    physics::{Body, System},
};

const TEXT: &str = include_str!("core-checkpoint.txt");

fn vec3(row: &[f64], i: usize) -> Vec3 {
    Vec3::new(row[i], row[i + 1], row[i + 2])
}

#[test]
fn cpp_components_round_trip_without_reconstructing_quaternion_rates() {
    let state = ComponentCheckpoint::parse(TEXT).unwrap();
    assert_eq!((state.bodies.len(), state.shafts.len()), (4, 2));
    let mut rows = include_str!("core-checkpoint.csv").lines();
    for (i, body) in state.bodies.iter().enumerate() {
        let row: Vec<f64> = rows
            .next()
            .unwrap()
            .split(',')
            .map(|s| s.parse().unwrap())
            .collect();
        assert_eq!(row.len(), if i < 2 { 23 } else { 21 });
        assert_eq!(state.time, row[0]);
        assert_eq!(body.position, vec3(&row, 1));
        assert_eq!(body.orientation, Quat::new(row[4], row[5], row[6], row[7]));
        assert_eq!(body.velocity, vec3(&row, 8));
        assert_eq!(
            body.orientation_rate,
            Quat::new(row[11], row[12], row[13], row[14])
        );
        let spin = body.angular_velocity();
        assert!((spin - vec3(&row, 15)).norm() < 2e-15);
        assert!((body.orientation.conjugate().rotate(spin) - vec3(&row, 18)).norm() < 4e-15);
        if i < 2 {
            assert_eq!(state.shafts[i], [row[21], row[22]]);
        }
    }
    assert!(rows.next().is_none());
    let text = state.to_ascii().unwrap();
    assert_eq!(ComponentCheckpoint::parse(&text).unwrap(), state);
    assert_eq!(
        ComponentCheckpoint::parse(&TEXT.replace('\n', " \r\n")).unwrap(),
        state
    );
    let mut targets = vec![Body::new(5., Vec3::ZERO).unwrap(); 4];
    targets[0].fixed = true;
    state.apply_bodies(&mut targets).unwrap();
    assert!(targets[0].fixed);
    assert_eq!(targets[2].mass(), 5.);
    assert_eq!(
        ComponentCheckpoint::from_bodies(state.time, &targets)
            .unwrap()
            .bodies,
        state.bodies
    );
}

#[test]
fn captured_bodies_resume_motion_and_invalid_updates_are_atomic() {
    let mut source = Body::new(2., Vec3::Y).unwrap();
    source.orientation = Quat::from_axis_angle(Vec3::Z, 1.);
    source.velocity = Vec3::X;
    source.angular_velocity = Vec3::Y;
    let state = BodyState::from_body(&source).unwrap();
    let mut target = Body::new(1., Vec3::ZERO).unwrap();
    state.apply(&mut target).unwrap();
    let mut sys = System::default();
    sys.add_body(target);
    sys.step(0.125).unwrap();
    let next = sys.body(0).unwrap();
    assert_eq!(next.position, Vec3::new(0.125, 1., 0.));
    assert!((next.angular_velocity - Vec3::Y).norm() < 1e-14);
    assert_ne!(next.orientation, source.orientation);

    let mut checkpoint = ComponentCheckpoint::parse(TEXT).unwrap();
    let mut targets = vec![source; 4];
    let before = ComponentCheckpoint::from_bodies(0., &targets).unwrap();
    assert!(checkpoint.apply_bodies(&mut targets[..3]).is_none());
    checkpoint.bodies[3].orientation_rate = checkpoint.bodies[3].orientation;
    assert!(checkpoint.apply_bodies(&mut targets).is_none());
    assert!(checkpoint.to_ascii().is_none());
    assert!(checkpoint.bodies[3].apply(&mut targets[0]).is_none());
    assert_eq!(
        ComponentCheckpoint::from_bodies(0., &targets).unwrap(),
        before
    );
}

#[test]
fn layout_and_numeric_validation() {
    for text in [
        "COMPONENT\n0\n0 0\n1 0\n",
        "COMPONENT\n-0.25\n1 1\n-2 0\n1 0",
        "COMPONENT\n0\n7 6\n1 2 3 1 0 0 0 1 2 3 0 -4 1 2\n1 0",
    ] {
        let state = ComponentCheckpoint::parse(text).unwrap();
        assert_eq!(
            ComponentCheckpoint::parse(&state.to_ascii().unwrap()),
            Some(state)
        );
    }
    for bad in [
        TEXT.replace("COMPONENT", "SYSTEM"),
        TEXT.replace("COMPONENT", "COMPONENT 2"),
        TEXT.replace("30 26", "29 26"),
        TEXT.replace("30 26", "1 2"),
        TEXT.replace("30 26", "100001 100001"),
        TEXT.replace("30 26", "18446744073709551615 1"),
        TEXT.replace("30 26", "30 26 1"),
        TEXT.replace("0.33333333333333331", "NaN"),
        TEXT.replace("12.5 -3.75", "12.5"),
        TEXT.replace("12.5 -3.75", "12.5 1e999"),
        TEXT.replace("-0.25 0 0 1", "-0.25 0 0 2"),
        TEXT.replace("-9.5 0 0 0 0", "-9.5 1 0 0 0"),
        TEXT.replace("-9.5 0 0 0 0", "-9.5 0 0 0"),
        TEXT.replace("-9.5 0 0 0 0", "-9.5 0 0 0 0 0"),
        TEXT.trim_end_matches("1 0\n").into(),
        format!("{TEXT}1 0\n"),
        TEXT.replace("\n1 0\n", "\n2 0 1\n"),
        TEXT.replace("12.5", "12.5\0"),
    ] {
        assert!(ComponentCheckpoint::parse(&bad).is_none(), "{bad}");
    }
    let mut invalid = ComponentCheckpoint::default();
    invalid.shafts.push([f64::NAN, 0.]);
    assert!(invalid.to_ascii().is_none());
    assert!(ComponentCheckpoint::from_bodies(f64::INFINITY, &[]).is_none());
}
