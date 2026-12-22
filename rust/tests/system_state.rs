//! Original body gather/scatter trace from system-state.sh BUILD OUT.
use chrono_rs::{
    math::Vec3,
    physics::{Body, System},
};

fn world(limited: bool) -> System {
    let mut sys = System::default();
    for i in 0..3 {
        let mut body = Body::new(1., Vec3::ZERO).unwrap();
        if i == 1 {
            body.fixed = true;
            body.position = Vec3::new(2., 4., 8.);
        }
        if i == 2 && limited {
            body.limit_speed = true;
            body.max_linear_speed = 0.75;
            body.max_angular_speed = 1.25;
        }
        sys.add_body(body);
    }
    sys
}

fn near(got: &[f64], expected: &[f64]) {
    assert_eq!(got.len(), expected.len());
    for (v, w) in got.iter().zip(expected) {
        assert!((v - w).abs() < 3e-14, "{v} vs {w}");
    }
}

#[test]
fn active_bodies_with_retained_rotation_acceleration() {
    let mut rows = include_str!("system-state.csv").lines();
    for model in 0..4 {
        let mut sys = world(model % 2 == 1);
        for j in 0..7 {
            let row: Vec<_> = rows
                .next()
                .unwrap()
                .split(',')
                .map(|s| s.parse::<f64>().unwrap())
                .collect();
            assert_eq!(row.len(), 98);
            assert_eq!(row[..2], [f64::from(model), f64::from(j)]);
            let time = row[3];
            if j % 2 == 1 {
                sys.state_scatter_packed(&row[4..30], time).unwrap();
            } else {
                sys.state_scatter(&row[4..18], &row[18..30], time).unwrap();
            }
            match row[2] as usize {
                0 => {}
                1 => sys.state_scatter_acceleration(&row[30..42]).unwrap(),
                2 => sys
                    .state_scatter_derivative(&[&[-32.; 12][..], &row[30..42]].concat())
                    .unwrap(),
                _ => panic!(),
            }
            let state = sys.state_gather().unwrap();
            assert_eq!(state.time, time);
            assert_eq!(sys.time(), time);
            near(&state.x, &row[42..56]);
            near(&state.v, &row[56..68]);
            near(&state.packed(), &row[42..68]);
            near(&sys.state_gather_acceleration().unwrap(), &row[68..80]);
            assert_eq!(sys.body(1).unwrap().position, Vec3::new(2., 4., 8.));
            for (body, expected) in sys.bodies().iter().zip(row[80..].as_chunks::<6>().0) {
                let v = body.angular_velocity;
                let a = body.angular_acceleration;
                near(&[v.x, v.y, v.z, a.x, a.y, a.z], expected);
            }
            // Every next scatter resumes across the serialization boundary.
            let checkpoint = sys.checkpoint().unwrap();
            assert!(checkpoint.windows(4).any(|w| w == b"QD02"));
            sys = System::from_checkpoint(&checkpoint).unwrap();
            assert_eq!(sys.checkpoint().unwrap(), checkpoint);
        }
    }
    assert!(rows.next().is_none());
}

#[test]
fn checked_scatter_commits_whole_system_and_preserves_history() {
    let mut sys = world(false);
    let state = sys.state_gather().unwrap();
    let layout = sys.state_layout().unwrap();
    let mut dx = [0.; 12];
    dx[0] = 0.25;
    dx[8] = -0.375;
    dx[10] = 1.1;
    let x = layout.increment(&state.x, &dx).unwrap();
    assert_eq!(sys.state_gather().unwrap(), state);
    sys.state_scatter(&x, &state.v, 0.125).unwrap();
    let before = sys.checkpoint().unwrap();
    let mut invalid = x.clone();
    invalid[0] = 1.;
    invalid[10..].fill(0.);
    let mut a = [1.; 12];
    a[9] = f64::NAN;
    for result in [
        sys.state_scatter(&invalid, &state.v, 2.),
        sys.state_scatter(&x, &state.v, -1.),
        sys.state_scatter(&x, &state.v[..11], 2.),
        sys.state_scatter_packed(&state.x, 2.),
        sys.state_scatter_acceleration(&a),
        sys.state_scatter_derivative(&[1.; 23]),
    ] {
        assert!(result.is_err());
    }
    assert_eq!(sys.checkpoint().unwrap(), before);
    sys.step(0.01).unwrap();
    assert!(!sys.checkpoint().unwrap().windows(4).any(|w| w == b"QD02"));
    for id in [0, 2] {
        sys.body_mut(id).unwrap().fixed = true;
    }
    sys.state_scatter(&[], &[], 0.).unwrap();
    assert!(sys.state_gather().unwrap().packed().is_empty());
    assert!(sys.state_gather_acceleration().unwrap().is_empty());
}
