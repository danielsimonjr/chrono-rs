use chrono_rs::{
    kinematics::MovingFrame,
    math::{Frame, Quat, Vec3},
    synchrono::{VehicleState, WheeledChannel},
};

fn frame(r: &[f64]) -> MovingFrame {
    let v = |i: usize| Vec3::new(r[i], r[i + 1], r[i + 2]);
    MovingFrame {
        frame: Frame {
            position: v(7),
            rotation: Quat::new(r[10], r[11], r[12], r[13]),
        },
        velocity: v(14),
        angular_velocity: v(17),
        acceleration: v(20),
        angular_acceleration: v(23),
    }
}

#[test]
fn absolute_motion_at_each_heartbeat_matches_chrono() {
    let mut channels = [0, 1].map(|node| WheeledChannel::new([node, 1], 4, 0.01).unwrap());
    let rows: Vec<Vec<f64>> = include_str!("synchrono-wheeled.csv")
        .lines()
        .map(|row| row.split(',').map(|s| s.parse().unwrap()).collect())
        .collect();
    assert_eq!(rows.len(), 110);
    for batch in rows.as_chunks::<5>().0 {
        let r = &batch[0];
        let source = [r[0] as u32, r[1] as u32];
        let channel = &mut channels[source[0] as usize];
        let incoming = VehicleState {
            source,
            time: r[2],
            chassis: frame(r),
            wheels: batch[1..].iter().map(|wheel| frame(wheel)).collect(),
        };
        assert_eq!(channel.synchronize(incoming), Some(r[3] == 1.));
        assert_eq!(channel.next_sync(), Some(r[4]));
        let state = channel.latest().unwrap();
        assert_eq!(state.source, source);
        assert_eq!(state.time, r[5]);
        for (i, (part, row)) in std::iter::once(&state.chassis)
            .chain(&state.wheels)
            .zip(batch)
            .enumerate()
        {
            assert_eq!(row.len(), 47);
            assert_eq!(row[6], i as f64);
            let rate = part.quaternion_rate().unwrap();
            let mut actual = Vec::new();
            for (v, q) in [
                (part.frame.position, part.frame.rotation),
                (part.velocity, rate.dt()),
                (part.acceleration, rate.dt2()),
            ] {
                actual.extend([v.x, v.y, v.z, q.w, q.x, q.y, q.z]);
            }
            for (a, b) in actual.iter().zip(&row[26..]) {
                assert!((a - b).abs() < 1e-12, "time {}, part {i}: {a} vs {b}", r[2]);
            }
        }
    }
}

#[test]
fn strict_owner_order_held_frames_interpolation_and_disconnect() {
    assert!(WheeledChannel::new([u32::MAX; 2], 1, 1.).is_none());
    assert!(WheeledChannel::new([0, 1], 1, 0.).is_none());
    let mut channel = WheeledChannel::new([0, 1], 1, 1.).unwrap();
    let mut state = VehicleState {
        source: [0, 1],
        time: 0.,
        chassis: MovingFrame::default(),
        wheels: vec![MovingFrame::default()],
    };
    assert_eq!(channel.synchronize(state.clone()), Some(true));
    state.time = 0.5;
    assert_eq!(channel.synchronize(state.clone()), Some(false));
    for t in [0.25, 0.5, f64::NAN] {
        state.time = t;
        assert_eq!(channel.synchronize(state.clone()), None);
    }
    state.time = 1.;
    state.source = [1, 1];
    assert_eq!(channel.synchronize(state.clone()), None);
    state.source = [0, 1];
    state.wheels[0].velocity.x = f64::INFINITY;
    assert_eq!(channel.synchronize(state.clone()), None);
    state.wheels[0].velocity.x = 0.;
    let s = std::f64::consts::FRAC_1_SQRT_2;
    state.chassis.frame.rotation = Quat::new(-s, 0., 0., -s);
    state.wheels[0].frame.position = 2. * Vec3::Y;
    assert_eq!(channel.synchronize(state.clone()), Some(true));
    let mid = channel.pose_at(0.5).unwrap();
    assert_eq!(mid.wheels[0].position, Vec3::Y);
    assert!((mid.chassis.rotation.rotate(Vec3::X) - Vec3::new(s, s, 0.)).norm() < 1e-14);
    assert_eq!(channel.pose_at(1.).unwrap().chassis, state.chassis.frame);
    assert!(channel.pose_at(1.1).is_none());
    channel.disconnect();
    assert!(
        channel.latest().is_none()
            && channel.pose_at(0.).is_none()
            && channel.next_sync().is_none()
    );
    state.time = 0.;
    assert_eq!(channel.synchronize(state.clone()), None);
    channel.reset();
    assert_eq!(channel.synchronize(state), Some(true));
}
