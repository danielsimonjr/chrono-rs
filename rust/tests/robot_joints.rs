use chrono_rs::joint_trajectory::{JointTrajectory, TimeLaw};

#[test]
fn matches_industrial_interpolator() {
    let points = [
        vec![1., -2., 0.5],
        vec![4., 2., 0.5],
        vec![4., 2., -1.5],
        vec![2., 4., -0.5],
    ];
    let csv = include_str!("robot-joints.csv");
    assert_eq!(csv.lines().count(), 152);
    for line in csv.lines() {
        let row: Vec<f64> = line.split(',').map(|s| s.parse().unwrap()).collect();
        let law = [
            TimeLaw::Linear,
            TimeLaw::Poly345,
            TimeLaw::ConstAcc,
            TimeLaw::Cycloidal,
        ][row[0] as usize];
        let durations = (row[1] == 1.).then_some(&[2., 3., 5.][..]);
        let model = JointTrajectory::new(10., &points, law, durations).unwrap();
        assert_eq!(model.durations(), &row[3..6]);
        let (cumulative, values) = row[7..].split_at(row[6] as usize);
        assert_eq!(model.cumulative(), cumulative);
        let states = model.sample(row[2]).unwrap();
        let position = model.evaluate(row[2]).unwrap();
        assert_eq!(values.len(), 12);
        for (j, expected) in values.as_chunks::<4>().0.iter().enumerate() {
            assert_eq!(position[j], states[j][0]);
            for (k, &target) in expected.iter().enumerate() {
                let error = (target - states[j][k]).abs();
                assert!(
                    error < if k == 3 { 1e-8 } else { 1e-12 },
                    "{line}, joint {j}, order {k}, error {error}"
                );
            }
        }
    }
}

#[test]
fn checks_waypoints_and_stationary_segments() {
    let make =
        |p: &[Vec<f64>], times: Option<&[f64]>| JointTrajectory::new(1., p, TimeLaw::Linear, times);
    let points = [vec![1.], vec![1.], vec![2.]];
    assert!(make(&points, None).is_none());
    assert!(make(&points, Some(&[0., 1.])).is_none());
    assert!(make(&points, Some(&[0.25, 0.25])).is_none());
    assert!(make(&points, Some(&[1.])).is_none());
    assert!(make(&[vec![1.], vec![]], None).is_none());
    assert!(make(&[vec![1.], vec![f64::NAN]], None).is_none());
    let trajectory = make(&points, Some(&[0.5, 0.5])).unwrap();
    assert_eq!(trajectory.evaluate(0.25).unwrap(), [0.]);
    assert_eq!(trajectory.evaluate(0.75).unwrap(), [0.5]);
    assert_eq!(trajectory.evaluate(1.).unwrap(), [0.]);
    assert!(trajectory.evaluate(f64::NAN).is_none());
}
