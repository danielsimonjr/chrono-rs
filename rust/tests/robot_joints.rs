use chrono_rs::joint_trajectory::{JointTrajectory, TimeLaw, MAX_LEGS, MAX_SCALARS};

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

// The largest numbers of joint values and of appended legs, and one above.
#[test]
fn takes_the_largest_motion_and_no_larger_one() {
    let rows = |count: usize, width: usize| -> Vec<Vec<f64>> {
        let value = |i: usize, j: usize| ((i * 7 + j) % 11) as f64;
        (0..count)
            .map(|i| (0..width).map(|j| value(i, j)).collect())
            .collect()
    };
    let make = |count, width| JointTrajectory::new(1., &rows(count, width), TimeLaw::Linear, None);
    assert_eq!(400 * 1000, MAX_SCALARS);
    assert_eq!(make(400, 1000).unwrap().durations().len(), 399);
    assert!(make(401, 1000).is_none());
    assert!(make(65536, 1).is_some() && make(65537, 1).is_none());
    let mut compiled = JointTrajectory::default();
    compiled.set_compiled_quirks(true);
    let (half, two) = (rows(65536, 1), rows(3, 1));
    let mut setup = |rows: &[Vec<f64>]| compiled.setup(1., rows, TimeLaw::Linear, None);
    assert!(setup(&half) && setup(&half) && setup(&two));
    assert_eq!(2 * 65535 + 2, MAX_LEGS);
    assert!(!setup(&rows(2, 1)));
    assert!(compiled.evaluate(0.5).is_some());
}
