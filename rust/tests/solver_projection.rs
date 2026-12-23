use chrono_rs::{
    descriptor::{
        ConstraintFlags, ConstraintMode, DescriptorRow, ProjectionRule, SystemDescriptor,
    },
    variables::Variables,
};

fn system(k: usize) -> SystemDescriptor {
    let rows = (0..k)
        .map(|i| DescriptorRow {
            variables: [0, 1],
            jacobian: [vec![1.; 6], vec![-1.; 6]],
            flags: ConstraintFlags::valid().with_mode(if i == 1 {
                ConstraintMode::Unilateral
            } else {
                ConstraintMode::Lock
            }),
            ..Default::default()
        })
        .collect();
    SystemDescriptor::new(
        vec![
            Variables::diagonal(6).unwrap(),
            Variables::diagonal(6).unwrap(),
        ],
        vec![],
        rows,
    )
    .unwrap()
}

fn rules(k: usize) -> Vec<ProjectionRule> {
    let mut rules = vec![ProjectionRule::Boxed {
        row: 2,
        lower: -0.5,
        upper: 0.25,
    }];
    if k > 3 {
        rules.push(ProjectionRule::Contact {
            row: 3,
            friction: 0.5,
            cohesion: 0.125,
            rolling: if k == 9 { 0.25 } else { 0. },
            spinning: if k == 9 { 0.125 } else { 0. },
        });
    }
    rules
}

#[test]
fn compare_both_descriptor_projection_conventions() {
    let rows = include_str!("solver-projection.csv").lines();
    assert_eq!(rows.clone().count(), 72);
    for line in rows {
        let values: Vec<f64> = line.split(',').map(|s| s.parse().unwrap()).collect();
        let packed = values[1] == 1.;
        let k = values[3] as usize;
        let mut d = system(k);
        let n = if packed { 12 + k } else { k };
        let mut got = d
            .project_mixed(&values[4..4 + n], packed, &rules(k))
            .unwrap();
        got.extend(d.multipliers());
        let expected = &values[4 + n..];
        assert_eq!(expected.len(), got.len());
        for (x, y) in got.into_iter().zip(expected) {
            assert!((x - y).abs() < 1e-13, "{x} != {y}");
        }
        assert_eq!(d.state(), [0.; 12]);
    }
}

#[test]
fn fail_without_storing_partial_results() {
    let mut d = system(9);
    d.set_multipliers(&[3.; 9]).unwrap();
    let boxed = |row| ProjectionRule::Boxed {
        row,
        lower: -2.,
        upper: 1.,
    };
    for rules in [
        vec![boxed(0), boxed(0)],
        vec![boxed(1), boxed(0)],
        vec![boxed(9)],
        vec![ProjectionRule::Boxed {
            row: 2,
            lower: 2.,
            upper: 1.,
        }],
        vec![rules(9)[1], boxed(8)],
        vec![ProjectionRule::Contact {
            row: 5,
            friction: 0.25,
            rolling: 1.,
            spinning: 0.,
            cohesion: 0.,
        }],
        vec![ProjectionRule::Contact {
            row: 3,
            friction: -0.25,
            rolling: 0.,
            spinning: 0.,
            cohesion: 0.,
        }],
    ] {
        assert!(d.project_mixed(&[1.; 9], false, &rules).is_err());
    }
    assert!(d.project_mixed(&[f64::MAX; 9], false, &rules(9)).is_err());
    assert_eq!(d.multipliers(), [3.; 9]);
}
