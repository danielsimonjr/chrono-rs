use chrono_rs::{
    descriptor::{ConstraintFlags, ConstraintMode, DescriptorRow, SystemDescriptor},
    variables::Variables,
};

fn sample(d: &SystemDescriptor, i: usize) -> Vec<f64> {
    let mut values = vec![
        i as f64,
        d.variables().len() as f64,
        d.constraints().len() as f64,
        d.active_dofs() as f64,
        d.active_constraints() as f64,
        d.mass_factor(),
        u8::from(d.supports_schur()) as f64,
    ];
    for v in d.variables() {
        values.extend([v.offset() as f64, u8::from(v.is_disabled()) as f64]);
        for j in 0..v.dof() {
            values.extend([v.state()[j], v.force()[j], v.mass()[j]]);
        }
    }
    for c in d.constraints() {
        values.extend([
            u8::from(c.flags.is_disabled()) as f64,
            u8::from(c.flags.is_unilateral()) as f64,
            c.bias,
            c.flags.compliance(),
            c.lambda,
        ]);
        for j in &c.jacobian {
            values.extend_from_slice(j);
        }
    }
    values
}
#[test]
fn edit_full_rows_and_variables_before_repacking() {
    let data: Vec<Vec<f64>> = include_str!("solver-edit.csv")
        .lines()
        .map(|s| s.split(',').map(|v| v.parse().unwrap()).collect())
        .collect();
    assert_eq!(data.len(), 9);
    let mut d = SystemDescriptor::default();
    assert_eq!(sample(&d, 0), data[0]);
    assert_eq!(d.product(&[]).unwrap(), Vec::<f64>::new());
    assert!(d.set_mass_inverse(&[]).is_err());
    assert!(d.matrix(1.).is_err());
    let mut a = Variables::diagonal(2).unwrap();
    a.set_mass(&[2., 3.]).unwrap();
    a.set_state(&[1., 2.]).unwrap();
    a.set_force(&[4., 5.]).unwrap();
    let mut b = Variables::diagonal(1).unwrap();
    b.set_mass(&[4.]).unwrap();
    b.set_state(&[3.]).unwrap();
    b.set_force(&[6.]).unwrap();
    d.set_mass_factor(1.25).unwrap();
    let mut batch = d.begin_insertion();
    batch.insert_variables(a);
    batch.insert_variables(b);
    batch.insert_constraint(DescriptorRow {
        variables: [0, 1],
        jacobian: [vec![1., -1.], vec![0.5]],
        ..Default::default()
    });
    batch.insert_constraint(DescriptorRow {
        variables: [1, 0],
        jacobian: [vec![-1.], vec![-2., 1.]],
        flags: ConstraintFlags::valid().with_mode(ConstraintMode::Unilateral),
        ..Default::default()
    });
    batch.end_insertion().unwrap();
    for (i, expected) in data.iter().enumerate().skip(1) {
        let mut edit = d.begin_edit();
        edit.variables_mut()[1].set_disabled(matches!(i, 2 | 3));
        edit.variables_mut()[0]
            .set_state(&[1., -0.25 * i as f64])
            .unwrap();
        edit.variables_mut()[1]
            .set_force(&[0.625 * i as f64])
            .unwrap();
        for (j, c) in edit.constraints_mut().iter_mut().enumerate() {
            c.flags.set_disabled((i + j).is_multiple_of(4));
            c.bias = -2. * i as f64 + j as f64;
            assert!(c.flags.set_compliance((2 * i + j) as f64 / 32.));
            c.lambda = i as f64 * 0.125 + j as f64;
        }
        edit.constraints_mut()[0].jacobian[0][0] = 0.25 * i as f64;
        edit.end_insertion().unwrap();
        assert_eq!(&sample(&d, i), expected);
    }
    let n = d.active_dofs();
    d.set_mass_inverse(&vec![1.; n * n]).unwrap();
    let mut bad = d.begin_edit();
    bad.constraints_mut()[1].jacobian[0].clear();
    assert!(bad.end_insertion().is_err());
    assert_eq!(sample(&d, 8), data[8]);
    assert!(d.has_mass_inverse());
    d.begin_edit().end_insertion().unwrap();
    assert!(!d.has_mass_inverse());
}
