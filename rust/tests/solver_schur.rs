use chrono_rs::{
    descriptor::{ConstraintFlags, ConstraintMode, DescriptorRow, KrmBlock, SystemDescriptor},
    variables::Variables,
};

fn system(id: usize) -> SystemDescriptor {
    let mut a = Variables::dense(2).unwrap();
    let mut b = Variables::diagonal(1).unwrap();
    a.set_mass(&[2., -0.5, -0.5, 3.]).unwrap();
    a.set_inverse_mass(&[12. / 23., 2. / 23., 2. / 23., 8. / 23.])
        .unwrap();
    b.set_mass(&[4.]).unwrap();
    a.set_state(&[0.25, 0.5]).unwrap();
    b.set_state(&[-0.5]).unwrap();
    a.set_force(&[3., 2.]).unwrap();
    b.set_force(&[1.]).unwrap();
    b.set_disabled(matches!(id, 1 | 4));
    let blocks = if matches!(id, 3 | 4 | 6) {
        vec![KrmBlock {
            variables: vec![0, 1],
            matrix: vec![1., 0., 0., 0., 1., 0., 0., 0., 1.],
            has_kr: id == 6,
        }]
    } else {
        vec![]
    };
    let mut rows = if matches!(id, 2 | 5) {
        vec![]
    } else {
        vec![
            DescriptorRow {
                variables: [0, 1],
                jacobian: [vec![1., -2.], vec![0.75]],
                bias: 0.25,
                lambda: 0.5,
                flags: ConstraintFlags::valid().with_compliance(0.125).unwrap(),
            },
            DescriptorRow {
                variables: [0, 1],
                jacobian: [vec![0.5, 1.], vec![-1.]],
                bias: -0.5,
                lambda: -0.25,
                flags: ConstraintFlags::valid()
                    .with_mode(ConstraintMode::Unilateral)
                    .with_compliance(0.0625)
                    .unwrap(),
            },
            DescriptorRow {
                variables: [1, 0],
                jacobian: [vec![0.75], vec![-1., 0.]],
                bias: 1.,
                lambda: 0.125,
                flags: ConstraintFlags::valid().with_disabled(matches!(id, 1 | 4)),
            },
        ]
    };
    if matches!(id, 1 | 4) {
        rows.rotate_right(1);
    }
    SystemDescriptor::new(vec![a, b], blocks, rows).unwrap()
}

fn diagnostics(d: &SystemDescriptor) -> [f64; 2] {
    let (violation, complementarity) = d.feasibility().unwrap();
    [violation, complementarity]
}

#[test]
fn original_descriptor_schur_products_and_state_effects() {
    let records = include_str!("solver-schur.csv");
    assert_eq!(records.lines().count(), 6);
    let scaled = include_str!("solver-schur-mass.csv");
    assert_eq!(scaled.lines().count(), 12);
    for (index, line) in records.lines().chain(scaled.lines()).enumerate() {
        let id = index % 6;
        let factor = [1., 1.25, 0.5][index / 6];
        let mut expected: Vec<f64> = line.split(',').map(|x| x.parse().unwrap()).collect();
        if index >= 6 {
            assert_eq!(expected.remove(0), factor);
        }
        let mut d = system(id);
        d.set_mass_factor(factor).unwrap();
        let (n, k) = (d.active_dofs(), d.active_constraints());
        let mut values = vec![
            id as f64,
            n as f64,
            k as f64,
            u8::from(d.supports_schur()) as f64,
        ];
        if id >= 3 {
            let inverse: Vec<f64> = (0..n * n)
                .map(|i| {
                    if i / n == i % n {
                        0.5 / (1 + i / n) as f64
                    } else {
                        0.0625
                    }
                })
                .collect();
            d.set_mass_inverse(&inverse).unwrap();
        }
        values.extend([d.has_mass_inverse(), d.supports_schur()].map(|v| u8::from(v) as f64));
        values.extend(diagnostics(&d));
        let x: Vec<_> = (0..k).map(|i| 0.75 * i as f64 - 1.).collect();
        values.extend(d.schur_rhs().unwrap());
        let mif = d.state();
        values.extend_from_slice(&mif);
        let (product, inverse) = d.schur_product(&x, true).unwrap();
        let inverse = inverse.unwrap();
        for (a, b) in d.schur_diagonal().unwrap().iter().zip(&inverse) {
            assert!((a * b - 1.).abs() < 1e-14);
        }
        assert_eq!(d.schur_product(&x, false).unwrap(), (product.clone(), None));
        values.extend(product);
        values.extend(inverse);
        values.extend(d.state());
        d.schur_increment(Some(&mif)).unwrap();
        values.extend(d.state());
        d.schur_increment_by(&x).unwrap();
        values.extend(d.state());
        d.schur_increment(None).unwrap();
        values.extend(d.state());
        values.extend(diagnostics(&d));
        assert_eq!(expected.len(), values.len());
        for (i, (a, b)) in values.iter().zip(expected).enumerate() {
            assert!((a - b).abs() < 1e-13, "case {id} field {i}: {a} vs {b}");
        }
    }
}

#[test]
fn invalid_and_singular_requests_leave_state_intact() {
    let mut d = system(0);
    let before = d.state();
    for factor in [0., -1., f64::from_bits(1)] {
        d.set_mass_factor(factor).unwrap();
        assert!(d.schur_rhs().is_err());
        assert!(d.schur_diagonal().is_err());
        assert!(d.schur_product(&[1.; 3], true).is_err());
        assert!(d.schur_increment(None).is_err());
        assert!(d.schur_increment_by(&[1.; 3]).is_err());
        assert_eq!(d.state(), before);
    }
    d.set_mass_factor(1.).unwrap();
    assert!(d.set_mass_inverse(&[0.; 8]).is_err());
    assert!(d.set_mass_inverse(&[f64::NAN; 9]).is_err());
    assert!(!d.has_mass_inverse());
    assert!(d.schur_increment(Some(&[1.])).is_err());
    assert!(d.schur_increment_by(&[f64::INFINITY; 3]).is_err());
    assert!(d.schur_product(&[], true).is_err());
    d.set_mass_inverse(&[0.; 9]).unwrap();
    assert!(d.schur_product(&[1.; 3], true).is_err());
    assert!(d.schur_product(&[1.; 3], false).is_ok());
    assert_eq!(before, d.state());
    let mut stiff = system(6);
    stiff.set_mass_inverse(&[1.; 9]).unwrap();
    assert!(!stiff.supports_schur());
    assert!(stiff.schur_rhs().is_err());
}
