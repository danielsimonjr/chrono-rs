use chrono_rs::{
    descriptor::{ConstraintFlags, ConstraintMode, DescriptorRow, KrmBlock, SystemDescriptor},
    variables::Variables,
};

fn variable(mass: &[f64]) -> Variables {
    let mut v = Variables::diagonal(mass.len()).unwrap();
    v.set_mass(mass).unwrap();
    v
}

fn setup() -> SystemDescriptor {
    let mut d = SystemDescriptor::new(vec![variable(&[1.])], vec![], vec![]).unwrap();
    d.set_mass_factor(1.25).unwrap();
    d.set_mass_inverse(&[1.]).unwrap();
    d
}

#[test]
fn reinsert_and_average_friction_diagonals() {
    replay(include_str!("solver-insertion.csv"), false);
    replay(include_str!("solver-insertion-archive.csv"), true);
}

fn replay(records: &str, legacy: bool) {
    let mut d = setup();
    let lines = records.lines();
    assert_eq!(lines.clone().count(), 6);
    for (i, line) in lines.enumerate() {
        let mut insertion = d.begin_insertion();
        let mut b = variable(&[4.]);
        b.set_disabled(matches!(i, 2 | 3));
        let mut variables = [variable(&[2., 3.]), b];
        let ids = [i % 2, 1 - i % 2];
        variables.swap(0, ids[0]);
        for (index, v) in variables.into_iter().enumerate() {
            assert_eq!(insertion.insert_variables(v), index);
        }
        if i == 0 {
            insertion.insert_krm_block(KrmBlock {
                variables: ids.to_vec(),
                matrix: vec![1., 0., 0., 0., 1., 0., 0., 0., 1.],
                has_kr: true,
            });
        }
        for j in 0..9 {
            let z = j as f64;
            let id = insertion.insert_constraint(DescriptorRow {
                variables: ids,
                jacobian: [vec![1. + 0.25 * z, 1. - 0.5 * z], vec![-0.5 - z]],
                flags: ConstraintFlags::valid()
                    .with_mode(if j == 4 {
                        ConstraintMode::Unilateral
                    } else {
                        ConstraintMode::Lock
                    })
                    .with_disabled(j == 8 && i % 2 == 1)
                    .with_compliance(z / 32.)
                    .unwrap(),
                ..Default::default()
            });
            assert_eq!(id, j);
        }
        insertion.end_insertion().unwrap();
        if legacy {
            d.set_legacy_schur_mass_factor(true);
        }
        assert!(!d.has_mass_inverse());
        let mut values = vec![
            i as f64,
            d.active_dofs() as f64,
            d.active_constraints() as f64,
            d.variables()[ids[0]].offset() as f64,
            d.variables()[ids[1]].offset() as f64,
            d.mass_factor(),
            u8::from(d.supports_schur()) as f64,
        ];
        values.extend(d.diagonal().unwrap());
        if d.supports_schur() {
            let x: Vec<_> = (0..d.active_constraints())
                .map(|j| 0.5 * j as f64 - 2.)
                .collect();
            for starts in [&[][..], &[1, 5], &[]] {
                d.set_friction_averaging(starts).unwrap();
                let (product, inverse) = d.schur_product(&x, true).unwrap();
                values.extend(product);
                values.extend(inverse.unwrap());
            }
        }
        let reference: Vec<f64> = line.split(',').map(|v| v.parse().unwrap()).collect();
        assert_eq!(reference.len(), values.len());
        for (j, (a, b)) in values.iter().zip(reference).enumerate() {
            assert!((a - b).abs() < 1e-12, "case {i} field {j} {a} != {b}");
        }
    }
}

#[test]
fn validate_before_replacement_and_use_compact_offsets() {
    let mut d = setup();
    let mut bad = d.begin_insertion();
    bad.insert_variables(variable(&[2.]));
    bad.insert_constraint(DescriptorRow::default());
    assert!(bad.end_insertion().is_err());
    assert!(d.has_mass_inverse());
    d.set_legacy_schur_mass_factor(true);
    let mut stage = d.begin_insertion();
    stage.insert_variables(variable(&[1.]));
    stage.insert_variables(variable(&[1.]));
    for j in 0..5 {
        stage.insert_constraint(DescriptorRow {
            variables: [0, 1],
            jacobian: [vec![1.], vec![0.]],
            flags: ConstraintFlags::valid()
                .with_disabled(j == 0)
                .with_compliance(j as f64)
                .unwrap(),
            ..Default::default()
        });
    }
    stage.end_insertion().unwrap();
    d.set_friction_averaging(&[1]).unwrap();
    for invalid in [&[0][..], &[1, 2], &[3], &[usize::MAX]] {
        assert!(d.set_friction_averaging(invalid).is_err());
        for (actual, expected) in d.schur_diagonal().unwrap().iter().zip([2.8, 2.8, 2.8, 4.8]) {
            assert!((actual - expected).abs() < 1e-14);
        }
    }
    d.set_mass_inverse(&[1., 0., 0., 1.]).unwrap();
    assert_eq!(d.schur_diagonal().unwrap(), [1.8, 2.8, 3.8, 4.8]);
}
