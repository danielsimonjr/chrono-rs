//! Original ChKRMBlock and ChSystemDescriptor results from solver-descriptor.sh.
use chrono_rs::{
    descriptor::{
        ConstraintFlags, ConstraintMode, DescriptorRow, KrmBlock, MatrixPart, SystemDescriptor,
    },
    sparsity::SparseMatrix,
    variables::Variables,
};

fn scene(id: usize) -> SystemDescriptor {
    let mut a = Variables::dense(2).unwrap();
    let mut b = Variables::diagonal(1).unwrap();
    let mut c = Variables::diagonal(2).unwrap();
    a.set_mass(&[2., -0.5, -0.5, 3.]).unwrap();
    b.set_mass(&[4.]).unwrap();
    c.set_mass(&[5., 7.]).unwrap();
    a.set_state(&[0.25, 0.5]).unwrap();
    b.set_state(&[0.75]).unwrap();
    c.set_state(&[1., 1.25]).unwrap();
    a.set_force(&[3., 2.]).unwrap();
    b.set_force(&[1.]).unwrap();
    c.set_force(&[0., -1.]).unwrap();
    b.set_offset(77);
    c.set_offset(99);
    b.set_disabled(matches!(id, 2 | 4));
    c.set_disabled(id == 3);
    let block = |variables, n: usize, seed: usize| KrmBlock {
        variables,
        has_kr: id != 4,
        matrix: (0..n * n)
            .map(|i| {
                let (r, c) = (i / n, i % n);
                (((7 * r + 3 * c + seed) % 9) as f64 - 4.) / 16. + if r == c { 1.25 } else { 0. }
            })
            .collect(),
    };
    let blocks = if id == 0 {
        vec![]
    } else {
        vec![block(vec![2, 0], 4, 1), block(vec![1, 0, 2], 5, 5)]
    };
    let rows = if id == 5 {
        vec![]
    } else {
        vec![
            DescriptorRow {
                variables: [0, 2],
                jacobian: [vec![1., -2.], vec![0., 0.75]],
                bias: 0.25,
                lambda: 0.5,
                flags: ConstraintFlags::valid().with_compliance(0.125).unwrap(),
            },
            DescriptorRow {
                variables: [2, 1],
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
                flags: ConstraintFlags::valid().with_disabled(matches!(id, 3 | 4)),
            },
        ]
    };
    let mut d = SystemDescriptor::new(vec![a, b, c], blocks, rows).unwrap();
    d.set_mass_factor([1., 2., 1.25, -1., 0., 1.][id]).unwrap();
    d
}

fn emit(output: &mut Vec<f64>, m: &SparseMatrix) {
    output.push(m.entries().len() as f64);
    for (r, c, v, _) in m.entries() {
        output.extend([r as f64, c as f64, v]);
    }
}

#[test]
fn assembly_signs_offsets_and_matrix_free_products() {
    let mut reference = include_str!("solver-descriptor.csv").lines();
    for (id, scale) in [1., 0.5, -2., 4., 1., 1.].into_iter().enumerate() {
        let mut d = scene(id);
        let (n, k) = (d.active_dofs(), d.active_constraints());
        let x: Vec<_> = (0..n + k).map(|i| 0.5 * i as f64 - 1.).collect();
        let mut row = vec![
            id as f64,
            n as f64,
            k as f64,
            d.mass_factor(),
            scale,
            u8::from(!d.blocks().is_empty()) as f64,
            u8::from(d.supports_schur()) as f64,
        ];
        row.extend(d.variables().iter().map(|v| v.offset() as f64));
        row.extend(d.state());
        row.extend(d.forces());
        row.extend(d.biases());
        row.extend(d.multipliers());
        row.extend(d.unknowns());
        let diagonal = d.diagonal().unwrap();
        row.extend(&diagonal);
        row.extend(&diagonal[..n]);
        row.extend(d.lower_diagonal());
        let product = d.product(&x).unwrap();
        assert_eq!(
            d.matrix(1.)
                .unwrap()
                .to_fixed()
                .unwrap()
                .multiply(&x)
                .unwrap(),
            product
        );
        row.extend(product);
        row.extend(d.product_parts(&x[..n], &x[n..], true).unwrap());
        row.extend(d.rhs(scale).unwrap());
        emit(&mut row, &d.matrix(scale).unwrap());
        let mut sub = SparseMatrix::new(n + k + 2, n + k + 3, false).unwrap();
        sub.set_element(1, 2, 9., 0., true).unwrap();
        d.paste_into(&mut sub, MatrixPart::MassKrm, [1, 2], scale)
            .unwrap();
        for transpose in [false, true] {
            d.paste_into(
                &mut sub,
                MatrixPart::Jacobian {
                    transpose,
                    bilateral_only: true,
                },
                if transpose { [1, n + 2] } else { [n + 1, 2] },
                scale,
            )
            .unwrap();
        }
        d.paste_into(
            &mut sub,
            MatrixPart::Compliance {
                bilateral_only: true,
            },
            [n + 1, n + 2],
            scale,
        )
        .unwrap();
        emit(&mut row, &sub);
        if id != 0 {
            let block = &d.blocks()[1];
            assert_eq!(block.variables, [1, 0, 2]);
            row.push(u8::from(block.has_kr) as f64);
            let y = d.block_add(1, &vec![1.; n], Some(&x[..n])).unwrap();
            row.extend(&y);
            row.extend(d.block_add(1, &y, None).unwrap());
            let mut target = SparseMatrix::new(n + 2, n + 3, false).unwrap();
            target.set_element(0, 0, 10., 0., true).unwrap();
            target.set_element(1, 2, -5., 0., true).unwrap();
            d.paste_into(
                &mut target,
                MatrixPart::Block {
                    index: 1,
                    overwrite: id % 2 != 0,
                },
                [1, 2],
                scale,
            )
            .unwrap();
            emit(&mut row, &target);
        }
        row.extend(d.project(&d.multipliers(), false).unwrap());
        row.extend(d.project(&x, true).unwrap());
        d.set_unknowns(&x, scale).unwrap();
        row.extend(d.state());
        row.extend(d.multipliers());
        let expected: Vec<f64> = reference
            .next()
            .unwrap()
            .split(',')
            .map(|s| s.parse().unwrap())
            .collect();
        assert_eq!(row.len(), expected.len(), "case {id}");
        for (i, (v, w)) in row.iter().zip(expected).enumerate() {
            assert_eq!(*v, w, "case {id}, field {i}");
        }
    }
    assert_eq!(reference.next(), None);
}

#[test]
fn invalid_blocks_and_rollback() {
    let mut d = scene(2);
    let v = d.variables().to_vec();
    let mut b = d.blocks().to_vec();
    b[0].variables[1] = 2;
    assert!(SystemDescriptor::new(v.clone(), b, vec![]).is_err());
    let mut rows = d.constraints().to_vec();
    rows[1].jacobian[0].pop();
    assert!(SystemDescriptor::new(v, vec![], rows).is_err());
    let saved = d.unknowns();
    assert!(d.set_mass_factor(f64::NAN).is_err());
    assert!(d.set_unknowns(&saved, 0.).is_err());
    assert!(d.set_unknowns(&saved, f64::from_bits(1)).is_err());
    assert!(d.set_state(&[0.; 3]).is_err());
    assert!(d.set_multipliers(&[0., 0., f64::INFINITY]).is_err());
    assert!(d.project(&[], true).is_err());
    assert_eq!(d.unknowns(), saved);
    assert!(d.product(&saved[..3]).is_err());
    let mut mat = SparseMatrix::new(3, 3, false).unwrap();
    mat.set_element(0, 0, 5., 0., true).unwrap();
    assert!(d
        .paste_into(&mut mat, MatrixPart::MassKrm, [0, 0], 1.)
        .is_err());
    assert!(mat.entries().eq([(0, 0, 5., 0.)]));
}

#[test]
fn state_and_multiplier_writes_preserve_disabled_storage() {
    let d = scene(4);
    let mut d = SystemDescriptor::new(
        d.variables().to_vec(),
        vec![KrmBlock::default()],
        d.constraints().to_vec(),
    )
    .unwrap();
    let y = [1., 2., 3., 4.];
    assert_eq!(d.block_add(0, &y, Some(&y)).unwrap(), y);
    d.set_state(&y).unwrap();
    d.set_multipliers(&[-2., 3.]).unwrap();
    assert_eq!(d.unknowns(), [1., 2., 3., 4., 2., -3.]);
    assert_eq!(d.variables()[1].state(), [0.75]);
    assert_eq!(d.constraints()[2].lambda, 0.125);
    assert_eq!(d.project(&[1., -2.], false).unwrap(), [1., 0.]);
    assert_eq!(d.multipliers(), [1., 0.]);
    d.project(&[0.; 6], true).unwrap();
    assert_eq!(d.state(), y);
}

#[test]
fn reproduce_cpp_matrix_files_and_version_only_metadata() {
    use chrono_rs::descriptor::Diagnostic::*;
    let expected = include_str!("solver-dump.csv");
    assert_eq!(expected.lines().count(), 109);
    let fields = [
        Mass,
        Jacobian,
        Compliance,
        Force,
        Bias,
        System,
        Rhs,
        SystemProducts,
        Rhs,
    ];
    let mut seen = std::collections::BTreeSet::new();
    for line in expected.lines() {
        let mut row = line.split(',').map(|s| s.parse::<usize>().unwrap());
        let [id, base, file] = [(); 3].map(|_| row.next().unwrap());
        assert!(seen.insert((id, base, file)));
        let bytes: Vec<u8> = row.map(|v| v.try_into().unwrap()).collect();
        let text = std::str::from_utf8(&bytes).unwrap();
        let d = scene(id);
        if file == 9 {
            let before = d.unknowns();
            d.read_metadata(text).unwrap();
            assert_eq!(text, d.metadata_json());
            assert!(d.read_metadata(&text.replace(": 0", ": 1")).is_err());
            assert!(d
                .read_metadata(&text.replace(": 0", ": 0, \"state\": 0"))
                .is_err());
            assert!(d.read_metadata("{}").is_err());
            assert_eq!(d.unknowns(), before);
        } else {
            let output = d.diagnostic(fields[file], base != 0).unwrap();
            assert_eq!(output, text, "system {id}, base {base}, file {file}");
        }
    }
}
