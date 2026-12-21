//! Dynamic and fixed matrix operations from ChMatrix.h and the Eigen extensions.
use chrono_rs::{
    matrix::{
        slice_vector, wrms_norm, DenseMatrix,
        StorageOrder::{ColumnMajor, RowMajor},
        MAX_ELEMENTS,
    },
    mbd_matrix::Matrix,
    sparsity::SparsityPattern,
};
fn fixture() -> Vec<Vec<f64>> {
    let r: Vec<_> = include_str!("core-matrix.csv")
        .lines()
        .map(|line| {
            line.split(',')
                .map(|x| x.parse().unwrap())
                .collect::<Vec<f64>>()
        })
        .collect();
    assert_eq!(r.len(), 13);
    r
}

#[test]
fn rectangular_and_fixed_matrices() {
    let r = fixture();
    let mut m = DenseMatrix::new(3, 4, r[0].clone(), RowMajor).unwrap();
    assert_eq!(
        m,
        DenseMatrix::new(3, 4, r[1].clone(), ColumnMajor).unwrap()
    );
    assert_eq!(m.clone().into_storage(ColumnMajor), r[1]);
    assert_eq!(m.add_scalar(2.25).unwrap().values(), r[3]);
    assert_eq!(r[3], r[4]);
    let v = DenseMatrix::new(1, 5, r[5].clone(), RowMajor).unwrap();
    let empty = DenseMatrix::new(0, 1, vec![], RowMajor).unwrap();
    let wrms = wrms_norm(&r[5], &r[6]).unwrap();
    let norms = [
        m.rms_norm().unwrap(),
        v.rms_norm().unwrap(),
        wrms,
        wrms,
        empty.rms_norm().unwrap(),
        wrms_norm(&[], &[]).unwrap(),
    ];
    assert_eq!(norms.len(), r[7].len());
    for (x, y) in norms.into_iter().zip(&r[7]) {
        assert!((x - y).abs() < 1e-14);
    }
    let indices: Vec<_> = r[8].iter().map(|&i| i as usize).collect();
    assert_eq!(slice_vector(&r[5], &indices).unwrap(), r[9]);
    assert!(m.fill_diagonal(-0.5));
    assert_eq!(m.values(), r[2]);
    assert!(m.to_fixed::<4, 3>().is_none());
    let mut six = DenseMatrix::from_fixed(&Matrix([[0.; 6]; 6])).unwrap();
    assert!(six.fill_diagonal(0.75));
    let fixed = six.add_scalar(0.125).unwrap().to_fixed::<6, 6>().unwrap();
    assert_eq!(fixed.0.as_flattened(), r[10]);
    let mapped = DenseMatrix::from_uniform(3, 4, -2., 3., &r[11]).unwrap();
    assert_eq!(mapped.values(), r[12]);
}

#[test]
fn json_both_storage_orders() {
    let r = fixture();
    for (name, order, text) in [
        ("row", RowMajor, include_str!("core-matrix-row.json")),
        (
            "column",
            ColumnMajor,
            include_str!("core-matrix-column.json"),
        ),
    ] {
        let matrix = DenseMatrix::from_json(text, order).unwrap();
        assert_eq!((matrix.rows(), matrix.columns()), (3, 4));
        assert_eq!(matrix.values(), r[0]);
        let saved = matrix.to_json(order);
        assert_eq!(DenseMatrix::from_json(&saved, order).unwrap(), matrix);
        if let Some(dir) = std::env::var_os("CHRONO_MATRIX_EXPORT") {
            std::fs::write(
                std::path::PathBuf::from(dir).join(format!("core-matrix-{name}.json")),
                saved,
            )
            .unwrap();
        }
        for (rows, cols) in [(0, 0), (5, 0), (0, 3)] {
            let empty = DenseMatrix::new(rows, cols, vec![], order).unwrap();
            assert_eq!(
                DenseMatrix::from_json(&empty.to_json(order), order).unwrap(),
                empty
            );
            assert_eq!(empty.stream_out(), "\n".repeat(rows));
        }
    }
}

#[test]
fn sparse_paste_and_extent() {
    let r = fixture();
    let a = DenseMatrix::new(3, 4, r[0].clone(), RowMajor).unwrap();
    let b = DenseMatrix::new(3, 4, r[2].clone(), RowMajor).unwrap();
    let c = DenseMatrix::new(2, 2, vec![-2., 0., 1.5, -3.], RowMajor).unwrap();
    let mut entries = Vec::new();
    for (row, col) in [(1, 2), (2, 1)] {
        for i in row..row + 3 {
            for j in col..col + 4 {
                entries.push([i, j]);
            }
        }
    }
    let assemble = |pattern: &[[usize; 2]]| {
        let mut m = SparsityPattern::learn(6, 7, pattern).unwrap().apply();
        m.paste_matrix(&a, 1, 2, true).unwrap();
        m.paste_matrix(&b, 2, 1, false).unwrap();
        m.paste_matrix(&c, 1, 2, true).unwrap();
        m
    };
    let m = assemble(&entries);
    assert_eq!(m.values().len(), 18);
    entries.push([5, 6]);
    let z = assemble(&entries);
    let mut text = a.stream_with_precision(17)
        + &m.stream_out(false)
        + &m.stream_out(true)
        + &z.stream_out(false);
    let data = vec![
        999999.5,
        0.00009999999998,
        -0.,
        1.25e-12,
        -8.372913e25,
        12.345678901234567,
    ];
    let varied = DenseMatrix::new(1, 6, data, RowMajor).unwrap();
    let slots = (0..6).map(|j| [0, j]).collect::<Vec<_>>();
    let mut triplets = SparsityPattern::learn(1, 6, &slots).unwrap().apply();
    triplets.paste_matrix(&varied, 0, 0, true).unwrap();
    for precision in [6, 1, 8, 17] {
        text.push_str(&varied.stream_with_precision(precision));
        text.push_str(&triplets.stream_with_precision(true, precision));
    }
    assert_eq!(varied.stream_out(), varied.stream_with_precision(6));
    assert_eq!(
        triplets.stream_out(true),
        triplets.stream_with_precision(true, 6)
    );
    assert_eq!(text, include_str!("core-matrix-stream.txt"));
}

#[test]
fn rollback_and_invalid_data() {
    let mut sparse = SparsityPattern::learn(2, 2, &[[0, 0], [0, 1], [1, 0]])
        .unwrap()
        .apply();
    sparse.assemble(&[1., 2., f64::MAX], true).unwrap();
    let before = sparse.values().to_vec();
    for (row, col, overwrite) in [(0, 0, true), (1, 0, false), (usize::MAX, 0, true)] {
        let block = DenseMatrix::new(
            if row == 1 { 1 } else { 2 },
            2,
            vec![f64::MAX; if row == 1 { 2 } else { 4 }],
            RowMajor,
        )
        .unwrap();
        assert!(sparse.paste_matrix(&block, row, col, overwrite).is_err());
        assert_eq!(sparse.values(), before);
    }
    let block = DenseMatrix::new(2, 1, vec![1., f64::MAX], RowMajor).unwrap();
    assert!(sparse.paste_matrix(&block, 0, 0, false).is_err());
    assert_eq!(sparse.values(), before);
    assert!(block.add_scalar(f64::MAX).is_none());
    assert!(block.rms_norm().is_none());
    assert!(DenseMatrix::new(MAX_ELEMENTS + 1, 0, vec![], RowMajor).is_none());
    assert!(DenseMatrix::new(usize::MAX, 2, vec![], ColumnMajor).is_none());
    assert!(DenseMatrix::new(1, 1, vec![f64::INFINITY], ColumnMajor).is_none());
    assert!(DenseMatrix::from_uniform(1, 1, 0., 1., &[-0.1]).is_none());
    assert!(wrms_norm(&[1.], &[]).is_none());
    assert!(slice_vector(&[1.], &[1]).is_none());
    let json = block.to_json(RowMajor);
    for bad in [
        json.replace("tagE\":1", "tagE\":2"),
        json.replace("\"rows\":2", "\"rows\":2.0"),
        json.replace("\"rows\":2", "\"rows\":1"),
        json.replace("\"rows\":2", "\"rows\":2,\"rows\":2"),
    ] {
        assert!(DenseMatrix::from_json(&bad, RowMajor).is_none());
    }
}
