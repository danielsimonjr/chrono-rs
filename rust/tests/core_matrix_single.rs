use chrono_rs::matrix::{
    Mat6f,
    StorageOrder::{ColumnMajor, RowMajor},
};

#[test]
fn chrono_single_precision_blocks_and_products() {
    let mut count = 0;
    for (i, row) in include_str!("core-matrix-single.csv").lines().enumerate() {
        let r: Vec<f32> = row.split(',').map(|s| s.parse().unwrap()).collect();
        assert_eq!(r.len(), 481);
        let mut rows = r[1..91].to_vec();
        let mut cols = r[91..163].to_vec();
        let x: [f32; 6] = r[163..169].try_into().unwrap();
        let p = [i % 4, i % 5];
        let q = [i % 3, i % 4];
        let a = Mat6f::read_block(&rows, [9, 10], p, RowMajor).unwrap();
        let b = Mat6f::read_block(&cols, [8, 9], q, ColumnMajor).unwrap();
        assert_eq!(a.0.as_flattened(), &r[169..205]);
        assert_eq!(b.0.as_flattened(), &r[205..241]);
        assert_eq!(a.transpose().0.as_flattened(), &r[241..277]);
        for (j, (&actual, &expected)) in (a * b)
            .0
            .as_flattened()
            .iter()
            .chain(&(a * x))
            .zip(&r[277..319])
            .enumerate()
        {
            // Eigen may reduce SIMD lanes in a different order.
            assert!(
                (actual - expected).abs() <= 2e-6,
                "row {i}, product {j}: {actual} != {expected}"
            );
        }
        a.transpose()
            .write_block(&mut rows, [9, 10], p, RowMajor)
            .unwrap();
        a.write_block(&mut cols, [8, 9], q, ColumnMajor).unwrap();
        assert_eq!(rows, &r[319..409]);
        assert_eq!(cols, &r[409..]);
        count += 1;
    }
    assert_eq!(count, 32);
}

#[test]
fn invalid_matrix_block_does_not_partially_update() {
    let mut data = [2.; 36];
    for (shape, origin) in [
        ([6, 6], [1, 0]),
        ([6, 6], [0, usize::MAX]),
        ([6, 7], [0, 0]),
        ([usize::MAX, 6], [0, 0]),
        ([4, 9], [0, 0]),
    ] {
        assert!(Mat6f::read_block(&data, shape, origin, RowMajor).is_none());
        assert!(Mat6f::default()
            .write_block(&mut data, shape, origin, ColumnMajor)
            .is_none());
        assert_eq!(data, [2.; 36]);
    }
}
