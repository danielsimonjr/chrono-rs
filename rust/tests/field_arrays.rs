//! Replays field-arrays.csv: Ch3DArrayOfItems and Ch2DArrayOfItems of
//! src/chrono/fea/multiphysics/ChBuilderVolume.h through
//! `chrono_rs::field::builder::Array3` and `Array2`: at, Resize and list.
//!
//! Tolerance, declared before the comparison: exact (0); the items are
//! integers copied in and out.
use chrono_rs::field::builder::{flat_index3, Array2, Array3, VolumeBox, MAX_ARRAY_ITEMS};

fn rows() -> Vec<Vec<f64>> {
    include_str!("field-arrays.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect()
}

#[test]
fn arrays_match_the_class() {
    let rows = rows();
    let mut a = Array3::<f64>::new(2, 3, 4).unwrap();
    for i in 0..2 {
        for j in 0..3 {
            for l in 0..4 {
                *a.at(i, j, l).unwrap() = (100 * i + 10 * j + l) as f64;
            }
        }
    }
    assert_eq!(a.list(), &rows[0][1..]);
    a.resize(3, 2, 2).unwrap();
    assert_eq!(a.list(), &rows[1][1..]);
    assert_eq!(
        [*a.at(1, 1, 1).unwrap(), *a.at(2, 1, 0).unwrap()],
        rows[2][1..]
    );
    let mut b = Array2::<f64>::new(3, 4).unwrap();
    for i in 0..3 {
        for j in 0..4 {
            *b.at(i, j).unwrap() = (10 * i + j) as f64;
        }
    }
    assert_eq!(b.list(), &rows[3][1..]);
    b.resize(2, 5).unwrap();
    assert_eq!(b.list(), &rows[4][1..]);
    assert_eq!([*b.at(1, 2).unwrap(), *b.at(1, 4).unwrap()], rows[5][1..]);
    let (c, d) = (Array3::<f64>::default(), Array2::<f64>::default());
    assert_eq!([c.list().len() as f64, d.list().len() as f64], rows[6][1..]);
}

#[test]
fn arrays_refuse_indices_out_of_range() {
    let mut a = Array3::<i32>::new(2, 3, 4).unwrap();
    // The class would reach item (0, 1, 0) through (0, 0, 4).
    assert!(a.at(0, 0, 4).is_none() && a.at(0, 3, 0).is_none() && a.at(2, 0, 0).is_none());
    assert!(Array3::<i32>::new(usize::MAX, 2, 2).is_none());
    // The largest accepted size and one above it, before any allocation.
    assert_eq!(
        Array3::<u8>::new(MAX_ARRAY_ITEMS, 1, 1).map(|a| a.list().len()),
        Some(MAX_ARRAY_ITEMS)
    );
    assert!(
        Array3::<u8>::new(MAX_ARRAY_ITEMS + 1, 1, 1).is_none()
            && Array3::<u8>::new(1 << 40, 1 << 10, 1).is_none()
    );
    assert!(
        Array2::<u8>::new(MAX_ARRAY_ITEMS, 1).is_some()
            && Array2::<u8>::new(1, MAX_ARRAY_ITEMS + 1).is_none()
    );
    assert!(a.resize(MAX_ARRAY_ITEMS + 1, 1, 1).is_none());
    assert!(a.resize(usize::MAX, 2, 1).is_none());
    assert_eq!(a.list().len(), 24);
    let mut b = Array2::<i32>::new(3, 4).unwrap();
    assert!(b.at(0, 4).is_none() && b.at(3, 0).is_none());
    assert!(Array3::<i32>::default().at(0, 0, 0).is_none());
    // The node grid of VolumeBox follows the same layout.
    assert_eq!(flat_index3(3, 4, 1, 2, 3), 12 + 8 + 3);
    let _ = VolumeBox::new;
}
