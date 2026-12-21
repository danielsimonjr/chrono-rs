//! Reuse each spline across the edits from src/tests/rust/core-cubic-live.sh.
use chrono_rs::cubic_spline::{Boundary, CubicSpline};

#[test]
fn change_one_endpoint_on_a_processed_spline() {
    let mut rows = include_str!("core-cubic-live.csv").lines();
    for (t, y) in [
        (&[-1., 2.][..], &[3., -1.][..]),
        (
            &[-2., -0.75, 0., 0.25, 1.375, 2.5],
            &[1., -3., 0.125, 4., -1., 2.],
        ),
    ] {
        let mut spline = CubicSpline::new(t, y).unwrap();
        for phase in 0..11 {
            for query in 0..6 {
                let s = rows.next().unwrap();
                let row = s
                    .split(',')
                    .map(|v| v.parse::<f64>().unwrap())
                    .collect::<Vec<_>>();
                assert_eq!(row.len(), 9);
                assert_eq!(&row[..2], [t.len() as f64, phase as f64]);
                if query == 0 {
                    let boundary = match row[3] as u8 {
                        0 => Boundary::Default,
                        1 => Boundary::First(row[4]),
                        2 => Boundary::Second(row[4]),
                        _ => panic!("{s}"),
                    };
                    match row[2] as i32 {
                        -1 => assert_eq!(phase, 0),
                        0 if boundary == Boundary::Default => {
                            spline.set_left_default(row[4]).unwrap()
                        }
                        0 => spline.set_left_bc(boundary).unwrap(),
                        1 => spline.set_right_bc(boundary).unwrap(),
                        _ => panic!("{s}"),
                    }
                }
                let actual = spline.evaluate(row[5]).unwrap();
                for (a, b) in actual.iter().zip(&row[6..]) {
                    assert!((a - b).abs() < 1e-12, "{s} vs {actual:?}");
                }
            }
        }
    }
    assert!(rows.next().is_none());
}

#[test]
fn edits_retain_mode_and_reject_overflow_atomically() {
    let mut s = CubicSpline::with_independent_boundaries(
        &[0., 0.5, 2.],
        &[0., 0.125, 8.],
        Boundary::Default,
        Boundary::Default,
    )
    .unwrap();
    s.set_right_bc(Boundary::Second(12.)).unwrap();
    s.set_left_default(7.).unwrap();
    assert!((s.evaluate(2.).unwrap()[2] - 12.).abs() < 1e-13);
    s.set_left_bc(Boundary::Second(0.)).unwrap();
    assert_eq!(s.evaluate(1.), Some([1., 3., 6.]));

    let mut live = CubicSpline::new(&[0., 4.], &[1., 4.]).unwrap();
    live.set_left_default(2.).unwrap();
    let saved = live.evaluate(1.);
    assert!(live.set_right_bc(Boundary::First(f64::MAX)).is_none());
    assert!(live.set_left_bc(Boundary::Second(f64::MAX)).is_none());
    assert!(live.set_left_default(f64::NAN).is_none());
    assert_eq!(live.evaluate(1.), saved);
    live.set_right_bc(Boundary::Second(-10.)).unwrap();
    assert_eq!(live.evaluate(4.).unwrap()[2], 2.);
    live.set_left_bc(Boundary::Default).unwrap();
    assert_eq!(live.evaluate(4.).unwrap()[2], 0.);
}
