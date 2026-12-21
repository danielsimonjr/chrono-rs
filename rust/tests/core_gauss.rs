use chrono_rs::gauss_rule::{points, Domain};
use chrono_rs::quadrature::GaussLegendre;

#[test]
fn matches_chrono_fea_point_order_and_weights() {
    let mut lines = include_str!("core-gauss.csv").lines();
    for (kind, domain, counts) in [
        (0, Domain::Triangle, &[1][..]),
        (1, Domain::Square, &[1, 4, 9, 16][..]),
        (2, Domain::Cube, &[1, 8, 27, 64][..]),
    ] {
        for &count in counts {
            let rule = points(domain, count).unwrap();
            assert_eq!(rule.len(), count);
            for point in rule {
                let row: Vec<f64> = lines
                    .next()
                    .unwrap()
                    .split(',')
                    .map(|n| n.parse().unwrap())
                    .collect();
                let p = point.coordinates;
                assert_eq!(
                    row,
                    [
                        kind as f64,
                        count as f64,
                        point.number as f64,
                        p.x,
                        p.y,
                        p.z,
                        point.weight
                    ]
                );
            }
        }
    }
    assert_eq!(lines.next(), None);
}

#[test]
fn tensor_moments_agree_with_general_quadrature() {
    for n in 1usize..=4 {
        let rule = GaussLegendre::new(n).unwrap();
        let square = points(Domain::Square, n * n).unwrap();
        let cube = points(Domain::Cube, n * n * n).unwrap();
        for k in 0..(2 * n) as i32 {
            let moment = rule.integrate(-1., 1., |x| x.powi(k)).unwrap();
            let area: f64 = square
                .iter()
                .map(|p| p.weight * p.coordinates.x.powi(k))
                .sum();
            let volume: f64 = cube
                .iter()
                .map(|p| p.weight * p.coordinates.z.powi(k))
                .sum();
            assert!((area - 2. * moment).abs() < 5e-14);
            assert!((volume - 4. * moment).abs() < 5e-14);
        }
    }
}

#[test]
fn rejects_unsupported_counts() {
    for (domain, count) in [
        (Domain::Triangle, 3),
        (Domain::Square, 8),
        (Domain::Cube, 4),
        (Domain::Cube, usize::MAX),
    ] {
        assert!(points(domain, count).is_none());
    }
}
