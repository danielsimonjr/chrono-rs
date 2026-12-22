//! ChElementSpring against the compiled Chrono class (`fea-spring.sh`).
//! Closed-form values: `|a - b| <= 1e-11 (1 + |b|)`.
use chrono_rs::{math::Vec3, spring::Spring};

const TOLERANCE: f64 = 1e-11;

#[test]
fn spring_matches_chrono() {
    let csv = include_str!("fea-spring.csv");
    let rows: Vec<Vec<f64>> = csv
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect();
    assert_eq!(rows.len(), 6);
    let (mut compared, mut worst) = (0usize, 0f64);
    let mut check = |label: &str, actual: f64, expected: f64| {
        let error = (actual - expected).abs() / (1. + expected.abs());
        compared += 1;
        worst = worst.max(error);
        assert!(error <= TOLERANCE, "{label}: {actual} vs {expected}");
    };
    let pair = |r: &[f64]| [Vec3::new(r[0], r[1], r[2]), Vec3::new(r[3], r[4], r[5])];
    for row in &rows[..5] {
        assert_eq!(row.len(), 144);
        let spring = Spring::new(pair(&row[2..8]), row[0], row[1]).unwrap();
        let (positions, velocities) = (pair(&row[8..14]), pair(&row[14..20]));
        check(
            "force",
            spring.current_force(positions, velocities).unwrap(),
            row[20],
        );
        let forces = spring.internal_forces(positions, velocities).unwrap();
        for (i, f) in forces.iter().flat_map(|f| [f.x, f.y, f.z]).enumerate() {
            check("Fi", f, row[21 + i]);
        }
        for block in 0..3 {
            let at = 27 + 39 * block;
            let h = spring
                .krm(positions, row[at], row[at + 1], row[at + 2])
                .unwrap();
            for (i, v) in h.iter().flatten().enumerate() {
                check("H", *v, row[at + 3 + i]);
            }
        }
    }
    // Chrono divides by the rest length: coincident reference nodes give a
    // non-finite matrix there, and this port refuses to build the spring.
    assert_eq!(rows[5][2], 0.);
    assert!(Spring::new([Vec3::new(1., 1., 1.); 2], rows[5][0], rows[5][1]).is_err());
    println!("spring: {compared} values compared, largest scaled error {worst:e}");
}
