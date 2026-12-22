//! Replay ChTire::EstimateInertia (`src/tests/rust/tire-estimate-inertia.sh`)
//! with chrono_rs::tire::estimate_inertia.
use chrono_rs::tire::{estimate_inertia, MAX_ESTIMATE_WIDTH_MM};

/// The same accumulated 1 µm search and closed-form sums of the same terms
/// as in C++: moments of up to 30 kg m^2 agree to a few ulp.
const TOL: f64 = 1e-11;

fn rows() -> Vec<Vec<f64>> {
    include_str!("tire-estimate-inertia.csv")
        .lines()
        .map(|l| l.split(',').map(|s| s.parse().unwrap()).collect())
        .collect()
}

#[test]
fn estimated_inertia_matches_cpp() {
    let rows = rows();
    assert_eq!(rows.len(), 48);
    let mut worst = 0.0f64;
    for r in &rows {
        // Compiled mode on every row; the documented mode agrees where the
        // tread factor is Chrono's default of 2 and only there.
        // The 180 kg tire is heavier than its solid section: Chrono returns
        // moments of a sidewall thicker than the tire (a negative spin
        // inertia for factor 1), which only the compiled mode reproduces.
        let solid = r[3] < 150.;
        assert_eq!(
            estimate_inertia(r[0], r[1], r[2], r[3], r[4], false).is_some(),
            solid
        );
        for quirks in [true, false].into_iter().filter(|&q| q || solid) {
            let j = estimate_inertia(r[0], r[1], r[2], r[3], r[4], quirks).unwrap();
            let same = quirks || r[4] == 2.;
            for (k, (a, e)) in [j.x, j.y, j.z].into_iter().zip(&r[5..8]).enumerate() {
                let err = (a - e).abs();
                if same || k != 1 {
                    assert!(err <= TOL, "{r:?} quirks {quirks} field {k}: {a} vs {e}");
                    worst = worst.max(err);
                } else {
                    assert!(
                        err > 1e-6,
                        "{r:?}: documented spin inertia equals the quirk"
                    );
                }
            }
        }
    }
    println!(
        "tire-estimate-inertia: {} tires, largest error {worst:.3e}",
        rows.len()
    );
}

#[test]
fn estimated_inertia_rejects_invalid_and_unreachable_tires() {
    assert!(estimate_inertia(MAX_ESTIMATE_WIDTH_MM, 5., 22.5, 1., 2., false).is_some());
    assert!(estimate_inertia(MAX_ESTIMATE_WIDTH_MM + 1., 5., 22.5, 1., 2., false).is_none());
    assert!(estimate_inertia(315., 80., 22.5, 180., 2., false).is_none());
    assert!(estimate_inertia(315., 80., 22.5, 1e9, 2., true).is_none());
    assert!(estimate_inertia(315., 80., 22.5, 70., f64::INFINITY, true).is_none());
    assert!(estimate_inertia(315., 80., -22.5, 70., 2., true).is_none());
}
