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
    // A rim of 1e200 in overflows the squared radii: no finite moments.
    assert!(estimate_inertia(315., 80., 1e200, 70., 2., true).is_none());
}

#[test]
fn estimated_inertia_search_limits() {
    // 315/400 R22.5, factor 1: the mass peaks at 1917 kg before the
    // sidewalls meet (2t = width at t = 0.1575 m), then climbs to 2201 kg
    // over a tread of negative height. The documented mode stops at the
    // width; the compiled search returns the later thickness.
    assert!(estimate_inertia(315., 400., 22.5, 2000., 1., false).is_none());
    assert!(estimate_inertia(315., 400., 22.5, 2000., 1., true).is_some());
    assert!(estimate_inertia(315., 400., 22.5, 1900., 1., false).is_some());
    // 1000/10 R0, factor 0.5: without a rim the sidewalls keep a positive
    // volume past t = section (19.8 kg there, 24 kg at t = 0.15 m). The
    // documented mode stops where the sidewall fills the section.
    assert!(estimate_inertia(1000., 10., 0., 22., 0.5, false).is_none());
    assert!(estimate_inertia(1000., 10., 0., 22., 0.5, true).is_some());
    assert!(estimate_inertia(1000., 10., 0., 19., 0.5, false).is_some());
    // 315/80 R22.5, factor 2: the cubic terms reach 3.0478e7 kg at a
    // sidewall of 10 m (MAX_QUIRK_THICKNESS), the longest accepted search.
    assert!(estimate_inertia(315., 80., 22.5, 3.04e7, 2., true).is_some());
    assert!(estimate_inertia(315., 80., 22.5, 3.06e7, 2., true).is_none());
}
