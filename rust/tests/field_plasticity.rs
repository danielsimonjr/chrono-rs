//! Replay the Chrono_core reference produced by src/tests/rust/field-plasticity.sh.
use chrono_rs::plasticity::{State, VonMises};

fn near(actual: f64, expected: f64, tolerance: f64) {
    assert!(
        (actual - expected).abs() <= tolerance,
        "{actual} vs {expected}"
    );
}

fn compare(s: State, row: &[f64]) {
    for (offset, values) in [
        (8, s.strain),
        (14, s.elastic),
        (20, s.plastic),
        (26, s.stress),
    ] {
        for (i, value) in values.into_iter().enumerate() {
            near(
                value,
                row[offset + i],
                if offset == 26 { 3e-8 } else { 1e-16 },
            );
        }
    }
    near(s.equivalent_stress, row[32], 3e-8);
    near(s.elastic_energy, row[33], 1e-9);
    near(s.dissipated, row[34], 1e-9);
}

#[test]
fn axial_shear_and_nonproportional_cycles_match_chrono() {
    let mut rows = include_str!("field-plasticity.csv").lines();
    let mut model = VonMises::new(2.5e8, 0.25, 0.015).unwrap();
    let mut total = model.clone();
    for (path, length) in [56, 56, 32].into_iter().enumerate() {
        model.reset();
        total.reset();
        let mut external = 0.;
        for step in 1..=length {
            let row: Vec<f64> = rows
                .next()
                .unwrap()
                .split(',')
                .map(|x| x.parse().unwrap())
                .collect();
            assert_eq!(row.len(), 35);
            assert_eq!(row[..2], [path as f64, step as f64]);
            let delta = row[2..8].try_into().unwrap();
            let previous = *model.state();
            let preview = model.trial_increment(delta).unwrap();
            assert_eq!(previous, *model.state());
            let state = model.update_increment(delta).unwrap();
            assert_eq!(preview, state);
            assert_eq!(state, *model.state());
            compare(state, &row);
            compare(total.update(row[8..14].try_into().unwrap()).unwrap(), &row);

            assert!(state.dissipated >= previous.dissipated);
            if path < 2 {
                // These proportional ramps have an endpoint at each change
                // of slope, so the trapezoidal work integral is exact.
                for (i, de) in delta.into_iter().enumerate() {
                    external += 0.5 * (state.stress[i] + previous.stress[i]) * de;
                }
                near(state.elastic_energy + state.dissipated, external, 1e-9);
                if step == 24 || step == 56 {
                    near(
                        state.dissipated,
                        if step == 24 { 30000. } else { 90000. },
                        1e-9,
                    );
                }
            }
            if step == length || (step == 24 && path < 2) {
                near(state.elastic_energy, 0., 1e-20);
                assert!(state.plastic.iter().any(|v| v.abs() > 0.009));
                for i in 0..6 {
                    near(state.stress[i], 0., 3e-8);
                    near(state.strain[i], state.plastic[i], 1e-16);
                }
            }
        }
    }
    assert!(rows.next().is_none());
}

#[test]
fn tiny_increment_reverses_elastic_strain_even_if_total_rounds_to_same_value() {
    // Deliberately tiny yield strain to separate the two numerical scales.
    let mut model = VonMises::new(2500., 0.25, 1.5e-20).unwrap();
    let peak = model.update([0.02, -0.01, -0.01, 0., 0., 0.]).unwrap();
    let half = model
        .update_increment(peak.elastic.map(|e| -e / 2.))
        .unwrap();
    assert_eq!(peak.strain, half.strain);
    assert_eq!(peak.plastic, half.plastic);
    near(half.equivalent_stress / peak.equivalent_stress, 0.5, 1e-14);
    assert_eq!(half.dissipated, peak.dissipated);
    for bad in [f64::NAN, f64::INFINITY, f64::MAX] {
        assert!(model.trial_increment([bad; 6]).is_err());
        assert!(model.update_increment([bad; 6]).is_err());
        assert_eq!(half, *model.state());
    }
}
