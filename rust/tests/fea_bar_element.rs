//! ChElementBar against the compiled Chrono class (`fea-bar-element.sh`):
//! rest length, mass, lengths, strain, stress, force, internal forces,
//! lumped nodal masses and two KRM matrices in six states. Closed-form
//! values: `|a - b| <= 1e-11 (1 + |b|)` relative to the largest entry of
//! each group.
use chrono_rs::{fea::Mesh, math::Vec3};

const TOLERANCE: f64 = 1e-11;

fn vec(r: &[f64]) -> Vec3 {
    Vec3::new(r[0], r[1], r[2])
}

#[test]
fn bar_element_matches_chrono() {
    let rows: Vec<Vec<f64>> = include_str!("fea-bar-element.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect();
    assert_eq!(rows.len(), 6);
    let (mut compared, mut worst) = (0usize, 0f64);
    let mut group = |label: &str, actual: &[f64], expected: &[f64]| {
        let scale = expected.iter().fold(1f64, |a, b| a.max(b.abs()));
        for (a, b) in actual.iter().zip(expected) {
            let error = (a - b).abs() / scale;
            compared += 1;
            worst = worst.max(error);
            assert!(error <= TOLERANCE, "{label}: {a} vs {b}");
        }
    };
    for row in &rows {
        assert_eq!(row.len(), 108);
        let (area, density, young, damping) = (row[0], row[1], row[2], row[3]);
        let mut mesh = Mesh::new(Vec3::ZERO);
        let a = mesh.add_node(vec(&row[4..7]), false).unwrap();
        let b = mesh.add_node(vec(&row[7..10]), false).unwrap();
        let bar = mesh.add_bar(a, b, area, density, young, damping).unwrap();
        mesh.set_position(a, vec(&row[10..13])).unwrap();
        mesh.set_position(b, vec(&row[13..16])).unwrap();
        mesh.set_velocity(a, vec(&row[16..19])).unwrap();
        mesh.set_velocity(b, vec(&row[19..22])).unwrap();
        let s = mesh.bar_state(bar).unwrap();
        group("rest length", &[s.rest_length], &row[22..23]);
        group("mass", &[s.mass], &row[23..24]);
        group("length", &[s.length], &row[24..25]);
        group("strain", &[s.strain], &row[25..26]);
        group("stress", &[s.stress], &row[26..27]);
        group("force", &[s.force], &row[27..28]);
        let f = mesh.bar_forces(bar).unwrap();
        group(
            "Fi",
            &[f[0].x, f[0].y, f[0].z, f[1].x, f[1].y, f[1].z],
            &row[28..34],
        );
        let masses = [mesh.node(a).unwrap().mass, mesh.node(b).unwrap().mass];
        group("nodal mass", &masses, &row[34..36]);
        for (k, [kf, rf, mf]) in [[1., 0., 0.], [0.4, 0.3, 2.]].into_iter().enumerate() {
            let h = mesh.krm(bar, kf, rf, mf).unwrap();
            group("H", h.as_flattened(), &row[36 + 36 * k..72 + 36 * k]);
        }
    }
    println!("bar element: {compared} values compared, largest scaled error {worst:e}");
}

#[test]
fn bar_element_rejects_invalid_input() {
    let mut mesh = Mesh::new(Vec3::ZERO);
    let a = mesh.add_node(Vec3::ZERO, false).unwrap();
    let b = mesh.add_node(Vec3::X, false).unwrap();
    let c = mesh.add_node(Vec3::ZERO, false).unwrap();
    // Coincident reference nodes, and Chrono's negative Rayleigh ratio.
    assert!(mesh.add_bar(a, c, 1., 1., 1., 0.).is_err());
    assert!(mesh.add_bar(a, b, 1., 1., 1., -0.1).is_err());
    assert!(mesh.add_bar(a, b, 0., 1., 1., 0.).is_err());
    let bar = mesh.add_bar(a, b, 1., 1., 1., 0.).unwrap();
    assert!(mesh.krm(bar + 1, 1., 0., 0.).is_err());
    assert!(mesh.bar_forces(bar + 1).is_err());
    // A bar collapsed to a point has no direction: the move is refused and
    // the state is kept.
    assert!(mesh.set_position(b, Vec3::ZERO).is_err());
    assert_eq!(mesh.node(b).unwrap().position, Vec3::X);
    assert_eq!(mesh.bar_forces(bar).unwrap(), [Vec3::ZERO, Vec3::ZERO]);
}
