//! Compare spatial beam assembly, modal analysis and transient integration
//! to closed-form modes of a uniform clamped-free Euler–Bernoulli beam.

use chrono_rs::{
    beam::{assemble, Beam, Node},
    math::Vec3,
    modal::modes,
    newmark::Newmark,
};
use std::f64::consts::TAU;

const LENGTH: f64 = 2.;
const ELEMENTS: usize = 6;
const MASS: f64 = 2.; // kg/m
const POLAR: f64 = 0.02; // kg m²/m
const SECTION: Beam = Beam {
    a: 0,
    b: 1,
    up: Vec3::Y,
    ea: 2000.,
    gj: 10.,
    eiy: 8.,
    eiz: 2.,
};

fn cantilever() -> (Vec<f64>, Vec<f64>) {
    let nodes: Vec<_> = (0..=ELEMENTS)
        .map(|i| Node {
            position: Vec3::X * (LENGTH * i as f64 / ELEMENTS as f64),
            fixed: i == 0,
            ..Node::default()
        })
        .collect();
    let beams: Vec<_> = (0..ELEMENTS)
        .map(|a| Beam {
            a,
            b: a + 1,
            ..SECTION
        })
        .collect();
    assemble(&nodes, &beams, &[MASS; ELEMENTS], &[POLAR; ELEMENTS]).unwrap()
}

// First three positive roots of cos(b) cosh(b) = -1.
const ROOTS: [f64; 3] = [1.875104068711961, 4.694091132974175, 7.854757438237613];

fn bending_hz(root: f64, rigidity: f64) -> f64 {
    (root / LENGTH).powi(2) * (rigidity / MASS).sqrt() / TAU
}

fn bending_shape(root: f64, fraction: f64) -> f64 {
    let ratio = (root.cosh() + root.cos()) / (root.sinh() + root.sin());
    let x = fraction * root;
    x.cosh() - x.cos() - ratio * (x.sinh() - x.sin())
}

#[test]
fn cantilever_bending_torsion_and_extension() {
    let (k, m) = cantilever();
    let modes = modes(&k, &m, 7).unwrap();
    assert_eq!(modes.len(), 7);
    for (i, mode) in modes.iter().enumerate() {
        assert_eq!(mode.shape.len(), ELEMENTS * 6);
        // Translational DOFs 1 and 2 bend about the z and y axes respectively.
        let (component, expected, tolerance) = match i {
            0..=4 => {
                let (component, ei) = if i % 2 == 0 {
                    (1, SECTION.eiz)
                } else {
                    (2, SECTION.eiy)
                };
                (
                    component,
                    bending_hz(ROOTS[i / 2], ei),
                    if i == 4 { 2e-3 } else { 3e-4 },
                )
            }
            // Linear axial and torsional interpolation converges more slowly
            // than the cubic Hermite interpolation of the bending modes.
            5 => (3, (SECTION.gj / POLAR).sqrt() / (4. * LENGTH), 3e-3),
            _ => (0, (SECTION.ea / MASS).sqrt() / (4. * LENGTH), 3e-3),
        };
        assert!(
            (mode.frequency / expected - 1.).abs() < tolerance,
            "mode {i}, measured {} Hz vs {expected} Hz",
            mode.frequency
        );
        let tip = mode.shape[(ELEMENTS - 1) * 6 + component];
        assert!(tip.abs() > 1e-6, "mode {i} missing tip amplitude");
        for node in 1..ELEMENTS {
            let x = node as f64 / ELEMENTS as f64;
            let ratio = mode.shape[(node - 1) * 6 + component] / tip;
            let exact = if i < 5 {
                let root = ROOTS[i / 2];
                bending_shape(root, x) / bending_shape(root, 1.)
            } else {
                (TAU * x / 4.).sin()
            };
            assert!(
                (ratio - exact).abs() < 5e-4,
                "mode {i}, node {node}, ratio {ratio} vs {exact}"
            );
        }

        // Mass normalization and cross-mode orthogonality, independent of sign.
        let mass_shape: Vec<f64> = m
            .as_chunks::<{ ELEMENTS * 6 }>()
            .0
            .iter()
            .map(|row| row.iter().zip(&mode.shape).map(|(a, b)| a * b).sum())
            .collect();
        for (j, other) in modes[..=i].iter().enumerate() {
            let dot: f64 = mass_shape
                .iter()
                .zip(&other.shape)
                .map(|(a, b)| a * b)
                .sum();
            let target = if i == j { 1. } else { 0. };
            assert!((dot - target).abs() < 1e-8, "modal mass ({i},{j}) = {dot}");
        }
    }
}

#[test]
fn undamped_tip_motion_over_one_period() {
    let (k, m) = cantilever();
    let first = modes(&k, &m, 1).unwrap().remove(0);
    let steps = 400;
    let dt = 1. / (first.frequency * steps as f64);
    let mut integration = Newmark::new(k, m, 0., 0., dt).unwrap();
    let zero = vec![0.; ELEMENTS * 6];
    integration.initialize(&first.shape, &zero, &zero).unwrap();
    let tip = 6 * (ELEMENTS - 1) + 1;
    let amplitude = first.shape[tip];
    assert!(amplitude.abs() > 1e-6);
    for i in 1..=steps {
        integration.step(&zero).unwrap();
        let ratio = integration.displacement()[tip] / amplitude;
        let exact = (TAU * i as f64 / steps as f64).cos();
        assert!(
            (ratio - exact).abs() < 2e-4,
            "step {i}, relative tip displacement {ratio} vs {exact}"
        );
    }
}
