//! Split the cantilever from modes.rs at its midpoint. Compare the coupled
//! Craig–Bampton model with the original six-element finite element system.

use chrono_rs::{
    assembly::Assembly,
    beam::{assemble, Beam, Node},
    cms::Component,
    harmonic,
    math::Vec3,
    modal::modes,
};

// Include both endpoint nodes. Node zero is the only physical clamp.
fn segment(first: usize, last: usize) -> (Vec<f64>, Vec<f64>) {
    let nodes: Vec<_> = (first..=last)
        .map(|index| Node {
            position: Vec3::X * (index as f64 / 3.),
            fixed: index == 0,
            ..Node::default()
        })
        .collect();
    let count = last - first;
    let beams: Vec<_> = (0..count)
        .map(|a| Beam {
            a,
            b: a + 1,
            up: Vec3::Y,
            ea: 2000.,
            gj: 10.,
            eiy: 8.,
            eiz: 2.,
        })
        .collect();
    assemble(&nodes, &beams, &vec![2.; count], &vec![0.02; count]).unwrap()
}

fn coupled(left_modes: usize, right_modes: usize) -> Assembly {
    let (kl, ml) = segment(0, 3);
    let (kr, mr) = segment(3, 6);
    // The interface is the last free node on the left and first on the right.
    let left = Component::new(&kl, &ml, &[12, 13, 14, 15, 16, 17], left_modes).unwrap();
    let right = Component::new(&kr, &mr, &[0, 1, 2, 3, 4, 5], right_modes).unwrap();
    Assembly::new(vec![(left, (0..6).collect()), (right, (0..6).collect())]).unwrap()
}

fn expand(assembly: &Assembly, global: &[f64]) -> Vec<f64> {
    let parts = assembly.expand(global).unwrap();
    assert_eq!(parts[0].len(), 18);
    assert_eq!(parts[1].len(), 24);
    assert_eq!(&parts[0][12..], &parts[1][..6]);
    // Count the shared node once when comparing against the full mesh.
    [&parts[0][..], &parts[1][6..]].concat()
}

#[test]
fn six_modes_per_half_recover_low_frequencies_and_damped_response() {
    let (k, m) = segment(0, 6);
    let assembly = coupled(6, 6);
    let (kr, mr) = assembly.matrices();
    assert_eq!(kr.len(), 18 * 18);
    let full_modes = modes(&k, &m, 4).unwrap();
    let reduced_modes = modes(&kr, &mr, 4).unwrap();
    for i in 0..4 {
        let error = reduced_modes[i].frequency / full_modes[i].frequency - 1.;
        // Rayleigh–Ritz frequencies approach the full model from above.
        let limit = if i < 2 { 3e-6 } else { 3e-4 };
        assert!(
            (-1e-9..limit).contains(&error),
            "mode {i} relative error {error}"
        );
    }

    let mut load = vec![0.; 36];
    load[31] = 1.; // Unit force in Y at the free tip.
    let projected = assembly
        .project_load(&[vec![0.; 18], load[12..].to_vec()])
        .unwrap();
    let full = harmonic::solve(&k, &m, &load, 0.12, 0.05, 0.002).unwrap();
    let reduced = harmonic::solve(&kr, &mr, &projected, 0.12, 0.05, 0.002).unwrap();
    let re = expand(&assembly, &reduced.real);
    let im = expand(&assembly, &reduced.imaginary);
    let amplitude = |i: usize| full.real[i].hypot(full.imaginary[i]);
    let error = |i: usize| (re[i] - full.real[i]).hypot(im[i] - full.imaginary[i]);
    assert!(error(31) / amplitude(31) < 3e-4);
    let squared_error: f64 = (0..36).map(|i| error(i).powi(2)).sum();
    let squared_norm: f64 = (0..36).map(|i| amplitude(i).powi(2)).sum();
    assert!((squared_error / squared_norm).sqrt() < 1e-3);
}

#[test]
fn retaining_all_modes_recovers_loads_on_both_sides_of_interface() {
    let (k, m) = segment(0, 6);
    let assembly = coupled(12, 18);
    let (kr, mr) = assembly.matrices();
    // Apply independent loads to every physical degree of freedom. Forces
    // and moments contributed by both sides at the common node must add.
    let left: Vec<_> = (0..18).map(|i| (i as f64).sin()).collect();
    let right: Vec<_> = (0..24).map(|i| (i as f64).cos()).collect();
    let mut load = vec![0.; 36];
    load[..18].copy_from_slice(&left);
    for (total, value) in load[12..].iter_mut().zip(&right) {
        *total += value;
    }
    let projected = assembly.project_load(&[left, right]).unwrap();
    let full = harmonic::solve(&k, &m, &load, 0.35, 0.1, 0.003).unwrap();
    let transformed = harmonic::solve(&kr, &mr, &projected, 0.35, 0.1, 0.003).unwrap();
    for (global, expected) in [
        (&transformed.real, &full.real),
        (&transformed.imaginary, &full.imaginary),
    ] {
        let values = expand(&assembly, global);
        for (i, (value, reference)) in values.iter().zip(expected).enumerate() {
            assert!(
                (value - reference).abs() < 1e-8 * (1. + reference.abs()),
                "DOF {i}: {value} vs {reference}"
            );
        }
    }
}
