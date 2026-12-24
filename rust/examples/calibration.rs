//! Fit the synthetic rig measurements produced by web/calibration.mjs,
//! then use the fitted spring law in a native rigid-body system.
use chrono_rs::{
    linear::SparseQr,
    math::Vec3,
    physics::{Body, System},
};
use std::{env, fs};

fn main() {
    let path = env::args_os().nth(1).expect("expected calibration CSV");
    let csv = fs::read_to_string(path).unwrap();
    let data: Vec<[f64; 10]> = csv
        .lines()
        .skip(1)
        .map(|line| {
            let fields: Vec<f64> = line.split(',').map(|x| x.parse().unwrap()).collect();
            fields.try_into().unwrap()
        })
        .collect();
    let n = 80;
    assert_eq!(data.len(), 2 * n);
    let design = data[..n]
        .iter()
        .enumerate()
        .flat_map(|(i, r)| [(i, 0, r[2]), (i, 1, r[3]), (i, 2, 1.)]);
    let qr = SparseQr::from_triplets(n, 3, design).unwrap();
    for trial in data.chunks_exact(n) {
        let forces: Vec<_> = trial.iter().map(|r| r[4]).collect();
        let fit = qr.solve(&forces).unwrap();
        let [k, c, preload]: [f64; 3] = fit.x.try_into().unwrap();
        assert!((fit.residual_norm - 2.9_f64.sqrt()).abs() < 1e-10);
        let mut system = System::default();
        let mut anchor = Body::new(1., Vec3::ZERO).unwrap();
        anchor.fixed = true;
        let base = system.add_body(anchor);
        let bob = system.add_body(Body::new(1., Vec3::X).unwrap());
        // A preloaded spring exerts preload at the rig's reference length of 1 m.
        system
            .add_spring(base, bob, 1. - preload / k, k, c)
            .unwrap();
        let dt = 1e-4;
        for r in trial {
            assert!(
                (k - r[7]).abs() < 1e-8
                    && (c - r[8]).abs() < 1e-9
                    && (preload - r[9]).abs() < 1e-10
            );
            let body = system.body_mut(bob).unwrap();
            body.position = (1. + r[2]) * Vec3::X;
            body.velocity = r[3] * Vec3::X;
            system.step(dt).unwrap();
            let restoring = (r[3] - system.body(bob).unwrap().velocity.x) / dt;
            assert!((restoring - r[5]).abs() < 1e-9);
        }
        println!("k={k:.6} N/m, c={c:.6} N s/m, preload={preload:.6} N");
    }
}
