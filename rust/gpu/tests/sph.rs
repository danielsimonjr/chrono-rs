//! The SPH kernels of sph.wgsl against the f64 CPU path (chrono_rs::sph::cfd
//! and chrono_rs::sph::shifting), which replays the upstream C++ kernels.
//!
//! Scenes: the five configurations of sph-cfd.csv and sph-shifting.csv (four
//! kernels, laminar and artificial viscosity, delta-SPH, a periodic axis, all
//! shifting methods, walls, solids, an isolated and two coincident markers;
//! the GPU has no consistent operators, so their flags are cleared on both
//! sides), and a jittered block of 4000 fluid markers on two wall layers.
//!
//! Tolerance, declared before the comparison: for each output quantity of a
//! scene, |gpu - cpu| <= 1e-4 max(|cpu|) over the markers of the scene. The
//! kernels run in f32 (unit roundoff 6e-8) and each input rounds to f32 once.
//! A rate sums 30 to 120 pair terms; in the hydrostatic block the pressure
//! terms are some 100 times the net acceleration, so the f32 error of the sum
//! reaches 1e-5 of the largest rate. A limited PPST shift is a cancelled sum
//! scaled to a fixed length, which magnifies the error of its direction. The
//! free-surface flag may differ only where the divergence lies within the
//! tolerance of the threshold.
mod common;
use chrono_gpu::sph::Sph;
use chrono_rs::{
    math::Vec3,
    sph::{
        cfd::{self, Params, Rates, State},
        grid::periodic_distance,
        shifting,
    },
};

const TOLERANCE: f64 = 1e-4;

struct Scene {
    p: Params,
    shift: Option<shifting::Params>,
    position: Vec<Vec3>,
    velocity: Vec<Vec3>,
    rho_pres_mu: Vec<[f64; 4]>,
    divergence: Vec<f64>,
    start: Vec<u32>,
    list: Vec<u32>,
}

impl Scene {
    fn state(&self) -> State<'_> {
        State {
            position: &self.position,
            velocity: &self.velocity,
            rho_pres_mu: &self.rho_pres_mu,
        }
    }

    fn shift_state(&self) -> shifting::State<'_> {
        shifting::State {
            position: &self.position,
            velocity: &self.velocity,
            rho_pres_mu: &self.rho_pres_mu,
        }
    }

    // The marker, then every other marker inside the support, in index order.
    fn neighbors(&mut self) {
        let radius = self.p.h_multiplier * self.p.h;
        let n = self.position.len();
        let cell = radius;
        let key = |x: Vec3| [x.x, x.y, x.z].map(|c| (c / cell).floor() as i64);
        let mut bins = std::collections::HashMap::<[i64; 3], Vec<usize>>::new();
        let periodic = self.p.periods != Vec3::ZERO;
        for (i, &x) in self.position.iter().enumerate() {
            bins.entry(key(x)).or_default().push(i);
        }
        for i in 0..n {
            self.start.push(self.list.len() as u32);
            self.list.push(i as u32);
            let mut near: Vec<usize> = if periodic {
                (0..n).collect()
            } else {
                let k = key(self.position[i]);
                let mut v = Vec::new();
                for dx in -1..=1 {
                    for dy in -1..=1 {
                        for dz in -1..=1 {
                            if let Some(b) = bins.get(&[k[0] + dx, k[1] + dy, k[2] + dz]) {
                                v.extend(b);
                            }
                        }
                    }
                }
                v
            };
            near.sort_unstable();
            for j in near.into_iter().filter(|&j| j != i) {
                let (d, _) = periodic_distance(
                    self.position[i],
                    self.position[j],
                    self.p.periods,
                    self.p.eps_min_dis * self.p.h,
                );
                if d.x * d.x + d.y * d.y + d.z * d.z < radius * radius {
                    self.list.push(j as u32);
                }
            }
        }
        self.start.push(self.list.len() as u32);
    }
}

fn rows(csv: &str) -> Vec<Vec<f64>> {
    csv.lines()
        .map(|l| l.split(',').map(|x| x.parse().unwrap()).collect())
        .collect()
}

fn v3(v: &[f64]) -> Vec3 {
    Vec3::new(v[0], v[1], v[2])
}

// The configurations of sph-cfd.csv, without the consistency flags.
fn cfd_scenes() -> Vec<Scene> {
    let mut scenes: Vec<Scene> = Vec::new();
    for r in rows(include_str!("../../tests/sph-cfd.csv")) {
        match r[0] as u32 {
            50 => {
                let mut p = Params::from_values(&r[2..27]).unwrap();
                p.consistent_gradient = false;
                p.consistent_laplacian = false;
                scenes.push(Scene {
                    p,
                    shift: None,
                    position: vec![],
                    velocity: vec![],
                    rho_pres_mu: vec![],
                    divergence: vec![],
                    start: vec![],
                    list: vec![],
                });
            }
            51 => {
                let s = scenes.last_mut().unwrap();
                s.position.push(v3(&r[3..6]));
                s.velocity.push(v3(&r[6..9]));
                s.rho_pres_mu.push([r[9], r[10], r[11], r[12]]);
            }
            _ => {}
        }
    }
    scenes
}

// The configurations of sph-shifting.csv, with the fluid parameters that they share.
fn shifting_scenes() -> Vec<Scene> {
    let mut scenes: Vec<Scene> = Vec::new();
    for r in rows(include_str!("../../tests/sph-shifting.csv")) {
        match r[0] as u32 {
            60 => {
                let mut values: Vec<f64> = r[2..16].to_vec();
                values.extend(&r[19..22]);
                values.push(0.);
                let sp = shifting::Params::from_values(&values).unwrap();
                let mut v = [0.; cfd::Params::VALUES];
                v[0] = r[3];
                v[5..12].copy_from_slice(&[
                    sp.h,
                    sp.h_multiplier,
                    sp.marker_mass,
                    sp.d0.powi(3),
                    r[16],
                    0.1,
                    r[18],
                ]);
                v[13] = sp.eps_min_dis;
                v[15] = 2.4;
                v[22..25].copy_from_slice(&[sp.periods.x, sp.periods.y, sp.periods.z]);
                scenes.push(Scene {
                    p: Params::from_values(&v).unwrap(),
                    shift: Some(sp),
                    position: vec![],
                    velocity: vec![],
                    rho_pres_mu: vec![],
                    divergence: vec![],
                    start: vec![],
                    list: vec![],
                });
            }
            61 => {
                let s = scenes.last_mut().unwrap();
                s.position.push(v3(&r[3..6]));
                s.velocity.push(v3(&r[6..9]));
                s.rho_pres_mu.push([r[9], r[10], r[11], r[12]]);
                s.divergence.push(r[13]);
            }
            _ => {}
        }
    }
    scenes
}

// A jittered block of fluid on two wall layers, with Wendland, laminar viscosity, delta-SPH and PPST.
fn block() -> Scene {
    let d0 = 0.01;
    let mut seed = 12345_u64;
    let mut rnd = || {
        seed = seed
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        (seed >> 11) as f64 / (1u64 << 53) as f64 - 0.5
    };
    let (mut position, mut velocity, mut rho_pres_mu) = (vec![], vec![], vec![]);
    for k in 0..10 {
        for j in 0..20 {
            for i in 0..20 {
                position.push(Vec3::new(
                    (i as f64 + 0.5 + 0.2 * rnd()) * d0,
                    (j as f64 + 0.5 + 0.2 * rnd()) * d0,
                    (k as f64 + 0.5 + 0.2 * rnd()) * d0,
                ));
                velocity.push(Vec3::new(rnd(), rnd(), rnd()) * 0.4);
                let depth = (10 - k) as f64 * d0;
                rho_pres_mu.push([1000. * (1. + 0.01 * rnd()), 1000. * 9.81 * depth, 0., -1.]);
            }
        }
    }
    for k in 0..2 {
        for j in -2..22 {
            for i in -2..22 {
                position.push(Vec3::new(
                    (i as f64 + 0.5) * d0,
                    (j as f64 + 0.5) * d0,
                    -(k as f64 + 0.5) * d0,
                ));
                velocity.push(Vec3::ZERO);
                rho_pres_mu.push([1000., 1000. * 9.81 * 0.1, 0., 0.]);
            }
        }
    }
    let mut v = [0.; cfd::Params::VALUES];
    v[0] = 3.;
    v[2] = 1.;
    v[5..12].copy_from_slice(&[
        1.2 * d0,
        2.,
        1000. * d0 * d0 * d0,
        d0 * d0 * d0,
        1000.,
        1e-3,
        15.,
    ]);
    v[12] = 0.1;
    v[13] = 0.01;
    v[15] = 2.4;
    v[18] = -9.81;
    let p = Params::from_values(&v).unwrap();
    let mut sv = [0.; shifting::Params::VALUES];
    sv[0] = 1.;
    sv[1] = 3.;
    sv[2..14].copy_from_slice(&[
        p.h,
        2.,
        d0,
        p.marker_mass,
        0.01,
        0.5,
        3.,
        1.,
        1.,
        2.9,
        2.,
        1e-4,
    ]);
    let n = position.len();
    Scene {
        p,
        shift: Some(shifting::Params::from_values(&sv).unwrap()),
        position,
        velocity,
        rho_pres_mu,
        divergence: vec![0.; n],
        start: vec![],
        list: vec![],
    }
}

fn components(r: &Rates) -> [f64; 7] {
    let [a, b, c, d] = r.deriv_vel_rho;
    [a, b, c, d, r.nabla_r, r.courant_dt, r.acceleration_dt]
}

// Compare per quantity against the largest CPU value of that quantity in the scene.
fn compare(name: &str, gpu: &[Vec<f64>], cpu: &[Vec<f64>]) -> f64 {
    let width = cpu[0].len();
    let mut worst = 0_f64;
    for k in 0..width {
        let scale = cpu
            .iter()
            .map(|c| c[k])
            .filter(|x| x.is_finite())
            .fold(0_f64, |m, x| m.max(x.abs()))
            .max(f64::MIN_POSITIVE);
        for (i, (g, c)) in gpu.iter().zip(cpu).enumerate() {
            if c[k].is_infinite() {
                assert_eq!(g[k], c[k], "{name} marker {i} value {k}");
                continue;
            }
            let error = (g[k] - c[k]).abs() / scale;
            worst = worst.max(error);
            assert!(
                error <= TOLERANCE,
                "{name} marker {i} value {k}: {} against {}",
                g[k],
                c[k]
            );
        }
    }
    worst
}

fn check_rates(name: &str, gpu: &Sph, s: &Scene) -> Vec<Rates> {
    let device = gpu.rates().unwrap();
    let state = s.state();
    let host: Vec<Rates> = (0..s.position.len())
        .map(|i| cfd::rhs(&s.p, &state, &s.start, &s.list, i).unwrap())
        .collect();
    let worst = compare(
        name,
        &device
            .iter()
            .map(|r| components(r).to_vec())
            .collect::<Vec<_>>(),
        &host
            .iter()
            .map(|r| components(r).to_vec())
            .collect::<Vec<_>>(),
    );
    for (i, (g, c)) in device.iter().zip(&host).enumerate() {
        if g.free_surface != c.free_surface {
            assert!(
                (c.nabla_r - s.p.free_surface_threshold).abs() <= TOLERANCE * 4.,
                "{name} marker {i} flag"
            );
        }
    }
    println!(
        "{name}: {} markers, largest rate error {worst:e} of the largest value",
        s.position.len()
    );
    host
}

fn check_shifts(name: &str, gpu: &Sph, s: &Scene, divergence: &[f64]) {
    let device = gpu.shifts(divergence).unwrap();
    let sp = s.shift.unwrap();
    let state = s.shift_state();
    let host: Vec<Vec<f64>> = (0..s.position.len())
        .map(|i| {
            let v = shifting::velocity(&sp, &state, divergence, &s.start, &s.list, i).unwrap();
            vec![v.x, v.y, v.z]
        })
        .collect();
    let device: Vec<Vec<f64>> = device.iter().map(|v| vec![v.x, v.y, v.z]).collect();
    let worst = compare(name, &device, &host);
    println!("{name}: largest shift error {worst:e} of the largest value");
}

#[test]
fn fluid_rates_match_the_cpu() {
    let Some(gpu) = common::gpu() else { return };
    for (k, mut s) in cfd_scenes().into_iter().enumerate() {
        s.neighbors();
        let sph = Sph::new(&gpu, &s.p, None, &s.state(), &s.start, &s.list).unwrap();
        let host = check_rates(&format!("sph-cfd configuration {k}"), &sph, &s);
        if k == 3 {
            // Without gravity the isolated marker has no acceleration and an infinite step.
            assert_eq!(host[128].acceleration_dt, f64::INFINITY);
        }
        assert!(sph.shifts_after_rates().is_err(), "no shifting parameters");
    }
}

#[test]
fn shifting_matches_the_cpu() {
    let Some(gpu) = common::gpu() else { return };
    for (k, mut s) in shifting_scenes().into_iter().enumerate() {
        s.neighbors();
        for quirks in [false, true] {
            let mut sp = s.shift.unwrap();
            sp.compiled_quirks = quirks;
            s.shift = Some(sp);
            let sph =
                Sph::new(&gpu, &s.p, s.shift.as_ref(), &s.state(), &s.start, &s.list).unwrap();
            let divergence = s.divergence.clone();
            check_shifts(
                &format!("sph-shifting configuration {k}, quirks {quirks}"),
                &sph,
                &s,
                &divergence,
            );
        }
    }
}

#[test]
fn block_of_four_thousand_markers() {
    let Some(gpu) = common::gpu() else { return };
    let mut s = block();
    s.neighbors();
    let sph = Sph::new(&gpu, &s.p, s.shift.as_ref(), &s.state(), &s.start, &s.list).unwrap();
    let host = check_rates("block", &sph, &s);
    // Shifting with the divergence that the rates kernel left on the device.
    let divergence: Vec<f64> = host.iter().map(|r| r.nabla_r).collect();
    let device = sph.shifts_after_rates().unwrap();
    let sp = s.shift.unwrap();
    let state = s.shift_state();
    let cpu: Vec<Vec<f64>> = (0..s.position.len())
        .map(|i| {
            let v = shifting::velocity(&sp, &state, &divergence, &s.start, &s.list, i).unwrap();
            vec![v.x, v.y, v.z]
        })
        .collect();
    let worst = compare(
        "block shifting",
        &device
            .iter()
            .map(|v| vec![v.x, v.y, v.z])
            .collect::<Vec<_>>(),
        &cpu,
    );
    println!("block: largest shift error {worst:e} of the largest value");
}

#[test]
fn rejects_what_the_shader_cannot_do() {
    let Some(gpu) = common::gpu() else { return };
    let mut s = cfd_scenes().remove(2);
    s.neighbors();
    let mut p = s.p;
    p.consistent_gradient = true;
    p.consistent_laplacian = true;
    assert!(Sph::new(&gpu, &p, None, &s.state(), &s.start, &s.list).is_err());
    let mut list = s.list.clone();
    list[0] = 1;
    assert!(Sph::new(&gpu, &s.p, None, &s.state(), &s.start, &list).is_err());
    let sph = Sph::new(&gpu, &s.p, None, &s.state(), &s.start, &s.list).unwrap();
    assert!(sph.shifts(&[0.; 3]).is_err());
}
