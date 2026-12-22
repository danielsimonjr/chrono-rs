//! The SPH kernels of sph.wgsl against the f64 CPU path (chrono_rs::sph::cfd
//! and chrono_rs::sph::shifting), which replays the upstream C++ kernels.
//!
//! Scenes: the configurations of sph-cfd.csv and sph-shifting.csv (four
//! kernels, laminar and artificial viscosity, delta-SPH, a periodic axis, all
//! shifting methods, walls, solids, ghosts, an isolated and two coincident
//! markers; the GPU has no consistent operators, so their flags are cleared on
//! both sides), and a jittered block of 4000 fluid markers on two wall layers.
//!
//! Every input is rounded to f32 before the comparison, as the packing does, so
//! both sides read the same numbers and only the arithmetic of the shader
//! differs. A result is a sum over 30 to 130 neighbors. Its f32 error does not
//! scale with the result but with the sum of the magnitudes of the terms, which
//! is up to 400 times larger for a marker of the hydrostatic block: the terms of
//! opposite neighbors cancel.
//!
//! Tolerance: |gpu - cpu| <= ROUNDINGS u M for every value of every marker, with
//! the f32 unit roundoff u = 2^-24 and the sum of magnitudes M of
//! [Scene::rate_bounds] and [Scene::shift_bound]. One pair term is a chain of
//! about 30 rounded operations, and the roundings of the sum mostly cancel. The
//! free-surface flag may differ only where the divergence lies within its bound
//! of the threshold.
mod common;
use chrono_gpu::sph::Sph;
use chrono_rs::{
    math::Vec3,
    sph::{
        cfd::{self, Params, Rates, State},
        crm::Viscosity,
        grid::periodic_distance,
        shifting::{self, Method},
    },
};

/// Rounded operations in one pair term.
const ROUNDINGS: f64 = 32.;
/// ROUNDINGS times the unit roundoff of f32.
const UNIT: f64 = ROUNDINGS * f32::EPSILON as f64 / 2.;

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
    // Round every input to f32, as the packing does.
    fn narrow(&mut self) {
        let r = |x: f64| f64::from(x as f32);
        let v = |x: Vec3| Vec3::new(r(x.x), r(x.y), r(x.z));
        let p = &mut self.p;
        for x in [
            &mut p.h,
            &mut p.h_multiplier,
            &mut p.marker_mass,
            &mut p.volume0,
            &mut p.rho0,
            &mut p.mu0,
            &mut p.sound_speed,
            &mut p.density_delta,
            &mut p.eps_min_dis,
            &mut p.artificial_viscosity,
            &mut p.free_surface_threshold,
        ] {
            *x = r(*x);
        }
        p.gravity = v(p.gravity + p.body_force);
        p.body_force = Vec3::ZERO;
        p.periods = v(p.periods);
        if let Some(s) = &mut self.shift {
            (s.h, s.h_multiplier) = (p.h, p.h_multiplier);
            (s.marker_mass, s.eps_min_dis) = (p.marker_mass, p.eps_min_dis);
            s.periods = p.periods;
            for x in [
                &mut s.d0,
                &mut s.xsph_eps,
                &mut s.ppst_push,
                &mut s.ppst_pull,
                &mut s.diffusion_a,
                &mut s.afsm,
                &mut s.afst,
                &mut s.dt,
            ] {
                *x = r(*x);
            }
        }
        for x in self.position.iter_mut().chain(&mut self.velocity) {
            *x = v(*x);
        }
        for x in self.rho_pres_mu.iter_mut().flatten() {
            *x = r(*x);
        }
        for x in &mut self.divergence {
            *x = r(*x);
        }
    }

    // The other markers in the list of marker i: index, separation and distance.
    fn near(&self, i: usize) -> impl Iterator<Item = (usize, Vec3, f64)> + '_ {
        let range = self.start[i] as usize + 1..self.start[i + 1] as usize;
        self.list[range].iter().map(move |&j| {
            let j = j as usize;
            let (r, _) = periodic_distance(
                self.position[i],
                self.position[j],
                self.p.periods,
                self.p.eps_min_dis * self.p.h,
            );
            (j, r, r.norm())
        })
    }

    /// The error bounds of the seven rates of marker `i` (see [components]),
    /// from the magnitudes of the pair terms: no term cancels another one, and a
    /// dot product counts as the product of the lengths. The bound of the
    /// acceleration carries over to its time step.
    fn rate_bounds(&self, i: usize, rates: &Rates) -> [f64; 7] {
        let p = &self.p;
        let a = self.rho_pres_mu[i];
        if a[3] > -0.5 && a[3] < 0.5 {
            return [0.; 7];
        }
        let sph = a[3] < -0.5 && a[3] > -1.5;
        let mut acceleration = if sph { p.gravity.norm() } else { 0. };
        let (mut density, mut divergence, mut speed) = (0., 0., 0_f64);
        for (j, r, d) in self.near(i) {
            let b = self.rho_pres_mu[j];
            if a[3] > -0.5 && b[3] > -0.5 {
                continue;
            }
            let grad = p.kernel.gradient(r, p.h).norm();
            let dv = (self.velocity[i] - self.velocity[j]).norm();
            let soft = d * d + p.eps_min_dis * p.h * p.h;
            let sum = a[0] + b[0];
            let pressure = a[1].abs() / (a[0] * a[0]) + b[1].abs() / (b[0] * b[0]);
            let viscous = match p.viscosity {
                Viscosity::Laminar => 8. * p.mu0 * d / soft * dv / (sum * sum),
                _ => p.artificial_viscosity * p.sound_speed * 2. / sum * p.h * dv * d / soft,
            };
            acceleration += p.marker_mass * grad * (pressure + viscous);
            density += p.marker_mass * grad * dv;
            if p.use_delta_sph {
                let psi = 2. * p.density_delta * p.h * p.sound_speed * p.marker_mass / b[0]
                    * (a[0] - b[0]).abs()
                    / soft;
                density += psi * d * grad;
            }
            divergence += p.volume0 * d * grad;
            speed = speed.max(p.h * dv * d / soft);
        }
        let [x, y, z, _] = rates.deriv_vel_rho;
        [
            acceleration,
            acceleration,
            acceleration,
            density,
            divergence,
            rates.courant_dt * (1. + speed / p.sound_speed),
            rates.acceleration_dt * (1. + acceleration / Vec3::new(x, y, z).norm()),
        ]
        .map(|m| UNIT * m)
    }

    /// The error bound of each component of the shifting velocity of marker `i`,
    /// from the magnitudes as in [Scene::rate_bounds]. The PPST limit scales the
    /// sum of the pushes to a fixed length, and its error with it.
    fn shift_bound(&self, i: usize, divergence: f64) -> f64 {
        let p = self.shift.as_ref().unwrap();
        let a = self.rho_pres_mu[i];
        if a[3] > -0.5 {
            return 0.;
        }
        let xsph = matches!(
            p.method,
            Method::Xsph | Method::PpstXsph | Method::DiffusionXsph
        );
        let diffusion = matches!(p.method, Method::Diffusion | Method::DiffusionXsph);
        let ppst = matches!(p.method, Method::Ppst | Method::PpstXsph);
        let speed = self.velocity[i].norm();
        let (mut average, mut push, mut gradient) = (0., 0., 0.);
        let (mut pushes, mut gradients) = (Vec3::ZERO, Vec3::ZERO);
        let sphere = 1.241 * p.d0;
        for (j, r, d) in self.near(i) {
            let b = self.rho_pres_mu[j];
            let fluid = b[3] < -0.5;
            if xsph && fluid {
                let dv = (self.velocity[i] - self.velocity[j]).norm();
                average += dv * p.kernel.value(d, p.h) / (0.5 * (a[0] + b[0]));
            }
            if ppst && fluid && d < 1.25 * sphere {
                // A gap is cut at a tenth of the sphere: its size then has no rounding.
                push += if d < sphere {
                    p.ppst_push * (sphere + d) / sphere
                } else {
                    p.ppst_pull * ((sphere + d) / sphere * f64::from(d < 1.1 * sphere) + 0.1)
                };
                pushes += shifting::ppst_pair(p.d0, p.ppst_push, p.ppst_pull, r, d);
            }
            if diffusion {
                let term = p.marker_mass / b[0] * p.kernel.gradient(r, p.h);
                gradient += term.norm();
                gradients += term;
            }
        }
        let limit = (0.05 / pushes.norm()).min(1.);
        let ramp = (divergence.abs() + p.afst.abs()) / (p.afsm - p.afst);
        UNIT * (p.marker_mass * p.xsph_eps * average
            + speed * limit * push
            + p.diffusion_a * p.h * speed * (gradient + ramp * gradients.norm()))
    }

    // Round the inputs, then list for each marker the marker itself and every other marker inside the
    // support, in index order.
    fn neighbors(&mut self) {
        self.narrow();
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

// Compare each value of each marker with its bound, and print the largest error in two units: roundings of
// the magnitude sum, and the largest CPU value of the quantity in the scene.
fn compare(name: &str, gpu: &[Vec<f64>], cpu: &[Vec<f64>], bounds: &[Vec<f64>]) {
    assert_eq!(gpu.len(), cpu.len());
    let (mut roundings, mut relative) = (0_f64, 0_f64);
    for k in 0..cpu[0].len() {
        let finite = cpu.iter().map(|c| c[k].abs()).filter(|x| x.is_finite());
        let scale = finite.fold(f64::MIN_POSITIVE, f64::max);
        for (i, ((g, c), b)) in gpu.iter().zip(cpu).zip(bounds).enumerate() {
            if c[k].is_infinite() {
                assert_eq!(g[k], c[k], "{name} marker {i} value {k}");
                continue;
            }
            let error = (g[k] - c[k]).abs();
            assert!(
                error <= b[k],
                "{name} marker {i} value {k}: {} against {}, bound {:e}",
                g[k],
                c[k],
                b[k]
            );
            if error > 0. {
                roundings = roundings.max(ROUNDINGS * error / b[k]);
            }
            relative = relative.max(error / scale);
        }
    }
    println!(
        "{name}: {} markers, largest error {roundings:.2} roundings, {relative:.1e} of the largest value",
        cpu.len()
    );
}

fn check_rates(name: &str, gpu: &Sph, s: &Scene) -> Vec<Rates> {
    let device = gpu.rates().unwrap();
    let state = s.state();
    let host: Vec<Rates> = (0..s.position.len())
        .map(|i| cfd::rhs(&s.p, &state, &s.start, &s.list, i).unwrap())
        .collect();
    let bounds: Vec<Vec<f64>> = host
        .iter()
        .enumerate()
        .map(|(i, r)| s.rate_bounds(i, r).to_vec())
        .collect();
    let values =
        |r: &[Rates]| -> Vec<Vec<f64>> { r.iter().map(|r| components(r).to_vec()).collect() };
    compare(name, &values(&device), &values(&host), &bounds);
    for (i, (g, c)) in device.iter().zip(&host).enumerate() {
        assert!(
            g.free_surface == c.free_surface
                || (c.nabla_r - s.p.free_surface_threshold).abs() <= bounds[i][4],
            "{name} marker {i} flag"
        );
    }
    host
}

fn check_shifts(name: &str, device: &[Vec3], s: &Scene, divergence: &[f64]) {
    let sp = s.shift.unwrap();
    let state = s.shift_state();
    let values = |v: &[Vec3]| -> Vec<Vec<f64>> { v.iter().map(|v| vec![v.x, v.y, v.z]).collect() };
    let host: Vec<Vec3> = (0..s.position.len())
        .map(|i| shifting::velocity(&sp, &state, divergence, &s.start, &s.list, i).unwrap())
        .collect();
    let bounds: Vec<Vec<f64>> = (0..host.len())
        .map(|i| vec![s.shift_bound(i, divergence[i]); 3])
        .collect();
    compare(name, &values(device), &values(&host), &bounds);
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
            s.shift.as_mut().unwrap().compiled_quirks = quirks;
            let sph =
                Sph::new(&gpu, &s.p, s.shift.as_ref(), &s.state(), &s.start, &s.list).unwrap();
            // The device holds no divergence yet.
            assert!(sph.shifts_after_rates().is_err());
            let device = sph.shifts(&s.divergence).unwrap();
            let name = format!("sph-shifting configuration {k}, quirks {quirks}");
            check_shifts(&name, &device, &s, &s.divergence);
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
    check_shifts("block shifting", &device, &s, &divergence);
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
