//! The boundary kernels of sph.wgsl (kernelSupport, boundary) against the f64
//! CPU path (chrono_rs::sph::boundary), which replays the upstream kernels of
//! SphForceWCSPH.cu (calcKernelSupport_D, CfdAdamiBC_D, CrmAdamiBC_D,
//! CfdHolmesBC_D, CrmHolmesBC_D).
//!
//! Scenes: the three configurations of sph-boundary.csv (cubic and Tait,
//! quintic and isothermal with a periodic axis, Wendland and Tait with a base
//! pressure; walls, a moving solid and isolated boundary markers) and a block
//! of 864 fluid markers on two wall layers beside an accelerating solid, each
//! with Adami and Holmes, fluid and granular.
//!
//! Every input is rounded to f32 before the comparison, so both sides read the
//! same numbers and only the arithmetic of the shader differs. A result is a
//! weighted mean over the fluid neighbors, and its f32 error scales with the
//! weighted mean of the magnitudes of the terms, not with the result.
//!
//! Tolerance: |gpu - cpu| <= ROUNDINGS u M for every value of every marker,
//! with the f32 unit roundoff u = 2^-24 and the magnitude M of [bounds]: for a
//! velocity the prescribed velocity twice plus the mean (Adami) or largest
//! (Holmes) fluid speed; for a pressure or stress the mean of the magnitudes of
//! the neighbor values and the hydrostatic terms; for a density that of the
//! pressure times the slope of the equation of state, plus the density. A
//! mean weights each term with w + W(0) over the sum of the weights w: a kernel
//! value takes some 20 roundings, and near the edge of the support its error is
//! a few roundings of W(0), not of w, since (2 - q) cancels. The Holmes velocity
//! depends on the support sums through a ratio of depths, which gets the same
//! factor W(0) over the sum of the weights.
mod common;
use chrono_gpu::sph::SphBoundary;
use chrono_rs::{
    math::Vec3,
    sph::{
        boundary::{self, Markers, Method, Output, Params, Problem},
        grid::periodic_distance,
        Eos,
    },
};

/// Rounded operations in one weighted term.
const ROUNDINGS: f64 = 32.;
/// ROUNDINGS times the unit roundoff of f32.
const UNIT: f64 = ROUNDINGS * f32::EPSILON as f64 / 2.;

struct Scene {
    p: Params,
    position: Vec<Vec3>,
    velocity: Vec<Vec3>,
    rho_pres_mu: Vec<[f64; 4]>,
    tau_diag: Vec<Vec3>,
    tau_off: Vec<Vec3>,
    acceleration: Vec<Vec3>,
    start: Vec<u32>,
    list: Vec<u32>,
}

fn f32v(v: Vec3) -> Vec3 {
    Vec3::new(
        f64::from(v.x as f32),
        f64::from(v.y as f32),
        f64::from(v.z as f32),
    )
}

impl Scene {
    fn markers(&self) -> Markers<'_> {
        Markers {
            position: &self.position,
            velocity: &self.velocity,
            rho_pres_mu: &self.rho_pres_mu,
            tau_diag: &self.tau_diag,
            tau_off: &self.tau_off,
            acceleration: &self.acceleration,
        }
    }

    // Round every input to f32, then list for each marker the marker itself and every other marker
    // inside the support, in index order.
    fn finish(mut self) -> Self {
        for v in [
            &mut self.position,
            &mut self.velocity,
            &mut self.tau_diag,
            &mut self.tau_off,
            &mut self.acceleration,
        ] {
            v.iter_mut().for_each(|x| *x = f32v(*x));
        }
        for r in &mut self.rho_pres_mu {
            *r = r.map(|x| f64::from(x as f32));
        }
        let p = &mut self.p;
        for x in [
            &mut p.h,
            &mut p.h_multiplier,
            &mut p.eps_min_dis,
            &mut p.rho0,
            &mut p.sound_speed,
            &mut p.base_pressure,
        ] {
            *x = f64::from(*x as f32);
        }
        p.gravity = f32v(p.gravity);
        p.periods = f32v(p.periods);
        let radius = self.p.h_multiplier * self.p.h;
        let n = self.position.len();
        for i in 0..n {
            self.start.push(self.list.len() as u32);
            self.list.push(i as u32);
            for j in (0..n).filter(|&j| j != i) {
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
        self
    }

    /// The magnitudes M of the velocity, density, pressure, stress diagonal and off-diagonal of
    /// marker i (see the module documentation).
    fn bounds(&self, i: usize, method: Method) -> [f64; 5] {
        let p = &self.p;
        let a = self.rho_pres_mu[i];
        let prescribed = if a[3] > 0.5 {
            self.velocity[i].norm()
        } else {
            0.
        };
        let accel = (p.gravity - self.acceleration[i]).norm();
        let w0 = p.kernel.value(0., p.h);
        let (mut w_sum, mut speed, mut fastest, mut pres, mut diag, mut off) =
            (0., 0., 0_f64, 0., 0., 0.);
        let range = self.start[i] as usize + 1..self.start[i + 1] as usize;
        for &j in &self.list[range] {
            let j = j as usize;
            let b = self.rho_pres_mu[j];
            if b[3] > -0.5 {
                continue;
            }
            let (r, _) = periodic_distance(
                self.position[i],
                self.position[j],
                p.periods,
                p.eps_min_dis * p.h,
            );
            let w = p.kernel.value(r.norm(), p.h);
            // The error of a kernel value is absolute: near the edge of the support (2 - q) cancels.
            let e = w + w0;
            let hydro = accel * r.norm() * b[0];
            w_sum += w;
            speed += self.velocity[j].norm() * e;
            fastest = fastest.max(self.velocity[j].norm());
            pres += (b[1].abs() + hydro) * e;
            diag += (self.tau_diag[j].norm() + hydro) * e;
            off += self.tau_off[j].norm() * e;
        }
        if w_sum <= 1e-8 {
            return [0.; 5];
        }
        let velocity = 2. * prescribed
            + if method == Method::Adami {
                speed / w_sum
            } else {
                2. * fastest * w0 / w_sum
            };
        let pressure = pres / w_sum;
        // The slope of the equation of state at the extrapolated pressure.
        let rho = p
            .eos
            .density(pressure, p.rho0, p.sound_speed, p.base_pressure)
            .abs()
            .max(p.rho0);
        let slope = match p.eos {
            Eos::Isothermal => 1. / (p.sound_speed * p.sound_speed),
            Eos::Tait => rho / (p.rho0 * p.sound_speed * p.sound_speed),
        };
        [
            velocity,
            rho + 7. * slope * pressure,
            pressure,
            diag / w_sum,
            off / w_sum,
        ]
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

fn empty(p: Params) -> Scene {
    Scene {
        p,
        position: Vec::new(),
        velocity: Vec::new(),
        rho_pres_mu: Vec::new(),
        tau_diag: Vec::new(),
        tau_off: Vec::new(),
        acceleration: Vec::new(),
        start: Vec::new(),
        list: Vec::new(),
    }
}

// The configurations of sph-boundary.csv.
fn csv_scenes() -> Vec<Scene> {
    let mut scenes: Vec<Scene> = Vec::new();
    for r in rows(include_str!("../../tests/sph-boundary.csv")) {
        match r[0] as u32 {
            40 => scenes.push(empty(Params::from_values(&r[2..16]).unwrap())),
            41 => {
                let s = scenes.last_mut().unwrap();
                s.position.push(v3(&r[3..6]));
                s.velocity.push(v3(&r[6..9]));
                s.rho_pres_mu.push([r[9], r[10], r[11], r[12]]);
                s.tau_diag.push(v3(&r[13..16]));
                s.tau_off.push(v3(&r[16..19]));
                s.acceleration.push(v3(&r[19..22]));
            }
            _ => {}
        }
    }
    scenes.into_iter().map(Scene::finish).collect()
}

// A jittered block of 12 x 12 x 6 fluid markers above two wall layers, beside a column of solid
// markers with a prescribed velocity and acceleration.
fn block() -> Scene {
    let mut v = [0.; Params::VALUES];
    v[..14].copy_from_slice(&[
        1., 0.012, 2., 0.01, 0., 0., -9.81, 0., 1000., 40., 0., 0., 0., 0.,
    ]);
    let mut s = empty(Params::from_values(&v).unwrap());
    let d0 = 0.01;
    let mut seed = 12345_u64;
    let mut rnd = |a: f64, b: f64| {
        seed = seed
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        a + (b - a) * (seed >> 11) as f64 / 9007199254740992.
    };
    let add = |s: &mut Scene, x: Vec3, code: f64, rnd: &mut dyn FnMut(f64, f64) -> f64| {
        let depth = 0.06 - x.z;
        let pressure = 1000. * 9.81 * depth + rnd(-50., 50.);
        s.position.push(x);
        s.velocity
            .push(Vec3::new(rnd(-0.3, 0.3), rnd(-0.3, 0.3), rnd(-0.3, 0.3)));
        s.rho_pres_mu
            .push([1000. + rnd(-5., 5.), pressure, 0., code]);
        s.tau_diag.push(Vec3::new(
            -pressure + rnd(-30., 30.),
            -pressure + rnd(-30., 30.),
            -pressure + rnd(-30., 30.),
        ));
        s.tau_off
            .push(Vec3::new(rnd(-40., 40.), rnd(-40., 40.), rnd(-40., 40.)));
        s.acceleration.push(if code > 0.5 {
            Vec3::new(rnd(-3., 3.), 0., rnd(-3., 3.))
        } else {
            Vec3::ZERO
        });
    };
    for k in 0..6 {
        for j in 0..12 {
            for i in 0..12 {
                let jitter = Vec3::new(rnd(-0.1, 0.1), rnd(-0.1, 0.1), rnd(-0.1, 0.1)) * d0;
                let x = Vec3::new(i as f64 + 0.5, j as f64 + 0.5, k as f64 + 0.5) * d0 + jitter;
                add(&mut s, x, -1., &mut rnd);
            }
        }
    }
    for k in 0..2 {
        for j in -2..14 {
            for i in -2..14 {
                add(
                    &mut s,
                    Vec3::new(i as f64 + 0.5, j as f64 + 0.5, -(k as f64) - 0.5) * d0,
                    0.,
                    &mut rnd,
                );
            }
        }
    }
    for k in 0..6 {
        for j in 4..8 {
            add(
                &mut s,
                Vec3::new(12.5, j as f64 + 0.5, k as f64 + 0.5) * d0,
                1.,
                &mut rnd,
            );
        }
    }
    s.finish()
}

fn compare(gpu: &chrono_gpu::Gpu, s: &Scene, method: Method, problem: Problem) -> f64 {
    let m = s.markers();
    let cpu = boundary::apply(&s.p, method, problem, &m, &s.start, &s.list).unwrap();
    let dev = SphBoundary::new(gpu, &s.p, method, problem, &m, &s.start, &s.list).unwrap();
    let out = dev.apply().unwrap();
    assert_eq!(out.len(), cpu.len());
    let mut worst = 0_f64;
    let mut boundary_markers = 0;
    for (i, (g, c)) in out.iter().zip(&cpu).enumerate() {
        let fluid = s.rho_pres_mu[i][3] < -0.5;
        boundary_markers += usize::from(!fluid);
        let b = if fluid { [0.; 5] } else { s.bounds(i, method) };
        let check = |x: f64, y: f64, scale: f64, what: &str| -> f64 {
            // A fluid marker and an untrusted boundary marker keep or clear values exactly (in f32).
            let tolerance = UNIT * scale
                + (y.abs() * f64::from(f32::EPSILON)).max(f64::from(f32::MIN_POSITIVE));
            assert!(
                (x - y).abs() <= tolerance,
                "{method:?} {problem:?} marker {i} {what}: {x} against {y} (bound {tolerance})"
            );
            if scale > 0. {
                (x - y).abs() / scale
            } else {
                0.
            }
        };
        let v = |g: Vec3, c: Vec3, scale, what| {
            [
                check(g.x, c.x, scale, what),
                check(g.y, c.y, scale, what),
                check(g.z, c.z, scale, what),
            ]
            .into_iter()
            .fold(0., f64::max)
        };
        let Output {
            velocity,
            density,
            pressure,
            tau_diag,
            tau_off,
        } = *g;
        worst = worst
            .max(v(velocity, c.velocity, b[0], "velocity"))
            .max(check(density, c.density, b[1], "density"))
            .max(check(pressure, c.pressure, b[2], "pressure"))
            .max(v(tau_diag, c.tau_diag, b[3], "stress diagonal"))
            .max(v(tau_off, c.tau_off, b[4], "stress off-diagonal"));
    }
    assert!(boundary_markers > 0);
    worst
}

#[test]
fn boundary_kernels_match_the_f64_path() {
    let Some(gpu) = common::gpu() else { return };
    let mut worst = 0_f64;
    let scenes: Vec<Scene> = csv_scenes().into_iter().chain([block()]).collect();
    assert_eq!(scenes.len(), 4);
    for s in &scenes {
        for method in [Method::Adami, Method::Holmes] {
            for problem in [Problem::Cfd, Problem::Crm] {
                worst = worst.max(compare(&gpu, s, method, problem));
            }
        }
    }
    println!("largest error over its magnitude bound: {worst:e} (limit {UNIT:e})");
}

#[test]
fn kernel_support_matches_the_f64_path() {
    let Some(gpu) = common::gpu() else { return };
    for s in csv_scenes().iter().chain([&block()]) {
        let m = s.markers();
        let dev = SphBoundary::new(
            &gpu,
            &s.p,
            Method::Holmes,
            Problem::Cfd,
            &m,
            &s.start,
            &s.list,
        )
        .unwrap();
        for (i, g) in dev.support().unwrap().iter().enumerate() {
            let c = boundary::kernel_support(&s.p, &m, &s.start, &s.list, i).unwrap();
            for k in 0..2 {
                assert!(
                    (g[k] - c[k]).abs() <= UNIT * c[0],
                    "marker {i}: {g:?} against {c:?}"
                );
            }
        }
    }
}

#[test]
fn invalid_boundary_input_is_rejected() {
    let Some(gpu) = common::gpu() else { return };
    let s = &csv_scenes()[0];
    let m = s.markers();
    let mut start = s.start.clone();
    start[1] += 1;
    assert!(
        SphBoundary::new(&gpu, &s.p, Method::Adami, Problem::Cfd, &m, &start, &s.list).is_err()
    );
    let short = Markers {
        tau_off: &s.tau_off[1..],
        ..m
    };
    assert!(SphBoundary::new(
        &gpu,
        &s.p,
        Method::Adami,
        Problem::Cfd,
        &short,
        &s.start,
        &s.list
    )
    .is_err());
    let mut huge = s.velocity.clone();
    huge[0].x = 1e39;
    let far = Markers {
        velocity: &huge,
        ..m
    };
    assert!(SphBoundary::new(
        &gpu,
        &s.p,
        Method::Holmes,
        Problem::Crm,
        &far,
        &s.start,
        &s.list
    )
    .is_err());
}
