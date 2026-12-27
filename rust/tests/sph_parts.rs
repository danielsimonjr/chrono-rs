//! Single functions of the SPH solver against the kernels of the C++ solver (src/tests/rust/sph-parts.sh, whose head
//! names the rows).
#[path = "common/sph_replay.rs"]
mod sph_replay;

use chrono_rs::{
    math::{Quat, Vec3},
    sph::{
        boundary::modify_pressure,
        cfd,
        crm::{self, pair_rate},
        cubic::{cubic_eigen, cubic_solve},
        grid::{copy_sorted_to_original, index_of_index, reorder_data},
        isph::{
            kernels::{
                clamp_pressure, density_error, initialize_variables, jacobi_sor_iter, subtract,
                update_and_calc_res, GradientType, HerschelBulkley, LaplacianType, OperatorForm,
                Scene,
            },
            Error, Params, Prescribed,
        },
        run::BodyState,
        types::MarkerSet,
        Kernel,
    },
};
use sph_replay::{neighbors, rows, vec3, Replay};

// Relative to max(1, |reference|): the kernels run in the same order of operations as the C++.
static REPLAY: Replay = Replay::new(1e-11);

const KERNELS: [Kernel; 4] = [
    Kernel::Quadratic,
    Kernel::CubicSpline,
    Kernel::QuinticSpline,
    Kernel::Wendland,
];

fn data() -> Vec<Vec<f64>> {
    rows(include_str!("sph-parts.csv"))
}

fn tagged(rows: &[Vec<f64>], tag: f64) -> Vec<&[f64]> {
    let own = rows.iter().filter(|r| r[0] == tag);
    own.map(|r| &r[1..]).collect()
}

fn all(actual: &[f64], expected: &[f64], what: &str) {
    assert_eq!(actual.len(), expected.len(), "{what}");
    for (a, e) in actual.iter().zip(expected) {
        REPLAY.close(*a, *e, what);
    }
}

fn length(v: Vec3) -> f64 {
    v.dot(v).sqrt()
}

fn xyz(v: Vec3) -> [f64; 3] {
    [v.x, v.y, v.z]
}

/// One scene of the fixture.
struct Case {
    params: Params,
    dt: f64,
    omega: f64,
    law: HerschelBulkley,
    position: Vec<Vec3>,
    velocity: Vec<Vec3>,
    rpm: Vec<[f64; 4]>,
    tau: Vec<(Vec3, Vec3)>,
    predicted: Vec<Vec3>,
    b3: Vec<Vec3>,
    b1: Vec<f64>,
    start: Vec<u32>,
    list: Vec<u32>,
}

impl Case {
    fn scene(&self) -> Scene<'_> {
        self.with(&self.rpm)
    }

    fn with<'a>(&'a self, rpm: &'a [[f64; 4]]) -> Scene<'a> {
        let (x, v) = (&self.position, &self.velocity);
        Scene::new(&self.params, x, v, rpm, &self.start, &self.list).unwrap()
    }

    // The volumes of calcRho_kernel, over the initial 1e-3 of the driver.
    fn volume(&self) -> Vec<f64> {
        let density = self.scene().density();
        density.iter().map(|d| d.map_or(1e-3, |d| d.1)).collect()
    }
}

fn case(rows: &[Vec<f64>], c: usize) -> Case {
    let head = tagged(rows, 70.)[c];
    let markers: Vec<&[f64]> = tagged(rows, 71.)
        .into_iter()
        .filter(|r| r[0] == c as f64)
        .collect();
    let at = |k: usize| -> Vec<Vec3> { markers.iter().map(|r| vec3(&r[k..])).collect() };
    let params = Params {
        kernel: KERNELS[head[1] as usize],
        h: head[2],
        h_multiplier: head[3],
        d0_multiplier: head[4],
        rho0: head[5],
        marker_mass: head[6],
        eps_min_dis: head[7],
        periods: Vec3::new(head[8], 0., 0.),
        ..Params::default()
    };
    let position = at(2);
    let (start, list) = neighbors(
        &position,
        params.periods,
        params.eps_min_dis * params.h,
        params.h_multiplier * params.h,
    );
    Case {
        dt: head[9],
        omega: head[10],
        law: HerschelBulkley {
            k: head[11],
            n: head[12],
            tau0: head[13],
            mu_max: head[14],
        },
        velocity: at(5),
        rpm: markers
            .iter()
            .map(|r| r[8..12].try_into().unwrap())
            .collect(),
        tau: at(12).into_iter().zip(at(15)).collect(),
        predicted: at(18),
        b3: at(21),
        b1: markers.iter().map(|r| r[24]).collect(),
        params,
        position,
        start,
        list,
    }
}

fn of(rows: &[Vec<f64>], tag: f64, c: usize) -> Vec<&[f64]> {
    let mut rows = tagged(rows, tag);
    rows.retain(|r| r[0] == c as f64);
    rows
}

// calcRho_kernel, Function_Gradient_Laplacian_Operator and PreProcessor.
#[test]
fn density_and_operators_match_the_kernels() {
    let data = data();
    for c in 0..3 {
        let case = case(&data, c);
        let scene = case.scene();
        let density = scene.density();
        for (r, d) in of(&data, 72., c).iter().zip(&density) {
            let i = r[1] as usize;
            assert_eq!(d.is_none(), case.rpm[i][3] == -2.);
            let (rho, volume) = d.unwrap_or((case.rpm[i][0], 1e-3));
            all(&[rho, volume], &r[2..], "calcRho_kernel");
        }
        let volume = case.volume();
        let op = scene.operators(&volume).unwrap();
        let value = scene.function_operator(&volume).unwrap();
        let expected = of(&data, 73., c);
        assert_eq!(expected.len(), case.list.len());
        for (e, r) in expected.iter().enumerate() {
            all(&xyz(op.gradient[e]), &r[2..5], "A_G");
            all(&[op.laplacian[e], value[e]], &r[5..], "A_L and A_f");
        }
        // PreProcessor launches both, one after the other.
        let (rpm, pre_process) = scene.pre_process();
        assert_eq!(pre_process, op);
        for (i, r) in rpm.iter().enumerate() {
            assert_eq!(r[0], density[i].map_or(case.rpm[i][0], |d| d.0));
            assert_eq!(r[1..], case.rpm[i][1..]);
        }
    }
    println!("largest error {:e}", REPLAY.largest());
}

// The forms of Function_Gradient_Laplacian_Operator that the compiled parameters never choose.
#[test]
fn other_operator_forms_match_the_kernel() {
    let data = data();
    let mut finite = [0; 5];
    for c in 0..3 {
        let case = case(&data, c);
        let (scene, volume) = (case.scene(), case.volume());
        let tensors = scene.correction_tensors(&volume).unwrap();
        let g: Vec<[f64; 9]> = tensors.iter().map(|t| t.map_or([0.; 9], |t| t.0)).collect();
        let a = scene.a_tensors(&volume, &g).unwrap();
        // The kernel leaves zeros for a boundary marker and NaN for a singular system.
        let l: Vec<[f64; 6]> = (scene.l_tensors(&volume, &a).unwrap().iter())
            .zip(&case.rpm)
            .map(|(l, r)| l.unwrap_or([if r[3] == -1. { f64::NAN } else { 0. }; 6]))
            .collect();
        let (rpm, _) = scene.pre_process();
        let scene = case.with(&rpm);
        let conservative = |gradient, laplacian| OperatorForm::Conservative {
            gradient,
            laplacian,
        };
        let forms = [
            OperatorForm::default(),
            conservative(GradientType::Sum, LaplacianType::Mass),
            conservative(GradientType::DensitySymmetric, LaplacianType::Volume),
            conservative(GradientType::VolumeSymmetric, LaplacianType::Gradient),
            OperatorForm::Corrected { g: &g, l: &l },
        ];
        let result = forms.map(|f| scene.operators_of(f, &volume).unwrap());
        for r in of(&data, 92., c) {
            let (f, e) = (r[1] as usize, r[2] as usize);
            let row = [
                xyz(result[f].gradient[e]).to_vec(),
                vec![result[f].laplacian[e]],
            ]
            .concat();
            assert_eq!(row.iter().all(|v| v.is_finite()), r[3] == 1., "{c} {f} {e}");
            if r[3] == 1. {
                finite[f] += 1;
                all(&row[..3], &r[4..7], "A_G");
                all(&row[3..], &r[7..], "A_L");
            }
        }
        assert!(scene.operators_of(forms[1], &volume[1..]).is_none());
        for (g, l) in [(&g[1..], &l[..]), (&g[..], &l[1..])] {
            assert!(scene
                .operators_of(OperatorForm::Corrected { g, l }, &volume)
                .is_none());
        }
    }
    assert!(finite[1..].iter().all(|&n| n > 1000), "{finite:?}");
    println!("largest error {:e}", REPLAY.largest());
}

// calcNormalizedRho_Gi_fillInMatrixIndices, calc_A_tensor and calc_L_tensor.
#[test]
fn correction_tensors_match_the_kernels() {
    let data = data();
    for c in 0..3 {
        let case = case(&data, c);
        let (scene, volume) = (case.scene(), case.volume());
        let tensors = scene.correction_tensors(&volume).unwrap();
        assert_eq!(tensors.iter().filter(|t| t.is_none()).count(), 1);
        for r in of(&data, 74., c) {
            let (g, normal) = tensors[r[1] as usize].unwrap();
            all(&g, &r[2..11], "G");
            all(&xyz(normal), &r[11..], "normal");
        }
        let g: Vec<[f64; 9]> = tensors.iter().map(|t| t.map_or([0.; 9], |t| t.0)).collect();
        let a = scene.a_tensors(&volume, &g).unwrap();
        for r in of(&data, 75., c) {
            all(&a[r[1] as usize], &r[2..], "A");
        }
        let l = scene.l_tensors(&volume, &a).unwrap();
        let mut solved = 0;
        for r in of(&data, 76., c) {
            // Where the C++ gives NaN the port gives None.
            assert_eq!(l[r[1] as usize].is_some(), r[2] == 1.);
            if let Some(l) = l[r[1] as usize] {
                solved += 1;
                for (a, e) in l.iter().zip(&r[3..]) {
                    REPLAY.close(*a, *e, "L");
                }
            }
        }
        assert_eq!(l.iter().flatten().count(), solved);
        assert!(scene.a_tensors(&volume, &g[1..]).is_none());
        assert!(scene.l_tensors(&volume, &a[1..]).is_none());
        assert!(scene.correction_tensors(&volume[1..]).is_none());
    }
    println!("largest error {:e}", REPLAY.largest());
}

// Viscosity_correction and UpdateDensity.
#[test]
fn viscosity_and_density_updates_match_the_kernels() {
    let data = data();
    for c in 0..3 {
        let case = case(&data, c);
        let (scene, volume) = (case.scene(), case.volume());
        let kept = scene.viscosity_correction(&case.tau, None).unwrap();
        let law = scene
            .viscosity_correction(&case.tau, Some(&case.law))
            .unwrap();
        for r in of(&data, 77., c) {
            let i = r[1] as usize;
            let got = [
                kept[i].viscosity,
                law[i].viscosity,
                law[i].strain_rate,
                law[i].shear_stress,
            ];
            all(&got, &r[2..], "Viscosity_correction");
        }
        let compiled = scene.update_density(&volume, case.dt, true).unwrap();
        let fixed = scene.update_density(&volume, case.dt, false).unwrap();
        for r in of(&data, 78., c) {
            let u = &compiled[r[1] as usize];
            all(&u.rho_pres_mu[..3], &r[2..5], "UpdateDensity");
            assert_eq!(u.mean_velocity.is_some(), r[5] == 1.);
            all(
                &xyz(u.mean_velocity.unwrap_or(Vec3::ZERO)),
                &r[6..9],
                "vis_vel",
            );
            all(&xyz(u.xsph), &r[9..], "XSPH_Vel");
        }
        assert!(compiled
            .iter()
            .zip(&fixed)
            .any(|(a, b)| (a.rho_pres_mu[0] - b.rho_pres_mu[0]).abs() > 1e-3));
        let bad = HerschelBulkley {
            mu_max: 0.,
            ..case.law
        };
        assert!(scene.viscosity_correction(&case.tau, Some(&bad)).is_none());
        assert!(scene.viscosity_correction(&case.tau[1..], None).is_none());
        assert!(scene.update_density(&volume, f64::NAN, false).is_none());
        assert!(scene.update_density(&volume[1..], 1e-3, false).is_none());
    }
    println!("largest error {:e}", REPLAY.largest());
}

// The continuity equation for v = (s x, 0, 0): d rho / dt = -rho s in a full lattice, whatever the marker volume. The
// compiled update is smaller by the volume 1e-6 m^3 and leaves the density as it is.
#[test]
fn the_density_follows_the_continuity_equation() {
    let (d0, s, dt) = (0.01, 0.5, 1e-3);
    let mut position = vec![];
    for k in -4..=4 {
        for j in -4..=4 {
            for i in -4..=4 {
                position.push(Vec3::new(f64::from(i), f64::from(j), f64::from(k)) * d0);
            }
        }
    }
    let velocity: Vec<Vec3> = position
        .iter()
        .map(|x| Vec3::new(s * x.x, 0., 0.))
        .collect();
    let rpm = vec![[1000., 0., 0.001, -1.]; position.len()];
    let p = Params {
        eps_min_dis: 0.01,
        ..Params::default()
    };
    let (start, list) = neighbors(&position, Vec3::ZERO, 0.01 * p.h, p.h_multiplier * p.h);
    let scene = Scene::new(&p, &position, &velocity, &rpm, &start, &list).unwrap();
    let volume = vec![1e-6; position.len()];
    let center = position.len() / 2;
    let rho = |quirk| scene.update_density(&volume, dt, quirk).unwrap()[center].rho_pres_mu[0];
    // The kernel gradient of the lattice is within 2 % of the identity at h = 1.2 d0.
    assert!(
        ((rho(false) - 1000.) / (-1000. * s * dt) - 1.).abs() < 0.02,
        "{}",
        rho(false)
    );
    assert!((rho(true) - 1000.).abs() < 1e-5);
}

// Initialize_Variables, Jacobi_SOR_Iter, Update_AND_Calc_Res and the functors of the pressure constraint and clamping.
#[test]
fn the_solver_parts_match_the_kernels() {
    let data = data();
    for c in 0..3 {
        let case = case(&data, c);
        let n = case.rpm.len();
        let (mut pressure, mut velocity) = (vec![-7.; n], case.velocity.clone());
        assert!(initialize_variables(
            &case.rpm,
            &case.predicted,
            &mut pressure,
            &mut velocity
        ));
        for r in of(&data, 79., c) {
            let i = r[1] as usize;
            all(&[pressure[i]], &r[2..3], "p_old");
            all(&xyz(velocity[i]), &r[3..], "vel_new");
        }
        assert!(!initialize_variables(
            &case.rpm,
            &case.predicted[1..],
            &mut pressure,
            &mut velocity
        ));
        let (start, list) = (&case.start, &case.list);
        let a: Vec<f64> = (0..n)
            .flat_map(|i| (start[i] as usize..start[i + 1] as usize).map(move |e| (i, e)))
            .map(|(i, e)| {
                if e == start[i] as usize {
                    5.
                } else {
                    (f64::from(list[e] % 3) - 1.) / 10.
                }
            })
            .collect();
        let (mut v_old, mut v_new) = (vec![Vec3::ZERO; n], vec![Vec3::ZERO; n]);
        let (mut q_old, mut q_new) = (vec![0.; n], vec![0.; n]);
        let mut residual = (0., 0.);
        for _ in 0..2 {
            assert!(jacobi_sor_iter(
                &a, &case.b3, start, list, &v_old, &mut v_new
            ));
            assert!(jacobi_sor_iter(
                &a, &case.b1, start, list, &q_old, &mut q_new
            ));
            residual = (
                update_and_calc_res(&mut v_old, &mut v_new, case.omega, length).unwrap(),
                update_and_calc_res(&mut q_old, &mut q_new, case.omega, f64::abs).unwrap(),
            );
            assert_eq!((&v_old, &q_old), (&v_new, &q_new));
        }
        let rows = of(&data, 80., c);
        for r in &rows {
            let i = r[1] as usize;
            all(&xyz(v_new[i]), &r[2..5], "V_new");
            all(&[q_new[i]], &r[5..6], "q_new");
        }
        // The step takes the maximum of Residuals.
        let largest = |k: usize| rows.iter().map(|r| r[k]).fold(0., f64::max);
        all(
            &[residual.0, residual.1],
            &[largest(6), largest(7)],
            "Residuals",
        );
        assert!(!jacobi_sor_iter(
            &a[1..],
            &case.b1,
            start,
            list,
            &q_old,
            &mut q_new
        ));
        assert!(!jacobi_sor_iter(
            &a,
            &case.b1,
            &start[1..],
            list,
            &q_old,
            &mut q_new
        ));
        assert!(update_and_calc_res(&mut q_old, &mut q_new[1..], 1., f64::abs).is_none());

        let sums = of(&data, 81., c)[0];
        let mean = case.b1.iter().sum::<f64>() / n as f64;
        let (mut b1, mut rpm) = (case.b1.clone(), case.rpm.clone());
        subtract(&mut b1, mean);
        let least = clamp_pressure(&mut rpm);
        let fluid = rpm.iter().filter(|r| r[3] < 0.).count();
        let error = density_error(&case.rpm, fluid, 1000.).unwrap();
        all(
            &[mean, least, error * fluid as f64 * 1000.],
            &sums[1..],
            "reductions",
        );
        for r in of(&data, 82., c) {
            let i = r[1] as usize;
            all(
                &[b1[i], rpm[i][1]],
                &r[2..],
                "my_Functor and my_Functor_real4y",
            );
        }
        assert_eq!(density_error(&case.rpm, 0, 1000.), None);
        assert_eq!(density_error(&case.rpm, 5, 0.), None);
    }
    println!("largest error {:e}", REPLAY.largest());
}

#[test]
fn a_scene_rejects_arrays_that_do_not_match() {
    let data = data();
    let case = case(&data, 0);
    let (p, x, v, r) = (
        &case.params,
        &case.position[..],
        &case.velocity[..],
        &case.rpm[..],
    );
    let (s, l) = (&case.start[..], &case.list[..]);
    fn bad(p: &Params, x: &[Vec3], v: &[Vec3], r: &[[f64; 4]], s: &[u32], l: &[u32]) {
        assert_eq!(
            Scene::new(p, x, v, r, s, l).err(),
            Some(Error::InvalidInput)
        );
    }
    bad(p, &[], &[], &[], &[0], &[]);
    bad(p, x, &v[1..], r, s, l);
    bad(p, x, v, &r[1..], s, l);
    bad(p, x, v, r, &s[1..], l);
    bad(p, x, v, r, s, &l[1..]);
    bad(&Params { h: 0., ..*p }, x, v, r, s, l);
    bad(&Params { rel_tol: -1., ..*p }, x, v, r, s, l);
    let mut list = l.to_vec();
    list[1] = x.len() as u32;
    bad(p, x, v, r, s, &list);
    let mut list = l.to_vec();
    list.swap(0, 1);
    bad(p, x, v, r, s, &list);
    let mut far = x.to_vec();
    far[3].y = f64::INFINITY;
    bad(p, &far, v, r, s, l);
}

fn cfd_params(kernel: f64, h: f64, mass: f64) -> cfd::Params {
    let mut v = vec![0.; cfd::Params::VALUES];
    v[0] = kernel;
    v[5..12].copy_from_slice(&[h, 2., mass, 8e-6, 1000., 0., 10.]);
    v[13] = 0.01;
    cfd::Params::from_values(&v).unwrap()
}

// GradientOperator, LaplacianOperator and CrmCalcDvDt_D.
#[test]
fn pair_functions_match_the_cpp() {
    let data = data();
    for r in tagged(&data, 83.) {
        let p = cfd_params(r[0], r[1], r[2]);
        let (g, l): ([f64; 9], [f64; 9]) =
            (r[3..12].try_into().unwrap(), r[12..21].try_into().unwrap());
        let sep = vec3(&r[21..]);
        let gradient = cfd::gradient_operator(&p, &g, sep, r[24], r[25], r[26]);
        all(&xyz(gradient), &r[27..30], "GradientOperator");
        let laplacian = cfd::laplacian_operator(&p, &l, sep, r[24], r[25], r[26]);
        all(&laplacian, &r[30..], "LaplacianOperator");
    }
    for r in tagged(&data, 84.) {
        let mut v = [0.; 34];
        v[1..13].copy_from_slice(&[
            r[1], r[0], r[2], r[9], r[3], 2., r[4], 1700., r[5], r[6], r[7], r[8],
        ]);
        v[13..15].copy_from_slice(&[1e5, 1e5]);
        let p = crm::Params::from_values(&v).unwrap();
        let sep = vec3(&r[10..]);
        let d = length(sep);
        let marker = |k: usize| {
            let rpm = [r[k + 3], r[k + 4], 0., r[k + 5]];
            (vec3(&r[k..]), rpm, (vec3(&r[k + 6..]), vec3(&r[k + 9..])))
        };
        let (a, b) = (marker(13), marker(25));
        let mut most = 0.01;
        let w = |d| p.kernel.value(d, p.h);
        let grad = p.kernel.gradient(sep, p.h);
        let rate = pair_rate(
            &p,
            1. / w(p.d0),
            w(d),
            grad,
            sep,
            d,
            a.0,
            b.0,
            a.1,
            b.1,
            a.2,
            b.2,
            &mut most,
        );
        all(&rate, &r[37..41], "CrmCalcDvDt_D");
        all(&[most], &r[41..], "max_vel_diff");
    }
    println!("largest error {:e}", REPLAY.largest());
}

#[test]
fn cubics_match_the_compiled_quirks_and_solve_the_equation() {
    let data = data();
    let (mut dropped, mut complex) = (0, 0);
    for r in tagged(&data, 85.) {
        let (a, b, c, d) = (r[0], r[1], r[2], r[3]);
        all(
            &cubic_solve(a, b, c, d, true).unwrap(),
            &r[4..],
            "CubicSolve",
        );
        let Some(x) = cubic_solve(a, b, c, d, false) else {
            complex += 1;
            continue;
        };
        dropped += usize::from(r[4..] == [0.; 3]);
        // The cosines carry an error in proportion to the largest root, so the residual scales with
        // the terms of the polynomial at that size.
        let top = x.iter().fold(0., |m: f64, x| m.max(x.abs()));
        let size = (a * top * top * top).abs() + (b * top * top).abs() + (c * top).abs() + d.abs();
        for x in x {
            assert!(
                (((a * x + b) * x + c) * x + d).abs() < 1e-14 * size,
                "{r:?}: {x}"
            );
        }
        // The compiled roots, where it finds any, carry the short pi and the offset of 1e-9.
        if r[4] != 0. && c * c != 25. && d.abs() > 4. {
            assert!((x[0] - r[4]).abs() < 1e-6, "{r:?}: {x:?}");
        }
    }
    // Only the two cubics with a pair of complex roots have no solution; the C++ drops many more.
    assert_eq!(complex, 2);
    assert!(dropped > 15, "{dropped}");
    for r in tagged(&data, 86.) {
        let (p, q) = (vec3(r), vec3(&r[3..]));
        all(
            &xyz(cubic_eigen(p, q, true).unwrap()),
            &r[6..],
            "CubicEigen",
        );
        let v = cubic_eigen(p, q, false).unwrap();
        assert!(v.dot(p).abs() < 1e-14 && v.dot(q).abs() < 1e-14 && (length(v) - 1.).abs() < 1e-15);
        assert!(length(v - vec3(&r[6..])) < 1e-6);
    }
}

#[test]
fn pressures_across_the_box_match_modify_pressure() {
    let data = data();
    for r in tagged(&data, 87.) {
        let p = modify_pressure(r[0], vec3(&r[1..]), vec3(&r[4..]), vec3(&r[7..]));
        all(&[p], &r[10..], "modifyPressure");
    }
}

// reorderDataD, CopySortedToOriginalISPH_D and calIndexOfIndex.
#[test]
fn copies_between_the_arrays_match_the_kernels() {
    let data = data();
    let case = case(&data, 0);
    let n = case.rpm.len();
    let index = tagged(&data, 90.);
    let order: Vec<u32> = index.iter().map(|r| r[1] as u32).collect();
    let (fluid, walls) = (index[0][4] as usize, index[0][5] as usize);
    for (r, (i, wall)) in index.iter().zip(index_of_index(&order, fluid, walls)) {
        assert_eq!((f64::from(i), f64::from(wall)), (r[2], r[3]));
    }
    let flat = |i: usize| -> Vec<f64> {
        let (x, v, t) = (xyz(case.position[i]), xyz(case.velocity[i]), case.tau[i]);
        [&x[..], &v, &case.rpm[i], &xyz(t.0), &xyz(t.1)].concat()
    };
    let original: Vec<[f64; 16]> = (0..n).map(|i| flat(i).try_into().unwrap()).collect();
    let sorted = reorder_data(&order, &original).unwrap();
    let extra: Vec<[f64; 4]> = (0..n)
        .map(|i| [i as f64, 2. * i as f64, 3. * i as f64, (i % 3) as f64])
        .collect();
    let extra = reorder_data(&order, &extra).unwrap();
    for r in tagged(&data, 88.) {
        let k = r[1] as usize;
        assert_eq!(order[k], r[2] as u32);
        // The kernel moves the stresses of a CRM problem only, and pcEvSv with them.
        let stresses = 13 + 6 * usize::from(r[0] == 1.);
        assert_eq!(sorted[k][..stresses - 3], r[3..stresses]);
        if r[0] == 1. {
            assert_eq!(extra[k][..3], r[19..22]);
        } else {
            assert_eq!(r[13..22], [0.; 9]);
        }
        assert_eq!(extra[k][3], r[22]);
    }
    let codes: Vec<f64> = sorted.iter().map(|s| s[9]).collect();
    let sorted: Vec<[f64; 24]> = (0..n)
        .map(|k| {
            let mut s = sorted[k].map(|x| 2. * x).to_vec();
            s[9] = codes[k];
            let k = k as f64;
            s.extend([k, k + 1., k + 2., k + 3., -k, -k - 1., -k - 2., -k - 3.]);
            s.try_into().unwrap()
        })
        .collect();
    let expected = tagged(&data, 89.);
    let mut copied = vec![];
    for (g, set) in MarkerSet::ALL.into_iter().enumerate() {
        let mut out = vec![[-1.; 24]; n];
        assert!(copy_sorted_to_original(
            set,
            &codes,
            &order,
            n - 5,
            &sorted,
            &mut out
        ));
        for (i, o) in out.iter().enumerate() {
            assert_eq!(o[..], expected[g * n + i][2..], "{set:?} {i}");
        }
        copied.push(out.iter().filter(|o| o[0] != -1.).count());
    }
    assert!(
        copied.windows(2).all(|w| w[0] != w[1]) && copied[6] == n - 5,
        "{copied:?}"
    );
    let mut out = vec![[-1.; 24]; n];
    let all = MarkerSet::All;
    assert!(!copy_sorted_to_original(
        all,
        &codes,
        &order,
        n + 1,
        &sorted,
        &mut out
    ));
    assert!(!copy_sorted_to_original(
        all,
        &codes[1..],
        &order,
        n,
        &sorted,
        &mut out
    ));
    assert!(!copy_sorted_to_original(
        all,
        &codes,
        &order,
        n,
        &sorted[1..],
        &mut out
    ));
    assert!(!copy_sorted_to_original(
        all,
        &codes,
        &order,
        n,
        &sorted,
        &mut out[1..]
    ));
    assert!(out.iter().flatten().all(|&x| x == -1.));
    assert!(reorder_data(&order, &extra[1..]).is_none());
}

// BCE_Vel_Acc: Prescribed.
#[test]
fn prescribed_motions_match_the_cpp() {
    let mut differ = 0;
    let data = data();
    for r in tagged(&data, 91.) {
        let local = vec3(&r[25..]);
        let got = match r[0] as usize {
            0 => Prescribed::default(),
            1 => {
                let state = BodyState {
                    orientation: Quat {
                        w: r[1],
                        x: r[2],
                        y: r[3],
                        z: r[4],
                    },
                    velocity: vec3(&r[5..]),
                    acceleration: vec3(&r[8..]),
                    angular_velocity: vec3(&r[11..]),
                    angular_acceleration: vec3(&r[14..]),
                    ..BodyState::default()
                };
                Prescribed::rigid(&state, local)
            }
            2 => {
                let nodes = |k: usize| [vec3(&r[k..]), vec3(&r[k + 3..])];
                let (v, a) = (nodes(1), nodes(10));
                // The documented weights: node 0 at the element coordinate 0, node 1 at 1.
                let end = |t| Prescribed::mesh(v, a, Vec3::new(t, 0., 0.), false).velocity;
                assert_eq!((end(0.), end(1.)), (v[0], v[1]));
                let swapped = Prescribed::mesh(v, a, local, true);
                differ += usize::from(Prescribed::mesh(v, a, local, false) != swapped);
                swapped
            }
            _ => {
                let nodes = |k: usize| [0, 3, 6].map(|j| vec3(&r[k + j..]));
                Prescribed::mesh(nodes(1), nodes(10), local, false)
            }
        };
        all(&xyz(got.velocity), &r[19..22], "V_prescribed");
        all(&xyz(got.acceleration), &r[22..25], "bceAcc");
    }
    assert_eq!(differ, 10);
    println!("largest error {:e}", REPLAY.largest());
}
