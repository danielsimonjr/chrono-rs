//! Single functions of the SPH solver on their own: the kernels of the implicit step
//! (`sph::isph::kernels`), the prescribed motion of the boundary markers, the pair operators, the
//! unused helpers of SphForceWCSPH.cu and the copies between the original and the sorted arrays.
//! The caller writes the input block with `mesh_values` and reads the result with `output_buffer`.
//! Every function returns the number of result values, or zero for a rejected input.
use super::{
    geometry::{index, DATA},
    sph::{publish, vec3},
};
use crate::math::{Quat, Vec3};
use crate::sph::{
    boundary, cfd, crm, cubic, grid,
    isph::{
        kernels::{self, HerschelBulkley, OperatorForm, Scene},
        Params, Prescribed,
    },
    length,
    run::BodyState,
    types::MarkerSet,
    Kernel,
};

/// Values of a marker in the block of [sph_isph_kernels], and the largest numbers of markers and
/// of list entries: a call then stays below 96 MiB of memory.
const MARKER: usize = 23;
const MAX_MARKERS: usize = 1 << 14;
const MAX_LIST: usize = 1 << 17;
/// Largest number of values that the copies between the arrays take.
const MAX_COPY: usize = 1 << 20;

const KERNELS: [Kernel; 4] = [
    Kernel::Quadratic,
    Kernel::CubicSpline,
    Kernel::QuinticSpline,
    Kernel::Wendland,
];

fn put(out: &mut Vec<f64>, v: Vec3) {
    out.extend([v.x, v.y, v.z]);
}

/// The kernels of the implicit step for `count` markers. Input: kernel, h, h multiplier, d0
/// multiplier, rest density, eps, periods (3), dt, omega, sweeps, number of fluid markers, law
/// flag, HB k, n, tau0 and largest viscosity (18 values); position, velocity, density, pressure,
/// viscosity, code, stress (6), predicted velocity, right-hand side (3) and right-hand side of
/// each marker (23); the `count + 1` list offsets, the lists, a matrix value for each list entry.
///
/// Output: for each marker its volume and density flag, density, volume, correction flag, G (9),
/// normal (3), A (27), L flag, L (6), viscosity, strain rate, shear stress, updated density,
/// pressure, viscosity, mean flag, mean velocity (3), XSPH velocity (3), initial pressure and
/// velocity (3), the Jacobi iterates (3 and 1), the constrained right-hand side and the clamped
/// pressure (73 values); then for each list entry `A_G` (3), `A_L` and `A_f`; then the residuals of
/// the two Jacobi iterations, the mean right-hand side, the least pressure and the density error.
#[no_mangle]
pub extern "C" fn sph_isph_kernels(count: usize, compiled_quirks: bool) -> usize {
    DATA.with_borrow(|v| isph_kernels(v, count, compiled_quirks))
        .map_or(0, publish)
}

// The parsed input block of [sph_isph_kernels].
struct Input<'a> {
    params: Params,
    position: Vec<Vec3>,
    velocity: Vec<Vec3>,
    predicted: Vec<Vec3>,
    b3: Vec<Vec3>,
    b1: Vec<f64>,
    rpm: Vec<[f64; 4]>,
    tau: Vec<(Vec3, Vec3)>,
    start: Vec<u32>,
    list: Vec<u32>,
    matrix: &'a [f64],
    dt: f64,
    omega: f64,
    sweeps: usize,
    num_fluid: usize,
    law: Option<HerschelBulkley>,
}

fn input(v: &[f64], n: usize) -> Option<Input<'_>> {
    if n == 0 || n > MAX_MARKERS || !v.iter().all(|x| x.is_finite()) {
        return None;
    }
    let (head, rest) = v.split_at_checked(18)?;
    let (body, rest) = rest.split_at_checked(MARKER * n)?;
    let (offsets, rest) = rest.split_at_checked(n + 1)?;
    let entries = rest.len() / 2;
    if !rest.len().is_multiple_of(2) || entries > MAX_LIST {
        return None;
    }
    let (list, matrix) = rest.split_at(entries);
    let indices =
        |v: &[f64]| -> Option<Vec<u32>> { v.iter().map(|&x| index(x).map(|i| i as u32)).collect() };
    let at = |k: usize| -> Vec<Vec3> { (0..n).map(|i| vec3(&body[MARKER * i + k..])).collect() };
    Some(Input {
        params: Params {
            kernel: *KERNELS.get(index(head[0])?)?,
            h: head[1],
            h_multiplier: head[2],
            d0_multiplier: head[3],
            rho0: head[4],
            eps_min_dis: head[5],
            periods: vec3(&head[6..]),
            ..Params::default()
        },
        position: at(0),
        velocity: at(3),
        predicted: at(16),
        b3: at(19),
        b1: (0..n).map(|i| body[MARKER * i + 22]).collect(),
        rpm: (0..n)
            .map(|i| {
                let r = &body[MARKER * i + 6..];
                [r[0], r[1], r[2], r[3]]
            })
            .collect(),
        tau: at(10).into_iter().zip(at(13)).collect(),
        start: indices(offsets)?,
        list: indices(list)?,
        matrix,
        dt: head[9],
        omega: head[10],
        sweeps: index(head[11]).filter(|s| *s <= 1000)?,
        num_fluid: index(head[12]).filter(|m| *m <= n)?,
        law: (index(head[13]).filter(|f| *f <= 1)? == 1).then(|| HerschelBulkley {
            k: head[14],
            n: head[15],
            tau0: head[16],
            mu_max: head[17],
        }),
    })
}

/// `Function_Gradient_Laplacian_Operator` in another form, for the input block of
/// [sph_isph_kernels]: conservative with `gradient_type` 0 to 3 and `laplacian_type` 0 to 2, or
/// with the correction tensors for the gradient type -1. The densities are those of
/// `calcRho_kernel`. For each list entry whether its values are finite, `A_G` (3) and `A_L`, zeros
/// where they are not.
#[no_mangle]
pub extern "C" fn sph_isph_operators(count: usize, gradient: i32, laplacian: i32) -> usize {
    DATA.with_borrow(|v| isph_operators(v, count, gradient, laplacian))
        .map_or(0, publish)
}

fn isph_operators(v: &[f64], n: usize, gradient: i32, laplacian: i32) -> Option<Vec<f64>> {
    use kernels::{GradientType, LaplacianType};
    let i = input(v, n)?;
    let scene = |rpm| Scene::new(&i.params, &i.position, &i.velocity, rpm, &i.start, &i.list).ok();
    let first = scene(&i.rpm)?;
    let mut rpm = i.rpm.clone();
    let mut volume = vec![1e-3; n];
    for (k, d) in first.density().into_iter().enumerate() {
        if let Some((rho, v)) = d {
            (rpm[k][0], volume[k]) = (rho, v);
        }
    }
    let laplacian = match laplacian {
        0 => LaplacianType::Gradient,
        1 => LaplacianType::Mass,
        2 => LaplacianType::Volume,
        _ => return None,
    };
    let (mut g, mut l) = (Vec::new(), Vec::new());
    let gradient = match gradient {
        -1 => None,
        0 => Some(GradientType::Difference),
        1 => Some(GradientType::Sum),
        2 => Some(GradientType::DensitySymmetric),
        3 => Some(GradientType::VolumeSymmetric),
        _ => return None,
    };
    let form = match gradient {
        Some(gradient) => OperatorForm::Conservative {
            gradient,
            laplacian,
        },
        None => {
            let tensors = first.correction_tensors(&volume)?;
            g.extend(tensors.iter().map(|t| t.map_or([0.; 9], |t| t.0)));
            let a = first.a_tensors(&volume, &g)?;
            // The kernel leaves zeros for a boundary marker and NaN for a singular system.
            let solved = first.l_tensors(&volume, &a)?;
            l.extend(
                (solved.iter().zip(&rpm))
                    .map(|(l, r)| l.unwrap_or([if r[3] == -1. { f64::NAN } else { 0. }; 6])),
            );
            OperatorForm::Corrected { g: &g, l: &l }
        }
    };
    let op = scene(&rpm)?.operators_of(form, &volume)?;
    let mut out = Vec::with_capacity(5 * i.list.len());
    for (a, l) in op.gradient.iter().zip(&op.laplacian) {
        let row = [1., a.x, a.y, a.z, *l];
        out.extend(if row.iter().all(|v| v.is_finite()) {
            row
        } else {
            [0.; 5]
        });
    }
    Some(out)
}

fn isph_kernels(v: &[f64], n: usize, quirks: bool) -> Option<Vec<f64>> {
    let Input {
        params: p,
        position,
        velocity,
        predicted,
        b3,
        mut b1,
        mut rpm,
        tau,
        start,
        list,
        matrix,
        dt,
        omega,
        sweeps,
        num_fluid,
        law,
    } = input(v, n)?;
    let entries = list.len();
    let scene = Scene::new(&p, &position, &velocity, &rpm, &start, &list).ok()?;
    let density = scene.density();
    let volume: Vec<f64> = density.iter().map(|d| d.map_or(1e-3, |d| d.1)).collect();
    let tensors = scene.correction_tensors(&volume)?;
    let g: Vec<[f64; 9]> = tensors.iter().map(|t| t.map_or([0.; 9], |t| t.0)).collect();
    let a = scene.a_tensors(&volume, &g)?;
    let l = scene.l_tensors(&volume, &a)?;
    let flow = scene.viscosity_correction(&tau, law.as_ref())?;
    let update = scene.update_density(&volume, dt, quirks)?;
    let op = scene.operators(&volume)?;
    let value = scene.function_operator(&volume)?;
    let mut pressure = vec![0.; n];
    let mut moved = velocity.clone();
    if !kernels::initialize_variables(&rpm, &predicted, &mut pressure, &mut moved) {
        return None;
    }
    let (mut v_old, mut v_new) = (vec![Vec3::ZERO; n], vec![Vec3::ZERO; n]);
    let (mut q_old, mut q_new) = (vec![0.; n], vec![0.; n]);
    let mut residual = [0.; 2];
    for _ in 0..sweeps {
        let swept = kernels::jacobi_sor_iter(matrix, &b3, &start, &list, &v_old, &mut v_new)
            && kernels::jacobi_sor_iter(matrix, &b1, &start, &list, &q_old, &mut q_new);
        if !swept {
            return None;
        }
        residual = [
            kernels::update_and_calc_res(&mut v_old, &mut v_new, omega, length)?,
            kernels::update_and_calc_res(&mut q_old, &mut q_new, omega, f64::abs)?,
        ];
    }
    let error = kernels::density_error(&rpm, num_fluid, p.rho0)?;
    let mean = b1.iter().sum::<f64>() / n as f64;
    kernels::subtract(&mut b1, mean);
    let least = kernels::clamp_pressure(&mut rpm);
    let mut out = Vec::with_capacity(73 * n + 5 * entries + 5);
    for i in 0..n {
        let (rho, vol) = density[i].unwrap_or_default();
        out.extend([f64::from(density[i].is_some()), rho, vol]);
        let (gi, normal) = tensors[i].unwrap_or_default();
        out.push(f64::from(tensors[i].is_some()));
        out.extend(gi);
        put(&mut out, normal);
        out.extend(a[i]);
        out.push(f64::from(l[i].is_some()));
        out.extend(l[i].unwrap_or_default());
        out.extend([flow[i].viscosity, flow[i].strain_rate, flow[i].shear_stress]);
        let u = &update[i];
        out.extend(&u.rho_pres_mu[..3]);
        out.push(f64::from(u.mean_velocity.is_some()));
        put(&mut out, u.mean_velocity.unwrap_or(Vec3::ZERO));
        put(&mut out, u.xsph);
        out.push(pressure[i]);
        put(&mut out, moved[i]);
        put(&mut out, v_new[i]);
        out.extend([q_new[i], b1[i], rpm[i][1]]);
    }
    for (c, f) in value.iter().enumerate() {
        put(&mut out, op.gradient[c]);
        out.extend([op.laplacian[c], *f]);
    }
    out.extend([residual[0], residual[1], mean, least, error]);
    Some(out)
}

/// `BCE_Vel_Acc`: velocity and acceleration (6 values) of a boundary marker. `kind` 1: a body, from
/// quaternion (4), velocity, acceleration, angular velocity and angular acceleration (3 each) and
/// the local position (3); 2 a segment and 3 a triangle, from the velocities and the accelerations
/// of its nodes (3 each) and the element coordinates (3).
#[no_mangle]
pub extern "C" fn sph_prescribed(kind: usize, compiled_quirks: bool) -> usize {
    fn mesh<const N: usize>(v: &[f64], quirks: bool) -> Option<Prescribed> {
        if v.len() != 6 * N + 3 {
            return None;
        }
        let nodes = |at: usize| std::array::from_fn(|k| vec3(&v[at + 3 * k..]));
        let coords = vec3(&v[6 * N..]);
        Some(Prescribed::mesh::<N>(
            nodes(0),
            nodes(3 * N),
            coords,
            quirks,
        ))
    }
    let out = DATA.with_borrow(|v| {
        if !v.iter().all(|x| x.is_finite()) {
            return None;
        }
        let m = match kind {
            1 if v.len() == 19 => {
                let state = BodyState {
                    position: Vec3::ZERO,
                    orientation: Quat {
                        w: v[0],
                        x: v[1],
                        y: v[2],
                        z: v[3],
                    },
                    velocity: vec3(&v[4..]),
                    acceleration: vec3(&v[7..]),
                    angular_velocity: vec3(&v[10..]),
                    angular_acceleration: vec3(&v[13..]),
                };
                Prescribed::rigid(&state, vec3(&v[16..]))
            }
            2 => mesh::<2>(v, compiled_quirks)?,
            3 => mesh::<3>(v, compiled_quirks)?,
            _ => return None,
        };
        let mut out = Vec::with_capacity(6);
        put(&mut out, m.velocity);
        put(&mut out, m.acceleration);
        Some(out)
    });
    out.map_or(0, publish)
}

/// `CubicSolve` for the four coefficients (`eigen` 0) or `CubicEigen` for two rows (6 values,
/// `eigen` 1). Three values, or zero where there is no result.
#[no_mangle]
pub extern "C" fn sph_cubic(eigen: bool, compiled_quirks: bool) -> usize {
    let out = DATA.with_borrow(|v| match (eigen, v.len()) {
        (false, 4) => cubic::cubic_solve(v[0], v[1], v[2], v[3], compiled_quirks),
        (true, 6) => {
            cubic::cubic_eigen(vec3(v), vec3(&v[3..]), compiled_quirks).map(|x| [x.x, x.y, x.z])
        }
        _ => None,
    });
    out.map_or(0, |x| publish(x.to_vec()))
}

/// `modifyPressure` for a pressure, a separation, the box and the pressure drops (10 values): NaN
/// for a wrong length.
#[no_mangle]
pub extern "C" fn sph_modify_pressure() -> f64 {
    DATA.with_borrow(|v| match v.len() {
        10 => boundary::modify_pressure(v[0], vec3(&v[1..]), vec3(&v[4..]), vec3(&v[7..])),
        _ => f64::NAN,
    })
}

/// `GradientOperator` and `LaplacianOperator` of a pair (7 values) after the 25 values of
/// `cfd::Params`: the matrices G and L (9 each), the separation, `f_A`, `f_B` and `rho_B`.
#[no_mangle]
pub extern "C" fn sph_pair_operators() -> usize {
    const N: usize = cfd::Params::VALUES;
    let out = DATA.with_borrow(|v| {
        if v.len() != N + 24 || !v.iter().all(|x| x.is_finite()) || v[N + 23] <= 0. {
            return None;
        }
        let p = cfd::Params::from_values(&v[..N])?;
        let g: [f64; 9] = v[N..N + 9].try_into().ok()?;
        let l: [f64; 9] = v[N + 9..N + 18].try_into().ok()?;
        let (r, fa, fb, rho) = (vec3(&v[N + 18..]), v[N + 21], v[N + 22], v[N + 23]);
        let mut out = Vec::with_capacity(7);
        put(&mut out, cfd::gradient_operator(&p, &g, r, fa, fb, rho));
        out.extend(cfd::laplacian_operator(&p, &l, r, fa, fb, rho));
        out.iter().all(|x| x.is_finite()).then_some(out)
    });
    out.map_or(0, publish)
}

/// `CrmCalcDvDt_D` of a pair: the rates (4 values) and the largest velocity difference. After the
/// 34 values of `crm::Params`: the separation, the difference reached so far, and for each of
/// the two markers velocity (3), density, pressure, code and stress (6).
#[no_mangle]
pub extern "C" fn sph_crm_pair() -> usize {
    const N: usize = 34;
    let out = DATA.with_borrow(|v| {
        if v.len() != N + 28 || !v.iter().all(|x| x.is_finite()) {
            return None;
        }
        let p = crm::Params::from_values(&v[..N])?;
        let r = vec3(&v[N..]);
        let d = length(r);
        let mut most = v[N + 3];
        let marker = |at: usize| {
            let m = &v[N + at..];
            let rpm = [m[3], m[4], 0., m[5]];
            (vec3(m), rpm, (vec3(&m[6..]), vec3(&m[9..])))
        };
        let (a, b) = (marker(4), marker(16));
        if d <= 0. || a.1[0] <= 0. || b.1[0] <= 0. {
            return None;
        }
        let w0 = 1. / p.kernel.value(p.d0, p.h);
        let (w, grad) = (p.kernel.value(d, p.h), p.kernel.gradient(r, p.h));
        let rate = crm::pair_rate(
            &p, w0, w, grad, r, d, a.0, b.0, a.1, b.1, a.2, b.2, &mut most,
        );
        let mut out = rate.to_vec();
        out.push(most);
        out.iter().all(|x| x.is_finite()).then_some(out)
    });
    out.map_or(0, publish)
}

fn order(v: &[f64]) -> Option<Vec<u32>> {
    v.iter().map(|&x| index(x).map(|i| i as u32)).collect()
}

/// `reorderDataD` of one array with `width` values per marker: the order of `count` markers, then
/// the values of the original markers.
#[no_mangle]
pub extern "C" fn sph_reorder(count: usize, width: usize) -> usize {
    let out = DATA.with_borrow(|v| {
        if count == 0 || !(1..=4).contains(&width) || v.len() > MAX_COPY {
            return None;
        }
        let (head, body) = v.split_at_checked(count)?;
        let order = order(head)?;
        let value = |i: usize| -> Option<[f64; 4]> {
            let mut out = [0.; 4];
            out[..width].copy_from_slice(body.get(width * i..width * (i + 1))?);
            Some(out)
        };
        if !body.len().is_multiple_of(width) || body.len() / width != count {
            return None;
        }
        let original: Vec<[f64; 4]> = (0..count).map(value).collect::<Option<_>>()?;
        let sorted = grid::reorder_data(&order, &original)?;
        Some(sorted.iter().flat_map(|s| s[..width].to_vec()).collect())
    });
    out.map_or(0, publish)
}

/// `CopySortedToOriginal` of one array with `width` values per marker for the first `active`
/// sorted markers of the group `set` (`MarkerGroupImpl`): the codes in sorted order, the order, the
/// sorted values and the original values. Returns the new original values.
#[no_mangle]
pub extern "C" fn sph_copy_sorted(set: usize, active: usize, count: usize, width: usize) -> usize {
    let out = DATA.with_borrow(|v| {
        let set = *MarkerSet::ALL.get(set)?;
        if count == 0 || !(1..=4).contains(&width) || v.len() > MAX_COPY {
            return None;
        }
        if v.len() != count.checked_mul(2 + 2 * width)? {
            return None;
        }
        let (codes, rest) = v.split_at(count);
        let (head, rest) = rest.split_at(count);
        let order = order(head)?;
        let (from, to) = rest.split_at(width * count);
        let read = |v: &[f64]| -> Vec<[f64; 4]> {
            let mut out = vec![[0.; 4]; count];
            for (o, c) in out.iter_mut().zip(v.chunks_exact(width)) {
                o[..width].copy_from_slice(c);
            }
            out
        };
        let mut original = read(to);
        grid::copy_sorted_to_original(set, codes, &order, active, &read(from), &mut original)
            .then(|| original.iter().flat_map(|s| s[..width].to_vec()).collect())
    });
    out.map_or(0, publish)
}

/// `calIndexOfIndex` for an order: the index and the wall flag of each sorted marker.
#[no_mangle]
pub extern "C" fn sph_index_of_index(num_fluid: usize, num_boundary: usize) -> usize {
    let out = DATA.with_borrow(|v| {
        if v.len() > MAX_COPY {
            return None;
        }
        let out = grid::index_of_index(&order(v)?, num_fluid, num_boundary);
        Some(
            out.iter()
                .flat_map(|&(i, w)| [f64::from(i), f64::from(w)])
                .collect(),
        )
    });
    out.map_or(0, publish)
}
