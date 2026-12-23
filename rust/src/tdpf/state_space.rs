//! State-space radiation of `ChFsiFluidSystemTDPF` (`ChTdpfRadiationMethod::STATE_SPACE`):
//! SEA-Stack's `RadiationStateSpaceFitter`, `RadiationStateSpaceModel` and
//! `RadiationStateSpaceComponent` (c02556b563fa7f52209afca38f350637edd57848).
//!
//! Each nonzero radiation impulse response `K_ij` (norm at least 1e-10, scaled by `rho`) is
//! fitted by the Hankel-SVD realization of WEC-Sim's `radiationIRFSS`: the Hankel matrix of
//! `y = dt K` (at most `max_hankel_size` square), its leading singular triplets, the balanced
//! discrete realization of every order from 1 to `min(max_order, size / 2)`, the bilinear
//! transform to continuous time, and the order of the best R² of the fitted kernel
//! `C exp(A t) B` against `r2_num_samples` subsamples. The fit is split into decaying modes
//! (eigenvalues of `A`; unstable ones are dropped) that are integrated exactly for a velocity
//! held over each step: `z ← e^{−α h} z + b (1 − e^{−α h}) / α v` for a real mode and the
//! rotated pair for an oscillating mode. The radiation force of DOF `i` is `−Σ_j H z_ij`.
//!
//! The Hankel matrix is symmetric, so its singular triplets are the eigenpairs by absolute
//! eigenvalue (Householder tridiagonalization, implicit QL for the eigenvalues, inverse
//! iteration for the vectors), where SEA-Stack calls `JacobiSVD`; the fitted modes do not
//! depend on the signs or the basis of the singular vectors.
//!
//! Each evaluation integrates over `dt = time - prev_time`, as the header documents. The
//! first evaluation has no previous time: it integrates over the co-simulation step that
//! `OnDoStepDynamics(time, step)` receives when the caller gives one, while the compiled
//! component integrates over `kFallbackDt = 0.001` s whatever the step
//! (radiation_ss_component.cpp:189), which `compiled_quirks` selects. `r2_threshold` is
//! validated but accepts or drops no fit, as compiled: the fitter keeps the best R² of all
//! orders, and a dropped pair would lose its radiation load. Units: kernels in N/(m/s)/s (and
//! the rotational equivalents), times in s.
use crate::mbs_yaml::tdpf::Radiation;
use crate::modal_eigen::{complex_schur, CMat, C64};

/// `kKernelZeroThreshold`: kernels with a smaller norm are not fitted.
const ZERO_KERNEL: f64 = 1e-10;
/// `kFallbackDt` of the first evaluation (s).
pub const FALLBACK_DT: f64 = 0.001;
/// Largest accepted `max_order` (the C++ has no limit; the fit work grows with its fourth
/// power).
pub const MAX_ORDER: i32 = 32;
/// Largest estimated work of the fit of one kernel (floating-point operations, see
/// [fit_work]). Every kernel is bounded on its own, so the total grows with the kernel count
/// (at most 36 N² pairs): `max_hankel_size` 500 with the defaults is about 5.3e8 per kernel.
pub const MAX_KERNEL_FIT_WORK: f64 = 2e9;

/// The estimated work (floating-point operations) of [fit_kernel] on `steps` samples: the
/// eigen decomposition of the Hankel matrix (3 hs³) and, for each order o, `samples`
/// exponentials of o × o matrices (30 o³ each).
pub fn fit_work(steps: usize, max_order: usize, max_hankel: usize, r2_samples: usize) -> f64 {
    let hs = steps.saturating_sub(1).min(max_hankel) as f64;
    let order = (max_order as f64).min((hs / 2.).floor());
    let samples = steps.min(r2_samples) as f64;
    3. * hs * hs * hs + order * samples * 30. * order * order * order
}

/// The fit of one kernel (`StateSpaceFitResult`).
#[derive(Clone, Debug, PartialEq)]
pub struct Fit {
    pub order: usize,
    pub r2: f64,
    /// Continuous realization: `a` row-major `order × order`, `b`, `c` and the feedthrough `d`.
    pub a: Vec<f64>,
    pub b: Vec<f64>,
    pub c: Vec<f64>,
    pub d: f64,
}

impl Fit {
    /// The fitted kernel `C exp(A t) B` at `t` (s), with every eigenvalue of `A`.
    pub fn kernel(&self, t: f64) -> Option<f64> {
        let at: Vec<f64> = self.a.iter().map(|x| x * t).collect();
        let e = expm(&at, self.order)?;
        let eb = mat_mul(&e, &self.b, self.order, self.order, 1);
        Some(self.c.iter().zip(&eb).map(|(x, y)| x * y).sum())
    }
}

/// One decaying mode: real (`omega == 0`, gain `h` on `z`) or oscillating (`h_c`, `h_s` on
/// `z_c`, `z_s`, input weights `b_c = 1`, `b_s = 0`).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Mode {
    pub alpha: f64,
    pub omega: f64,
    pub h_c: f64,
    pub h_s: f64,
}

/// The modes of one fitted kernel from velocity DOF `j` to force DOF `i`.
#[derive(Clone, Debug, PartialEq)]
pub struct Pair {
    pub i: usize,
    pub j: usize,
    pub r2: f64,
    pub modes: Vec<Mode>,
}

/// The state-space radiation of all DOF pairs, with its mode states.
#[derive(Clone, Debug, PartialEq)]
pub struct StateSpace {
    pub pairs: Vec<Pair>,
    /// Two states per mode (`z`, 0 for a real mode; `z_c`, `z_s` otherwise), pair by pair.
    states: Vec<f64>,
    previous: Option<f64>,
}

fn mat_mul(a: &[f64], b: &[f64], n: usize, k: usize, m: usize) -> Vec<f64> {
    let mut out = vec![0.; n * m];
    for i in 0..n {
        for l in 0..k {
            let x = a[i * k + l];
            if x != 0. {
                for j in 0..m {
                    out[i * m + j] += x * b[l * m + j];
                }
            }
        }
    }
    out
}

/// Inverse of a square matrix by Gauss-Jordan elimination with partial pivoting.
fn inverse(a: &[f64], n: usize) -> Option<Vec<f64>> {
    let mut m = a.to_vec();
    let mut inv: Vec<f64> = (0..n * n).map(|k| f64::from(k / n == k % n)).collect();
    for col in 0..n {
        let p = (col..n).max_by(|&x, &y| m[x * n + col].abs().total_cmp(&m[y * n + col].abs()))?;
        if m[p * n + col] == 0. {
            return None;
        }
        for j in 0..n {
            m.swap(col * n + j, p * n + j);
            inv.swap(col * n + j, p * n + j);
        }
        let d = m[col * n + col];
        for j in 0..n {
            m[col * n + j] /= d;
            inv[col * n + j] /= d;
        }
        for r in (0..n).filter(|&r| r != col) {
            let f = m[r * n + col];
            if f != 0. {
                for j in 0..n {
                    m[r * n + j] -= f * m[col * n + j];
                    inv[r * n + j] -= f * inv[col * n + j];
                }
            }
        }
    }
    inv.iter().all(|v| v.is_finite()).then_some(inv)
}

/// `exp(A)` by scaling and squaring with the Padé approximants of Eigen's
/// `MatrixExponential` (degrees 3 to 13 by the 1-norm).
fn expm(a: &[f64], n: usize) -> Option<Vec<f64>> {
    let norm = (0..n)
        .map(|j| (0..n).map(|i| a[i * n + j].abs()).sum::<f64>())
        .fold(0., f64::max);
    let ident: Vec<f64> = (0..n * n).map(|k| f64::from(k / n == k % n)).collect();
    let pade = |a: &[f64], coeffs: &[f64]| -> (Vec<f64>, Vec<f64>) {
        // U = A Σ c_odd A^(2k), V = Σ c_even A^(2k).
        let a2 = mat_mul(a, a, n, n, n);
        let mut power = ident.clone();
        let (mut u, mut v) = (vec![0.; n * n], vec![0.; n * n]);
        for (k, pair) in coeffs.chunks(2).enumerate() {
            if k > 0 {
                power = mat_mul(&power, &a2, n, n, n);
            }
            for idx in 0..n * n {
                v[idx] += pair[0] * power[idx];
                if let Some(c) = pair.get(1) {
                    u[idx] += c * power[idx];
                }
            }
        }
        (mat_mul(a, &u, n, n, n), v)
    };
    const B3: [f64; 4] = [120., 60., 12., 1.];
    const B5: [f64; 6] = [30240., 15120., 3360., 420., 30., 1.];
    const B7: [f64; 8] = [
        17297280., 8648640., 1995840., 277200., 25200., 1512., 56., 1.,
    ];
    const B9: [f64; 10] = [
        17643225600.,
        8821612800.,
        2075673600.,
        302702400.,
        30270240.,
        2162160.,
        110880.,
        3960.,
        90.,
        1.,
    ];
    const B13: [f64; 14] = [
        64764752532480000.,
        32382376266240000.,
        7771770303897600.,
        1187353796428800.,
        129060195264000.,
        10559470521600.,
        670442572800.,
        33522128640.,
        1323241920.,
        40840800.,
        960960.,
        16380.,
        182.,
        1.,
    ];
    let (coeffs, squarings): (&[f64], i32) = if norm < 1.495585217958292e-2 {
        (&B3, 0)
    } else if norm < 2.53939833006323e-1 {
        (&B5, 0)
    } else if norm < 9.504178996162932e-1 {
        (&B7, 0)
    } else if norm < 2.097847961257068 {
        (&B9, 0)
    } else {
        let s = (norm / 5.371920351148152).log2().ceil().max(0.);
        if s.is_nan() || s > 1024. {
            return None;
        }
        (&B13, s as i32)
    };
    let scaled: Vec<f64> = a.iter().map(|v| v * 0.5f64.powi(squarings)).collect();
    let (u, v) = pade(&scaled, coeffs);
    let numer: Vec<f64> = u.iter().zip(&v).map(|(u, v)| u + v).collect();
    let denom: Vec<f64> = u.iter().zip(&v).map(|(u, v)| v - u).collect();
    let mut r = mat_mul(&inverse(&denom, n)?, &numer, n, n, n);
    for _ in 0..squarings {
        r = mat_mul(&r, &r, n, n, n);
    }
    r.iter().all(|x| x.is_finite()).then_some(r)
}

/// Householder reduction of a symmetric matrix to tridiagonal form (EISPACK `tred2`): the
/// diagonal, the subdiagonal (`e[0] = 0`) and the accumulated orthogonal transformation.
fn tridiagonalize(mut v: Vec<f64>, n: usize) -> (Vec<f64>, Vec<f64>, Vec<f64>) {
    let mut d: Vec<f64> = (0..n).map(|j| v[(n - 1) * n + j]).collect();
    let mut e = vec![0.; n];
    for i in (1..n).rev() {
        let scale: f64 = d[..i].iter().map(|x| x.abs()).sum();
        let mut h = 0.;
        if scale == 0. {
            e[i] = d[i - 1];
            for j in 0..i {
                d[j] = v[(i - 1) * n + j];
                v[i * n + j] = 0.;
                v[j * n + i] = 0.;
            }
        } else {
            for x in &mut d[..i] {
                *x /= scale;
                h += *x * *x;
            }
            let f = d[i - 1];
            let g = if f > 0. { -h.sqrt() } else { h.sqrt() };
            e[i] = scale * g;
            h -= f * g;
            d[i - 1] = f - g;
            e[..i].fill(0.);
            for j in 0..i {
                let f = d[j];
                v[j * n + i] = f;
                let mut g = e[j] + v[j * n + j] * f;
                for k in j + 1..i {
                    g += v[k * n + j] * d[k];
                    e[k] += v[k * n + j] * f;
                }
                e[j] = g;
            }
            let mut f = 0.;
            for j in 0..i {
                e[j] /= h;
                f += e[j] * d[j];
            }
            let hh = f / (h + h);
            for j in 0..i {
                e[j] -= hh * d[j];
            }
            for j in 0..i {
                let (f, g) = (d[j], e[j]);
                for k in j..i {
                    v[k * n + j] -= f * e[k] + g * d[k];
                }
                d[j] = v[(i - 1) * n + j];
                v[i * n + j] = 0.;
            }
        }
        d[i] = h;
    }
    for i in 0..n.saturating_sub(1) {
        v[(n - 1) * n + i] = v[i * n + i];
        v[i * n + i] = 1.;
        let h = d[i + 1];
        if h != 0. {
            for k in 0..=i {
                d[k] = v[k * n + i + 1] / h;
            }
            for j in 0..=i {
                let g: f64 = (0..=i).map(|k| v[k * n + i + 1] * v[k * n + j]).sum();
                for k in 0..=i {
                    v[k * n + j] -= g * d[k];
                }
            }
        }
        for k in 0..=i {
            v[k * n + i + 1] = 0.;
        }
    }
    for j in 0..n {
        d[j] = v[(n - 1) * n + j];
        v[(n - 1) * n + j] = 0.;
    }
    if n > 0 {
        v[(n - 1) * n + n - 1] = 1.;
        e[0] = 0.;
    }
    (d, e, v)
}

/// Eigenvalues of the symmetric tridiagonal matrix with diagonal `d` and subdiagonal
/// `e[1..]`, by the implicit QL iteration of EISPACK `tql2` without the vectors.
fn tridiagonal_eigenvalues(mut d: Vec<f64>, e: &[f64]) -> Option<Vec<f64>> {
    let n = d.len();
    let mut e: Vec<f64> = (0..n)
        .map(|i| if i + 1 < n { e[i + 1] } else { 0. })
        .collect();
    let (mut f, mut tst1) = (0f64, 0f64);
    for l in 0..n {
        tst1 = tst1.max(d[l].abs() + e[l].abs());
        let mut m = l;
        while m < n && e[m].abs() > f64::EPSILON * tst1 {
            m += 1;
        }
        if m == n {
            return None;
        }
        if m > l {
            let mut iterations = 0;
            loop {
                iterations += 1;
                if iterations > 100 {
                    return None;
                }
                let g = d[l];
                let p = (d[l + 1] - g) / (2. * e[l]);
                let r = (p * p + 1.).sqrt();
                let r = if p < 0. { -r } else { r };
                d[l] = e[l] / (p + r);
                d[l + 1] = e[l] * (p + r);
                let dl1 = d[l + 1];
                let h = g - d[l];
                for x in &mut d[l + 2..] {
                    *x -= h;
                }
                f += h;
                let mut p = d[m];
                let (mut c, mut c2, mut c3) = (1f64, 1f64, 1f64);
                let el1 = e[l + 1];
                let (mut s, mut s2) = (0f64, 0f64);
                for i in (l..m).rev() {
                    c3 = c2;
                    c2 = c;
                    s2 = s;
                    let g = c * e[i];
                    let h = c * p;
                    let r = (p * p + e[i] * e[i]).sqrt();
                    e[i + 1] = s * r;
                    s = e[i] / r;
                    c = p / r;
                    p = c * d[i] - s * g;
                    d[i + 1] = h + s * (c * g + s * d[i]);
                }
                let p = -s * s2 * c3 * el1 * e[l] / dl1;
                e[l] = s * p;
                d[l] = c * p;
                if e[l].abs() <= f64::EPSILON * tst1 {
                    break;
                }
            }
        }
        d[l] += f;
        e[l] = 0.;
    }
    d.iter().all(|x| x.is_finite()).then_some(d)
}

/// Eigenvector of the tridiagonal matrix (`d`, `e[1..]`) for `lambda` by inverse iteration
/// with the LU factors of LAPACK `dgttrf`, orthogonalized against `previous` eigenvectors.
fn tridiagonal_vector(d: &[f64], e: &[f64], lambda: f64, previous: &[Vec<f64>]) -> Vec<f64> {
    let n = d.len();
    let norm = (0..n).fold(f64::MIN_POSITIVE, |m: f64, i| {
        m.max(d[i].abs() + e[i].abs() + if i + 1 < n { e[i + 1].abs() } else { 0. })
    });
    let tiny = f64::EPSILON * norm;
    let mut dd: Vec<f64> = d.iter().map(|v| v - lambda).collect();
    let mut dl: Vec<f64> = (0..n.saturating_sub(1)).map(|i| e[i + 1]).collect();
    let mut du = dl.clone();
    let mut du2 = vec![0.; n.saturating_sub(2)];
    let mut swapped = vec![false; n.saturating_sub(1)];
    for i in 0..n.saturating_sub(1) {
        if dd[i].abs() >= dl[i].abs() {
            if dd[i] == 0. {
                dd[i] = tiny;
            }
            let f = dl[i] / dd[i];
            dl[i] = f;
            dd[i + 1] -= f * du[i];
        } else {
            let f = dd[i] / dl[i];
            dd[i] = dl[i];
            dl[i] = f;
            let temp = du[i];
            du[i] = dd[i + 1];
            dd[i + 1] = temp - f * dd[i + 1];
            if i + 2 < n {
                du2[i] = du[i + 1];
                du[i + 1] *= -f;
            }
            swapped[i] = true;
        }
    }
    if n > 0 && dd[n - 1] == 0. {
        dd[n - 1] = tiny;
    }
    let mut x: Vec<f64> = (0..n)
        .map(|i| 1. + ((i * 7919) % 101) as f64 * 1e-3)
        .collect();
    for _ in 0..3 {
        for i in 0..n.saturating_sub(1) {
            if swapped[i] {
                let temp = x[i];
                x[i] = x[i + 1];
                x[i + 1] = temp - dl[i] * x[i];
            } else {
                x[i + 1] -= dl[i] * x[i];
            }
        }
        for i in (0..n).rev() {
            let mut v = x[i];
            if i + 1 < n {
                v -= du[i] * x[i + 1];
            }
            if i + 2 < n {
                v -= du2[i] * x[i + 2];
            }
            x[i] = v / dd[i];
        }
        for p in previous {
            let dot: f64 = p.iter().zip(&x).map(|(a, b)| a * b).sum();
            for (xi, pi) in x.iter_mut().zip(p) {
                *xi -= dot * pi;
            }
        }
        let len = x.iter().map(|v| v * v).sum::<f64>().sqrt();
        if !(len > 0. && len.is_finite()) {
            return vec![0.; n];
        }
        x.iter_mut().for_each(|v| *v /= len);
    }
    x
}

/// Singular values with their left and right vectors.
type Triplets = (Vec<f64>, Vec<Vec<f64>>, Vec<Vec<f64>>);

/// The `count` leading singular values and vectors of the symmetric matrix `h` (`n × n`):
/// eigenpairs by decreasing absolute eigenvalue, `u = q`, `v = sign(λ) q`.
fn symmetric_svd(h: Vec<f64>, n: usize, count: usize) -> Option<Triplets> {
    let (d, e, q) = tridiagonalize(h, n);
    let values = tridiagonal_eigenvalues(d.clone(), &e)?;
    let mut order: Vec<usize> = (0..n).collect();
    order.sort_by(|&a, &b| values[b].abs().total_cmp(&values[a].abs()));
    let mut sigma = Vec::new();
    let (mut us, mut vs) = (Vec::new(), Vec::new());
    let mut tri: Vec<(f64, Vec<f64>)> = Vec::new();
    let scale = values.iter().fold(0., |m: f64, v| m.max(v.abs()));
    for &k in order.iter().take(count) {
        let lambda = values[k];
        let close: Vec<Vec<f64>> = tri
            .iter()
            .filter(|(l, _)| (l - lambda).abs() <= 1e-8 * scale)
            .map(|(_, y)| y.clone())
            .collect();
        let y = tridiagonal_vector(&d, &e, lambda, &close);
        let u: Vec<f64> = (0..n)
            .map(|i| (0..n).map(|j| q[i * n + j] * y[j]).sum())
            .collect();
        let sign = if lambda < 0. { -1. } else { 1. };
        vs.push(u.iter().map(|x| sign * x).collect());
        us.push(u);
        sigma.push(lambda.abs());
        tri.push((lambda, y));
    }
    Some((sigma, us, vs))
}

/// `RadiationStateSpaceFitter::ComputeR2`.
fn r2(actual: &[f64], fit: &[f64]) -> f64 {
    let res: f64 = actual.iter().zip(fit).map(|(a, f)| (a - f) * (a - f)).sum();
    let mean = actual.iter().sum::<f64>() / actual.len() as f64;
    let tot: f64 = actual.iter().map(|a| (a - mean) * (a - mean)).sum();
    if tot < 1e-20 {
        return if res < 1e-20 { 1. } else { 0. };
    }
    (1. - res / tot).clamp(0., 1.)
}

/// `RadiationStateSpaceFitter::FitKernel` with the validated options (`max_order`,
/// `max_hankel_size`, `r2_num_samples`). `None` when no order gives a valid fit.
pub fn fit_kernel(
    k: &[f64],
    dt: f64,
    max_order: usize,
    max_hankel: usize,
    r2_samples: usize,
) -> Option<Fit> {
    let n = k.len();
    let norm = k.iter().map(|v| v * v).sum::<f64>().sqrt();
    if n < 4 || norm < 1e-14 || dt.is_nan() || dt <= 0. {
        return None;
    }
    let hs = (n - 1).min(max_hankel);
    let y: Vec<f64> = k.iter().map(|v| dt * v).collect();
    let mut h = vec![0.; hs * hs];
    for i in 0..hs {
        for j in 0..hs {
            let idx = i + j + 1;
            h[i * hs + j] = if idx < n { y[idx] } else { 0. };
        }
    }
    let max_possible = max_order.min(hs / 2);
    if max_possible == 0 {
        return None;
    }
    let (svh, u, v) = symmetric_svd(h, hs, max_possible)?;
    let samples = n.min(r2_samples);
    let step = (n / samples).max(1);
    let indices: Vec<usize> = (0..samples).map(|i| (i * step).min(n - 1)).collect();
    let ksub: Vec<f64> = indices.iter().map(|&i| k[i]).collect();
    // A candidate replaces the best fit only with a larger R², starting from 0.
    let mut best: Option<Fit> = None;
    let mut best_r2 = 0.;
    for o in 1..=max_possible {
        if svh[o - 1] < 1e-10 * svh[0] {
            continue;
        }
        let len = hs - 1;
        let sqs: Vec<f64> = svh[..o].iter().map(|s| s.sqrt()).collect();
        let mut a = vec![0.; o * o];
        for i in 0..o {
            for j in 0..o {
                let ubar: f64 = (0..len).map(|r| u[i][r] * u[j][r + 1]).sum();
                a[i * o + j] = ubar * sqs[j] / sqs[i];
            }
        }
        let b: Vec<f64> = (0..o).map(|j| v[j][0] * sqs[j]).collect();
        let c: Vec<f64> = (0..o).map(|i| u[i][0] * sqs[i]).collect();
        let d = y[0];
        let half: Vec<f64> = (0..o * o)
            .map(|idx| (dt / 2.) * (a[idx] + f64::from(idx / o == idx % o)))
            .collect();
        let Some(iidd) = inverse(&half, o) else {
            continue;
        };
        let am: Vec<f64> = (0..o * o)
            .map(|idx| a[idx] - f64::from(idx / o == idx % o))
            .collect();
        let ac = mat_mul(&am, &iidd, o, o, o);
        let bc: Vec<f64> = mat_mul(&iidd, &b, o, o, 1).iter().map(|x| dt * x).collect();
        let cc = mat_mul(&c, &iidd, 1, o, o);
        let cib: f64 = cc.iter().zip(&b).map(|(x, y)| x * y).sum();
        let dc = d - (dt / 2.) * cib;
        let mut fit = Vec::with_capacity(samples);
        for &i in &indices {
            let t = i as f64 * dt;
            let at: Vec<f64> = ac.iter().map(|x| x * t).collect();
            let Some(e) = expm(&at, o) else { break };
            let eb = mat_mul(&e, &bc, o, o, 1);
            fit.push(cc.iter().zip(&eb).map(|(x, y)| x * y).sum::<f64>());
        }
        if fit.len() != samples {
            continue;
        }
        let score = r2(&ksub, &fit);
        if score > best_r2 {
            best_r2 = score;
            best = Some(Fit {
                order: o,
                r2: score,
                a: ac,
                b: bc,
                c: cc,
                d: dc,
            });
        }
    }
    best
}

/// `RadiationStateSpaceModel::FromFitResult`: decaying modes of the eigenvalues of `A` with
/// the residues `C r_k l_k B`.
pub fn modes(fit: &Fit) -> Option<Vec<Mode>> {
    let n = fit.order;
    let mut a = CMat::zeros(n, n);
    for i in 0..n {
        for j in 0..n {
            a.set(i, j, C64::real(fit.a[i * n + j]));
        }
    }
    let (u, t) = complex_schur(&a).ok()?;
    let raw: Vec<C64> = (0..n).map(|k| t.get(k, k)).collect();
    // Eigen's real EigenSolver returns exactly real eigenvalues and exact conjugate pairs; the
    // complex Schur form of a real matrix leaves both off by rounding relative to |λ|, which
    // the absolute tolerances of 1e-10 below reject for fast poles. Restore both first.
    // The compiled 1e-10 for ordinary poles, relative to |λ| above 100 rad/s.
    let close = |l: C64| (1e-12 * l.abs()).max(1e-10);
    let mut lambda = raw.clone();
    for l in &mut lambda {
        if l.im.abs() <= close(*l) {
            *l = C64::real(l.re);
        }
    }
    let mut paired = vec![false; n];
    for k in 0..n {
        if paired[k] || lambda[k].im == 0. {
            continue;
        }
        let partner = (k + 1..n)
            .filter(|&j| !paired[j] && lambda[j].im != 0.)
            .map(|j| (j, (lambda[j] - lambda[k].conj()).abs()))
            .filter(|&(_, d)| d <= close(lambda[k]))
            .min_by(|x, y| x.1.total_cmp(&y.1));
        if let Some((j, _)) = partner {
            let re = 0.5 * (lambda[k].re + lambda[j].re);
            let im = 0.5 * (lambda[k].im - lambda[j].im);
            lambda[k] = C64::new(re, im);
            lambda[j] = C64::new(re, -im);
            paired[k] = true;
            paired[j] = true;
        }
    }
    let lambda = lambda;
    let scale = raw
        .iter()
        .fold(0., |m: f64, l| m.max(l.abs()))
        .max(f64::MIN_POSITIVE);
    let safe = |z: C64| {
        if z.abs() == 0. {
            C64::real(f64::EPSILON * scale)
        } else {
            z
        }
    };
    let residue = |k: usize| -> C64 {
        // Right eigenvector y of T (y_k = 1, zero below), left eigenvector w (w_k = 1, zero above).
        let mut y = vec![C64::ZERO; n];
        y[k] = C64::ONE;
        for i in (0..k).rev() {
            let s = (i + 1..=k).fold(C64::ZERO, |s, j| s + t.get(i, j) * y[j]);
            y[i] = -s / safe(t.get(i, i) - raw[k]);
        }
        let mut w = vec![C64::ZERO; n];
        w[k] = C64::ONE;
        for j in k + 1..n {
            let s = (k..j).fold(C64::ZERO, |s, i| s + w[i] * t.get(i, j));
            w[j] = -s / safe(t.get(j, j) - raw[k]);
        }
        // r = U y, l = w Uᴴ.
        let r: Vec<C64> = (0..n)
            .map(|i| (0..n).fold(C64::ZERO, |s, j| s + u.get(i, j) * y[j]))
            .collect();
        let l: Vec<C64> = (0..n)
            .map(|i| (0..n).fold(C64::ZERO, |s, j| s + w[j] * u.get(i, j).conj()))
            .collect();
        let cr = (0..n).fold(C64::ZERO, |s, i| s + r[i] * fit.c[i]);
        let lb = (0..n).fold(C64::ZERO, |s, i| s + l[i] * fit.b[i]);
        let lr = (0..n).fold(C64::ZERO, |s, i| s + l[i] * r[i]);
        cr * lb / safe(lr)
    };
    let mut processed = vec![false; n];
    let mut out = Vec::new();
    for k in 0..n {
        if processed[k] {
            continue;
        }
        processed[k] = true;
        let l = lambda[k];
        if l.re >= 0. {
            continue;
        }
        if l.im.abs() < 1e-10 {
            let g = residue(k);
            out.push(Mode {
                alpha: -l.re,
                omega: 0.,
                h_c: g.re,
                h_s: 0.,
            });
            continue;
        }
        let Some(j) = (k + 1..n).find(|&j| {
            !processed[j]
                && (lambda[j].re - l.re).abs() < 1e-10
                && (lambda[j].im + l.im).abs() < 1e-10
        }) else {
            continue;
        };
        processed[j] = true;
        // The member with the positive imaginary part, as Eigen's EigenSolver lists it first.
        let g = residue(if l.im > 0. { k } else { j });
        out.push(Mode {
            alpha: -l.re,
            omega: l.im.abs(),
            h_c: 2. * g.re,
            h_s: -2. * g.im,
        });
    }
    out.iter()
        .all(|m| m.alpha.is_finite() && m.h_c.is_finite() && m.h_s.is_finite())
        .then_some(out)
}

impl StateSpace {
    /// `RadiationStateSpaceComponent::InitializeFromRirf` for the `6N × 6N` kernels of
    /// `kernel` (row-major pairs, `steps` samples each, spacing from `times`) with the options
    /// of `radiation`: `max_order` ≤ 0 means 10, as the fitter resets it; `r2_threshold` drops
    /// no fit. `Err` for a `max_order` above [MAX_ORDER], a nonpositive
    /// `max_hankel_size` or `r2_num_samples` (the C++ divides by zero or sizes a negative
    /// vector), RIRF times that are not increasing, or a fit work per kernel above
    /// [MAX_KERNEL_FIT_WORK].
    pub fn new(
        kernel: &[f64],
        n6: usize,
        times: &[f64],
        radiation: &Radiation,
    ) -> Result<Self, String> {
        let steps = times.len();
        if steps == 0 || kernel.len() != n6 * n6 * steps {
            return Err("the radiation kernels do not match the RIRF times".into());
        }
        let max_order = if radiation.max_order <= 0 {
            10
        } else {
            radiation.max_order
        };
        if max_order > MAX_ORDER {
            return Err(format!("state-space max_order above {MAX_ORDER}"));
        }
        if radiation.max_hankel_size <= 0 || radiation.r2_num_samples <= 0 {
            return Err("state-space max_hankel_size and r2_num_samples must be positive".into());
        }
        let dt = if steps > 1 {
            (times[steps - 1] - times[0]) / (steps - 1) as f64
        } else {
            0.01
        };
        if !(dt > 0. && dt.is_finite()) {
            return Err("the RIRF times must increase".into());
        }
        let work = fit_work(
            steps,
            max_order as usize,
            radiation.max_hankel_size as usize,
            radiation.r2_num_samples as usize,
        );
        if work > MAX_KERNEL_FIT_WORK {
            return Err(format!(
                "the state-space fit of one kernel exceeds {MAX_KERNEL_FIT_WORK:e} operations"
            ));
        }
        let mut pairs = Vec::new();
        for (index, k) in kernel.chunks_exact(steps).enumerate() {
            if k.iter().map(|v| v * v).sum::<f64>().sqrt() < ZERO_KERNEL {
                continue;
            }
            let Some(fit) = fit_kernel(
                k,
                dt,
                max_order as usize,
                radiation.max_hankel_size as usize,
                radiation.r2_num_samples as usize,
            ) else {
                continue;
            };
            let Some(modes) = modes(&fit) else { continue };
            pairs.push(Pair {
                i: index / n6,
                j: index % n6,
                r2: fit.r2,
                modes,
            });
        }
        let states = vec![0.; 2 * pairs.iter().map(|p| p.modes.len()).sum::<usize>()];
        Ok(Self {
            pairs,
            states,
            previous: None,
        })
    }

    /// Zero mode states and no previous time (`Reset`).
    pub fn reset(&mut self) {
        self.states.fill(0.);
        self.previous = None;
    }

    /// `Compute` at `time` for the `6N` velocities: the radiation forces `Σ_j H z_ij` per DOF
    /// (the load is their negative) and the mode states after the step, without changing the
    /// model. `first_step` (s, positive) is the interval of the first evaluation after a reset;
    /// later evaluations use `time` minus the previous time ([FALLBACK_DT] when that is not
    /// positive, as compiled).
    pub fn compute(&self, time: f64, velocities: &[f64], first_step: f64) -> (Vec<f64>, Vec<f64>) {
        let dt = match self.previous {
            Some(p) if time - p > 0. => time - p,
            Some(_) => FALLBACK_DT,
            None => first_step,
        };
        let mut states = self.states.clone();
        let mut forces = vec![0.; velocities.len()];
        let mut at = 0;
        for pair in &self.pairs {
            let v = velocities[pair.j];
            let mut force = 0.;
            for m in &pair.modes {
                let decay = (-m.alpha * dt).exp();
                if m.omega == 0. {
                    let z = decay * states[at] + (1. - decay) / m.alpha * v;
                    states[at] = z;
                    force += m.h_c * z;
                } else {
                    let (alpha, omega) = (m.alpha, m.omega);
                    let (cos, sin) = ((omega * dt).cos(), (omega * dt).sin());
                    let (zc, zs) = (states[at], states[at + 1]);
                    let zc_hom = decay * (cos * zc - sin * zs);
                    let zs_hom = decay * (sin * zc + cos * zs);
                    let denom = alpha * alpha + omega * omega;
                    let int_cos = (alpha - decay * (alpha * cos - omega * sin)) / denom;
                    let int_sin = (omega - decay * (omega * cos + alpha * sin)) / denom;
                    states[at] = zc_hom + int_cos * v;
                    states[at + 1] = zs_hom + int_sin * v;
                    force += m.h_c * states[at] + m.h_s * states[at + 1];
                }
                at += 2;
            }
            forces[pair.i] += force;
        }
        (forces, states)
    }

    /// Records the states of a [Self::compute] at `time`.
    pub fn commit(&mut self, time: f64, states: Vec<f64>) {
        self.states = states;
        self.previous = Some(time);
    }
}
