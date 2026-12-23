//! Signed SVD and right polar convention from utest_MCORE_svd.cpp.
//! One-sided Jacobi keeps small singular values out of the normal equations.
use super::{columns, dot, matrix, multiply, transpose, Matrix, Vector};

const IDENTITY: Matrix = [1., 0., 0., 0., 1., 0., 0., 0., 1.];

fn norm([x, y, z]: Vector) -> f64 {
    crate::math::hypot(crate::math::hypot(x, y), z)
}

fn unit(v: Vector) -> Vector {
    let n = norm(v);
    v.map(|x| x / n)
}

fn cross([a, b, c]: Vector, [x, y, z]: Vector) -> Vector {
    [b * z - c * y, c * x - a * z, a * y - b * x]
}

fn rotate(cols: &mut [Vector; 3], p: usize, q: usize, c: f64, s: f64) {
    let (u, v) = (cols[p], cols[q]);
    for i in 0..3 {
        cols[p][i] = c * u[i] - s * v[i];
        cols[q][i] = s * u[i] + c * v[i];
    }
}

// Orthogonalize a pair of columns by applying the same rotation on the
// right to A and V. Scale locally to avoid squaring unscaled matrix entries.
fn sweep_pair(a: &mut [Vector; 3], v: &mut [Vector; 3], p: usize, q: usize) -> bool {
    let (x, y) = (norm(a[p]), norm(a[q]));
    if x == 0. || y == 0. {
        return false;
    }
    let cosine = dot(a[p].map(|t| t / x), a[q].map(|t| t / y));
    if cosine.abs() <= 4. * f64::EPSILON {
        return false;
    }
    let scale = x.max(y);
    let (x, y) = (x / scale, y / scale);
    let b = 2. * cosine * x * y;
    if b == 0. {
        return false;
    }
    let gap = (y - x) * (y + x);
    let t = b / (gap + crate::math::hypot(b, gap).copysign(gap));
    let c = 1. / (1. + t * t).sqrt();
    let s = t * c;
    rotate(a, p, q, c, s);
    rotate(v, p, q, c, s);
    true
}

// Complete two directions into a proper rotation. A rank-one input leaves
// the second direction undetermined, so choose the least aligned coordinate.
fn basis(first: Vector, second: Vector) -> Matrix {
    let a = unit(first);
    let mut z = cross(a, second);
    if norm(z) <= 8. * f64::EPSILON {
        let mut k = 0;
        for i in [1, 2] {
            if a[i].abs() < a[k].abs() {
                k = i;
            }
        }
        z = cross(a, columns(&IDENTITY)[k]);
    }
    let c = unit(z);
    let b = cross(c, a);
    [a, b, c].as_flattened().try_into().unwrap()
}

fn decompose(input: &Matrix) -> (Matrix, Vector, Matrix) {
    let scale = input.iter().fold(0_f64, |m, x| m.max(x.abs()));
    if scale == 0. {
        return (IDENTITY, [0.; 3], IDENTITY);
    }
    // Scale very small inputs up, preserving the full exponent range
    // in mixed-magnitude matrices. hypot handles large column norms.
    let scale = scale.min(1.);
    let mut a = columns(&input.map(|t| t / scale));
    let mut v = columns(&IDENTITY);
    for _ in 0..16 {
        let mut changed = false;
        for (p, q) in [(0, 1), (0, 2), (1, 2)] {
            changed |= sweep_pair(&mut a, &mut v, p, q);
        }
        if !changed {
            break;
        }
    }
    let mut d = a.map(norm);
    for (p, q) in [(0, 1), (1, 2), (0, 1)] {
        if d[p] < d[q] {
            d.swap(p, q);
            a.swap(p, q);
            v.swap(p, q);
        }
    }
    // Fix the paired signs by the dominant entries of V's first two
    // columns. Complete both frames right-handed, assigning a reflection
    // to the smallest singular value (the PhysBAM convention in the test).
    for j in [0, 1] {
        let mut k = 0;
        for i in [1, 2] {
            if v[j][i].abs() > v[j][k].abs() {
                k = i;
            }
        }
        if v[j][k] < 0. {
            v[j] = v[j].map(|x| -x);
            a[j] = a[j].map(|x| -x);
        }
    }
    let u = basis(a[0], if d[1] == 0. { [0.; 3] } else { unit(a[1]) });
    let right = basis(v[0], v[1]);
    if d[2] > 0. && dot(columns(&u)[2], unit(a[2])) * dot(columns(&right)[2], v[2]) < 0. {
        d[2] = -d[2];
    }
    (u, d.map(|t| t * scale), right)
}

pub(super) fn svd(a: &Matrix) -> [f64; 21] {
    let (u, s, v) = decompose(a);
    let mut output = [0.; 21];
    output[..9].copy_from_slice(&u);
    output[9..12].copy_from_slice(&s);
    output[12..].copy_from_slice(&v);
    output
}

pub(super) fn polar(a: &Matrix) -> [f64; 18] {
    let (u, d, v) = decompose(a);
    let vt = transpose(&v);
    let r = multiply(&u, &vt);
    let s = multiply(&matrix(|i| v[i] * d[i / 3]), &vt);
    let st = transpose(&s);
    let stretch = matrix(|i| s[i].midpoint(st[i]));
    [r, stretch].as_flattened().try_into().unwrap()
}
