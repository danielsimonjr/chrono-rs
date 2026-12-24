//! Compare the fixed-size operators and products in ChMatrixMBD.h.
use chrono_rs::{
    math::{Quat, Vec3},
    mbd_matrix::{
        double_star33, fm, fp, gl, gl_t_times_v, gl_times_q, gw, star33, star44, Matrix, Matrix34,
        Matrix43, Matrix44,
    },
};

fn xyz(v: Vec3) -> [f64; 3] {
    [v.x, v.y, v.z]
}

fn wxyz(q: Quat) -> [f64; 4] {
    [q.w, q.x, q.y, q.z]
}

#[test]
fn chrono_reference() {
    let rows = include_str!("core-mbd.csv").lines();
    assert_eq!(rows.clone().count(), 9);
    for (i, line) in rows.enumerate() {
        let r: Vec<f64> = line.split(',').map(|x| x.parse().unwrap()).collect();
        assert_eq!(r.len(), 194);
        let q = Quat::new(r[0], r[1], r[2], r[3]);
        let p = Quat::new(r[4], r[5], r[6], r[7]);
        let v = Vec3::new(r[8], r[9], r[10]);
        let w = Vec3::new(r[11], r[12], r[13]);
        let maps = [fp(q), fm(q), gl(q), gw(q)];
        let a = star33(v);
        let ab = double_star33(v, w);
        // Check signed zeros, which a dense product of two star matrices
        // can lose even though the absolute error remains zero.
        for (x, expected) in ab.0.as_flattened().iter().zip(&r[71..80]) {
            assert_eq!(x.to_bits(), expected.to_bits());
        }
        let left = star44(q);
        let stars = [left, left.semi_transpose(), left.semi_negate()];
        let mut result = Vec::new();
        for m in maps {
            result.extend_from_slice(m.0.as_flattened());
        }
        result.extend_from_slice(a.0.as_flattened());
        result.extend_from_slice(ab.0.as_flattened());
        for m in stars {
            result.extend_from_slice(m.0.as_flattened());
        }
        result.extend_from_slice((fp(q) * fm(q).transpose()).0.as_flattened());
        for m in maps {
            result.extend(xyz(m * p));
        }
        for m in maps {
            result.extend(wxyz(m.transpose() * v));
        }
        let transpose: Matrix43 = gl(q).transpose();
        result.extend(wxyz(transpose * v));
        result.extend(xyz(gl_times_q(q, p)));
        result.extend(wxyz(gl_t_times_v(q, v)));
        result.extend(xyz(a * w));
        result.extend(xyz(ab * p.vector()));
        for m in stars {
            result.extend(wxyz(m * p));
        }
        assert_eq!(result.len(), r.len() - 14);
        for (j, (actual, expected)) in result.iter().zip(&r[14..]).enumerate() {
            assert!(
                (actual - expected).abs() < 1e-13,
                "case {i} output {j}: {actual} vs {expected}"
            );
        }
    }
}

#[test]
fn local_and_world_angular_rates() {
    let q = Quat::from_axis_angle(Vec3::new(3., -4., 5.), 1.2);
    let local = Vec3::new(3., 1., -2.);
    let rate = q * Quat::new(0., local.x / 2., local.y / 2., local.z / 2.);
    let world = q.rotate(local);
    assert!((gl(q) * rate - local).norm() < 1e-14);
    assert!((gw(q) * rate - world).norm() < 1e-14);
    assert!((fp(q) * fm(q).transpose() * local - world).norm() < 1e-14);
    assert!((gl_times_q(q, rate) - local).norm() < 1e-14);
    for (a, b) in wxyz(gl_t_times_v(q, local)).into_iter().zip(wxyz(rate)) {
        assert!((a - 4. * b).abs() < 1e-14);
    }
}

#[test]
fn star_product_identities() {
    let a = Vec3::new(1., -2., 4.);
    let b = Vec3::new(0.25, 0.75, -0.125);
    assert_eq!(star33(a) * b, a.cross(b));
    assert_eq!(double_star33(a, b) * a, a.cross(b.cross(a)));
    let q = Quat::new(-0.125, 2., -1., 0.75);
    let p = Quat::new(2., -4., 6., -8.);
    let m = star44(q);
    assert_eq!(m * p, q * p);
    assert_eq!(m.semi_transpose() * p, p * q);
    assert_eq!(m.semi_negate() * p, q * p.conjugate());
    assert_eq!(m.semi_negate().semi_negate(), m);
    assert_eq!(m.semi_transpose().semi_transpose(), m);
}

/// Replay core-mbd-products.sh with general matrices, including a
/// ChMatrix43 read from Eigen storage and cancellation in the Gl shortcuts.
#[test]
fn chrono_products_and_storage() {
    let rows = include_str!("core-mbd-products.csv").lines();
    assert_eq!(rows.clone().count(), 7);
    for (case, line) in rows.enumerate() {
        let r: Vec<f64> = line.split(',').map(|x| x.parse().unwrap()).collect();
        assert_eq!(r.len(), 286);
        let q = Quat::new(r[0], r[1], r[2], r[3]);
        let p = Quat::new(r[4], r[5], r[6], r[7]);
        let v = Vec3::new(r[8], r[9], r[10]);
        let a: Matrix34 = Matrix(r[11..23].as_chunks::<4>().0.try_into().unwrap());
        let b = Matrix43::from_column_major(r[23..35].try_into().unwrap());
        let c: Matrix44 = Matrix(r[35..51].as_chunks::<4>().0.try_into().unwrap());
        assert_eq!(b.to_column_major(), r[23..35]);

        let g = gl(q);
        let mut result = Vec::new();
        result.extend(xyz(gl_times_q(q, p)));
        result.extend(wxyz(gl_t_times_v(q, v)));
        result.extend(xyz(g * p));
        result.extend(wxyz(g.transpose() * v));
        result.extend_from_slice(b.0.as_flattened());
        result.extend(xyz(a * p));
        result.extend(wxyz(b * v));
        result.extend(wxyz(a.transpose() * v));
        result.extend(wxyz(c * p));
        for op in [
            c.semi_transpose(),
            c.semi_negate(),
            c.semi_transpose().semi_negate(),
        ] {
            result.extend_from_slice(op.0.as_flattened());
        }

        let x = Vec3::new(0.5, 1.125, -0.375);
        let s = star33(x);
        let t = double_star33(x, Vec3::new(-0.25, 0.75, 1.5));
        result.extend_from_slice((s * t).0.as_flattened());
        result.extend_from_slice((t * a).0.as_flattened());
        result.extend_from_slice((a * b).0.as_flattened());
        result.extend_from_slice((a * c).0.as_flattened());
        result.extend_from_slice((b * s).0.as_flattened());
        result.extend_from_slice((b * a).0.as_flattened());
        result.extend_from_slice((c * b).0.as_flattened());
        result.extend_from_slice((c * c.transpose()).0.as_flattened());
        for map in [fp(q), fm(q), g, gw(q)] {
            result.extend_from_slice((map * c).0.as_flattened());
        }
        // All matrix products use small dyadic coefficients. The extreme
        // rates are used in direct products with specified evaluation order.
        assert_eq!(result.len(), r.len() - 51);
        for (j, (&x, &expected)) in result.iter().zip(&r[51..]).enumerate() {
            assert_eq!(x, expected, "case {case}, output {j}");
        }
    }
}
