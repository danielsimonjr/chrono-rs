//! `MeshSphericalDecomposition` of chrono_dem/utils/ChDemSphereDecomp.h with
//! `Real = float`, as the DEM demos call it: sphere centres that cover each
//! triangle of a mesh in rows parallel to one edge.
//!
//! The arithmetic follows the compiled template in single precision: vector
//! operations of `ChVector3<float>`, `Normalize` as a multiplication by the
//! inverse length, and the products with the double literals `2.0` and `1.5`
//! where the C++ widens them. The coordinates of the mesh are rounded to
//! single precision, as tinyobjloader reads them, then scaled and moved in
//! double precision, as `ChTriangleMeshConnected::Transform` does.
//!
//! The C++ has no bound on its loops. A radius far below the size of the
//! mesh can run it out of memory. The row loop ends only when a row is at
//! most 1.5 radii wide: rows move 2 radii toward the vertex A of the
//! smallest angle, the width falls by about 2 r (cot B + cot C) per row and
//! grows again once the rows pass A. When that fall is above 3 r, as on a
//! sliver, the loop ends only if some row width |w0 - k (fall)| lands in
//! [0, 1.5 r]; otherwise it never ends. The sliver (30, 0, 0), (38, 0, 0),
//! (34, 0.6, 0) ends at r = 0.2358 and 0.2853 but not at 0.2357 or 0.2854.
//! Here the count of centres is bounded by `limit`, which refuses such a
//! mesh after at most `limit` centres, and a last row whose step does not
//! move toward A (the x axis of a degenerate `Normalize`) rejects the mesh.

/// Largest count of centres that [sphere_decomposition] accepts by default:
/// 2^20 centres. The Wasm export holds them in f32 while the vector grows
/// (up to 24 MiB with the old block) and copies them to f64 (24 MiB), which
/// stays within the 96 MiB of one call; 2^21 centres took 98 MiB.
pub const MAX_SPHERES: usize = 1 << 20;

type V = [f32; 3];

fn sub(a: V, b: V) -> V {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
fn add(a: V, b: V) -> V {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}
fn scale(a: V, s: f32) -> V {
    [a[0] * s, a[1] * s, a[2] * s]
}
fn dot(a: V, b: V) -> f32 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
fn cross(a: V, b: V) -> V {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}
fn length(a: V) -> f32 {
    dot(a, a).sqrt()
}
/// `ChVector3::Normalize`: the x axis below the smallest normal length.
fn normalize(a: V) -> V {
    let l = length(a);
    if l < f32::MIN_POSITIVE {
        [1., 0., 0.]
    } else {
        scale(a, 1. / l)
    }
}

/// The sphere centres of `MeshSphericalDecomposition` for the triangles
/// `faces` over `vertices` (in the order of the mesh file), after each
/// coordinate is rounded to f32, as tinyobjloader reads it, and becomes
/// `scaling * v + offset` in double precision. All spheres have the radius `radius` (same length
/// unit). Returns `None` for an empty face list, a face index out of range,
/// a non-finite value, a radius that is not positive, more than `limit`
/// centres, or a last row that would not end.
pub fn sphere_decomposition(
    vertices: &[[f64; 3]],
    faces: &[[usize; 3]],
    scaling: [f32; 3],
    offset: [f32; 3],
    radius: f32,
    limit: usize,
) -> Option<Vec<[f32; 3]>> {
    if faces.is_empty()
        || !(radius > 0. && radius.is_finite())
        || scaling.iter().chain(&offset).any(|c| !c.is_finite())
        || vertices.iter().flatten().any(|c| !c.is_finite())
    {
        return None;
    }
    // tinyobjloader stores the coordinates of the file as float (`real_t`)
    // before Transform scales and moves them in double.
    let moved = |v: [f64; 3]| -> V {
        std::array::from_fn(|k| {
            (f64::from(scaling[k]) * f64::from(v[k] as f32) + f64::from(offset[k])) as f32
        })
    };
    let r = radius;
    let mut points: Vec<V> = Vec::new();
    let push = |p: V, points: &mut Vec<V>| -> Option<()> {
        if points.len() >= limit || p.iter().any(|c| !c.is_finite()) {
            return None;
        }
        points.try_reserve(1).ok()?;
        points.push(p);
        Some(())
    };
    for face in faces {
        let corner = |k: usize| vertices.get(face[k]).map(|&v| moved(v));
        let tri = [corner(0)?, corner(1)?, corner(2)?];
        let (a, b, c) = (tri[0], tri[1], tri[2]);
        // Order so that A has the smallest angle.
        let (ab, ac, bc) = (sub(b, a), sub(c, a), sub(c, b));
        let theta_a = (dot(ab, ac) / (length(ab) * length(ac))).acos().abs();
        let theta_b = (dot(bc, scale(ab, -1.)) / (length(bc) * length(ab)))
            .acos()
            .abs();
        let theta_c = std::f64::consts::PI as f32 - (theta_a + theta_b);
        let small = if theta_a <= theta_c {
            if theta_a <= theta_b {
                0
            } else {
                1
            }
        } else if theta_c <= theta_b {
            2
        } else {
            1
        };
        let (a, b, c) = (tri[small], tri[(small + 1) % 3], tri[(small + 2) % 3]);
        let bc = normalize(sub(c, b));
        let ba = normalize(sub(a, b));
        let ca = normalize(sub(a, c));
        let n_tilde = cross(scale(ba, -1.), bc);
        let n = normalize(cross(bc, n_tilde));
        let mut start = add(b, scale(add(bc, ba), r));
        let mut end = add(c, scale(sub(ca, bc), r));
        // Parallel rows until the width is too small.
        while f64::from(length(sub(start, end))) > 1.5 * f64::from(r) {
            let l = length(sub(start, end));
            let across = (f64::from(l) / (2.0 * f64::from(r))).ceil();
            if across > limit as f64 {
                return None;
            }
            let across = across as i32;
            let increment = l / across as f32;
            let mut j = 0f32;
            while j <= across as f32 {
                push(add(start, scale(bc, j * increment)), &mut points)?;
                j += 1.;
            }
            start = add(start, scale(ba, -2. * r / dot(ba, n)));
            end = add(end, scale(ca, -2. * r / dot(ca, n)));
        }
        // The last row toward the vertex A.
        let a_star = scale(add(start, end), 0.5);
        let step = normalize(sub(a, a_star));
        let end_product = dot(n, a);
        let mut start = a_star;
        if dot(start, n) > end_product && dot(scale(step, 2.), n) * r >= 0. {
            return None;
        }
        while dot(start, n) > end_product {
            push(start, &mut points)?;
            start = add(start, scale(scale(step, 2.), r));
        }
    }
    Some(points)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rows_cover_a_right_triangle_and_bad_input_is_refused() {
        let v = [[0., 0., 0.], [4., 0., 0.], [0., 4., 0.]];
        let f = [[0, 1, 2]];
        let points = sphere_decomposition(&v, &f, [1.; 3], [0.; 3], 0.5, MAX_SPHERES).unwrap();
        assert!(!points.is_empty());
        // Every centre lies in the plane of the triangle and inside its box.
        for p in &points {
            assert_eq!(p[2], 0.);
            assert!(
                (-0.5..=4.5).contains(&p[0]) && (-0.5..=4.5).contains(&p[1]),
                "{p:?}"
            );
        }
        let few = sphere_decomposition(&v, &f, [1.; 3], [0.; 3], 0.5, points.len() - 1);
        assert!(few.is_none());
        assert!(sphere_decomposition(&v, &f, [1.; 3], [0.; 3], 0.5, points.len()).is_some());
        for radius in [0., -1., f32::NAN, f32::INFINITY] {
            assert!(sphere_decomposition(&v, &f, [1.; 3], [0.; 3], radius, MAX_SPHERES).is_none());
        }
        assert!(
            sphere_decomposition(&v, &[[0, 1, 3]], [1.; 3], [0.; 3], 0.5, MAX_SPHERES).is_none()
        );
        assert!(sphere_decomposition(&v, &[], [1.; 3], [0.; 3], 0.5, MAX_SPHERES).is_none());
        // The right triangle of side 2890 at radius 1 stays below the limit,
        // side 2896 gives 1 049 075 centres and passes it.
        let side = |s: f64| [[0., 0., 0.], [s, 0., 0.], [0., s, 0.]];
        assert!(
            sphere_decomposition(&side(2890.), &f, [1.; 3], [0.; 3], 1., MAX_SPHERES).is_some()
        );
        assert!(
            sphere_decomposition(&side(2896.), &f, [1.; 3], [0.; 3], 1., MAX_SPHERES).is_none()
        );
        // A tiny radius on a large triangle passes the limit instead of
        // filling the memory.
        assert!(sphere_decomposition(&v, &f, [1e3; 3], [0.; 3], 1e-3, MAX_SPHERES).is_none());
    }
}
