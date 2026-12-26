//! One parametric curve per Wasm instance.
use super::geometry::{DATA, INPUT};
use crate::{
    curve::BezierCurve,
    line_bezier::LineBezier,
    line_poly::LinePoly,
    line_spline::{distance_pass, distance_samples, DistancePass, Line, LineBSpline},
    math::Vec3,
    nurbs::Nurbs,
};
use std::cell::RefCell;

enum Curve {
    Rational(Nurbs),
    Polynomial(LineBSpline),
    Polyline(LinePoly),
    Bezier(LineBezier),
}

impl Curve {
    fn line(&self) -> &dyn Line {
        match self {
            Self::Rational(n) => n,
            Self::Polynomial(p) => p,
            Self::Polyline(p) => p,
            Self::Bezier(p) => p,
        }
    }
}

thread_local! {
    static CURVE: RefCell<Option<Curve>> = const { RefCell::new(None) };
}

fn install(degree: usize, count: usize, knots: bool, weights: bool, closed: Option<bool>) -> bool {
    if !(1..=128).contains(&degree) || !(degree + 1..=1_000_000).contains(&count) {
        return false;
    }
    // Packed control point triples, optional knot vector, optional weights.
    let curve = DATA.with_borrow(|data| {
        let (xyz, rest) = data.split_at_checked(3 * count)?;
        let (k, w) = rest.split_at_checked(if knots { count + degree + 1 } else { 0 })?;
        if w.len() != if weights { count } else { 0 } {
            return None;
        }
        let points = xyz
            .as_chunks::<3>()
            .0
            .iter()
            .map(|&[x, y, z]| Vec3::new(x, y, z))
            .collect();
        let knots = knots.then(|| k.to_vec());
        if let Some(closed) = closed {
            LineBSpline::new(degree, points, knots, closed).map(Curve::Polynomial)
        } else {
            Nurbs::new(degree, points, knots, weights.then(|| w.to_vec())).map(Curve::Rational)
        }
    });
    if curve.is_none() {
        return false;
    }
    CURVE.set(curve);
    true
}

#[no_mangle]
pub extern "C" fn nurbs_new(degree: usize, count: usize, knots: bool, weights: bool) -> bool {
    install(degree, count, knots, weights, None)
}

#[no_mangle]
pub extern "C" fn line_bspline_new(degree: usize, count: usize, knots: bool, closed: bool) -> bool {
    install(degree, count, knots, false, Some(closed))
}

#[no_mangle]
pub extern "C" fn nurbs_sample(t: f64, tangent: bool) -> usize {
    let value = CURVE.with_borrow(|curve| {
        let curve = curve.as_ref()?;
        if !tangent {
            return curve.line().evaluate(t);
        }
        match curve {
            Curve::Rational(n) => n.tangent(t),
            Curve::Polynomial(p) => p.tangent(t),
            Curve::Polyline(p) => p.tangent(t),
            Curve::Bezier(p) => p.tangent(t),
        }
    });
    write_vector(value)
}

#[no_mangle]
pub extern "C" fn nurbs_second_derivative(t: f64) -> usize {
    write_vector(CURVE.with_borrow(|curve| match curve.as_ref()? {
        Curve::Rational(n) => n.second_derivative(t),
        Curve::Polynomial(_) | Curve::Polyline(_) | Curve::Bezier(_) => None,
    }))
}

fn write_vector(value: Option<Vec3>) -> usize {
    let Some(v) = value else {
        return 0;
    };
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend([v.x, v.y, v.z]);
        data.len()
    })
}

#[no_mangle]
pub extern "C" fn nurbs_curvature(t: f64) -> f64 {
    CURVE
        .with_borrow(|curve| match curve.as_ref()? {
            Curve::Rational(n) => n.curvature(t),
            Curve::Polynomial(_) | Curve::Polyline(_) | Curve::Bezier(_) => None,
        })
        .unwrap_or(f64::NAN)
}

#[no_mangle]
pub extern "C" fn nurbs_project(x: f64, y: f64, z: f64, tolerance: f64) -> usize {
    let result = CURVE.with_borrow(|curve| match curve.as_ref()? {
        Curve::Rational(n) => n.project(Vec3::new(x, y, z), tolerance),
        Curve::Polynomial(_) | Curve::Polyline(_) | Curve::Bezier(_) => None,
    });
    let Some(best) = result else {
        return 0;
    };
    DATA.with_borrow_mut(|data| {
        data.clear();
        let Vec3 { x, y, z } = best.point;
        data.extend([
            best.parameter,
            f64::from(best.converged),
            x,
            y,
            z,
            best.distance,
            best.curvature.unwrap_or(f64::NAN),
        ]);
        data.len()
    })
}

#[no_mangle]
pub extern "C" fn nurbs_length() -> f64 {
    CURVE
        .with_borrow(|curve| match curve.as_ref()? {
            Curve::Rational(n) => n.arc_length(),
            Curve::Polynomial(_) | Curve::Polyline(_) | Curve::Bezier(_) => None,
        })
        .unwrap_or(f64::NAN)
}

/// ChLineBSpline::SetClosed or ChLineNurbs::SetClosed on the current curve.
#[no_mangle]
pub extern "C" fn line_spline_set_closed(closed: bool) -> bool {
    CURVE.with_borrow_mut(|curve| match curve {
        Some(Curve::Polynomial(p)) => p.set_closed(closed),
        Some(Curve::Rational(n)) => {
            n.set_closed(closed);
            true
        }
        _ => false,
    })
}

/// GetOrder, point count, IsClosed, GetComplexity, then the knots.
#[no_mangle]
pub extern "C" fn line_spline_layout() -> usize {
    CURVE.with_borrow(|curve| {
        let (basis, count) = match curve {
            Some(Curve::Polynomial(p)) => (p.basis(), p.points().len()),
            Some(Curve::Rational(n)) => (n.basis(), n.points().len()),
            _ => return 0,
        };
        let closed = curve.as_ref().is_some_and(|c| c.line().is_closed());
        DATA.with_borrow_mut(|data| {
            data.clear();
            data.extend([
                basis.degree() as f64,
                count as f64,
                f64::from(closed),
                count as f64,
            ]);
            data.extend_from_slice(basis.knots());
            data.len()
        })
    })
}

/// ComputeKnotUfromU, or ComputeUfromKnotU with `inverse`.
#[no_mangle]
pub extern "C" fn line_spline_knot_map(value: f64, inverse: bool) -> f64 {
    CURVE
        .with_borrow(|curve| {
            let basis = match curve.as_ref()? {
                Curve::Polynomial(p) => p.basis(),
                Curve::Rational(n) => n.basis(),
                _ => return None,
            };
            if inverse {
                basis.u_from_knot(value)
            } else {
                basis.knot_from_u(value)
            }
        })
        .unwrap_or(f64::NAN)
}

#[no_mangle]
pub extern "C" fn line_sampled_length(sampling: usize) -> f64 {
    CURVE
        .with_borrow(|curve| curve.as_ref()?.line().sampled_length(sampling))
        .unwrap_or(f64::NAN)
}

#[no_mangle]
pub extern "C" fn line_nearest(x: f64, y: f64, z: f64, tolerance: f64) -> usize {
    let result = CURVE.with_borrow(|curve| {
        curve
            .as_ref()?
            .line()
            .nearest(Vec3::new(x, y, z), tolerance)
    });
    let Some(best) = result else {
        return 0;
    };
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend([best.parameter, f64::from(best.converged)]);
        data.len()
    })
}

fn with_line<T>(f: impl FnOnce(&dyn Line) -> Option<T>) -> Option<T> {
    CURVE.with_borrow(|curve| match curve {
        Some(curve) => f(curve.line()),
        None => super::line_path::PATH.with_borrow(|path| f(path.as_ref()?)),
    })
}

#[no_mangle]
pub extern "C" fn line_irrlicht(count: usize, r: f32, g: f32, b: f32) -> usize {
    let color = crate::color::Color::new(r, g, b);
    let Some(view) = with_line(|line| line.irrlicht_line(count, color)) else {
        return 0;
    };
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.push(f64::from(view.argb));
        data.extend(view.bounds.into_iter().flatten().map(f64::from));
        data.extend(view.positions.into_iter().flatten().map(f64::from));
        data.extend(view.indices.into_iter().map(f64::from));
        data.len()
    })
}

/// The points of the strip that Chrono::VSG draws for the curve, 0 above a limit.
#[no_mangle]
pub extern "C" fn line_strip(count: usize) -> usize {
    let Some(points) = with_line(|line| line.strip(count)) else {
        return 0;
    };
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend(points.into_iter().flat_map(|p| [p.x, p.y, p.z]));
        data.len()
    })
}

#[no_mangle]
pub extern "C" fn line_distance_samples(samples: usize) -> usize {
    let Some(points) = with_line(|line| distance_samples(line, samples)) else {
        return 0;
    };
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend(points.into_iter().flat_map(|p| [p.x, p.y, p.z]));
        data.len()
    })
}

#[no_mangle]
pub extern "C" fn line_distance_pass(samples: usize, sum: f64, maximum: f64, pass: u32) -> usize {
    // Preserve the two-pass ABI values 0 (running sum) and 1 (final mean).
    let mode = match pass {
        0 => DistancePass::Accumulate,
        1 => DistancePass::Symmetric,
        2 => DistancePass::Directed,
        _ => return 0,
    };
    DATA.with_borrow_mut(|data| {
        let (points, rest) = data.as_chunks::<3>();
        if !rest.is_empty() {
            return 0;
        }
        let xyz = points.iter().map(|&[x, y, z]| Vec3::new(x, y, z));
        let Some(totals) =
            with_line(|line| distance_pass(line, samples, xyz, [sum, maximum], mode))
        else {
            return 0;
        };
        data.clear();
        data.extend(totals);
        data.len()
    })
}

// A self-contained reconstruction record. After degree and point count
// the remaining values can be passed straight to nurbs_new with both
// optional arrays enabled in another Wasm instance.
fn pack_curve(data: &mut Vec<f64>, curve: &Nurbs) {
    data.extend([curve.basis().degree() as f64, curve.points().len() as f64]);
    data.extend(curve.points().iter().flat_map(|p| [p.x, p.y, p.z]));
    data.extend_from_slice(curve.basis().knots());
    data.extend_from_slice(curve.weights());
}

fn export_curves(write: impl FnOnce(&Nurbs, &mut Vec<f64>) -> Option<()>) -> usize {
    CURVE.with_borrow(|curve| {
        let Some(Curve::Rational(n)) = curve else {
            return 0;
        };
        DATA.with_borrow_mut(|data| {
            data.clear();
            if write(n, data).is_some() {
                data.len()
            } else {
                0
            }
        })
    })
}

#[no_mangle]
pub extern "C" fn nurbs_definition() -> usize {
    export_curves(|n, data| {
        pack_curve(data, n);
        Some(())
    })
}

#[no_mangle]
pub extern "C" fn nurbs_split(t: f64) -> usize {
    export_curves(|n, data| {
        let (left, right) = n.split(t)?;
        pack_curve(data, &left);
        pack_curve(data, &right);
        Some(())
    })
}

#[no_mangle]
pub extern "C" fn nurbs_trim(start: f64, end: f64) -> usize {
    export_curves(|n, data| {
        pack_curve(data, &n.trim(start, end)?);
        Some(())
    })
}

#[no_mangle]
pub extern "C" fn nurbs_elevate_degree() -> usize {
    export_curves(|n, data| {
        pack_curve(data, &n.elevate_degree()?);
        Some(())
    })
}

#[no_mangle]
pub extern "C" fn nurbs_remove_knot(u: f64) -> usize {
    export_curves(|n, data| {
        pack_curve(data, &n.remove_knot(u)?);
        Some(())
    })
}

#[no_mangle]
pub extern "C" fn line_poly_new(archive: bool, closed: bool) -> usize {
    let line = if archive {
        INPUT.with_borrow(|bytes| LinePoly::from_archive(std::str::from_utf8(bytes).ok()?))
    } else {
        DATA.with_borrow(|data| {
            let (xyz, rest) = data.as_chunks::<3>();
            if !rest.is_empty() || xyz.len() > LinePoly::MAX_POINTS {
                return None;
            }
            LinePoly::new(
                xyz.iter().map(|&[x, y, z]| Vec3::new(x, y, z)).collect(),
                closed,
            )
        })
    };
    let Some(line) = line else {
        return 0;
    };
    let count = line.complexity();
    CURVE.set(Some(Curve::Polyline(line)));
    count
}

#[no_mangle]
pub extern "C" fn line_poly_closed() -> bool {
    CURVE.with_borrow(|c| matches!(c,Some(Curve::Polyline(p)) if p.is_closed()))
}

#[no_mangle]
pub extern "C" fn line_poly_close(closed: bool) {
    CURVE.with_borrow_mut(|c| {
        if let Some(Curve::Polyline(p)) = c {
            p.set_closed(closed)
        }
    });
}

#[no_mangle]
pub extern "C" fn line_poly_point(i: usize) -> usize {
    write_vector(CURVE.with_borrow(|c| match c {
        Some(Curve::Polyline(p)) => p.points().get(i).copied(),
        _ => None,
    }))
}

#[no_mangle]
pub extern "C" fn line_poly_set(i: usize, x: f64, y: f64, z: f64) -> bool {
    CURVE.with_borrow_mut(|c| match c {
        Some(Curve::Polyline(p)) => p.set_point(i, Vec3::new(x, y, z)),
        _ => false,
    })
}

#[no_mangle]
pub extern "C" fn line_poly_archive() -> usize {
    CURVE.with_borrow(|c| {
        let Some(Curve::Polyline(p)) = c else {
            return 0;
        };
        let text = p.to_archive();
        let n = text.len();
        INPUT.set(text.into_bytes());
        n
    })
}

// A path file, a standalone ChLineBezier archive or explicit control rows.
#[no_mangle]
pub extern "C" fn line_bezier_new(mode: u32, closed: bool) -> usize {
    let line = match mode {
        0 | 1 => INPUT.with_borrow(|bytes| {
            let text = std::str::from_utf8(bytes).ok()?;
            if mode == 0 {
                LineBezier::parse(text)
            } else {
                LineBezier::from_archive(text)
            }
        }),
        2 => DATA.with_borrow(|data| {
            let (rows, end) = data.as_chunks::<9>();
            if !end.is_empty() || rows.len() > 65536 {
                return None;
            }
            let points = rows
                .iter()
                .map(|p| std::array::from_fn(|i| Vec3::new(p[i * 3], p[i * 3 + 1], p[i * 3 + 2])))
                .collect();
            BezierCurve::with_controls(points, closed).map(LineBezier::new)
        }),
        _ => None,
    };
    let Some(line) = line else {
        return 0;
    };
    let n = line.complexity();
    if n > 65536 {
        return 0;
    }
    let bounds = line.knot_bounds();
    CURVE.set(Some(Curve::Bezier(line)));
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.push(n as f64);
        for v in [bounds.min, bounds.max] {
            data.extend([v.x, v.y, v.z]);
        }
        data.len()
    })
}

#[no_mangle]
pub extern "C" fn line_bezier_archive() -> usize {
    let Some(text) = CURVE.with_borrow(|curve| match curve {
        Some(Curve::Bezier(p)) => p.to_archive(),
        _ => None,
    }) else {
        return 0;
    };
    let len = text.len();
    INPUT.set(text.into_bytes());
    len
}
