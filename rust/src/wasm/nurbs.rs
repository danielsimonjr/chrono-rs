//! One immutable parametric curve per Wasm instance.
use super::geometry::DATA;
use crate::{
    line_spline::{Line, LineBSpline},
    math::Vec3,
    nurbs::Nurbs,
};
use std::cell::RefCell;

enum Curve {
    Rational(Nurbs),
    Polynomial(LineBSpline),
}

impl Curve {
    fn line(&self) -> &dyn Line {
        match self {
            Self::Rational(n) => n,
            Self::Polynomial(p) => p,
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
        }
    });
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
pub extern "C" fn nurbs_length() -> f64 {
    CURVE
        .with_borrow(|curve| match curve.as_ref()? {
            Curve::Rational(n) => n.arc_length(),
            Curve::Polynomial(_) => None,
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
