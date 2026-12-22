//! Divergence-theorem moments of a trimmed face on any parametric surface.
//!
//! The face flux of f(x) = (x·n/3, x x·n/4, x xᵀ x·n/5) over the trimmed
//! domain D is ∬_D f(S) · (S_u × S_v) du dv. With the primitive
//! G(u, v) = ∫ f(u, s) ds from a fixed V* to v, Green's theorem turns it
//! into -∮ G du along the trim loops in parameter space. Integrating V
//! inside and the periodic U outside makes seams free (du = 0 along them).
//! The loops keep their STEP orientation, which fixes the sign for either
//! face sense. A loop that winds once around U closes at a pole, where V*
//! is placed so that the missing boundary contributes nothing. Points
//! where an edge meets a degenerate side, such as a collapsed spline row,
//! invert to different parameters; the straight gap between them is part
//! of the domain boundary and is integrated as such.
use super::geometry::{Column, Curve, Surface};
use super::moments::{square, Measure};
use super::Vec3;
use crate::quadrature::GaussLegendre;

/// One oriented trim: curve parameters from the start to the end vertex.
pub(super) struct Trim {
    pub curve: Curve,
    pub t: [f64; 2],
}

struct Rules {
    inner: GaussLegendre,
    outer: GaussLegendre,
}

/// Work bound per document: surface evaluations weighted by
/// [Surface::cost], including those of point inversion, and 4096 per
/// projected spline vertex. The robot of demo_CAS_robot uses 30.7 million
/// (about 5 s natively and 8 s in Wasm); a larger load is refused.
pub(super) const BUDGET: usize = 40_000_000;

fn scaled(m: &Measure, k: f64) -> Measure {
    Measure {
        volume: m.volume * k,
        moment: m.moment * k,
        second: m.second * k,
    }
}

struct Face<'a> {
    surface: &'a Surface,
    origin: Vec3,
    rules: Rules,
    budget: &'a mut usize,
}

impl Face<'_> {
    fn eval(&mut self, u: f64, v: f64) -> Option<[Vec3; 3]> {
        *self.budget = self.budget.checked_sub(self.surface.cost())?;
        self.surface.eval(u, v)
    }
    fn integrand(&mut self, column: &Column, v: f64) -> Option<Measure> {
        *self.budget = self.budget.checked_sub(self.surface.cost())?;
        let [s, su, sv] = column.eval(v)?;
        let x = s - self.origin;
        let g = x.dot(su.cross(sv));
        Some(Measure {
            volume: g / 3.,
            moment: x * (g / 4.),
            second: square(x) * (g / 5.),
        })
    }
    // Gauss samples along one trim, with continuous periodic parameters.
    fn trim(
        &mut self,
        trim: &Trim,
        mut hint: Option<[f64; 2]>,
        tolerance: f64,
    ) -> Option<Vec<Sample>> {
        let periods = self.surface.periods();
        let [t0, t1] = trim.t;
        // Lines get pieces of their own; curves already break at knots.
        let pieces = match (&trim.curve, self.surface.is_ruled()) {
            (_, true) => 1,
            (Curve::Line(..), false) => 4,
            _ => 1,
        };
        let mut cuts = vec![t0];
        let mut a = t0;
        for b in trim.curve.breaks(t0, t1).into_iter().chain([t1]) {
            for i in 1..=pieces {
                cuts.push(a + (b - a) * i as f64 / pieces as f64);
            }
            a = b;
        }
        let rule = self.rules.outer.clone();
        let mut edge = vec![];
        for w in cuts.windows(2) {
            let (mid, half) = ((w[0] + w[1]) / 2., (w[1] - w[0]) / 2.);
            for &[x, weight] in rule.points().iter().rev() {
                let [p, dp] = trim.curve.eval(mid + half * x)?;
                let raw = self.surface.invert(p, hint, self.budget)?;
                let uv = hint.map_or(raw, |h| near(raw, h, periods));
                let [s, su, sv] = self.eval(uv[0], uv[1])?;
                if (s - p).norm() > tolerance {
                    return None;
                }
                let (a, b, c) = (su.dot(su), su.dot(sv), sv.dot(sv));
                let du = (c * dp.dot(su) - b * dp.dot(sv)) / (a * c - b * b);
                if !du.is_finite() {
                    return None;
                }
                hint = Some(uv);
                edge.push(Sample {
                    uv,
                    du: du * weight * half,
                });
            }
        }
        Some(edge)
    }

    // G(u, v): oriented integral over V from `from` to `v`.
    fn primitive(&mut self, u: f64, from: f64, v: f64) -> Option<Measure> {
        let mut total = Measure::default();
        let mut a = from;
        let surface = self.surface;
        let breaks = surface.v_breaks(from, v);
        let column = surface.column(u, [from, v])?;
        for b in breaks.into_iter().chain([v]) {
            let (mid, half) = ((a + b) / 2., (b - a) / 2.);
            if half != 0. {
                for k in 0..self.rules.inner.points().len() {
                    let [x, w] = self.rules.inner.points()[k];
                    total.add(scaled(&self.integrand(&column, mid + half * x)?, w * half));
                }
            }
            a = b;
        }
        Some(total)
    }
}

// Unwrap periodic coordinates next to a reference point.
fn near(uv: [f64; 2], to: [f64; 2], periods: [Option<f64>; 2]) -> [f64; 2] {
    let mut out = uv;
    for i in 0..2 {
        if let Some(p) = periods[i] {
            out[i] += ((to[i] - uv[i]) / p).round() * p;
        }
    }
    out
}

/// A parameter-space sample along a loop: position and du times weight.
struct Sample {
    uv: [f64; 2],
    du: f64,
}

/// Flux of one face. `same_sense` is the ADVANCED_FACE flag, used only to
/// pick the pole of a single winding loop.
pub(super) fn face(
    surface: &Surface,
    loops: &[Vec<Trim>],
    same_sense: bool,
    origin: Vec3,
    tolerance: f64,
    budget: &mut usize,
) -> Option<Measure> {
    let rules = Rules {
        inner: GaussLegendre::new(surface.inner_nodes())?,
        outer: GaussLegendre::new(16)?,
    };
    let periods = surface.periods();
    let mut f = Face {
        surface,
        origin,
        rules,
        budget,
    };
    // Gauss samples of every loop, then gap segments in parameter space.
    let mut samples: Vec<Sample> = vec![];
    let mut winding = 0i32;
    let mut first_v = None;
    // Per loop: first sample, U turns and V of its start.
    let mut spans: Vec<(usize, i32, f64)> = vec![];
    for ring in loops {
        let begin = samples.len();
        let mut previous: Option<[f64; 2]> = None;
        let mut loop_start: Option<[f64; 2]> = None;
        for trim in ring {
            let mut edge = f.trim(trim, previous, tolerance)?;
            // Both vertices, inverted next to the adjacent interior samples.
            let [t0, t1] = trim.t;
            let first = edge.first()?.uv;
            let last = edge.last()?.uv;
            let mut a = near(
                surface.invert(trim.curve.eval(t0)?[0], Some(first), f.budget)?,
                first,
                periods,
            );
            let mut b = near(
                surface.invert(trim.curve.eval(t1)?[0], Some(last), f.budget)?,
                last,
                periods,
            );
            if let Some(e) = previous {
                let moved = near(a, e, periods);
                let d = [moved[0] - a[0], moved[1] - a[1]];
                for s in &mut edge {
                    s.uv = [s.uv[0] + d[0], s.uv[1] + d[1]];
                }
                a = moved;
                b = [b[0] + d[0], b[1] + d[1]];
                gap(&mut samples, e, a, &f.rules.outer);
            }
            loop_start.get_or_insert(a);
            previous = Some(b);
            samples.extend(edge);
        }
        // Close the loop: a whole number of periods is a winding, any
        // other difference is a degenerate side.
        let (Some(s), Some(e)) = (loop_start, previous) else {
            return None;
        };
        let closing = near(s, e, periods);
        gap(&mut samples, e, closing, &f.rules.outer);
        first_v.get_or_insert(s[1]);
        if closing[1] != s[1] {
            return None;
        }
        let mut turns = 0;
        if let Some(p) = periods[0] {
            let t = ((closing[0] - s[0]) / p).round();
            if t.abs() > 1. {
                return None;
            }
            turns = t as i32;
            winding += turns;
        }
        spans.push((begin, turns, s[1]));
    }
    // On a torus the V of each loop is known modulo 2π. The face lies on
    // the left of a loop that winds around U (its right when the face is
    // reversed), which fixes the period of every other loop.
    if let (Some(p), Some(&(_, turns, v0))) = (periods[1], spans.iter().find(|s| s.1 != 0)) {
        let up = (turns > 0) == same_sense;
        for (k, &(begin, _, v)) in spans.iter().enumerate() {
            let end = spans.get(k + 1).map_or(samples.len(), |s| s.0);
            let target = if up {
                v0 + (v - v0).rem_euclid(p)
            } else {
                v0 - (v0 - v).rem_euclid(p)
            };
            let shift = target - v;
            for s in &mut samples[begin..end] {
                s.uv[1] += shift;
            }
        }
        first_v = Some(v0);
    }
    let start = match winding {
        0 => first_v?,
        1 | -1 => surface.pole((winding > 0) == same_sense)?,
        _ => return None,
    };
    let mut total = Measure::default();
    for s in &samples {
        total.add(scaled(&f.primitive(s.uv[0], start, s.uv[1])?, -s.du));
    }
    (total.volume.is_finite() && total.moment.is_finite()).then_some(total)
}

// Straight parameter segment across a degenerate side.
fn gap(samples: &mut Vec<Sample>, a: [f64; 2], b: [f64; 2], rule: &GaussLegendre) {
    let d = [b[0] - a[0], b[1] - a[1]];
    if d[0] == 0. {
        return;
    }
    for &[x, w] in rule.points() {
        let t = 0.5 + 0.5 * x;
        samples.push(Sample {
            uv: [a[0] + d[0] * t, a[1] + d[1] * t],
            du: d[0] * w * 0.5,
        });
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::{Frame, Quat};
    use crate::nurbs_surface::NurbsSurface;
    use std::f64::consts::{FRAC_PI_2, PI, TAU};

    fn at(z: f64) -> Frame {
        Frame::new(Vec3::new(0., 0., z), Quat::IDENTITY)
    }
    fn circle(r: f64, z: f64, turn: f64) -> Vec<Trim> {
        vec![Trim {
            curve: Curve::Conic(at(z), r, r),
            t: [0., turn],
        }]
    }
    // Sum of the face fluxes, then volume, centroid and ∫z², ∫x² about it.
    fn solid(faces: &[(Surface, Vec<Vec<Trim>>, bool)]) -> (f64, Vec3, f64, f64) {
        let origin = Vec3::new(0.1, -0.2, 0.3);
        let mut total = Measure::default();
        let mut budget = BUDGET;
        for (s, loops, same) in faces {
            total.add(face(s, loops, *same, origin, 1e-12, &mut budget).unwrap());
        }
        let solid = total.centered(origin).unwrap();
        let (c, v, d) = (solid.center, solid.volume, solid.central.diagonal());
        (v, c, d.z + v * c.z * c.z, d.x + v * c.x * c.x)
    }

    // Exact values within 1e-14 relative.
    fn near(a: f64, b: f64) {
        near_by(a, b, 1e-14);
    }
    fn near_by(a: f64, b: f64, tolerance: f64) {
        assert!((a - b).abs() <= tolerance * b.abs().max(1e-3), "{a} vs {b}");
    }

    #[test]
    fn hemisphere_closes_at_its_pole() {
        let r = 0.7;
        let (v, c, zz, xx) = solid(&[
            (Surface::Sphere(at(0.), r), vec![circle(r, 0., TAU)], true),
            (Surface::Plane(at(0.)), vec![circle(r, 0., -TAU)], false),
        ]);
        near(v, TAU / 3. * r.powi(3));
        near(c.z, 3. * r / 8.);
        near(c.x.abs() + c.y.abs() + 1., 1.);
        near(zz, 2. / 15. * PI * r.powi(5));
        near(xx, 2. / 15. * PI * r.powi(5));
    }

    #[test]
    fn half_torus_across_the_v_seam() {
        let (big, r) = (2., 0.5);
        let (v, c, ..) = solid(&[
            (
                Surface::Torus(at(0.), big, r),
                vec![circle(big + r, 0., TAU), circle(big - r, 0., -TAU)],
                true,
            ),
            (
                Surface::Plane(at(0.)),
                vec![circle(big + r, 0., -TAU), circle(big - r, 0., TAU)],
                false,
            ),
        ]);
        near(v, PI * PI * big * r * r);
        near(c.z, 4. * r / (3. * PI));
    }

    #[test]
    fn cone_closes_at_its_apex() {
        let (v, c, ..) = solid(&[
            (
                Surface::Cone(at(0.), 1., -0.5),
                vec![circle(1., 0., TAU)],
                true,
            ),
            (Surface::Plane(at(0.)), vec![circle(1., 0., -TAU)], false),
        ]);
        near(v, TAU / 3.);
        near(c.z, 0.5);
    }

    #[test]
    fn extruded_circle_and_revolved_line_are_cylinders() {
        let (r, h) = (0.3, 1.25);
        let side = |s: Surface| {
            solid(&[
                (s, vec![circle(r, 0., TAU), circle(r, h, -TAU)], true),
                (Surface::Plane(at(0.)), vec![circle(r, 0., -TAU)], false),
                (Surface::Plane(at(h)), vec![circle(r, h, TAU)], true),
            ])
        };
        let extruded = Surface::Extrusion(Curve::Conic(at(0.), r, r), Vec3::new(0., 0., h));
        let line = Curve::Line(Vec3::new(r, 0., 0.), Vec3::new(r, 0., h));
        let revolved = Surface::Revolution(line, Vec3::ZERO, Vec3::Z);
        for (v, c, zz, xx) in [side(extruded), side(revolved)] {
            near(v, PI * r * r * h);
            near(c.z, h / 2.);
            near(zz, PI * r * r * h.powi(3) / 3.);
            near(xx, PI * r.powi(4) * h / 4.);
        }
    }

    fn line(a: Vec3, b: Vec3) -> Trim {
        Trim {
            curve: Curve::Line(a, b),
            t: [0., 1.],
        }
    }
    fn arc(r: f64, z: f64, t: [f64; 2]) -> Trim {
        Trim {
            curve: Curve::Conic(at(z), r, r),
            t,
        }
    }
    fn plane(origin: Vec3, x: Vec3, y: Vec3) -> Surface {
        Surface::Plane(Frame::new(origin, Quat::from_axes(x, y, x.cross(y))))
    }

    #[test]
    fn tetrahedron_of_collapsed_spline_patches() {
        // Each face is a bilinear patch from its base edge (V = 0) to the
        // apex, whose row V = 1 collapses to one point. The trims meet
        // that row at the apex and the gap along it closes each loop.
        let (a, b, c) = (0.7, 1.1, 1.9);
        let o = Vec3::ZERO;
        let [x, y, z] = [Vec3::X * a, Vec3::Y * b, Vec3::Z * c];
        let patch = |p: Vec3, q: Vec3, apex: Vec3| {
            let net = vec![p, apex, q, apex];
            let s = NurbsSurface::new([1, 1], [2, 2], net, [None, None], None).unwrap();
            let loops = vec![vec![line(p, q), line(q, apex), line(apex, p)]];
            (Surface::Spline(s), loops, true)
        };
        // Inversion near the apex divides by |S_u| ∝ 1 - v, which is 0.0053
        // at the last Gauss node: rounding grows to about 4e-14.
        let tolerance = 1e-13;
        let (v, cg, zz, xx) = solid(&[
            patch(o, y, x),
            patch(o, x, z),
            patch(o, z, y),
            patch(x, y, z),
        ]);
        near_by(v, a * b * c / 6., tolerance);
        near_by(cg.x, a / 4., tolerance);
        near_by(cg.y, b / 4., tolerance);
        near_by(cg.z, c / 4., tolerance);
        near_by(zz, a * b * c * c * c / 60., tolerance);
        near_by(xx, a * a * a * b * c / 60., tolerance);
    }

    #[test]
    fn box_under_a_bilinear_roof() {
        // The roof z = h + k x y is a curved bilinear patch.
        let (a, b, h, k) = (0.9, 1.4, 0.6, 0.8);
        let corner = |x: f64, y: f64, z: f64| Vec3::new(x, y, z);
        let [b00, b10, b11, b01] =
            [(0., 0.), (a, 0.), (a, b), (0., b)].map(|(x, y)| corner(x, y, 0.));
        let [t00, t10, t11, t01] =
            [(0., 0.), (a, 0.), (a, b), (0., b)].map(|(x, y)| corner(x, y, h + k * x * y));
        let roof = NurbsSurface::new([1, 1], [2, 2], vec![t00, t01, t10, t11], [None, None], None);
        let ring = |p: [Vec3; 4]| vec![(0..4).map(|i| line(p[i], p[(i + 1) % 4])).collect()];
        let (v, cg, zz, xx) = solid(&[
            (
                Surface::Spline(roof.unwrap()),
                ring([t00, t10, t11, t01]),
                true,
            ),
            (Surface::Plane(at(0.)), ring([b00, b01, b11, b10]), false),
            (
                plane(b00, Vec3::Z, Vec3::X),
                ring([b00, b10, t10, t00]),
                false,
            ),
            (
                plane(b10, Vec3::Y, Vec3::Z),
                ring([b10, b11, t11, t10]),
                true,
            ),
            (
                plane(b01, Vec3::Z, Vec3::X),
                ring([b11, b01, t01, t11]),
                true,
            ),
            (
                plane(b00, Vec3::Y, Vec3::Z),
                ring([b01, b00, t00, t01]),
                false,
            ),
        ]);
        let (a2, b2) = (a * a, b * b);
        let volume = a * b * h + k * a2 * b2 / 4.;
        near(v, volume);
        near(cg.x * volume, h * a2 * b / 2. + k * a2 * a * b2 / 6.);
        near(
            cg.z * volume,
            (h * h * a * b + h * k * a2 * b2 / 2. + k * k * a2 * a * b2 * b / 9.) / 2.,
        );
        let cubes = h.powi(3) * a * b
            + 0.75 * h * h * k * a2 * b2
            + h * k * k * a2 * a * b2 * b / 3.
            + k.powi(3) * a2 * a2 * b2 * b2 / 16.;
        near(zz, cubes / 3.);
        near(xx, h * a2 * a * b / 3. + k * a2 * a2 * b2 / 8.);
    }

    #[test]
    fn cone_over_a_twisted_bilinear_patch() {
        // Planar triangles join the origin to the edges of a generic
        // bilinear patch. About the origin the triangles carry no flux, so
        // the moments are those of the patch: a direct 8 x 8 Gauss surface
        // integral, exact for these polynomials, is the reference.
        let p = [
            Vec3::new(0.2, -0.1, 1.0),
            Vec3::new(-0.3, 0.9, 1.3),
            Vec3::new(1.1, 0.05, 0.8),
            Vec3::new(0.9, 1.2, 1.6),
        ];
        let net = NurbsSurface::new([1, 1], [2, 2], p.to_vec(), [None, None], None).unwrap();
        let s = |u: f64, v: f64| {
            let at = p[0] * ((1. - u) * (1. - v))
                + p[1] * ((1. - u) * v)
                + p[2] * (u * (1. - v))
                + p[3] * (u * v);
            let su = (p[2] - p[0]) * (1. - v) + (p[3] - p[1]) * v;
            let sv = (p[1] - p[0]) * (1. - u) + (p[3] - p[2]) * u;
            (at, su.cross(sv))
        };
        let rule = GaussLegendre::new(8).unwrap();
        let (mut volume, mut first, mut zz, mut xx) = (0., Vec3::ZERO, 0., 0.);
        for &[x, w] in rule.points() {
            for &[y, z] in rule.points() {
                let (at, n) = s(0.5 + 0.5 * x, 0.5 + 0.5 * y);
                let g = at.dot(n) * w * z / 4.;
                volume += g / 3.;
                first += at * (g / 4.);
                zz += at.z * at.z * g / 5.;
                xx += at.x * at.x * g / 5.;
            }
        }
        let side = |a: Vec3, b: Vec3| {
            let x = a.normalized();
            let y = (b - x * b.dot(x)).normalized();
            let ring = vec![vec![line(b, a), line(a, Vec3::ZERO), line(Vec3::ZERO, b)]];
            (
                Surface::Plane(Frame::new(Vec3::ZERO, Quat::from_axes(x, y, x.cross(y)))),
                ring,
                true,
            )
        };
        let (v, cg, z2, x2) = solid(&[
            (
                Surface::Spline(net),
                vec![vec![
                    line(p[0], p[2]),
                    line(p[2], p[3]),
                    line(p[3], p[1]),
                    line(p[1], p[0]),
                ]],
                true,
            ),
            side(p[0], p[2]),
            side(p[2], p[3]),
            side(p[3], p[1]),
            side(p[1], p[0]),
        ]);
        assert!(volume > 0.);
        near(v, volume);
        near(cg.x, first.x / volume);
        near(cg.y, first.y / volume);
        near(cg.z, first.z / volume);
        near(z2, zz);
        near(x2, xx);
    }

    #[test]
    fn rational_spline_wedge_in_both_orders() {
        // A quarter cylinder whose side is a rational quadratic arc swept
        // along Z, with the arc along U and then along V: a swapped index,
        // weight or derivative changes the result.
        let (r, h) = (0.8, 1.3);
        let w = std::f64::consts::FRAC_1_SQRT_2;
        let arc_net = [
            Vec3::new(r, 0., 0.),
            Vec3::new(r, r, 0.),
            Vec3::new(0., r, 0.),
        ];
        let rise = Vec3::Z * h;
        let (o, top) = (Vec3::ZERO, Vec3::Z * h);
        let (xr, yr) = (Vec3::X * r, Vec3::Y * r);
        let side = |arc_along_u: bool| {
            let (net, weights, degrees, size) = if arc_along_u {
                let net = arc_net.iter().flat_map(|p| [*p, *p + rise]).collect();
                (net, vec![1., 1., w, w, 1., 1.], [2, 1], [3, 2])
            } else {
                let net = [0., 1.]
                    .iter()
                    .flat_map(|k| arc_net.map(|p| p + rise * *k))
                    .collect();
                (net, vec![1., w, 1., 1., w, 1.], [1, 2], [2, 3])
            };
            // Knot domains of width 2.5 and 0.75: derivatives carry the
            // chain rule to normalized parameters.
            let arc_knots = vec![1., 1., 1., 3.5, 3.5, 3.5];
            let rise_knots = vec![-2., -2., -1.25, -1.25];
            let knots = if arc_along_u {
                [Some(arc_knots), Some(rise_knots)]
            } else {
                [Some(rise_knots), Some(arc_knots)]
            };
            let s = NurbsSurface::new(degrees, size, net, knots, Some(weights)).unwrap();
            // Counterclockwise about the outward normal in either order:
            // the patch normal points inward when the arc runs along V.
            let ring = vec![
                arc(r, 0., [0., FRAC_PI_2]),
                line(yr, yr + rise),
                arc(r, h, [FRAC_PI_2, 0.]),
                line(xr + rise, xr),
            ];
            (Surface::Spline(s), vec![ring], arc_along_u)
        };
        for along_u in [true, false] {
            let (v, cg, zz, xx) = solid(&[
                side(along_u),
                (
                    Surface::Plane(at(0.)),
                    vec![vec![line(o, yr), arc(r, 0., [FRAC_PI_2, 0.]), line(xr, o)]],
                    false,
                ),
                (
                    Surface::Plane(at(h)),
                    vec![vec![
                        line(top, xr + rise),
                        arc(r, h, [0., FRAC_PI_2]),
                        line(yr + rise, top),
                    ]],
                    true,
                ),
                (
                    plane(o, Vec3::Y, Vec3::Z),
                    vec![vec![
                        line(o, top),
                        line(top, yr + rise),
                        line(yr + rise, yr),
                        line(yr, o),
                    ]],
                    false,
                ),
                (
                    plane(o, Vec3::Z, Vec3::X),
                    vec![vec![
                        line(o, xr),
                        line(xr, xr + rise),
                        line(xr + rise, top),
                        line(top, o),
                    ]],
                    false,
                ),
            ]);
            near(v, PI * r * r * h / 4.);
            near(cg.x, 4. * r / (3. * PI));
            near(cg.y, 4. * r / (3. * PI));
            near(cg.z, h / 2.);
            near(zz, PI * r * r * h.powi(3) / 12.);
            near(xx, PI * r.powi(4) * h / 16.);
        }
    }

    #[test]
    fn rejects_open_and_double_windings() {
        let mut budget = BUDGET;
        let sphere = Surface::Sphere(at(0.), 1.);
        // A loop around a cylinder cannot close at a pole.
        let cylinder = Surface::Cone(at(0.), 1., 0.);
        assert!(face(
            &cylinder,
            &[circle(1., 0., TAU)],
            true,
            Vec3::ZERO,
            1e-9,
            &mut budget
        )
        .is_none());
        assert!(face(
            &sphere,
            &[circle(1., 0., 2. * TAU)],
            true,
            Vec3::ZERO,
            1e-9,
            &mut budget
        )
        .is_none());
        // A trim away from its surface.
        assert!(face(
            &sphere,
            &[circle(0.9, 0., TAU)],
            true,
            Vec3::ZERO,
            1e-9,
            &mut budget
        )
        .is_none());
        let mut empty = 10;
        assert!(face(
            &sphere,
            &[circle(1., 0., TAU)],
            true,
            Vec3::ZERO,
            1e-9,
            &mut empty
        )
        .is_none());
    }

    #[test]
    fn general_path_matches_closed_form() {
        let text = include_str!("../../../data/cascade/assembly.stp");
        let exact = crate::step::parse(text).unwrap();
        crate::step::solid::tests::GENERAL.set(true);
        let general = crate::step::parse(text).unwrap();
        crate::step::solid::tests::GENERAL.set(false);
        for (a, b) in exact.iter().zip(&general) {
            let (p, q) = (
                a.mass_properties(1000.).unwrap(),
                b.mass_properties(1000.).unwrap(),
            );
            assert!((a.volume - b.volume).abs() <= 1e-14 * a.volume);
            assert!((a.center - b.center).norm() <= 1e-15);
            for i in 0..3 {
                for j in 0..3 {
                    assert!((p.inertia[i][j] - q.inertia[i][j]).abs() <= 1e-17);
                }
            }
        }
    }
}
