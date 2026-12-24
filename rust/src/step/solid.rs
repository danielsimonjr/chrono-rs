//! Boundary integration by the divergence theorem. Each oriented face
//! contributes integral(x·n)/3 to volume and integral(x (x·n))/4 to its
//! first moment and integral(xxᵀ (x·n))/5 to the second moment. All integrations are analytic, including circular trims.
use super::flux;
use super::geometry::Curve;
use super::{
    moments::{mixed, square, transverse, Measure, Solid, Sym},
    Document, Value, Vec3,
};
use std::collections::BTreeMap;
use std::f64::consts::{PI, TAU};

/// One edge of a face loop, in the direction of the loop.
pub(super) struct Oriented {
    pub edge: u32,
    pub curve: u32,
    pub start: u32,
    pub end: u32,
    /// The loop runs along the curve direction.
    pub along: bool,
    /// The loop runs from the first to the second EDGE_CURVE vertex.
    pub positive: bool,
}

/// A face of a shell: surface, ADVANCED_FACE same_sense, edge loops.
pub(super) struct Topology {
    pub surface: u32,
    pub same: bool,
    pub rings: Vec<Vec<Oriented>>,
}

const EPS: f64 = 1e-9;
/// Largest distance of a vertex from its edge curve, and of a trim from
/// its surface, in metres. Exported files exceed their declared
/// uncertainty, which OCCT tolerates by enlarging vertex tolerances: the
/// robot of demo_CAS_robot declares 1e-6 m, its vertices lie up to
/// 9.0e-6 m off their B-spline edges and its trims up to 1.8e-6 m off
/// their surfaces. The bound is 3.3 times the larger offset.
pub(super) const VERTEX: f64 = 3e-5;
#[derive(Clone, Copy)]
struct Arc {
    center: Vec3,
    axis: Vec3,
    radius: f64,
    sweep: f64,
}
struct Edge {
    start: Vec3,
    end: Vec3,
    arc: Option<Arc>,
}

impl Document<'_> {
    pub(super) fn vertex(&self, id: u32) -> Option<Vec3> {
        let [Value::Text(_), point] = self.entity(id, "VERTEX_POINT")? else {
            return None;
        };
        self.point(point)
    }
    fn edge(&self, curve: u32, start: u32, end: u32, positive: bool) -> Option<Edge> {
        let x = self.vertex(start)?;
        let y = self.vertex(end)?;
        let c = self.call(curve)?;
        let arc = match (c.name, c.args.as_slice()) {
            ("LINE", [Value::Text(_), p, v]) => {
                let [Value::Text(_), d, length] = self.entity(v.id()?, "VECTOR")? else {
                    return None;
                };
                let dir = self.direction(d)?;
                if length.number()? <= 0.
                    || (x - y).norm() <= EPS
                    || (x - self.point(p)?).cross(dir).norm() > EPS
                    || (y - x).cross(dir).norm() > EPS
                    || ((y - x).dot(dir) > 0.) != positive
                {
                    return None;
                }
                None
            }
            ("CIRCLE", [Value::Text(_), placement, r]) => {
                let frame = self.frame(placement)?;
                let axis = frame.rotation.rotate(Vec3::Z);
                let center = frame.position;
                let radius = r.number()?;
                if radius <= EPS {
                    return None;
                }
                for p in [x - center, y - center] {
                    if (p.norm() - radius).abs() > EPS || p.dot(axis).abs() > EPS {
                        return None;
                    }
                }
                let a = x - center;
                let b = y - center;
                let sign = if positive { 1. } else { -1. };
                let sweep = if start == end {
                    sign * TAU
                } else {
                    let angle = axis.dot(a.cross(b)).atan2(a.dot(b));
                    sign * (sign * angle).rem_euclid(TAU)
                };
                if !sweep.is_finite() || sweep == 0. {
                    return None;
                }
                Some(Arc {
                    center,
                    axis,
                    radius,
                    sweep,
                })
            }
            _ => return None,
        };
        Some(Edge {
            start: x,
            end: y,
            arc,
        })
    }

    /// Faces of a CLOSED_SHELL with their oriented edge loops. Every edge
    /// must be used once in each direction. Charges the loop sizes to
    /// `budget`.
    pub(super) fn shell(&self, id: u32, budget: &mut usize) -> Option<Vec<Topology>> {
        let [Value::Text(_), Value::List(faces)] = self.entity(id, "CLOSED_SHELL")? else {
            return None;
        };
        let mut incidence = BTreeMap::new();
        let mut out = Vec::with_capacity(faces.len().min(4096));
        for face in faces {
            let [Value::Text(_), Value::List(bounds), surface, same] =
                self.entity(face.id()?, "ADVANCED_FACE")?
            else {
                return None;
            };
            if bounds.is_empty() {
                return None;
            }
            let mut rings: Vec<Vec<Oriented>> = vec![];
            for b in bounds {
                let bound = self.call(b.id()?)?;
                if !matches!(bound.name, "FACE_BOUND" | "FACE_OUTER_BOUND") {
                    return None;
                }
                let [Value::Text(_), ring, direction] = bound.args.as_slice() else {
                    return None;
                };
                let [Value::Text(_), Value::List(ids)] = self.entity(ring.id()?, "EDGE_LOOP")?
                else {
                    return None;
                };
                let forward = direction.flag()?;
                if ids.is_empty() {
                    return None;
                }
                *budget = budget.checked_sub(ids.len())?;
                let mut edges = vec![];
                for j in 0..ids.len() {
                    let id = ids[if forward { j } else { ids.len() - 1 - j }].id()?;
                    let [Value::Text(_), Value::Token("*"), Value::Token("*"), e, oriented] =
                        self.entity(id, "ORIENTED_EDGE")?
                    else {
                        return None;
                    };
                    let positive = oriented.flag()? == forward;
                    let e = e.id()?;
                    let count = incidence.entry(e).or_insert(0u8);
                    let flag = if positive { 1 } else { 2 };
                    if *count & flag != 0 {
                        return None;
                    }
                    *count |= flag;
                    let [Value::Text(_), a, b, curve, sense] = self.entity(e, "EDGE_CURVE")? else {
                        return None;
                    };
                    let (a, b) = if positive {
                        (a.id()?, b.id()?)
                    } else {
                        (b.id()?, a.id()?)
                    };
                    if edges.last().is_some_and(|o: &Oriented| o.end != a) {
                        return None;
                    }
                    edges.push(Oriented {
                        edge: e,
                        curve: curve.id()?,
                        start: a,
                        end: b,
                        along: positive == sense.flag()?,
                        positive,
                    });
                }
                if edges.last()?.end != edges.first()?.start {
                    return None;
                }
                rings.push(edges);
            }
            out.push(Topology {
                surface: surface.id()?,
                same: same.flag()?,
                rings,
            });
        }
        if incidence.values().any(|count| *count != 3) {
            return None;
        }
        Some(out)
    }

    pub(super) fn solid(
        &self,
        id: u32,
        budget: &mut usize,
        flux_budget: &mut usize,
        cavity: bool,
        metres: f64,
    ) -> Option<Solid> {
        let mut total = Measure::default();
        let mut origin = None;
        for face in self.shell(id, budget)? {
            // Evaluate all face moments about the same nearby origin.
            let shift = *origin.get_or_insert(self.vertex(face.rings.first()?.first()?.start)?);
            let mut edges = vec![];
            for o in face.rings.iter().flatten() {
                match self.edge(o.curve, o.start, o.end, o.along) {
                    Some(edge) if !tests::forced() => edges.push(edge),
                    _ => {
                        edges.clear();
                        break;
                    }
                }
            }
            let closed_form = if edges.is_empty() {
                None
            } else {
                self.closed_form(face.surface, face.same, &mut edges, shift)
            };
            let m = match closed_form {
                Some(m) => m,
                None => {
                    let tolerance = VERTEX / metres;
                    self.general(&face, shift, tolerance, flux_budget)?
                }
            };
            total.add(m);
        }
        // A cavity shell may face either way; its magnitude is removed.
        if cavity && total.volume < 0. {
            total = Measure {
                volume: -total.volume,
                moment: total.moment * -1.,
                second: total.second * -1.,
            };
        }
        if !(total.volume.is_finite() && total.volume > 0. && total.moment.is_finite()) {
            return None;
        }
        total.centered(origin?)
    }

    /// Curve of an oriented edge and its parameters from start to end
    /// vertex. Both vertices must lie within `tolerance` of the curve.
    pub(super) fn trim(&self, o: &Oriented, tolerance: f64) -> Option<flux::Trim> {
        let (x, y) = (self.vertex(o.start)?, self.vertex(o.end)?);
        let curve = self.curve(o.curve, x, y)?;
        let t = match &curve {
            Curve::Line(..) => [0., 1.],
            _ => {
                let (ta, da) = curve.parameter(x)?;
                let (tb, db) = curve.parameter(y)?;
                if da.max(db) > tolerance {
                    return None;
                }
                let conic = matches!(curve, Curve::Conic(..));
                let period = if conic { TAU } else { 1. };
                match (conic, o.start == o.end, o.along) {
                    (true, true, true) => [ta, ta + TAU],
                    (true, true, false) => [ta, ta - TAU],
                    (true, false, true) => [ta, ta + (tb - ta).rem_euclid(period)],
                    (true, false, false) => [ta, ta - (ta - tb).rem_euclid(period)],
                    (false, true, true) => [0., 1.],
                    (false, true, false) => [1., 0.],
                    (false, false, _) => [ta, tb],
                }
            }
        };
        Some(flux::Trim { curve, t })
    }

    // Trims of one face for the general integrator.
    fn general(
        &self,
        face: &Topology,
        origin: Vec3,
        tolerance: f64,
        budget: &mut usize,
    ) -> Option<Measure> {
        let surface = self.surface(face.surface, 0)?;
        let mut loops = vec![];
        for ring in &face.rings {
            let mut trims = vec![];
            for o in ring {
                // Projection of both vertices on a spline edge.
                *budget = budget.checked_sub(4096)?;
                trims.push(self.trim(o, tolerance)?);
            }
            loops.push(trims);
        }
        flux::face(&surface, &loops, face.same, origin, tolerance, budget)
    }

    // The exact integrals below, or None when a trim or surface is outside them.
    fn closed_form(
        &self,
        surface: u32,
        same: bool,
        edges: &mut [Edge],
        shift: Vec3,
    ) -> Option<Measure> {
        {
            let s = self.call(surface)?;
            let [Value::Text(_), placement, params @ ..] = s.args.as_slice() else {
                return None;
            };
            let frame = self.frame(placement)?;
            for e in edges.iter_mut() {
                e.start -= shift;
                e.end -= shift;
                if let Some(arc) = &mut e.arc {
                    arc.center -= shift;
                }
            }
            let center = frame.position - shift;
            let axis = frame.rotation.rotate(Vec3::Z);
            let sense = if same { 1. } else { -1. };
            let m = match (s.name, params) {
                ("PLANE", []) => plane(edges, center, axis * sense)?,
                ("CYLINDRICAL_SURFACE", [r]) => cylinder(edges, center, axis, sense, r.number()?)?,
                ("CONICAL_SURFACE", [r, t]) => {
                    revolution(edges, center, axis, sense, r.number()?, t.number()?, false)?
                }
                ("TOROIDAL_SURFACE", [r, t]) => {
                    revolution(edges, center, axis, sense, r.number()?, t.number()?, true)?
                }
                _ => return None,
            };
            Some(m)
        }
    }
}

// Signed triangles based at p, with exact circular-segment corrections.
fn plane(edges: &[Edge], p: Vec3, n: Vec3) -> Option<Measure> {
    let mut area = 0.;
    let mut moment = Vec3::ZERO;
    let mut second = Sym::default();
    for e in edges {
        let (a, b) = (e.start - p, e.end - p);
        if a.dot(n).abs() > EPS || b.dot(n).abs() > EPS {
            return None;
        }
        let triangle = 0.5 * n.dot(a.cross(b));
        area += triangle;
        let sum = p + e.start + e.end;
        moment += sum * (triangle / 3.);
        second += (square(sum) + square(p) + square(e.start) + square(e.end)) * (triangle / 12.);
        if let Some(arc) = e.arc {
            if arc.axis.cross(n).norm() > EPS {
                return None;
            }
            let sweep = arc.sweep;
            let half = sweep / 2.;
            let x = (e.start - arc.center) / arc.radius;
            let mid = x * half.cos() + arc.axis.cross(x) * half.sin();
            let sign = n.dot(arc.axis);
            let segment = sign * arc.radius.powi(2) * (sweep - sweep.sin()) * 0.5;
            area += segment;
            let first = mid * (sign * 2. / 3. * (arc.radius * half.sin()).powi(3));
            moment += arc.center * segment + first;
            // Sector minus signed chord triangle, translated from arc center.
            let y = (e.end - arc.center) / arc.radius;
            let chord = (square(x) + square(y) + square(x + y)) * (sweep.sin() / 24.);
            let sector = radial_second(mid, arc.axis, sweep) * 0.25;
            second += square(arc.center) * segment
                + mixed(arc.center, first)
                + (sector + chord * (-1.)) * (sign * arc.radius.powi(4));
        }
    }
    (area > 0.).then_some(Measure {
        volume: n.dot(p) * area / 3.,
        moment: moment * (n.dot(p) / 4.),
        second: second * (n.dot(p) / 5.),
    })
}

// Integral of e eᵀ over an oriented arc centered about the mid direction.
fn radial_second(mid: Vec3, n: Vec3, angle: f64) -> Sym {
    square(mid) * ((angle + angle.sin()) * 0.5)
        + square(n.cross(mid)) * ((angle - angle.sin()) * 0.5)
}

// Coaxial circular trims at two axial levels, joined by generators when
// only a sector is present. Integrate 1, e and e eᵀ for the radial unit e.
fn cylinder(edges: &[Edge], p: Vec3, n: Vec3, sense: f64, r: f64) -> Option<Measure> {
    if r <= EPS {
        return None;
    }
    let mut low = f64::INFINITY;
    let mut high = f64::NEG_INFINITY;
    for edge in edges {
        if let Some(arc) = edge.arc {
            if arc.axis.cross(n).norm() > EPS
                || (arc.center - p).cross(n).norm() > EPS
                || (arc.radius - r).abs() > EPS
            {
                return None;
            }
            let z = (arc.center - p).dot(n);
            low = low.min(z);
            high = high.max(z);
        } else if (edge.end - edge.start).cross(n).norm() > EPS {
            return None;
        }
    }
    let h = high - low;
    if !(h > EPS && h.is_finite()) {
        return None;
    }
    let c = p + n * low;
    let mut span = 0.;
    let mut top = 0.;
    let mut radial = Vec3::ZERO;
    let mut second = Vec3::ZERO;
    let mut angular = Sym::default();
    for edge in edges {
        let Some(arc) = edge.arc else {
            for x in [edge.start, edge.end] {
                let z = (x - c).dot(n);
                if ((x - c).cross(n).norm() - r).abs() > EPS || z < -EPS || z > h + EPS {
                    return None;
                }
            }
            continue;
        };
        let z = (arc.center - c).dot(n);
        let angle = arc.sweep * arc.axis.dot(n).signum();
        if (z - h).abs() < EPS {
            if angle * sense >= 0. {
                return None;
            }
            top += angle;
        } else if z.abs() < EPS {
            if angle * sense <= 0. {
                return None;
            }
            span += angle;
            let x = (edge.start - c) / r;
            let y = (edge.end - c) / r;
            radial += n.cross(x - y);
            // Integral of e eᵀ (r + e·c). Odd sine terms cancel about mid.
            let (sin, cos) = (angle * 0.5).sin_cos();
            let mid = x * cos + n.cross(x) * sin;
            let side = n.cross(mid);
            let css = 2. * sin.powi(3) / 3.;
            let ccc = 2. * sin - css;
            angular += radial_second(mid, n, angle) * r
                + (square(mid) * ccc + square(side) * css) * mid.dot(c)
                + mixed(mid, side) * (side.dot(c) * css);
            second += (x * n.cross(x).dot(c) - y * n.cross(y).dot(c)) * 0.5;
        } else {
            return None;
        }
    }
    if (span + top).abs() > EPS || span.abs() > TAU + EPS || span == 0. {
        return None;
    }
    second += (c - n * c.dot(n)) * (span * 0.5);
    let flux = span * r + radial.dot(c);
    let g = c + n * (h * 0.5);
    let offset = radial * r + second;
    Some(Measure {
        volume: r * h * flux / 3.,
        moment: (g * flux + offset * r) * (r * h / 4.),
        second: ((square(g) + square(n) * (h * h / 12.)) * flux
            + mixed(g, offset) * r
            + angular * (r * r))
            * (r * h / 5.),
    })
}

// Full conical or toroidal bands. Integrate disks pi r² dz along the
// meridian, then subtract the two oriented disk caps to isolate this face.
fn revolution(
    edges: &[Edge],
    p: Vec3,
    n: Vec3,
    sense: f64,
    r: f64,
    k: f64,
    torus: bool,
) -> Option<Measure> {
    let [a, b] = edges else {
        return None;
    };
    let (mut a, mut b) = (a.arc?, b.arc?);
    if r <= 0. || k <= 0. {
        return None;
    }
    for e in [a, b] {
        if e.axis.cross(n).norm() > EPS
            || (e.center - p).cross(n).norm() > EPS
            || e.sweep.abs() != TAU
        {
            return None;
        }
    }
    if a.axis.dot(n) * a.sweep * sense < 0. {
        std::mem::swap(&mut a, &mut b);
    }
    if b.axis.dot(n) * b.sweep * sense >= 0. || a.axis.dot(n) * a.sweep * sense <= 0. {
        return None;
    }
    let (z0, z1) = ((a.center - p).dot(n), (b.center - p).dot(n));
    let (x, y) = (a.radius, b.radius);
    // Meridian integrals of ρ², z ρ², z² ρ² and ρ⁴ with respect to z.
    let (integral, first, axial, radial) = if torus {
        if k >= r
            || (crate::math::hypot(x - r, z0) - k).abs() > EPS
            || (crate::math::hypot(y - r, z1) - k).abs() > EPS
        {
            return None;
        }
        let t0 = z0.atan2(x - r);
        let t1 = t0 + (z1.atan2(y - r) - t0).rem_euclid(TAU);
        if t1 <= t0 {
            return None;
        }
        let primitive = |t: f64| {
            let (s, c) = t.sin_cos();
            let u = k * c;
            let s3 = s.powi(3) / 3.;
            let s5 = s.powi(5) / 5.;
            let sin4 = (4. * t).sin();
            let z2 = k.powi(3) * (r * r * s3 + r * k * (t - sin4 / 4.) / 4. + k * k * (s3 - s5));
            let r4 = k
                * (r.powi(4) * s
                    + 2. * r.powi(3) * k * (t + s * c)
                    + 6. * r * r * k * k * (s - s3)
                    + 4. * r * k.powi(3) * (3. * t / 8. + s * c / 2. + sin4 / 32.)
                    + k.powi(4) * (s - 2. * s3 + s5));
            (
                r * r * k * s + r * k * k * (t + s * c) + k.powi(3) * (s - s.powi(3) / 3.),
                -u * u * (r * r * 0.5 + 2. * r * u / 3. + u * u * 0.25),
                z2,
                r4,
            )
        };
        let (a, b, e, f) = primitive(t0);
        let (c, d, g, j) = primitive(t1);
        (c - a, d - b, g - e, j - f)
    } else {
        let h = z1 - z0;
        if h <= EPS
            || k >= PI / 2.
            || (x - r - k.tan() * z0).abs() > EPS
            || (y - r - k.tan() * z1).abs() > EPS
        {
            return None;
        }
        let integral = h * (x * x + x * y + y * y) / 3.;
        let m = h * h * (x * x + 2. * x * y + 3. * y * y) / 12.;
        let z2 =
            z0 * z0 * integral + 2. * z0 * m + h.powi(3) * (x * x + 3. * x * y + 6. * y * y) / 30.;
        let r4 = h * (x.powi(4) + x.powi(3) * y + x * x * y * y + x * y.powi(3) + y.powi(4)) / 5.;
        (integral, z0 * integral + m, z2, r4)
    };
    let cap_a = x * x * a.center.dot(n);
    let cap_b = y * y * b.center.dot(n);
    let disk = transverse(n);
    let band =
        square(p) * integral + mixed(p, n) * first + square(n) * axial + disk * (radial / 4.);
    let lower = (square(a.center) + disk * (x * x / 4.)) * cap_a;
    let upper = (square(b.center) + disk * (y * y / 4.)) * cap_b;
    Some(Measure {
        volume: sense * PI * (integral + (cap_a - cap_b) / 3.),
        second: (band + lower * 0.2 + upper * (-0.2)) * (sense * PI),
        moment: (p * integral + n * first + (a.center * cap_a - b.center * cap_b) / 4.)
            * (sense * PI),
    })
}

/// Test switch that routes analytic faces through the general integrator.
pub(super) mod tests {
    #[cfg(test)]
    thread_local! {
        pub static GENERAL: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
    }
    #[cfg(test)]
    pub fn forced() -> bool {
        GENERAL.get()
    }
    #[cfg(not(test))]
    pub fn forced() -> bool {
        false
    }
}
