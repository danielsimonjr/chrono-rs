//! Boundary integration by the divergence theorem. Each oriented face
//! contributes integral(x·n)/3 to volume and integral(x (x·n))/4 to its
//! first moment. All integrations are analytic, including circular trims.
use super::{Document, Measure, Value, Vec3};
use std::collections::BTreeMap;
use std::f64::consts::{PI, TAU};

const EPS: f64 = 1e-9;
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
    fn vertex(&self, id: u32) -> Option<Vec3> {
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

    pub(super) fn solid(&self, id: u32, budget: &mut usize) -> Option<Measure> {
        let [Value::Text(_), Value::List(faces)] = self.entity(id, "CLOSED_SHELL")? else {
            return None;
        };
        let mut incidence = BTreeMap::new();
        let mut total = Measure::default();
        for face in faces {
            let [Value::Text(_), Value::List(bounds), surface, same] =
                self.entity(face.id()?, "ADVANCED_FACE")?
            else {
                return None;
            };
            if bounds.is_empty() {
                return None;
            }
            let mut edges = Vec::new();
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
                let mut first = None;
                let mut last = None;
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
                    if last.is_some_and(|v| v != a) {
                        return None;
                    }
                    first.get_or_insert(a);
                    last = Some(b);
                    edges.push(self.edge(curve.id()?, a, b, positive == sense.flag()?)?);
                }
                if last != first {
                    return None;
                }
            }
            let s = self.call(surface.id()?)?;
            let [Value::Text(_), placement, params @ ..] = s.args.as_slice() else {
                return None;
            };
            let frame = self.frame(placement)?;
            let center = frame.position;
            let axis = frame.rotation.rotate(Vec3::Z);
            let sense = if same.flag()? { 1. } else { -1. };
            let m = match (s.name, params) {
                ("PLANE", []) => plane(&edges, center, axis * sense)?,
                ("CYLINDRICAL_SURFACE", [r]) => cylinder(&edges, center, axis, sense, r.number()?)?,
                ("CONICAL_SURFACE", [r, t]) => {
                    revolution(&edges, center, axis, sense, r.number()?, t.number()?, false)?
                }
                ("TOROIDAL_SURFACE", [r, t]) => {
                    revolution(&edges, center, axis, sense, r.number()?, t.number()?, true)?
                }
                _ => return None,
            };
            total.add(m);
        }
        if incidence.values().any(|count| *count != 3)
            || !(total.volume.is_finite() && total.volume > 0. && total.moment.is_finite())
        {
            return None;
        }
        Some(total)
    }
}

// Signed triangles based at p, with exact circular-segment corrections.
fn plane(edges: &[Edge], p: Vec3, n: Vec3) -> Option<Measure> {
    let mut area = 0.;
    let mut moment = Vec3::ZERO;
    for e in edges {
        let (a, b) = (e.start - p, e.end - p);
        if a.dot(n).abs() > EPS || b.dot(n).abs() > EPS {
            return None;
        }
        let triangle = 0.5 * n.dot(a.cross(b));
        area += triangle;
        moment += (p + e.start + e.end) * (triangle / 3.);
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
            moment +=
                arc.center * segment + mid * (sign * 2. / 3. * (arc.radius * half.sin()).powi(3));
        }
    }
    (area > 0.).then_some(Measure {
        volume: n.dot(p) * area / 3.,
        moment: moment * (n.dot(p) / 4.),
    })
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
    Some(Measure {
        volume: r * h * flux / 3.,
        moment: ((c + n * (h * 0.5)) * flux + (radial * r + second) * r) * (r * h / 4.),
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
    let (integral, first) = if torus {
        if k >= r || ((x - r).hypot(z0) - k).abs() > EPS || ((y - r).hypot(z1) - k).abs() > EPS {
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
            (
                r * r * k * s + r * k * k * (t + s * c) + k.powi(3) * (s - s.powi(3) / 3.),
                -u * u * (r * r * 0.5 + 2. * r * u / 3. + u * u * 0.25),
            )
        };
        let (a, b) = primitive(t0);
        let (c, d) = primitive(t1);
        (c - a, d - b)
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
        (
            integral,
            z0 * integral + h * h * (x * x + 2. * x * y + 3. * y * y) / 12.,
        )
    };
    let cap_a = x * x * a.center.dot(n);
    let cap_b = y * y * b.center.dot(n);
    Some(Measure {
        volume: sense * PI * (integral + (cap_a - cap_b) / 3.),
        moment: (p * integral + n * first + (a.center * cap_a - b.center * cap_b) / 4.)
            * (sense * PI),
    })
}
