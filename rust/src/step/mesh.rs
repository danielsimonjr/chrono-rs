//! Watertight tessellation of STEP shells with a bound on the chord error,
//! in place of ChCascadeMeshTools::FillTriangleMeshFromCascade and the
//! BRepMesh_IncrementalMesh call that it makes with ChCascadeTriangulate.
//!
//! Each EDGE_CURVE is sampled once, by the chord deviation and the tangent
//! turn of its curve, and both incident faces use the same vertices in
//! opposite directions. A face inverts its boundary samples to surface
//! parameters (as the general integrator of `flux` does), closes loops that
//! wind around a periodic U with a cut line, and around a pole with the
//! collapsed pole row, then triangulates the trimmed parameter domain and
//! bisects interior parameter edges until the surface lies within the
//! deflection of every triangle at seven probes per triangle. Boundary
//! edges are never bisected inside a face: when the surface at the
//! parameter midpoint of a boundary segment departs from its chord by more
//! than half the deflection, the edge gains a sample and the shell is
//! meshed again with the new sample on both sides.
use super::flux::Trim;
use super::geometry::{Curve, Surface};
use super::solid::{Oriented, Topology};
use super::{Document, Vec3};
use crate::surface::{planar, TriangleMesh};
use std::collections::{BTreeMap, BTreeSet};

/// Largest vertex and triangle count of one tessellation.
pub const MAX_TRIANGLES: usize = 1 << 18;
/// Surface and curve evaluations of one tessellation.
const WORK: usize = 60_000_000;
/// Meshing rounds of one shell after edge refinement requests.
const ROUNDS: usize = 12;
/// Refinement passes of one face.
const PASSES: usize = 80;

/// Settings of the tessellation, as ChCascadeTriangulate.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Triangulate {
    /// Largest distance between the mesh and the surface, in metres, or
    /// relative to the largest side of the bounding box of the tessellated
    /// shape's vertices when `relative` is set.
    pub deflection: f64,
    /// Read `deflection` as a fraction of the shape size.
    pub relative: bool,
    /// Largest angle between the surface normals at the corners of one
    /// triangle, and between the tangents at the ends of one edge segment,
    /// in radians.
    pub angular: f64,
}

impl Default for Triangulate {
    /// ChCascadeTriangulate's defaults: 0.05, absolute, 0.5 rad.
    fn default() -> Self {
        Self {
            deflection: 0.05,
            relative: false,
            angular: 0.5,
        }
    }
}

impl Triangulate {
    /// Checked settings: a deflection in [1e-7, 1e3] (metres or a fraction
    /// of the shape size) and an angle in [0.01, π] rad.
    pub fn new(deflection: f64, relative: bool, angular: f64) -> Option<Self> {
        ((1e-7..=1e3).contains(&deflection) && (0.01..=std::f64::consts::PI).contains(&angular))
            .then_some(Self {
                deflection,
                relative,
                angular,
            })
    }
}

/// Vertices in file units and triangles of one shell, and the number of triangles up to the end of each face.
pub(super) type Local = (Vec<Vec3>, Vec<[usize; 3]>, Vec<usize>);

/// Canonical samples of an edge: curve parameters from its first to its
/// second EDGE_CURVE vertex.
struct Samples {
    trim: Trim,
    t: Vec<f64>,
}

pub(super) struct Mesher<'a, 'b> {
    doc: &'a Document<'b>,
    /// Chord bound in file units.
    deflection: f64,
    angular: f64,
    /// Largest vertex offset from its curve and surface, in file units.
    tolerance: f64,
    pub vertices: Vec<Vec3>,
    pub faces: Vec<[usize; 3]>,
    /// The number of triangles up to the end of each face of the shell.
    pub ends: Vec<usize>,
    points: BTreeMap<u32, usize>,
    /// Vertices merged into another across an edge shorter than the
    /// tolerance: VERTEX_POINT id to its representative.
    alias: BTreeMap<u32, u32>,
    edges: BTreeMap<u32, Samples>,
    /// Vertex indices of the current round, canonical order.
    placed: BTreeMap<u32, Vec<usize>>,
    /// Curve parameters at which an edge passes through a pole of one of
    /// its faces, to become samples in the next round.
    pinned: Vec<(u32, f64)>,
    work: usize,
}

/// Origin of a boundary segment of a face in parameter space.
#[derive(Clone, Copy, PartialEq)]
enum Source {
    /// Canonical edge and segment index.
    Edge(u32, usize),
    /// A cut line or a pole row, sampled by the face itself.
    Face,
}

/// One boundary point in parameter space with its mesh vertex.
#[derive(Clone, Copy)]
struct Point {
    uv: [f64; 2],
    id: usize,
    /// Origin of the segment from this point to the next.
    next: Source,
}

fn near(uv: [f64; 2], to: [f64; 2], periods: [Option<f64>; 2]) -> [f64; 2] {
    let mut out = uv;
    for i in 0..2 {
        if let Some(p) = periods[i] {
            out[i] += ((to[i] - uv[i]) / p).round() * p;
        }
    }
    out
}

// Start a loop at point k, keeping U continuous: the points before k
// follow the end of the loop, one winding later.
fn rotate(points: &mut [Point], k: usize, turns: i32, period: f64) {
    for q in &mut points[..k] {
        q.uv[0] += period * turns as f64;
    }
    points.rotate_left(k);
}

fn segment_distance(p: Vec3, a: Vec3, b: Vec3) -> f64 {
    let d = b - a;
    let l = d.norm_squared();
    let t = if l > 0. {
        ((p - a).dot(d) / l).clamp(0., 1.)
    } else {
        0.
    };
    (a + d * t - p).norm()
}

const THIRD: f64 = 1. / 3.;
/// Barycentric probes: edge midpoints, centroid, and the midpoints
/// between each corner and its opposite edge midpoint.
const PROBES: [[f64; 3]; 7] = [
    [0.5, 0.5, 0.],
    [0., 0.5, 0.5],
    [0.5, 0., 0.5],
    [THIRD; 3],
    [0.5, 0.25, 0.25],
    [0.25, 0.5, 0.25],
    [0.25, 0.25, 0.5],
];

impl<'a, 'b> Mesher<'a, 'b> {
    pub fn new(doc: &'a Document<'b>, deflection: f64, angular: f64, tolerance: f64) -> Self {
        Self {
            doc,
            deflection,
            angular,
            tolerance,
            vertices: vec![],
            faces: vec![],
            ends: vec![],
            points: BTreeMap::new(),
            alias: BTreeMap::new(),
            edges: BTreeMap::new(),
            placed: BTreeMap::new(),
            pinned: vec![],
            work: WORK,
        }
    }

    fn charge(&mut self, n: usize) -> Option<()> {
        self.work = self.work.checked_sub(n)?;
        Some(())
    }

    fn vertex(&mut self, p: Vec3) -> Option<usize> {
        if self.vertices.len() >= MAX_TRIANGLES || !p.is_finite() {
            return None;
        }
        self.vertices.push(p);
        Some(self.vertices.len() - 1)
    }

    /// Add one closed shell. A cavity is reversed when it faces outward,
    /// so that it removes its volume from the mesh.
    pub fn shell(&mut self, faces: &[Topology], cavity: bool) -> Option<()> {
        let (start_vertices, start_faces) = (self.vertices.len(), self.faces.len());
        // Collapse edges shorter than the vertex tolerance: a loop corner
        // that close stalls the triangulation of the parameter loop.
        let limit = self.tolerance.min(0.01 * self.deflection);
        for o in faces.iter().flat_map(|f| f.rings.iter().flatten()) {
            let (a, b) = (self.root(o.start), self.root(o.end));
            if a != b && (self.doc.vertex(a)? - self.doc.vertex(b)?).norm() < limit {
                self.alias.insert(a.max(b), a.min(b));
            }
        }
        for _ in 0..ROUNDS {
            self.vertices.truncate(start_vertices);
            self.faces.truncate(start_faces);
            self.points.clear();
            self.placed.clear();
            self.ends.clear();
            let mut splits = BTreeSet::new();
            for face in faces {
                self.face(face, &mut splits)?;
                self.ends.push(self.faces.len());
            }
            let pinned = std::mem::take(&mut self.pinned);
            if splits.is_empty() && pinned.is_empty() {
                let volume =
                    TriangleMesh::new(self.vertices.clone(), self.faces[start_faces..].to_vec())
                        .ok()?
                        .signed_volume();
                if cavity && volume > 0. {
                    for f in &mut self.faces[start_faces..] {
                        f.swap(1, 2);
                    }
                }
                return (volume.is_finite() && (cavity || volume > 0.)).then_some(());
            }
            // Descending, so that an insertion keeps the indices to split.
            for (edge, segment) in splits.into_iter().rev() {
                let samples = self.edges.get_mut(&edge)?;
                let t = (samples.t[segment] + samples.t[segment + 1]) / 2.;
                samples.t.insert(segment + 1, t);
                if samples.t.len() > MAX_TRIANGLES / 4 {
                    return None;
                }
            }
            for (edge, t) in pinned {
                let samples = self.edges.get_mut(&edge)?;
                let k = samples
                    .t
                    .windows(2)
                    .position(|w| (w[0] < t && t < w[1]) || (w[1] < t && t < w[0]));
                if let Some(k) = k {
                    samples.t.insert(k + 1, t);
                }
            }
        }
        None
    }

    // Adaptive samples of a trim by chord deviation and tangent turn.
    fn sample(&mut self, trim: &Trim, closed: bool) -> Option<Vec<f64>> {
        let [t0, t1] = trim.t;
        if matches!(trim.curve, Curve::Line(..)) {
            return Some(vec![t0, t1]);
        }
        let mut cuts = vec![t0];
        cuts.extend(trim.curve.breaks(t0, t1));
        cuts.push(t1);
        if closed && cuts.len() < 4 {
            cuts = (0..=3).map(|i| t0 + (t1 - t0) * i as f64 / 3.).collect();
        }
        let mut out = vec![t0];
        for w in cuts.windows(2) {
            self.split(&trim.curve, w[0], w[1], 0, &mut out)?;
        }
        // Drop samples next to another, as at a knot close to an end.
        let limit = self.tolerance.min(0.01 * self.deflection);
        let end = trim.curve.eval(t1)?[0];
        let mut kept = vec![t0];
        let mut last = trim.curve.eval(t0)?[0];
        for &t in &out[1..out.len() - 1] {
            let p = trim.curve.eval(t)?[0];
            if (p - last).norm() >= limit && (p - end).norm() >= limit {
                kept.push(t);
                last = p;
            }
        }
        kept.push(t1);
        Some(kept)
    }

    fn split(
        &mut self,
        curve: &Curve,
        a: f64,
        b: f64,
        depth: usize,
        out: &mut Vec<f64>,
    ) -> Option<()> {
        self.charge(5)?;
        let [pa, ta] = curve.eval(a)?;
        let [pb, tb] = curve.eval(b)?;
        let mut error = 0f64;
        for s in [0.25, 0.5, 0.75] {
            let p = curve.eval(a + (b - a) * s)?[0];
            error = error.max(segment_distance(p, pa, pb));
        }
        let turn = ta.cross(tb).norm().atan2(ta.dot(tb));
        if depth < 24 && (error > self.deflection || turn > self.angular) {
            let m = (a + b) / 2.;
            self.split(curve, a, m, depth + 1, out)?;
            return self.split(curve, m, b, depth + 1, out);
        }
        if out.len() >= MAX_TRIANGLES / 4 {
            return None;
        }
        out.push(b);
        Some(())
    }

    fn root(&self, mut id: u32) -> u32 {
        while let Some(&next) = self.alias.get(&id) {
            id = next;
        }
        id
    }

    fn point(&mut self, id: u32) -> Option<usize> {
        let id = self.root(id);
        if let Some(&i) = self.points.get(&id) {
            return Some(i);
        }
        let p = self.doc.vertex(id)?;
        let i = self.vertex(p)?;
        self.points.insert(id, i);
        Some(i)
    }

    // Vertex indices of an oriented edge, in loop order.
    fn edge(&mut self, o: &Oriented) -> Option<Vec<usize>> {
        let (first, second) = if o.positive {
            (o.start, o.end)
        } else {
            (o.end, o.start)
        };
        if !self.edges.contains_key(&o.edge) {
            let canonical = Oriented {
                edge: o.edge,
                curve: o.curve,
                start: first,
                end: second,
                along: o.along == o.positive,
                positive: true,
            };
            let trim = self.doc.trim(&canonical, self.tolerance)?;
            let t = if first != second && self.root(first) == self.root(second) {
                trim.t.to_vec()
            } else {
                self.sample(&trim, first == second)?
            };
            self.edges.insert(o.edge, Samples { trim, t });
        }
        if !self.placed.contains_key(&o.edge) {
            let a = self.point(first)?;
            let b = self.point(second)?;
            let samples = self.edges.get(&o.edge)?;
            let mut points = vec![];
            for &t in &samples.t[1..samples.t.len() - 1] {
                points.push(samples.trim.curve.eval(t)?[0]);
            }
            let mut ids = vec![a];
            for p in points {
                ids.push(self.vertex(p)?);
            }
            ids.push(b);
            self.placed.insert(o.edge, ids);
        }
        let mut ids = self.placed.get(&o.edge)?.clone();
        if !o.positive {
            ids.reverse();
        }
        Some(ids)
    }

    // Surface parameters of a mesh vertex near a hint.
    fn invert(&mut self, surface: &Surface, id: usize, hint: Option<[f64; 2]>) -> Option<[f64; 2]> {
        let p = self.vertices[id];
        let periods = surface.periods();
        let raw = surface.invert(p, hint, &mut self.work)?;
        let uv = hint.map_or(raw, |h| near(raw, h, periods));
        let q = surface.point(uv[0], uv[1])?;
        ((q - p).norm() <= self.tolerance).then_some(uv)
    }

    // A pole of the surface at a parameter point: S_u vanishes.
    fn at_pole(surface: &Surface, uv: [f64; 2]) -> Option<f64> {
        Some(Self::pole_side(surface, uv)?.0)
    }

    // The V of a pole at a parameter point, and whether it is the +V one.
    fn pole_side(surface: &Surface, uv: [f64; 2]) -> Option<(f64, bool)> {
        [true, false]
            .into_iter()
            .filter_map(|upper| Some((surface.pole(upper)?, upper)))
            .find(|&(v, _)| v.is_finite() && (uv[1] - v).abs() <= 1e-7 * (1. + v.abs()))
    }

    fn face(&mut self, face: &Topology, splits: &mut BTreeSet<(u32, usize)>) -> Option<()> {
        let surface = self.doc.surface(face.surface, 0)?;
        let periods = surface.periods();
        // Parameter loops with their winding around U.
        let mut loops: Vec<(Vec<Point>, i32)> = vec![];
        let mut pinned = false;
        for ring in &face.rings {
            let mut points: Vec<Point> = vec![];
            for o in ring {
                let ids = self.edge(o)?;
                if ids.len() == 2
                    && ids[0] == ids[1]
                    && self.root(o.start) == self.root(o.end)
                    && o.start != o.end
                {
                    continue;
                }
                let count = ids.len() - 1;
                for (k, &id) in ids[..count].iter().enumerate() {
                    let segment = if o.positive { k } else { count - 1 - k };
                    points.push(Point {
                        uv: [0.; 2],
                        id,
                        next: Source::Edge(o.edge, segment),
                    });
                }
            }
            // Invert along the loop, each point next to the previous one.
            // A pole point takes the U of its neighbours (two points).
            let mut hint = None;
            let mut poles = vec![];
            for (k, p) in points.iter_mut().enumerate() {
                let mut uv = self.invert(&surface, p.id, hint)?;
                // A point within the vertex tolerance of a pole is on it.
                for v in [true, false].into_iter().filter_map(|u| surface.pole(u)) {
                    self.charge(surface.cost())?;
                    let q = surface.point(uv[0], v)?;
                    if v.is_finite() && (q - self.vertices[p.id]).norm() <= self.tolerance {
                        uv[1] = v;
                    }
                }
                p.uv = uv;
                if Self::at_pole(&surface, uv).is_some() {
                    poles.push(k);
                    continue;
                }
                hint = Some(uv);
            }
            if poles.len() == points.len() {
                return None;
            }
            // An edge that passes through a pole between two samples: the
            // U of the loop jumps there, the way unknown. Sample the edge
            // at the pole.
            if self.pole_crossings(&surface, &points)? {
                pinned = true;
            }
            // Re-anchor the loop on its first regular point.
            let first = (0..points.len()).find(|k| !poles.contains(k))?;
            points.rotate_left(first);
            let n = points.len();
            let mut previous = points[0].uv;
            let mut out: Vec<Point> = vec![];
            for k in 0..n {
                let mut p = points[k];
                if let Some((v, upper)) = Self::pole_side(&surface, p.uv) {
                    // Next regular point. The pole row runs from the U of
                    // the previous point to the U of the next one, the way
                    // that keeps the face on the left of the loop: -U at
                    // the +V pole, +U at the -V pole (reversed when the
                    // face is against the surface normal). The nearest U
                    // is wrong when the loop turns the other way, and
                    // ambiguous when it passes straight through the pole.
                    let next = (1..n)
                        .map(|j| points[(k + j) % n])
                        .find(|q| Self::at_pole(&surface, q.uv).is_none())?;
                    let after = match periods[0] {
                        Some(period) => {
                            let d = if upper == face.same { -1. } else { 1. };
                            previous[0] + d * (d * (next.uv[0] - previous[0])).rem_euclid(period)
                        }
                        None => next.uv[0],
                    };
                    // Samples of the row, so that its triangles stay small.
                    let span = after - previous[0];
                    let steps = (span.abs() / self.angular).ceil().max(1.) as usize;
                    for j in 0..steps {
                        out.push(Point {
                            uv: [previous[0] + span * j as f64 / steps as f64, v],
                            id: p.id,
                            next: Source::Face,
                        });
                    }
                    p.uv = [after, v];
                    previous = p.uv;
                    out.push(p);
                    continue;
                }
                p.uv = near(p.uv, previous, periods);
                previous = p.uv;
                out.push(p);
            }
            let start = out[0].uv;
            let end = near(start, previous, periods);
            let mut turns = 0;
            if let Some(period) = periods[0] {
                let t = ((end[0] - start[0]) / period).round();
                if t.abs() > 1. {
                    return None;
                }
                turns = t as i32;
            }
            if (end[1] - start[1]).abs() > 1e-9 * (1. + start[1].abs()) {
                return None;
            }
            loops.push((out, turns));
        }
        if pinned {
            return Some(());
        }
        self.v_periods(&mut loops, periods, face.same)?;
        let rings = self.close(&surface, loops, face.same)?;
        // Boundary segments that bend away from the surface.
        let mut requested = false;
        for ring in &rings {
            for k in 0..ring.len() {
                let (a, b) = (ring[k], ring[(k + 1) % ring.len()]);
                let Source::Edge(edge, segment) = a.next else {
                    continue;
                };
                self.charge(surface.cost())?;
                let m = [(a.uv[0] + b.uv[0]) / 2., (a.uv[1] + b.uv[1]) / 2.];
                let s = surface.point(m[0], m[1])?;
                let (x, y) = (self.vertices[a.id], self.vertices[b.id]);
                // Far below the vertex tolerance: splitting cannot help.
                if (x - y).norm() < self.tolerance.min(0.01 * self.deflection) {
                    continue;
                }
                let turn = self.turn(&surface, &[a.uv, b.uv])?;
                if segment_distance(s, x, y) > 0.5 * self.deflection || turn > self.angular {
                    splits.insert((edge, segment));
                    requested = true;
                }
            }
        }
        if requested {
            return Some(());
        }
        if self.triangulate(&surface, &rings, face.same)? {
            return Some(());
        }
        // Rejected loops: refine the segments that cross or collapse.
        let before = splits.len();
        self.conflicts(&rings, splits)?;
        (splits.len() > before).then_some(())
    }

    // Request samples where an edge segment of a loop runs through a pole
    // of the surface; true when one was requested.
    fn pole_crossings(&mut self, surface: &Surface, points: &[Point]) -> Option<bool> {
        let poles: Vec<f64> = [true, false]
            .into_iter()
            .filter_map(|u| surface.pole(u))
            .filter(|v| v.is_finite())
            .collect();
        let mut found = false;
        let n = points.len();
        for k in 0..n {
            let (a, b) = (points[k], points[(k + 1) % n]);
            let Source::Edge(edge, segment) = a.next else {
                continue;
            };
            if Self::at_pole(surface, a.uv).is_some() || Self::at_pole(surface, b.uv).is_some() {
                continue;
            }
            for &v in &poles {
                self.charge(surface.cost())?;
                let pole = surface.point(a.uv[0], v)?;
                let (x, y) = (self.vertices[a.id], self.vertices[b.id]);
                if segment_distance(pole, x, y) > self.deflection + self.tolerance {
                    continue;
                }
                // Projection of the pole on a spline edge.
                self.charge(4096)?;
                let samples = self.edges.get(&edge)?;
                let (t0, t1) = (samples.t[segment], samples.t[segment + 1]);
                let (mut t, d) = samples.trim.curve.parameter(pole)?;
                let (lo, hi) = (t0.min(t1), t0.max(t1));
                if matches!(samples.trim.curve, Curve::Conic(..)) {
                    t += ((lo - t) / std::f64::consts::TAU).ceil() * std::f64::consts::TAU;
                }
                if d <= self.tolerance && lo < t && t < hi {
                    self.pinned.push((edge, t));
                    found = true;
                }
            }
        }
        Some(found)
    }

    // On a torus the V of each loop is known modulo 2π: as in flux::face,
    // the face lies on the left of a loop that winds around U.
    fn v_periods(
        &self,
        loops: &mut [(Vec<Point>, i32)],
        periods: [Option<f64>; 2],
        same: bool,
    ) -> Option<()> {
        let (Some(p), Some((v0, turns))) = (
            periods[1],
            loops.iter().find(|l| l.1 != 0).map(|l| (l.0[0].uv[1], l.1)),
        ) else {
            return Some(());
        };
        let up = (turns > 0) == same;
        for (points, _) in loops.iter_mut() {
            let v = points[0].uv[1];
            let target = if up {
                v0 + (v - v0).rem_euclid(p)
            } else {
                v0 - (v0 - v).rem_euclid(p)
            };
            for q in points.iter_mut() {
                q.uv[1] += target - v;
            }
        }
        Some(())
    }

    // Samples of a straight parameter line between two boundary points,
    // ends excluded, by the chord deviation of its surface image.
    fn line(
        &mut self,
        surface: &Surface,
        a: [f64; 2],
        b: [f64; 2],
        depth: usize,
        out: &mut Vec<[f64; 2]>,
    ) -> Option<()> {
        self.charge(3 * surface.cost())?;
        let (pa, pb) = (surface.point(a[0], a[1])?, surface.point(b[0], b[1])?);
        let mut error = 0f64;
        for s in [0.25, 0.5, 0.75] {
            let p = surface.point(a[0] + (b[0] - a[0]) * s, a[1] + (b[1] - a[1]) * s)?;
            error = error.max(segment_distance(p, pa, pb));
        }
        if depth < 20
            && (error > 0.5 * self.deflection || self.turn(surface, &[a, b])? > self.angular)
        {
            let m = [(a[0] + b[0]) / 2., (a[1] + b[1]) / 2.];
            self.line(surface, a, m, depth + 1, out)?;
            out.push(m);
            self.line(surface, m, b, depth + 1, out)?;
        }
        (out.len() < MAX_TRIANGLES / 4).then_some(())
    }

    // Request splits of edge segments that cross another segment in
    // parameter space, and of all segments of a loop under three points.
    fn conflicts(
        &mut self,
        rings: &[Vec<Point>],
        splits: &mut BTreeSet<(u32, usize)>,
    ) -> Option<()> {
        let before = splits.len();
        let limit = self.tolerance.min(0.01 * self.deflection);
        let mut segments = vec![];
        for ring in rings {
            let n = ring.len();
            for k in 0..n {
                let (a, b) = (ring[k], ring[(k + 1) % n]);
                if n < 3 {
                    if let Source::Edge(e, s) = a.next {
                        splits.insert((e, s));
                    }
                }
                segments.push((a.uv, b.uv, a.next, a.id, b.id));
            }
        }
        let cross = |p: [f64; 2], q: [f64; 2], r: [f64; 2]| {
            (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])
        };
        self.charge(segments.len() * segments.len() / 8)?;
        for i in 0..segments.len() {
            for j in i + 1..segments.len() {
                let (a, b, s, x, y) = segments[i];
                let (c, d, t, z, w) = segments[j];
                if x == z || x == w || y == z || y == w {
                    continue;
                }
                let (o1, o2) = (cross(a, b, c), cross(a, b, d));
                let (o3, o4) = (cross(c, d, a), cross(c, d, b));
                if o1 * o2 <= 0. && o3 * o4 <= 0. {
                    for source in [s, t] {
                        if let Source::Edge(e, k) = source {
                            splits.insert((e, k));
                        }
                    }
                }
            }
        }
        // No crossing: a coarse chord cut a hole off its loop. Halve
        // every boundary segment of the face.
        if splits.len() == before {
            for (_, _, source, x, y) in segments {
                if let Source::Edge(e, k) = source {
                    if (self.vertices[x] - self.vertices[y]).norm() >= limit {
                        splits.insert((e, k));
                    }
                }
            }
        }
        Some(())
    }

    // Join loops that wind around U into simple parameter rings.
    fn close(
        &mut self,
        surface: &Surface,
        loops: Vec<(Vec<Point>, i32)>,
        same: bool,
    ) -> Option<Vec<Vec<Point>>> {
        let period = surface.periods()[0];
        let mut rings = vec![];
        let mut winding = vec![];
        for (points, turns) in loops {
            if turns == 0 {
                rings.push(points);
            } else {
                winding.push((points, turns));
            }
        }
        // Start the first winding loop where no hole lies, so that the
        // cut line stays clear of the holes.
        if let (Some(period), Some((first, turns))) = (period, winding.first_mut()) {
            let spans: Vec<[f64; 2]> = rings
                .iter()
                .map(|r| {
                    let u = r.iter().map(|q| q.uv[0]);
                    [
                        u.clone().fold(f64::INFINITY, f64::min),
                        u.fold(f64::NEG_INFINITY, f64::max),
                    ]
                })
                .collect();
            let clear = |u: f64| {
                spans
                    .iter()
                    .map(|s| {
                        // Distance to the span, negative inside it.
                        let width = s[1] - s[0];
                        let into = (u - s[0]).rem_euclid(period);
                        if into <= width {
                            -into.min(width - into)
                        } else {
                            (into - width).min(period - into)
                        }
                    })
                    .fold(period, f64::min)
            };
            let k = (0..first.len())
                .max_by(|&i, &j| clear(first[i].uv[0]).total_cmp(&clear(first[j].uv[0])))?;
            rotate(first, k, *turns, period);
        }
        // Lower end of the parameter strip that a winding loop spans.
        let lowest = match (winding.first(), period) {
            (Some((w, turns)), Some(p)) => Some(w[0].uv[0].min(w[0].uv[0] + p * *turns as f64)),
            _ => None,
        };
        match winding.len() {
            0 => {}
            1 => {
                // Close at the pole on the side of the face.
                let (mut points, turns) = winding.pop()?;
                let p = period? * turns as f64;
                let v = surface.pole((turns > 0) == same)?;
                let s = points[0].uv;
                let e = [s[0] + p, s[1]];
                let pole = surface.point(s[0], v)?;
                let pole = self.vertex(pole)?;
                let start = points[0].id;
                let mut cut = vec![];
                self.line(surface, e, [e[0], v], 0, &mut cut)?;
                let ids = cut
                    .iter()
                    .map(|uv| {
                        let q = surface.point(uv[0], uv[1])?;
                        self.vertex(q)
                    })
                    .collect::<Option<Vec<_>>>()?;
                points.push(Point {
                    uv: e,
                    id: start,
                    next: Source::Face,
                });
                for (uv, &id) in cut.iter().zip(&ids) {
                    points.push(Point {
                        uv: *uv,
                        id,
                        next: Source::Face,
                    });
                }
                // The pole row, sampled so that triangles stay small.
                let steps = (std::f64::consts::TAU / self.angular).ceil().max(32.) as usize;
                for j in 0..=steps {
                    let u = e[0] - p * j as f64 / steps as f64;
                    points.push(Point {
                        uv: [u, v],
                        id: pole,
                        next: Source::Face,
                    });
                }
                for (uv, &id) in cut.iter().zip(&ids).rev() {
                    points.push(Point {
                        uv: [uv[0] - p, uv[1]],
                        id,
                        next: Source::Face,
                    });
                }
                rings.push(points);
            }
            2 => {
                // A band: cut from the end of the first loop to the nearest
                // point of the second, and back one period earlier.
                let (b, tb) = winding.pop()?;
                let (mut a, ta) = winding.pop()?;
                if ta + tb != 0 {
                    return None;
                }
                let p = period? * ta as f64;
                let e = [a[0].uv[0] + p, a[0].uv[1]];
                let k = (0..b.len()).min_by(|&i, &j| {
                    let d = |q: &Point| {
                        let w = near(q.uv, e, [period, None]);
                        (w[0] - e[0]).abs() + (w[1] - e[1]).abs()
                    };
                    d(&b[i]).total_cmp(&d(&b[j]))
                })?;
                let mut b2 = b.clone();
                rotate(&mut b2, k, tb, period?);
                let shift = near(b2[0].uv, e, [period, None])[0] - b2[0].uv[0];
                for q in &mut b2 {
                    q.uv[0] += shift;
                }
                let f = b2[0].uv;
                let mut cut = vec![];
                self.line(surface, e, f, 0, &mut cut)?;
                let ids = cut
                    .iter()
                    .map(|uv| {
                        let q = surface.point(uv[0], uv[1])?;
                        self.vertex(q)
                    })
                    .collect::<Option<Vec<_>>>()?;
                let start = a[0].id;
                a.push(Point {
                    uv: e,
                    id: start,
                    next: Source::Face,
                });
                for (uv, &id) in cut.iter().zip(&ids) {
                    a.push(Point {
                        uv: *uv,
                        id,
                        next: Source::Face,
                    });
                }
                // The second loop ends one period of its own turn later.
                let first_b = b2[0];
                let pb = -p;
                b2.push(Point {
                    uv: [first_b.uv[0] + pb, first_b.uv[1]],
                    id: first_b.id,
                    next: Source::Face,
                });
                a.extend(b2);
                for (uv, &id) in cut.iter().zip(&ids).rev() {
                    a.push(Point {
                        uv: [uv[0] + pb, uv[1]],
                        id,
                        next: Source::Face,
                    });
                }
                rings.push(a);
            }
            _ => return None,
        }
        // Other loops start in the parameter strip [lo, lo + period] of
        // the winding loop, or of the loop with the widest U range.
        if let Some(period) = period {
            let range = |r: &[Point]| {
                let u = r.iter().map(|q| q.uv[0]);
                [
                    u.clone().fold(f64::INFINITY, f64::min),
                    u.fold(f64::NEG_INFINITY, f64::max),
                ]
            };
            let outer = match lowest {
                Some(_) => rings.len().checked_sub(1)?,
                None => (0..rings.len()).max_by(|&i, &j| {
                    let w = |k: usize| {
                        let [a, b] = range(&rings[k]);
                        b - a
                    };
                    w(i).total_cmp(&w(j))
                })?,
            };
            let lo = lowest.unwrap_or(range(&rings[outer])[0]);
            for (i, hole) in rings.iter_mut().enumerate() {
                if i == outer {
                    continue;
                }
                let shift = ((lo - range(hole)[0]) / period).ceil() * period;
                for q in hole.iter_mut() {
                    q.uv[0] += shift;
                }
            }
        }
        Some(rings)
    }

    // Mesh one face; false when the parameter loops are not simple.
    fn triangulate(&mut self, surface: &Surface, rings: &[Vec<Point>], same: bool) -> Option<bool> {
        // Parameter scales: mean speeds along the boundary.
        let mut speed = [0f64; 2];
        let mut count = 0.;
        for q in rings.iter().flatten() {
            self.charge(surface.cost())?;
            let [_, su, sv] = surface.eval(q.uv[0], q.uv[1])?;
            speed[0] += su.norm();
            speed[1] += sv.norm();
            count += 1.;
        }
        let scale = speed.map(|s| s / count);
        if !(scale[0] > 0. && scale[1] > 0. && scale.iter().all(|s| s.is_finite())) {
            return None;
        }
        let mut uv: Vec<Vec3> = vec![];
        let mut global = vec![];
        let mut boundary = BTreeSet::new();
        let mut index = vec![];
        // A loop through one vertex twice, at the same parameters, keeps
        // one parameter point there: the contour touches itself.
        let mut seen: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
        // STEP edges through each boundary parameter point.
        let mut curves: BTreeMap<usize, Vec<u32>> = BTreeMap::new();
        for ring in rings {
            let mut list = vec![];
            for q in ring {
                let p = Vec3::new(q.uv[0] * scale[0], q.uv[1] * scale[1], 0.);
                let same = seen.entry(q.id).or_default();
                let k = match same
                    .iter()
                    .find(|&&k| (uv[k] - p).norm() <= 1e-9 * (1. + p.norm()))
                {
                    Some(&k) => k,
                    None => {
                        uv.push(p);
                        global.push(q.id);
                        same.push(uv.len() - 1);
                        uv.len() - 1
                    }
                };
                list.push(k);
            }
            for k in 0..list.len() {
                let (a, b) = (list[k], list[(k + 1) % list.len()]);
                boundary.insert([a.min(b), a.max(b)]);
                if let Source::Edge(e, _) = ring[k].next {
                    for v in [a, b] {
                        curves.entry(v).or_default().push(e);
                    }
                }
            }
            index.push(list);
        }
        self.join_touching(&uv, &mut index)?;
        let normal = if same { Vec3::Z } else { -Vec3::Z };
        let mut faces = vec![];
        let mut budget = 1usize << 26;
        let ok = planar::triangulate(&uv, index.clone(), normal, &mut faces, &mut budget);
        self.charge((1 << 26) - budget)?;
        if ok.is_none() {
            return Some(false);
        }
        let mut params = uv;
        // Parameter points on a pole row share the pole vertex.
        let poles: Vec<(f64, usize)> = rings
            .iter()
            .flatten()
            .filter_map(|q| Some((Self::at_pole(surface, q.uv)?, q.id)))
            .collect();
        let mut adjacent: BTreeMap<[usize; 2], Vec<usize>> = BTreeMap::new();
        for (i, f) in faces.iter().enumerate() {
            for k in 0..3 {
                let (a, b) = (f[k], f[(k + 1) % 3]);
                adjacent.entry([a.min(b), a.max(b)]).or_default().push(i);
            }
        }
        for _ in 0..PASSES {
            self.flip(&params, &mut faces, &mut adjacent, &boundary, same)?;
            // Mesh vertices of new parameter points.
            for p in &params[global.len()..] {
                let (u, v) = (p.x / scale[0], p.y / scale[1]);
                self.charge(surface.cost())?;
                let pole = poles
                    .iter()
                    .find(|q| (q.0 - v).abs() <= 1e-7 * (1. + v.abs()));
                global.push(match pole {
                    Some(&(_, id)) => id,
                    None => self.vertex(surface.point(u, v)?)?,
                });
            }
            // A chord between two samples of one STEP edge could also be a
            // chord of the neighbouring face: bisect it.
            let mut split: BTreeSet<[usize; 2]> = adjacent
                .keys()
                .filter(|e| !boundary.contains(*e))
                .filter(|e| {
                    let (Some(x), Some(y)) = (curves.get(&e[0]), curves.get(&e[1])) else {
                        return false;
                    };
                    x.iter().any(|c| y.contains(c))
                })
                .copied()
                .collect();
            let mut stuck = vec![];
            for (i, &[a, b, c]) in faces.iter().enumerate() {
                if !self.coarse(
                    surface,
                    [a, b, c].map(|k| (params[k], global[k], k)),
                    scale,
                    &boundary,
                )? {
                    continue;
                }
                // Bisect the longest interior edge, or add the centroid of a
                // triangle bounded by the loop alone.
                let longest = [(a, b), (b, c), (c, a)]
                    .into_iter()
                    .map(|(x, y)| [x.min(y), x.max(y)])
                    .filter(|e| !boundary.contains(e))
                    .max_by(|e, f| {
                        let l = |e: &[usize; 2]| (params[e[0]] - params[e[1]]).norm_squared();
                        l(e).total_cmp(&l(f))
                    });
                match longest {
                    Some(e) => {
                        split.insert(e);
                    }
                    None => stuck.push(i),
                }
            }
            if split.is_empty() && stuck.is_empty() {
                return self.emit(&faces, &global).map(|_| true);
            }
            if faces.len() + 2 * split.len() + 2 * stuck.len() > MAX_TRIANGLES {
                return None;
            }
            for i in stuck {
                let [a, b, c] = faces[i];
                for (x, y) in [(b, c), (c, a)] {
                    adjacent.get_mut(&[x.min(y), x.max(y)])?.retain(|&f| f != i);
                }
                let m = params.len();
                params.push((params[a] + params[b] + params[c]) * THIRD);
                for (k, f) in [[a, b, m], [b, c, m], [c, a, m]].into_iter().enumerate() {
                    let index = if k == 0 { i } else { faces.len() };
                    if k == 0 {
                        faces[i] = f;
                    } else {
                        faces.push(f);
                    }
                    for (x, y) in [(f[0], f[1]), (f[1], f[2]), (f[2], f[0])] {
                        let list = adjacent.entry([x.min(y), x.max(y)]).or_default();
                        if !list.contains(&index) {
                            list.push(index);
                        }
                    }
                }
            }
            // Conforming bisection: both triangles of an edge are split.
            for e in split {
                let Some(owners) = adjacent.remove(&e) else {
                    continue;
                };
                let m = params.len();
                params.push((params[e[0]] + params[e[1]]) * 0.5);
                for i in owners {
                    let f = faces[i];
                    let k = (0..3).find(|&k| {
                        let (x, y) = (f[k], f[(k + 1) % 3]);
                        [x.min(y), x.max(y)] == e
                    })?;
                    let (x, y, z) = (f[k], f[(k + 1) % 3], f[(k + 2) % 3]);
                    let j = faces.len();
                    faces[i] = [x, m, z];
                    faces.push([m, y, z]);
                    let swap = |list: &mut Vec<usize>| {
                        for f in list.iter_mut() {
                            if *f == i {
                                *f = j;
                            }
                        }
                    };
                    swap(adjacent.get_mut(&[y.min(z), y.max(z)])?);
                    adjacent.entry([x.min(m), x.max(m)]).or_default().push(i);
                    adjacent.entry([m.min(y), m.max(y)]).or_default().push(j);
                    adjacent
                        .entry([m.min(z), m.max(z)])
                        .or_default()
                        .extend([i, j]);
                }
            }
        }
        None
    }

    // A loop that touches another at a parameter point (a hole on its
    // outer wire, or two holes at one vertex) is joined to it there, so
    // that the contour passes that point twice: the ear clipper takes
    // one contour per region and cannot classify a hole by a point on
    // another loop. The loop with the larger signed area keeps its place.
    fn join_touching(&mut self, uv: &[Vec3], index: &mut Vec<Vec<usize>>) -> Option<()> {
        let area = |l: &[usize]| {
            (0..l.len())
                .map(|k| uv[l[k]].cross(uv[l[(k + 1) % l.len()]]).z)
                .sum::<f64>()
        };
        loop {
            self.charge(index.iter().map(Vec::len).sum())?;
            let mut owner = BTreeMap::new();
            let mut pair = None;
            'search: for (j, list) in index.iter().enumerate() {
                for &k in list {
                    match owner.insert(k, j) {
                        Some(i) if i != j => {
                            pair = Some((i, j, k));
                            break 'search;
                        }
                        _ => {}
                    }
                }
            }
            let Some((i, j, shared)) = pair else {
                return Some(());
            };
            let (keep, other) = if area(&index[i]) >= area(&index[j]) {
                (i, j)
            } else {
                (j, i)
            };
            let mut hole = index.remove(other);
            let keep = if keep > other { keep - 1 } else { keep };
            let start = hole.iter().position(|&k| k == shared)?;
            hole.rotate_left(start);
            hole.push(shared);
            let at = index[keep].iter().position(|&k| k == shared)?;
            index[keep].splice(at + 1..at + 1, hole.into_iter().skip(1));
        }
    }

    // Lawson flips to a Delaunay triangulation of the scaled parameter
    // plane, boundary edges fixed: bisection alone leaves slivers whose
    // images fold over on a curved surface.
    fn flip(
        &mut self,
        params: &[Vec3],
        faces: &mut [[usize; 3]],
        adjacent: &mut BTreeMap<[usize; 2], Vec<usize>>,
        boundary: &BTreeSet<[usize; 2]>,
        same: bool,
    ) -> Option<()> {
        let sign = if same { 1. } else { -1. };
        let orient = |a: usize, b: usize, c: usize| {
            sign * (params[b] - params[a]).cross(params[c] - params[a]).z
        };
        for _ in 0..64 {
            let mut changed = false;
            let edges: Vec<[usize; 2]> = adjacent.keys().copied().collect();
            self.charge(edges.len())?;
            for e in edges {
                if boundary.contains(&e) {
                    continue;
                }
                let Some(&[i, j]) = adjacent.get(&e).map(Vec::as_slice) else {
                    continue;
                };
                let (fi, fj) = (faces[i], faces[j]);
                let k = (0..3)
                    .find(|&k| [fi[k].min(fi[(k + 1) % 3]), fi[k].max(fi[(k + 1) % 3])] == e)?;
                let (x, y, p) = (fi[k], fi[(k + 1) % 3], fi[(k + 2) % 3]);
                let q = *fj.iter().find(|&&v| v != x && v != y)?;
                if p == q || adjacent.contains_key(&[p.min(q), p.max(q)]) {
                    continue;
                }
                // q inside the circumcircle of the positive triangle x, y, p.
                let [a, b, c, d] = [x, y, p, q].map(|v| params[v]);
                let row = |v: Vec3| {
                    let w = v - d;
                    [w.x, w.y, w.x * w.x + w.y * w.y]
                };
                let [r, t, u] = [row(a), row(b), row(c)];
                let det = r[0] * (t[1] * u[2] - t[2] * u[1]) - r[1] * (t[0] * u[2] - t[2] * u[0])
                    + r[2] * (t[0] * u[1] - t[1] * u[0]);
                let scale = [a, b, c]
                    .iter()
                    .map(|v| (*v - d).norm_squared())
                    .fold(0., f64::max);
                if sign * det <= 1e-12 * scale * scale
                    || orient(x, q, p) <= 1e-14 * scale
                    || orient(q, y, p) <= 1e-14 * scale
                {
                    continue;
                }
                faces[i] = [x, q, p];
                faces[j] = [q, y, p];
                adjacent.remove(&e);
                for (edge, from, to) in [([x, q], j, i), ([y, p], i, j)] {
                    for f in adjacent.get_mut(&[edge[0].min(edge[1]), edge[0].max(edge[1])])? {
                        if *f == from {
                            *f = to;
                        }
                    }
                }
                adjacent.insert([p.min(q), p.max(q)], vec![i, j]);
                changed = true;
            }
            if !changed {
                return Some(());
            }
        }
        Some(())
    }

    // Largest angle between the surface normals at parameter points;
    // a pole, where the normal is undefined, is skipped.
    fn turn(&mut self, surface: &Surface, at: &[[f64; 2]]) -> Option<f64> {
        let mut normals = vec![];
        for q in at {
            self.charge(surface.cost())?;
            let [_, su, sv] = surface.eval(q[0], q[1])?;
            let m = su.cross(sv);
            if m.norm() > 1e-12 * (su.norm_squared() + sv.norm_squared()) {
                normals.push(m.normalized());
            }
        }
        let mut turn = 0f64;
        for x in 0..normals.len() {
            for y in x + 1..normals.len() {
                let (a, b) = (normals[x], normals[y]);
                turn = turn.max(a.cross(b).norm().atan2(a.dot(b)));
            }
        }
        Some(turn)
    }

    // Whether a triangle departs from the surface by more than the
    // deflection, measured normal to the triangle at the probes, or turns
    // by more than the angular deflection between corner normals.
    fn coarse(
        &mut self,
        surface: &Surface,
        corners: [(Vec3, usize, usize); 3],
        scale: [f64; 2],
        boundary: &BTreeSet<[usize; 2]>,
    ) -> Option<bool> {
        // A triangle without parameter area lies on a cut or pole line:
        // bisection cannot shrink it.
        let [x, y, z] = corners.map(|c| c.0);
        let size = (y - x).norm_squared().max((z - x).norm_squared());
        if (y - x).cross(z - x).z.abs() <= 1e-12 * size {
            return Some(false);
        }
        let p = corners.map(|c| self.vertices[c.1]);
        let at = corners.map(|c| [c.0.x / scale[0], c.0.y / scale[1]]);
        let n = (p[1] - p[0]).cross(p[2] - p[0]);
        if n.norm() == 0. {
            // A collapsed pole triangle is dropped from the mesh.
            return Some(false);
        }
        let n = n.normalized();
        let mut error = 0f64;
        for w in PROBES {
            self.charge(surface.cost())?;
            let u = at[0][0] * w[0] + at[1][0] * w[1] + at[2][0] * w[2];
            let v = at[0][1] * w[0] + at[1][1] * w[1] + at[2][1] * w[2];
            error = error.max((surface.point(u, v)? - p[0]).dot(n).abs());
        }
        // Corner pairs on a boundary segment were checked with it.
        let mut turn = 0f64;
        for (x, y) in [(0, 1), (1, 2), (2, 0)] {
            let (i, j) = (corners[x].2, corners[y].2);
            if !boundary.contains(&[i.min(j), i.max(j)]) {
                turn = turn.max(self.turn(surface, &[at[x], at[y]])?);
            }
        }
        if !error.is_finite() {
            return None;
        }
        Some(error > self.deflection || turn > self.angular)
    }

    // Append the triangles of one face without collapsed pole triangles.
    fn emit(&mut self, faces: &[[usize; 3]], global: &[usize]) -> Option<()> {
        for f in faces {
            let g = f.map(|k| global[k]);
            if g[0] == g[1] || g[1] == g[2] || g[0] == g[2] {
                continue;
            }
            if self.faces.len() >= MAX_TRIANGLES {
                return None;
            }
            self.faces.push(g);
        }
        Some(())
    }
}
