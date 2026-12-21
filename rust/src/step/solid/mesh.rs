//! Reuse the same sample indices on either side of a topological STEP
//! edge. Edge winding is already corrected by the analytic shell reader.
use super::{Edge, Vec3, EPS, TAU};
use crate::surface::TriangleMesh;
use std::collections::BTreeMap;

const LIMIT: usize = 65_536;
struct Trim {
    line: Vec<usize>,
    curved: bool,
}

pub(in crate::step) struct Builder {
    segments: usize,
    vertices: Vec<Vec3>,
    faces: Vec<[usize; 3]>,
    points: BTreeMap<u32, usize>,
    edges: BTreeMap<u32, Vec<usize>>,
    loops: Vec<Vec<Trim>>,
    budget: usize,
}

impl Builder {
    pub(in crate::step) fn new(segments: usize) -> Self {
        Self {
            segments,
            vertices: vec![],
            faces: vec![],
            points: BTreeMap::new(),
            edges: BTreeMap::new(),
            loops: vec![],
            budget: 1 << 24,
        }
    }

    pub(in crate::step) fn finish(mut self, scale: f64) -> Option<TriangleMesh> {
        for v in &mut self.vertices {
            *v *= scale;
        }
        if !self.edges.is_empty() {
            return None;
        }
        let mesh = TriangleMesh::new(self.vertices, self.faces).ok()?;
        let volume = mesh.signed_volume();
        (volume.is_finite() && volume > 0. && mesh.is_closed()).then_some(mesh)
    }

    fn vertex(&mut self, p: Vec3) -> Option<usize> {
        let i = self.vertices.len();
        if i >= LIMIT {
            return None;
        }
        self.vertices.push(p);
        Some(i)
    }
    fn endpoint(&mut self, id: u32, p: Vec3) -> Option<usize> {
        if let Some(&i) = self.points.get(&id) {
            return Some(i);
        }
        let i = self.vertex(p)?;
        self.points.insert(id, i);
        Some(i)
    }
    fn triangle(&mut self, face: [usize; 3]) -> Option<()> {
        if self.faces.len() >= LIMIT {
            return None;
        }
        self.faces.push(face);
        Some(())
    }
    fn subdivisions(&self, angle: f64) -> usize {
        (self.segments as f64 * (angle.abs() / TAU)).ceil().max(2.) as usize
    }
    pub(super) fn edge(
        &mut self,
        key: u32,
        [a, b]: [u32; 2],
        e: &Edge,
        new_loop: bool,
    ) -> Option<()> {
        if new_loop {
            self.loops.push(vec![]);
        }
        // Keep each sample list only until its second incident face.
        let line = if let Some(old) = self.edges.remove(&key) {
            // Shell incidence check guarantees opposite traversal.
            old.into_iter().rev().collect()
        } else {
            let mut line = vec![self.endpoint(a, e.start)?];
            if let Some(arc) = e.arc {
                let radial = e.start - arc.center;
                let tangent = arc.axis.cross(radial);
                let count = self.subdivisions(arc.sweep);
                for i in 1..count {
                    let (s, c) = (arc.sweep * i as f64 / count as f64).sin_cos();
                    line.push(self.vertex(arc.center + radial * c + tangent * s)?);
                }
            }
            line.push(self.endpoint(b, e.end)?);
            self.edges.insert(key, line.clone());
            line
        };
        self.loops.last_mut()?.push(Trim {
            line,
            curved: e.arc.is_some(),
        });
        Some(())
    }

    pub(super) fn face(
        &mut self,
        flat: bool,
        p: Vec3,
        n: Vec3,
        sense: f64,
        torus: Option<(f64, f64)>,
    ) -> Option<()> {
        let loops = std::mem::take(&mut self.loops);
        if flat {
            let rings = loops
                .into_iter()
                .map(|ring| {
                    ring.into_iter()
                        .flat_map(|trim| trim.line.into_iter().skip(1))
                        .collect()
                })
                .collect();
            return crate::surface::planar::triangulate(
                &self.vertices,
                rings,
                n * sense,
                &mut self.faces,
                &mut self.budget,
            );
        }
        // A band has two rings or one closed boundary with two straight
        // generators. Adjacent arcs may subdivide only one side.
        let mut rims = vec![];
        for mut ring in loops {
            let gap = ring.iter().position(|e| !e.curved);
            if let Some(i) = gap {
                ring.rotate_left(i + 1);
            }
            let mut line = vec![];
            for edge in ring {
                if edge.curved {
                    if line.is_empty() {
                        line.push(edge.line[0]);
                    }
                    line.extend(edge.line.into_iter().skip(1));
                } else {
                    if line.is_empty() {
                        return None;
                    }
                    rims.push(std::mem::take(&mut line));
                }
            }
            if !line.is_empty() {
                rims.push(line);
            }
        }
        let [mut a, mut b]: [Vec<usize>; 2] = rims.try_into().ok()?;
        b.reverse();
        if a.len() < 3 || b.len() < 3 {
            return None;
        }
        let closed = a.first() == a.last();
        if closed != (b.first() == b.last()) {
            return None;
        }
        let radial = |i: usize| {
            let d = self.vertices[i] - p;
            d - n * d.dot(n)
        };
        if closed {
            // The two seam vertices need not be at the same angle.
            let start = radial(a[0]);
            b.pop();
            let offset = (0..b.len())
                .max_by(|&i, &j| start.dot(radial(b[i])).total_cmp(&start.dot(radial(b[j]))))?;
            b.rotate_left(offset);
            b.push(b[0]);
        } else {
            for (&i, &j) in [a.first()?, a.last()?]
                .into_iter()
                .zip([b.first()?, b.last()?])
            {
                if (radial(i) - radial(j)).norm() > EPS {
                    return None;
                }
            }
        }
        if let Some((major, minor)) = torus {
            if !closed {
                return None;
            }
            let meridian = |i: usize| {
                (self.vertices[i] - p)
                    .dot(n)
                    .atan2(radial(i).norm() - major)
            };
            let sign = radial(a[0]).cross(radial(a[1])).dot(n).signum() * sense;
            let t0 = meridian(a[0]);
            let span = sign * ((meridian(b[0]) - t0) * sign).rem_euclid(TAU);
            let count = self.subdivisions(span);
            let directions: Vec<_> = a[..a.len() - 1]
                .iter()
                .map(|&i| radial(i).normalized())
                .collect();
            for j in 1..count {
                let (s, c) = (t0 + span * j as f64 / count as f64).sin_cos();
                let mut next = Vec::with_capacity(a.len());
                for &dir in &directions {
                    next.push(self.vertex(p + n * (minor * s) + dir * (major + minor * c))?);
                }
                next.push(next[0]);
                self.strip(&a, &next)?;
                a = next;
            }
        }
        self.strip(&a, &b)
    }

    // Join in boundary order, taking the shorter available diagonal.
    fn strip(&mut self, a: &[usize], b: &[usize]) -> Option<()> {
        let (mut i, mut j) = (0, 0);
        while i + 1 < a.len() || j + 1 < b.len() {
            if j + 1 == b.len()
                || i + 1 < a.len()
                    && (self.vertices[a[i + 1]] - self.vertices[b[j]]).norm_squared()
                        <= (self.vertices[a[i]] - self.vertices[b[j + 1]]).norm_squared()
            {
                self.triangle([a[i], a[i + 1], b[j]])?;
                i += 1;
            } else {
                self.triangle([a[i], b[j + 1], b[j]])?;
                j += 1;
            }
        }
        Some(())
    }
}
