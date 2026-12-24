//! The half-edge mesh of HACDv2 (`dgPolyhedra`, and the parts of
//! `dgMeshEffect` that a decomposition uses). Edges are visited in the order
//! of their vertex pair, which decides the order of the clusters.
use crate::math::Vec3;
use std::collections::BTreeMap;

const NONE: u32 = u32::MAX;

#[derive(Clone, Copy, Debug)]
pub(super) struct Edge {
    /// First vertex.
    pub vertex: u32,
    /// Positive for a face, -1 on a border.
    pub face: i32,
    pub next: u32,
    pub previous: u32,
    pub twin: u32,
    pub mark: i32,
}

type Key = (u32, u32);

#[derive(Default)]
pub(super) struct Polyhedra {
    pub points: Vec<Vec3>,
    /// Edges in the order of their making; a deleted one leaves only `keys`.
    pub edges: Vec<Edge>,
    keys: BTreeMap<Key, u32>,
    faces: i32,
    mark: i32,
}

impl Polyhedra {
    pub fn next_mark(&mut self) -> i32 {
        self.mark += 1;
        self.mark
    }

    /// Edges, those of borders included.
    pub fn len(&self) -> usize {
        self.keys.len()
    }

    /// Edges in the order of their vertices.
    pub fn sorted(&self) -> impl Iterator<Item = u32> + '_ {
        self.keys.values().copied()
    }

    pub fn edge(&self, id: u32) -> &Edge {
        &self.edges[id as usize]
    }

    fn at(&mut self, id: u32) -> &mut Edge {
        &mut self.edges[id as usize]
    }

    pub fn next(&self, id: u32) -> u32 {
        self.edge(id).next
    }

    pub fn twin(&self, id: u32) -> u32 {
        self.edge(id).twin
    }

    fn previous(&self, id: u32) -> u32 {
        self.edge(id).previous
    }

    /// First point of an edge.
    pub fn point(&self, id: u32) -> Vec3 {
        self.points[self.edge(id).vertex as usize]
    }

    /// The edges of a loop, `first` first.
    pub fn ring(&self, first: u32) -> impl Iterator<Item = u32> + '_ {
        let mut at = Some(first);
        std::iter::from_fn(move || {
            let id = at?;
            at = Some(self.next(id)).filter(|&n| n != first);
            Some(id)
        })
    }

    fn insert(&mut self, a: u32, b: u32, face: i32) -> Option<u32> {
        if a == b || self.keys.contains_key(&(a, b)) {
            return None;
        }
        let id = self.edges.len() as u32;
        self.keys.insert((a, b), id);
        self.edges.push(Edge {
            vertex: a,
            face,
            next: NONE,
            previous: NONE,
            twin: NONE,
            mark: 0,
        });
        Some(id)
    }

    /// `AddFace`. False, with nothing added, if two corners are equal or an
    /// edge already has a face on that side.
    pub fn add_triangle(&mut self, [a, b, c]: [u32; 3]) -> bool {
        let pairs = [(c, a), (a, b), (b, c)];
        if pairs
            .iter()
            .any(|p| p.0 == p.1 || self.keys.contains_key(p))
        {
            return false;
        }
        self.faces += 1;
        let ids = pairs.map(|(a, b)| self.insert(a, b, self.faces).unwrap_or(NONE));
        for i in 0..3 {
            let edge = self.at(ids[i]);
            edge.next = ids[(i + 1) % 3];
            edge.previous = ids[(i + 2) % 3];
        }
        true
    }

    /// `EndFace`: connect the two sides of every edge and close the borders
    /// with edges of the face -1.
    pub fn finish(&mut self) {
        let sorted: Vec<(Key, u32)> = self.keys.iter().map(|(&k, &id)| (k, id)).collect();
        let mut border = Vec::new();
        for ((a, b), id) in sorted {
            let twin = match self.keys.get(&(b, a)) {
                Some(&twin) => twin,
                None => {
                    let twin = self.insert(b, a, -1).unwrap_or(NONE);
                    border.push(twin);
                    twin
                }
            };
            self.at(id).twin = twin;
            self.at(twin).twin = id;
        }
        for id in border {
            let mut last = self.twin(id);
            while self.next(last) != NONE {
                last = self.twin(self.next(last));
            }
            self.at(last).next = id;
            self.at(id).previous = last;
        }
    }

    /// `FaceNormal` of a triangle: the normal times twice the area.
    pub fn normal(&self, id: u32) -> Vec3 {
        let origin = self.point(id);
        let mut e1 = self.point(self.next(id)) - origin;
        let mut normal = Vec3::ZERO;
        for i in self.ring(id).skip(2) {
            let e2 = self.point(i) - origin;
            normal += e1.cross(e2);
            e1 = e2;
        }
        normal
    }

    fn link(&mut self, first: u32, second: u32) {
        self.at(first).next = second;
        self.at(second).previous = first;
    }

    /// `DeleteEdge`: remove an edge with its twin and join the loops.
    fn delete_edge(&mut self, id: u32) {
        let twin = self.twin(id);
        self.link(self.previous(id), self.next(twin));
        self.link(self.previous(twin), self.next(id));
        let (a, b) = (self.edge(id).vertex, self.edge(twin).vertex);
        self.keys.remove(&(a, b));
        self.keys.remove(&(b, a));
    }

    /// `DeleteFace`: turn a face into a border and remove the edges that then
    /// have no face.
    fn delete_face(&mut self, id: u32) {
        if self.edge(id).face <= 0 {
            return;
        }
        let ring: Vec<u32> = self.ring(id).collect();
        let mut list: Vec<u32> = Vec::new();
        for i in ring {
            self.at(i).face = -1;
            if !list.iter().any(|&e| e == i || self.twin(e) == i) {
                list.push(i);
            }
        }
        for i in list {
            if self.edge(self.twin(i)).face < 0 {
                self.delete_edge(i);
            }
        }
    }

    /// The first edge of every face, in order.
    pub fn face_edges(&mut self) -> Vec<u32> {
        let mark = self.next_mark();
        let mut out = Vec::new();
        for id in self.keys.values().copied().collect::<Vec<_>>() {
            if self.edge(id).mark == mark || self.edge(id).face <= 0 {
                continue;
            }
            out.push(id);
            for i in self.ring(id).collect::<Vec<_>>() {
                self.at(i).mark = mark;
            }
        }
        out
    }

    /// `DeleteDegenerateFaces`.
    fn delete_degenerate(&mut self, area: f64) {
        let least = area * area * 4.;
        for id in self.face_edges() {
            if self.normal(id).norm_squared() < least {
                self.delete_face(id);
            }
        }
    }

    /// `SeparateDuplicateLoops`: cut a loop that meets a vertex twice.
    fn separate_loops(&mut self, face: u32) -> bool {
        let ring: Vec<u32> = self.ring(face).collect();
        for (i, &a) in ring.iter().enumerate() {
            for &b in &ring[i + 1..] {
                if self.edge(a).vertex == self.edge(b).vertex {
                    let (before_a, before_b) = (self.previous(a), self.previous(b));
                    self.link(before_a, b);
                    self.link(before_b, a);
                    return true;
                }
            }
        }
        false
    }

    /// `ConectVertex`: split a loop by an edge between the first points of
    /// two of its edges. None if only one side of that edge exists.
    fn connect(&mut self, e0: u32, e1: u32) -> Option<()> {
        let (v0, v1) = (self.edge(e0).vertex, self.edge(e1).vertex);
        match (self.insert(v1, v0, -1), self.insert(v0, v1, -1)) {
            (Some(edge), Some(twin)) => {
                (self.at(edge).twin, self.at(twin).twin) = (twin, edge);
                self.at(edge).face = self.edge(e0).face;
                self.at(twin).face = self.edge(e1).face;
                let (before0, before1) = (self.previous(e0), self.previous(e1));
                self.link(before0, twin);
                self.link(twin, e1);
                self.link(before1, edge);
                self.link(edge, e0);
                Some(())
            }
            (None, None) => Some(()),
            _ => None,
        }
    }

    /// Whether every point of a border loop lies on one line, and the edge
    /// from its lower end. None for coordinates or a loop outside the range
    /// that the C++ search accepts.
    fn slit(&self, face: u32) -> Option<Option<u32>> {
        let (mut direction, mut longest) = (Vec3::ZERO, 0.);
        for i in self.ring(face) {
            let d = self.point(self.next(i)) - self.point(i);
            if d.norm_squared() > longest {
                (longest, direction) = (d.norm_squared(), d);
            }
        }
        let (mut first, mut last) = (None, None);
        let (mut lowest, mut highest) = (-1e10, -1e10);
        for i in self.ring(face) {
            let value = self.point(i).dot(direction);
            if value > highest {
                (highest, last) = (value, Some(i));
            }
            if -value > lowest {
                (lowest, first) = (-value, Some(i));
            }
        }
        let (first, last) = (first?, last?);
        let p0 = self.point(first);
        let along = self.point(last) - p0;
        let squared = along.norm_squared();
        let tolerance = f64::from(1e-4_f32) * f64::from(1e-4_f32);
        let straight = self.ring(first).skip(1).all(|i| {
            let p = self.point(i);
            let q = p0 + along * ((p - p0).dot(along) / squared);
            (p - q).norm_squared() < tolerance
        });
        Some(straight.then_some(first))
    }

    /// `RepairTJoints`: close border loops without area by joining their
    /// points to the longer edge, then drop faces without area. None if the
    /// mesh is too broken to go on, where C++ follows a null pointer.
    pub fn repair(&mut self) -> Option<()> {
        let mark = self.next_mark();
        // More steps than edges and splits can give mean a broken loop.
        let mut budget = 16 * self.edges.len() + 64;
        let mut cursor = self.keys.first_key_value().map(|(&k, _)| k);
        while let Some(key) = cursor {
            let face = *self.keys.get(&key)?;
            let after = (key.0, key.1.checked_add(1)?);
            let mut next = self.keys.range(after..).next().map(|(&k, &id)| (k, id));
            cursor = next.map(|n| n.0);
            if self.edge(face).face >= 0 || self.edge(face).mark == mark {
                continue;
            }
            while self.separate_loops(face) {
                budget = budget.checked_sub(1)?;
            }
            let slit = self.slit(face)?;
            for i in self.ring(face).collect::<Vec<_>>() {
                self.at(i).mark = mark;
            }
            let mut at = slit;
            while let Some(first) = at {
                budget = budget.checked_sub(1)?;
                at = None;
                let (after, before) = (self.next(first), self.previous(first));
                let p0 = self.point(first);
                let ahead = (self.point(after) - p0).norm_squared();
                let back = (self.point(before) - p0).norm_squared();
                let triangle = self.next(self.next(after)) == first;
                let (begin, last, old);
                if back > ahead {
                    if !triangle {
                        self.connect(before, after)?;
                        at = Some(self.next(self.twin(self.next(first))));
                    }
                    (begin, last) = (self.next(first), first);
                    old = self.previous(first);
                    let face = self.edge(self.twin(old)).face;
                    self.at(first).face = face;
                    self.at(begin).face = face;
                } else {
                    if !triangle {
                        self.connect(after, before)?;
                        at = Some(self.twin(self.next(first)));
                    }
                    (begin, last) = (self.previous(first), self.next(first));
                    old = first;
                    let face = self.edge(self.twin(first)).face;
                    self.at(last).face = face;
                    self.at(begin).face = face;
                }
                let restart = next.is_some_and(|(_, id)| id == old || id == self.twin(old));
                self.delete_edge(old);
                if restart {
                    next = self.keys.first_key_value().map(|(&k, &id)| (k, id));
                    cursor = next.map(|n| n.0);
                }
                self.fan(begin, last, &mut budget)?;
            }
        }
        self.delete_degenerate(f64::from(1e-7_f32));
        Some(())
    }

    /// Triangulate the face from `begin` to `last` around the first point of
    /// `begin`.
    fn fan(&mut self, begin: u32, last: u32, budget: &mut usize) -> Option<()> {
        let mut at = self.next(self.next(begin));
        while at != last {
            *budget = budget.checked_sub(1)?;
            let (a, b) = (self.edge(begin).vertex, self.edge(at).vertex);
            let out = self.insert(a, b, -1);
            let back = self.insert(b, a, -1);
            match (out, back) {
                (Some(out), Some(back)) => {
                    let face = self.edge(at).face;
                    (self.at(out).twin, self.at(back).twin) = (back, out);
                    (self.at(out).face, self.at(back).face) = (face, face);
                    self.link(self.previous(at), back);
                    self.link(out, at);
                    let after = self.next(last);
                    self.link(back, after);
                    self.link(last, out);
                }
                (None, None) => {}
                _ => return None,
            }
            at = self.next(at);
        }
        Some(())
    }

    /// `GetConectedSurface` until none is left: the points of each connected
    /// group of faces.
    pub fn connected_points(&mut self) -> Vec<Vec<Vec3>> {
        let mark = self.next_mark();
        let mut out = Vec::new();
        for first in self.sorted().collect::<Vec<_>>() {
            if self.edge(first).mark == mark || self.edge(first).face <= 0 {
                continue;
            }
            let mut vertices = Vec::new();
            let mut stack = vec![first];
            while let Some(id) = stack.pop() {
                if self.edge(id).mark == mark {
                    continue;
                }
                for i in self.ring(id).collect::<Vec<_>>() {
                    self.at(i).mark = mark;
                    vertices.push(self.edge(i).vertex);
                    let twin = self.edge(self.twin(i));
                    if twin.face > 0 && twin.mark != mark {
                        stack.push(self.twin(i));
                    }
                }
            }
            vertices.sort_unstable();
            vertices.dedup();
            let points = vertices.iter().map(|&v| self.points[v as usize]);
            out.push(points.collect());
        }
        out
    }
}
