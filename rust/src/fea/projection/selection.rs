//! Sweep node centers through expanded face bounds, then resolve shared features.
use super::{Error, Mesh, NodeFace, NodeTriangle, Vec3};
use crate::geometry::Aabb;
use std::collections::{BTreeMap, BTreeSet};

fn key(i: usize, j: usize) -> [usize; 2] {
    [i.min(j), i.max(j)]
}

fn canonical(mut face: [usize; 3]) -> [usize; 3] {
    face.sort_unstable();
    face
}

#[derive(Default)]
struct Incidence {
    faces: BTreeSet<[usize; 3]>,
    counts: BTreeMap<[usize; 2], usize>,
}

impl Incidence {
    fn add(&mut self, ids: [usize; 3]) -> Result<(), Error> {
        if !self.faces.insert(canonical(ids)) {
            return Err(Error::InvalidProjection);
        }
        for i in 0..3 {
            for j in [i, (i + 1) % 3] {
                *self.counts.entry(key(ids[i], ids[j])).or_default() += 1;
            }
        }
        Ok(())
    }

    // Faces containing the probing node cannot vote for self-contact.
    fn required(&self, node: usize, [i, j]: [usize; 2]) -> usize {
        let excluded = if i == j {
            self.counts.get(&key(i, node)).copied().unwrap_or(0)
        } else {
            usize::from(self.faces.contains(&canonical([i, j, node])))
        };
        self.counts[&[i, j]] - excluded
    }
}

impl Mesh {
    /// Return touching and overlapping spherical node/face pairs in input
    /// node order, then face order. Recompute before each projected step.
    /// Faces containing the probing node are excluded. A shared edge or
    /// vertex is returned once if all eligible incident faces select it.
    pub fn node_face_contacts(
        &self,
        nodes: &[usize],
        faces: &[[usize; 3]],
        radius: f64,
        friction: f64,
    ) -> Result<Vec<NodeFace>, Error> {
        self.node_face_contacts_limited(nodes, faces, radius, friction, usize::MAX)
    }

    pub(crate) fn node_face_contacts_limited(
        &self,
        nodes: &[usize],
        faces: &[[usize; 3]],
        radius: f64,
        friction: f64,
        limit: usize,
    ) -> Result<Vec<NodeFace>, Error> {
        if !radius.is_finite() || radius <= 0. || !friction.is_finite() || friction < 0. {
            return Err(Error::InvalidProjection);
        }
        let mut seen = BTreeSet::new();
        let mut probes = Vec::with_capacity(nodes.len());
        let mut bounds = Aabb::default();
        for (order, &id) in nodes.iter().enumerate() {
            let node = self.node(id).ok_or(Error::InvalidNode)?;
            if node.fixed || !seen.insert(id) {
                return Err(Error::InvalidProjection);
            }
            probes.push((order, node.position));
            bounds.include(node.position);
        }
        let mut incidence = Incidence::default();
        let mut boxes = Vec::with_capacity(faces.len());
        for &face in faces {
            let mut bbox = Aabb::default();
            let [a, b, c] =
                face.map(|i| self.node(i).map(|n| n.position).ok_or(Error::InvalidNode));
            let vertices = [a?, b?, c?];
            let [a, b, c] = vertices;
            let area = super::super::chrono_length((b - a).cross(c - a));
            if !area.is_finite() || area < 1e-10 {
                return Err(Error::InvalidProjection);
            }
            incidence.add(face)?;
            for p in vertices {
                bbox.include(p);
            }
            bounds = bounds.union(bbox);
            boxes.push(bbox.inflate(Vec3::new(radius, radius, radius)));
        }
        if probes.is_empty() || boxes.is_empty() {
            return Ok(Vec::new());
        }
        let size = bounds.size();
        let axis = |p: Vec3| {
            if size.x >= size.y && size.x >= size.z {
                p.x
            } else if size.y >= size.z {
                p.y
            } else {
                p.z
            }
        };
        probes.sort_unstable_by(|a, b| axis(a.1).total_cmp(&axis(b.1)));
        let mut starts: Vec<_> = (0..boxes.len()).collect();
        let mut ends = starts.clone();
        starts.sort_unstable_by(|&a, &b| axis(boxes[a].min).total_cmp(&axis(boxes[b].min)));
        ends.sort_unstable_by(|&a, &b| axis(boxes[a].max).total_cmp(&axis(boxes[b].max)));
        let (mut start, mut end) = (0, 0);
        let mut active = BTreeSet::new();
        let mut selected = Vec::new();
        for (order, p) in probes {
            let node = nodes[order];
            // Closed intervals retain exact touching at both endpoints.
            while start < starts.len() && axis(boxes[starts[start]].min) <= axis(p) {
                active.insert(starts[start]);
                start += 1;
            }
            while end < ends.len() && axis(boxes[ends[end]].max) < axis(p) {
                active.remove(&ends[end]);
                end += 1;
            }
            let mut votes = BTreeMap::new();
            for &index in &active {
                let face = faces[index];
                let Aabb { min, max } = boxes[index];
                if face.contains(&node)
                    || p.x < min.x
                    || p.x > max.x
                    || p.y < min.y
                    || p.y > max.y
                    || p.z < min.z
                    || p.z > max.z
                {
                    continue;
                }
                let triangle = NodeTriangle {
                    node,
                    vertices: face.map(|i| self.nodes[i].position),
                    radius,
                    friction,
                };
                let Some(witness) = triangle.query(self)? else {
                    continue;
                };
                if let Some([i, j]) = witness.feature {
                    let feature = key(face[i], face[j]);
                    let (first, count) = votes.entry(feature).or_insert((index, 0));
                    *count += 1;
                    if *count == incidence.required(node, feature) {
                        selected.push((order, *first));
                    }
                } else {
                    selected.push((order, index));
                }
                if selected.len() > limit {
                    return Err(Error::InvalidProjection);
                }
            }
        }
        selected.sort_unstable();
        Ok(selected
            .into_iter()
            .map(|(i, j)| NodeFace {
                node: nodes[i],
                face: faces[j],
                radius,
                friction,
            })
            .collect())
    }
}
