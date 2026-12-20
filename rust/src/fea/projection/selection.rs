//! Sweep node centers through expanded face bounds, then resolve shared features.
use super::{EdgePair, Error, Mesh, NodeFace, NodeTriangle, Vec3};
use crate::geometry::Aabb;
use std::collections::{BTreeMap, BTreeSet};

fn key(i: usize, j: usize) -> [usize; 2] {
    [i.min(j), i.max(j)]
}

// A vertex uses the same node twice. Canonicalize both endpoints of
// each edge and the order of the two features, independent of winding.
pub(super) type Features = BTreeSet<[[usize; 2]; 2]>;

pub(super) fn feature_pair([a, b]: [usize; 2], [c, d]: [usize; 2]) -> [[usize; 2]; 2] {
    let x = key(a, b);
    let y = key(c, d);
    [x.min(y), x.max(y)]
}

/// Contact distance and friction shared by one family of candidate pairs.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ContactSettings {
    /// Positive node radius or sum of the two edge sweep radii, in metres.
    pub radius: f64,
    /// Nonnegative Coulomb friction coefficient.
    pub friction: f64,
}

/// Distinct contact pairs selected on one incoming configuration.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct MixedContacts {
    pub faces: Vec<NodeFace>,
    pub edges: Vec<EdgePair>,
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
    /// Select node-face and edge-edge contacts with a common contact
    /// distance and friction. A node-face pair owns a repeated boundary
    /// witness. Reciprocal vertex contacts follow probe order.
    pub fn mixed_contacts(
        &self,
        nodes: &[usize],
        faces: &[[usize; 3]],
        edges: &[[usize; 2]],
        radius: f64,
        friction: f64,
    ) -> Result<MixedContacts, Error> {
        let settings = ContactSettings { radius, friction };
        self.mixed_contacts_with(nodes, faces, edges, settings, settings)
    }

    /// Select contacts using separate settings for node-face and edge-edge
    /// pairs. At a repeated boundary witness the larger radius wins, with
    /// ties going to the face. The winning pair supplies its own friction.
    pub fn mixed_contacts_with(
        &self,
        nodes: &[usize],
        faces: &[[usize; 3]],
        edges: &[[usize; 2]],
        face_settings: ContactSettings,
        edge_settings: ContactSettings,
    ) -> Result<MixedContacts, Error> {
        self.mixed_contacts_limited(
            nodes,
            faces,
            edges,
            face_settings,
            edge_settings,
            usize::MAX,
        )
    }

    pub(crate) fn mixed_contacts_limited(
        &self,
        nodes: &[usize],
        faces: &[[usize; 3]],
        edges: &[[usize; 2]],
        face_settings: ContactSettings,
        edge_settings: ContactSettings,
        limit: usize,
    ) -> Result<MixedContacts, Error> {
        let mut owned = Features::new();
        let find_faces = |budget, owned: &mut Features| {
            self.select_faces(
                nodes,
                faces,
                face_settings.radius,
                face_settings.friction,
                budget,
                Some(owned),
            )
        };
        let find_edges = |budget, ownership| {
            self.select_edges(
                edges,
                edge_settings.radius,
                edge_settings.friction,
                budget,
                ownership,
            )
        };
        // At identical witnesses the larger radius gives the deeper gap.
        // Let that family claim features first, without changing solver order.
        use super::edge_selection::Ownership;
        let (faces, edges) = if edge_settings.radius > face_settings.radius {
            let edges = find_edges(limit, Ownership::Claim(&mut owned))?;
            let faces = find_faces(limit - edges.len(), &mut owned)?;
            (faces, edges)
        } else {
            let faces = find_faces(limit, &mut owned)?;
            let edges = find_edges(limit - faces.len(), Ownership::Exclude(&owned))?;
            (faces, edges)
        };
        Ok(MixedContacts { faces, edges })
    }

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
        self.select_faces(nodes, faces, radius, friction, limit, None)
    }

    fn select_faces(
        &self,
        nodes: &[usize],
        faces: &[[usize; 3]],
        radius: f64,
        friction: f64,
        limit: usize,
        mut owned: Option<&mut Features>,
    ) -> Result<Vec<NodeFace>, Error> {
        // At most two reciprocal probes can select the same vertex pair.
        let candidate_limit = if owned.is_some() {
            limit.saturating_mul(2)
        } else {
            limit
        };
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
                    if owned
                        .as_ref()
                        .is_some_and(|set| set.contains(&feature_pair([node; 2], feature)))
                    {
                        continue;
                    }
                    let (first, count) = votes.entry(feature).or_insert((index, 0));
                    *count += 1;
                    if *count == incidence.required(node, feature) {
                        selected.push((order, *first, Some(feature)));
                    }
                } else {
                    selected.push((order, index, None));
                }
                if selected.len() > candidate_limit {
                    return Err(Error::InvalidProjection);
                }
            }
        }
        selected.sort_unstable();
        if let Some(owned) = &mut owned {
            selected.retain(|&(i, _, feature)| match feature {
                None => true,
                Some(edge) => owned.insert(feature_pair([nodes[i]; 2], edge)),
            });
            if selected.len() > limit {
                return Err(Error::InvalidProjection);
            }
        }
        Ok(selected
            .into_iter()
            .map(|(i, j, _)| NodeFace {
                node: nodes[i],
                face: faces[j],
                radius,
                friction,
            })
            .collect())
    }
}
