//! Cross-surface contact candidates on two disjoint sets of mesh nodes.
use super::{
    selection::Features, EdgePair, Error, Mesh, Participants, SweptEdgeContact, SweptMixedContacts,
    Vec3,
};
use crate::geometry::Aabb;
use std::collections::{BTreeMap, BTreeSet};

struct Ridge {
    endpoints: [usize; 2],
    corners: Vec<usize>,
    bounds: Aabb,
}

impl Ridge {
    // A closest point in the edge interior is exposed only if every
    // adjacent triangle recedes from the other surface. Flat seams fail.
    fn exposed(&self, mesh: &Mesh, away: Vec3) -> bool {
        let p = mesh.nodes[self.endpoints[0]].position;
        self.corners
            .iter()
            .all(|&id| (mesh.nodes[id].position - p).dot(away) > 0.)
    }
}

struct Surface {
    ids: BTreeSet<usize>,
    probes: Vec<usize>,
    edges: Vec<Ridge>,
}

impl Surface {
    fn new(mesh: &Mesh, faces: &[[usize; 3]], radius: f64) -> Result<Self, Error> {
        let mut ids = BTreeSet::new();
        let mut probes = Vec::new();
        let mut edges = Vec::<Ridge>::new();
        let mut indices = BTreeMap::new();
        let pad = radius.next_up().next_up();
        for face in faces {
            for k in 0..3 {
                let i = face[k];
                let j = face[(k + 1) % 3];
                let a = mesh.node(i).ok_or(Error::InvalidNode)?;
                let b = mesh.node(j).ok_or(Error::InvalidNode)?;
                if ids.insert(i) && !a.fixed {
                    probes.push(i);
                }
                let index = *indices.entry([i.min(j), i.max(j)]).or_insert_with(|| {
                    let mut bounds = Aabb::default();
                    bounds.include(a.position);
                    bounds.include(b.position);
                    edges.push(Ridge {
                        endpoints: [i, j],
                        corners: Vec::new(),
                        bounds: bounds.inflate(Vec3::new(pad, pad, pad)),
                    });
                    edges.len() - 1
                });
                edges[index].corners.push(face[(k + 2) % 3]);
            }
        }
        Ok(Self { ids, probes, edges })
    }
}

impl Mesh {
    /// Find node-face and interior edge crossings between disjoint triangle
    /// surfaces in this mesh. Only free vertices probe the opposite surface.
    /// Fixed vertices can support faces and edges. No within-surface pairs
    /// are generated. Results follow first occurrence in the triangle lists.
    pub fn surface_pair_contacts(
        &self,
        first: &[[usize; 3]],
        second: &[[usize; 3]],
        radii: [f64; 2],
        friction: f64,
    ) -> Result<SweptMixedContacts, Error> {
        self.surface_pair_contacts_limited(first, second, radii, friction, usize::MAX)
    }

    pub(crate) fn surface_pair_contacts_limited(
        &self,
        first: &[[usize; 3]],
        second: &[[usize; 3]],
        radii: [f64; 2],
        friction: f64,
        limit: usize,
    ) -> Result<SweptMixedContacts, Error> {
        let radius = radii[0] + radii[1];
        if radii.iter().any(|&r| r < 0.)
            || !radius.is_finite()
            || radius <= 0.
            || !friction.is_finite()
            || friction < 0.
        {
            return Err(Error::InvalidProjection);
        }
        let a = Surface::new(self, first, radii[0])?;
        let b = Surface::new(self, second, radii[1])?;
        if !a.ids.is_disjoint(&b.ids) {
            return Err(Error::InvalidProjection);
        }
        // Each pass also validates the opposite triangles, even without probes.
        let mut owned = Features::new();
        let mut faces =
            self.select_faces(&a.probes, second, radius, friction, limit, Some(&mut owned))?;
        faces.extend(self.select_faces(
            &b.probes,
            first,
            radius,
            friction,
            limit - faces.len(),
            Some(&mut owned),
        )?);
        let edges =
            self.crossing_edges([&a.edges, &b.edges], radii, friction, limit - faces.len())?;
        Ok(SweptMixedContacts { faces, edges })
    }

    fn crossing_edges(
        &self,
        sides: [&[Ridge]; 2],
        radii: [f64; 2],
        friction: f64,
        limit: usize,
    ) -> Result<Vec<SweptEdgeContact>, Error> {
        // Start events precede end events at tangency. Each start visits
        // only the opposite active set, never pairs in the same surface.
        let mut events = Vec::new();
        for (side, edges) in sides.iter().enumerate() {
            for (index, edge) in edges.iter().enumerate() {
                events.push((edge.bounds.min.x, false, side, index));
                events.push((edge.bounds.max.x, true, side, index));
            }
        }
        events.sort_unstable_by(|a, b| a.0.partial_cmp(&b.0).unwrap().then(a.1.cmp(&b.1)));
        let mut active = [BTreeSet::new(), BTreeSet::new()];
        let mut hits = Vec::new();
        for (_, end, side, index) in events {
            if end {
                active[side].remove(&index);
                continue;
            }
            active[side].insert(index);
            for &other in &active[1 - side] {
                let (i, j) = if side == 0 {
                    (index, other)
                } else {
                    (other, index)
                };
                let (a, b) = (&sides[0][i], &sides[1][j]);
                let (x, y) = (a.bounds, b.bounds);
                if x.max.y < y.min.y || y.max.y < x.min.y || x.max.z < y.min.z || y.max.z < x.min.z
                {
                    continue;
                }
                let pair = EdgePair {
                    first: a.endpoints,
                    second: b.endpoints,
                    radius: radii[0] + radii[1],
                    friction,
                };
                let Some(hit) = pair.query_with_radii(self, true, radii)? else {
                    continue;
                };
                let Participants::Edges { weights, .. } = hit.participants else {
                    unreachable!()
                };
                // Endpoints belong to the vertex/face passes.
                if weights.contains(&0.)
                    || !a.exposed(self, hit.axes[0])
                    || !b.exposed(self, -hit.axes[0])
                {
                    continue;
                }
                if hits.len() == limit {
                    return Err(Error::InvalidProjection);
                }
                hits.push((i, j));
            }
        }
        hits.sort_unstable();
        Ok(hits
            .into_iter()
            .map(|(i, j)| SweptEdgeContact {
                first: sides[0][i].endpoints,
                second: sides[1][j].endpoints,
                radii,
                friction,
                restitution: 0.,
                bounce_threshold: 0.1,
            })
            .collect())
    }
}
