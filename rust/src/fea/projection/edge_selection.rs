//! Sweep closed edge bounds and assign shared endpoints to one pair.
use super::selection::{feature_pair, Features};
use super::{
    ContactSettings, EdgePair, Error, Mesh, NodeFace, Participants, SweptEdgeContact, Vec3,
};
use crate::geometry::Aabb;
use std::collections::{BTreeMap, BTreeSet};

type Edge = [usize; 2];

/// Selected pairs with per-segment sweep radii in input order.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct SweptMixedContacts {
    pub faces: Vec<NodeFace>,
    pub edges: Vec<SweptEdgeContact>,
}

#[derive(Clone, Copy)]
pub(super) enum Radii<'a> {
    Combined(f64),
    Individual(&'a [f64]),
}

impl Radii<'_> {
    fn validate(self, count: usize) -> Result<(), Error> {
        match self {
            Self::Combined(r) if r.is_finite() && r > 0. => Ok(()),
            Self::Individual(rs) if rs.len() == count => {
                let mut largest: f64 = 0.;
                for &r in rs {
                    if r < 0. || !(largest + r).is_finite() {
                        return Err(Error::InvalidProjection);
                    }
                    largest = largest.max(r);
                }
                Ok(())
            }
            _ => Err(Error::InvalidProjection),
        }
    }

    fn sum(self, [i, j]: Edge) -> f64 {
        match self {
            Self::Combined(r) => r,
            Self::Individual(rs) => rs[i] + rs[j],
        }
    }

    fn extent(self, i: usize) -> f64 {
        match self {
            Self::Combined(_) => 0.,
            Self::Individual(rs) => rs[i],
        }
    }
}

type Owners = BTreeMap<[Edge; 2], Edge>;

fn ordered(owners: Owners) -> Vec<Edge> {
    let mut selected: Vec<_> = owners.into_values().collect();
    selected.sort_unstable();
    selected
}

fn swept_pairs(
    edges: &[Edge],
    radii: &[f64],
    friction: f64,
    indices: Vec<Edge>,
) -> Vec<SweptEdgeContact> {
    indices
        .into_iter()
        .map(|[i, j]| SweptEdgeContact {
            first: edges[i],
            second: edges[j],
            radii: [radii[i], radii[j]],
            friction,
            restitution: 0.,
            bounce_threshold: 0.1,
        })
        .collect()
}

fn incident(a: Edge, b: Edge) -> bool {
    a.contains(&b[0]) || a.contains(&b[1])
}

impl Mesh {
    /// Find contacts within a list of unique, undirected edges. Pairs
    /// follow input order (i < j). Adjacent edges and immobile contacts
    /// are skipped. Recompute before each projected step.
    pub fn edge_contacts(
        &self,
        edges: &[Edge],
        radius: f64,
        friction: f64,
    ) -> Result<Vec<EdgePair>, Error> {
        self.edge_contacts_limited(edges, radius, friction, usize::MAX)
    }

    pub(crate) fn edge_contacts_limited(
        &self,
        edges: &[Edge],
        radius: f64,
        friction: f64,
        limit: usize,
    ) -> Result<Vec<EdgePair>, Error> {
        let owners = self.sweep_edges(edges, Radii::Combined(radius), friction, limit)?;
        Ok(ordered(owners)
            .into_iter()
            .map(|[i, j]| EdgePair {
                first: edges[i],
                second: edges[j],
                radius,
                friction,
            })
            .collect())
    }

    /// Query edges with one nonnegative sweep radius per segment.
    /// Pairs of zero-radius segments are skipped. Returned contacts have
    /// zero restitution and may be passed to [Self::step_projected_swept_edges].
    pub fn swept_edge_contacts(
        &self,
        edges: &[Edge],
        radii: &[f64],
        friction: f64,
    ) -> Result<Vec<SweptEdgeContact>, Error> {
        self.swept_edge_contacts_limited(edges, radii, friction, usize::MAX)
    }

    pub(crate) fn swept_edge_contacts_limited(
        &self,
        edges: &[Edge],
        radii: &[f64],
        friction: f64,
        limit: usize,
    ) -> Result<Vec<SweptEdgeContact>, Error> {
        let owners = self.sweep_edges(edges, Radii::Individual(radii), friction, limit)?;
        Ok(swept_pairs(edges, radii, friction, ordered(owners)))
    }

    /// Select node-face and edge contacts with a separate radius per edge.
    /// At repeated boundary features the deepest contact owns the reaction.
    /// Faces win ties, followed by the earliest edge pair in input order.
    pub fn swept_mixed_contacts(
        &self,
        nodes: &[usize],
        faces: &[[usize; 3]],
        edges: &[Edge],
        radii: &[f64],
        face_settings: ContactSettings,
        edge_friction: f64,
    ) -> Result<SweptMixedContacts, Error> {
        self.swept_mixed_contacts_limited(
            nodes,
            faces,
            edges,
            radii,
            face_settings,
            edge_friction,
            usize::MAX,
        )
    }

    #[allow(clippy::too_many_arguments)]
    pub(crate) fn swept_mixed_contacts_limited(
        &self,
        nodes: &[usize],
        faces: &[[usize; 3]],
        edges: &[Edge],
        radii: &[f64],
        face_settings: ContactSettings,
        edge_friction: f64,
        limit: usize,
    ) -> Result<SweptMixedContacts, Error> {
        let (faces, indices) = self.select_mixed(
            nodes,
            faces,
            edges,
            Radii::Individual(radii),
            face_settings,
            edge_friction,
            limit,
        )?;
        Ok(SweptMixedContacts {
            faces,
            edges: swept_pairs(edges, radii, edge_friction, indices),
        })
    }

    #[allow(clippy::too_many_arguments)]
    pub(super) fn select_mixed(
        &self,
        nodes: &[usize],
        faces: &[[usize; 3]],
        edges: &[Edge],
        radii: Radii<'_>,
        settings: ContactSettings,
        friction: f64,
        limit: usize,
    ) -> Result<(Vec<NodeFace>, Vec<Edge>), Error> {
        let mut owners = self.sweep_edges(edges, radii, friction, limit)?;
        // Only vertex contacts can occur in both families. Claim deeper
        // edge contacts first, then let faces displace shallower edge pairs.
        let mut owned = Features::new();
        for (&key, &pair) in &owners {
            if radii.sum(pair) > settings.radius && key.iter().any(|[i, j]| i == j) {
                owned.insert(key);
            }
        }
        let faces = self.select_faces(
            nodes,
            faces,
            settings.radius,
            settings.friction,
            limit,
            Some(&mut owned),
        )?;
        owners.retain(|key, pair| radii.sum(*pair) > settings.radius || !owned.contains(key));
        if owners.len() > limit - faces.len() {
            return Err(Error::InvalidProjection);
        }
        Ok((faces, ordered(owners)))
    }

    fn sweep_edges(
        &self,
        edges: &[Edge],
        radii: Radii<'_>,
        friction: f64,
        limit: usize,
    ) -> Result<Owners, Error> {
        radii.validate(edges.len())?;
        if !friction.is_finite() || friction < 0. {
            return Err(Error::InvalidProjection);
        }
        let mut seen = BTreeSet::new();
        let mut neighbors = BTreeMap::<usize, Vec<(usize, usize)>>::new();
        let mut bounds = Aabb::default();
        let mut boxes = Vec::with_capacity(edges.len());
        for (index, &[i, j]) in edges.iter().enumerate() {
            let a = self.node(i).ok_or(Error::InvalidNode)?.position;
            let b = self.node(j).ok_or(Error::InvalidNode)?.position;
            if a == b || !(a - b).is_finite() || !seen.insert([i.min(j), i.max(j)]) {
                return Err(Error::InvalidProjection);
            }
            neighbors.entry(i).or_default().push((j, index));
            neighbors.entry(j).or_default().push((i, index));
            let mut bbox = Aabb::default();
            bbox.include(a);
            bbox.include(b);
            bounds = bounds.union(bbox);
            // Computing (gap - r2) and (r1 + r2) rounds independently.
            // Allow for both operations in the broad phase only. The exact
            // contact query below still uses the unmodified sum.
            let r = radii.extent(index).next_up().next_up();
            boxes.push(bbox.inflate(Vec3::new(r, r, r)));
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
        let mut order: Vec<_> = (0..edges.len()).collect();
        order.sort_unstable_by(|&i, &j| axis(boxes[i].min).total_cmp(&axis(boxes[j].min)));
        let radius = match radii {
            Radii::Combined(r) => r.next_up().next_up(),
            Radii::Individual(_) => 0.,
        };
        let mut owners = BTreeMap::new();
        for (pos, &left) in order.iter().enumerate() {
            let expanded = boxes[left].inflate(Vec3::new(radius, radius, radius));
            for &right in &order[pos + 1..] {
                let b = boxes[right];
                if axis(b.min) > axis(expanded.max) {
                    break;
                }
                // Aabb::overlaps uses half-open intervals. Keep exact tangencies here.
                if b.min.x > expanded.max.x
                    || b.min.y > expanded.max.y
                    || b.min.z > expanded.max.z
                    || b.max.x < expanded.min.x
                    || b.max.y < expanded.min.y
                    || b.max.z < expanded.min.z
                    || incident(edges[left], edges[right])
                {
                    continue;
                }
                let indices = [left.min(right), left.max(right)];
                let [i, j] = indices;
                let radius = radii.sum(indices);
                if radius == 0. {
                    continue;
                }
                let candidate = EdgePair {
                    first: edges[i],
                    second: edges[j],
                    radius,
                    friction,
                };
                let Some(hit) = candidate.query(self, true)? else {
                    continue;
                };
                let Participants::Edges { weights, .. } = hit.participants else {
                    unreachable!()
                };
                // A vertex is a local minimum only when no other eligible
                // incident edge descends toward the opposite witness.
                let feature = |index: usize, other: Edge, w: f64, normal: Vec3| {
                    let edge = edges[index];
                    let [i, j] = if w == 0. {
                        edge
                    } else if w == 1. {
                        [edge[1], edge[0]]
                    } else {
                        return Some(edge);
                    };
                    let p = self.nodes[i].position;
                    let closer = neighbors[&i].iter().any(|&(k, neighbor)| {
                        k != j
                            && radii.extent(neighbor) >= radii.extent(index)
                            && !other.contains(&k)
                            && (self.nodes[k].position - p).dot(normal) < 0.
                    });
                    (!closer).then_some([i, i])
                };
                let (a, b) = (candidate.first, candidate.second);
                let n = hit.axes[0];
                if let (Some(x), Some(y)) =
                    (feature(i, b, weights[1], n), feature(j, a, -weights[3], -n))
                {
                    let key = feature_pair(x, y);
                    let owner = owners.entry(key).or_insert(indices);
                    let previous = radii.sum(*owner);
                    if radius > previous || (radius == previous && indices < *owner) {
                        *owner = indices;
                    }
                    if owners.len() > limit {
                        return Err(Error::InvalidProjection);
                    }
                }
            }
        }
        Ok(owners)
    }
}
