//! Sweep closed edge bounds and assign shared endpoints to one pair.
use super::selection::{feature_pair, Features};
use super::{EdgePair, Error, Mesh, Participants, Vec3};
use crate::geometry::Aabb;
use std::collections::{BTreeMap, BTreeSet};

type Edge = [usize; 2];

pub(super) enum Ownership<'a> {
    Independent,
    Exclude(&'a Features),
    Claim(&'a mut Features),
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
        self.select_edges(edges, radius, friction, limit, Ownership::Independent)
    }

    pub(super) fn select_edges(
        &self,
        edges: &[Edge],
        radius: f64,
        friction: f64,
        limit: usize,
        ownership: Ownership<'_>,
    ) -> Result<Vec<EdgePair>, Error> {
        if !radius.is_finite() || radius <= 0. || !friction.is_finite() || friction < 0. {
            return Err(Error::InvalidProjection);
        }
        let mut seen = BTreeSet::new();
        let mut neighbors = BTreeMap::<usize, Vec<usize>>::new();
        let mut bounds = Aabb::default();
        let mut boxes = Vec::with_capacity(edges.len());
        for &[i, j] in edges {
            let a = self.node(i).ok_or(Error::InvalidNode)?.position;
            let b = self.node(j).ok_or(Error::InvalidNode)?.position;
            if a == b || !(a - b).is_finite() || !seen.insert([i.min(j), i.max(j)]) {
                return Err(Error::InvalidProjection);
            }
            neighbors.entry(i).or_default().push(j);
            neighbors.entry(j).or_default().push(i);
            let mut bbox = Aabb::default();
            bbox.include(a);
            bbox.include(b);
            bounds = bounds.union(bbox);
            boxes.push(bbox);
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
        let pair = |[i, j]: Edge| EdgePair {
            first: edges[i],
            second: edges[j],
            radius,
            friction,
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
                let candidate = pair(indices);
                let Some(hit) = candidate.query(self, true)? else {
                    continue;
                };
                let Participants::Edges { weights, .. } = hit.participants else {
                    unreachable!()
                };
                // A vertex is a local minimum only when no other eligible
                // incident edge descends toward the opposite witness.
                let feature = |edge: Edge, other: Edge, w: f64, normal: Vec3| {
                    let [i, j] = if w == 0. {
                        edge
                    } else if w == 1. {
                        [edge[1], edge[0]]
                    } else {
                        return Some(edge);
                    };
                    let p = self.nodes[i].position;
                    let closer = neighbors[&i].iter().any(|&k| {
                        k != j
                            && !other.contains(&k)
                            && (self.nodes[k].position - p).dot(normal) < 0.
                    });
                    (!closer).then_some([i, i])
                };
                let (a, b) = (candidate.first, candidate.second);
                let n = hit.axes[0];
                if let (Some(x), Some(y)) =
                    (feature(a, b, weights[1], n), feature(b, a, -weights[3], -n))
                {
                    let key = feature_pair(x, y);
                    if matches!(&ownership, Ownership::Exclude(owned) if owned.contains(&key)) {
                        continue;
                    }
                    let owner = owners.entry(key).or_insert(indices);
                    *owner = indices.min(*owner);
                    if owners.len() > limit {
                        return Err(Error::InvalidProjection);
                    }
                }
            }
        }
        if let Ownership::Claim(owned) = ownership {
            // A face can only duplicate a segment contact at an endpoint.
            owned.extend(
                owners
                    .keys()
                    .filter(|pair| pair.iter().any(|[i, j]| i == j))
                    .copied(),
            );
        }
        let mut selected: Vec<_> = owners.into_values().collect();
        selected.sort_unstable();
        Ok(selected.into_iter().map(pair).collect())
    }
}
