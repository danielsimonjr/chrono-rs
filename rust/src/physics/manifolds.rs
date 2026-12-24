use super::{Body, Hit};
use crate::broadphase::{MeshTree, Sweep};
use std::collections::BTreeMap;

/// A dispatcher slot at the current pose. Indices address the hit slice
/// returned by the same call to [super::System::contact_manifolds].
/// Several slots can refer to one compound pair. Slots can be empty.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ContactManifold {
    pub a: usize,
    pub b: usize,
    pub indices: Vec<usize>,
}

impl ContactManifold {
    /// Return a witness in this manifold's model order.
    pub fn witness(&self, hits: &[Hit], point: usize) -> Option<Hit> {
        let mut hit = *hits.get(*self.indices.get(point)?)?;
        if hit.a != self.a {
            hit = flipped(hit);
        }
        (self.a == hit.a && self.b == hit.b).then_some(hit)
    }
}

pub(super) fn flipped(mut hit: Hit) -> Hit {
    std::mem::swap(&mut hit.a, &mut hit.b);
    let c = &mut hit.contact;
    std::mem::swap(&mut c.point_a, &mut c.point_b);
    c.normal = -c.normal;
    hit
}

// The solver sorts by resistance after dispatch and drops nonpenetrating
// SMC contacts. Map the original child slots to the final witness indices.
pub(super) fn collect(
    sweep: &Sweep,
    bodies: &[Body],
    hits: &[Hit],
    children: &[u64],
    smc: bool,
    sort_resistance: bool,
) -> Vec<ContactManifold> {
    let mut slots = Vec::new();
    let mut lookup = BTreeMap::new();
    let compound = |i: usize| bodies[i].mesh.as_ref().is_some_and(|m| m.faces().len() > 1);
    let mut slot = |a: usize, b: usize, child: u64, slots: &mut Vec<ContactManifold>| {
        let p = MeshTree::pair_key(bodies, a, b);
        *lookup.entry((p, child)).or_insert_with(|| {
            let swap = if compound(a) != compound(b) {
                compound(b)
            } else {
                sweep.proxy_precedes(b, a)
            };
            let (a, b) = if swap { (b, a) } else { (a, b) };
            slots.push(ContactManifold {
                a,
                b,
                indices: Vec::new(),
            });
            slots.len() - 1
        })
    };
    sweep.visit_slots(bodies, |a, b, id| {
        slot(a, b, id, &mut slots);
    });
    let mut order: Vec<_> = hits
        .iter()
        .enumerate()
        .filter(|(_, h)| !smc || h.contact.depth < 0.)
        .collect();
    if sort_resistance {
        order.sort_by_key(|(_, h)| super::contact::resisted(bodies, h));
    }
    for (i, (original, h)) in order.into_iter().enumerate() {
        let k = slot(
            h.a,
            h.b,
            children.get(original).copied().unwrap_or(0),
            &mut slots,
        );
        slots[k].indices.push(i);
    }
    slots
}
