//! Counts, proximities and node removal of ChPeridynamics and ChMatterPeri.
use super::*;

/// Which horizon decides a pair of nodes with different horizons
/// ([System::new_composite_with_horizons]).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum HorizonRule {
    /// The mean of the two horizons, for the bond and for the influence of a
    /// linear elastic bond: the order of the nodes does not matter. The
    /// boxes of the broadphase, of half size horizon/2, reach the same
    /// distance along an axis.
    #[default]
    Mean,
    /// ChMatterPeri::AddProximity before it compared with the mean horizon:
    /// the horizon of the node with the lower address, for which the index
    /// stands here, within the broadphase boxes. In that C++ the bonds
    /// depended on the allocation order.
    Compiled,
}

impl HorizonRule {
    /// The horizon (m) of the pair of nodes `a` and `b`.
    pub(super) fn reach(self, horizons: &[f64], a: usize, b: usize) -> f64 {
        match self {
            Self::Mean => 0.5 * horizons[a] + 0.5 * horizons[b],
            Self::Compiled => horizons[a.min(b)],
        }
    }
}

/// Sizes that ChPeridynamics reports.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Counts {
    /// GetNnodes().
    pub nodes: usize,
    /// GetNumCoordsPosLevel(): three per node that is not fixed.
    pub coordinates: usize,
    /// GetNumConstraints(): one per implicit bond that is not broken, the
    /// rows of the next step.
    pub constraints: usize,
    /// Bonds that are not broken. A liquid part keeps none.
    /// ChMatterPeri::GetNbonds also counts those that the last step broke.
    pub bonds: usize,
    /// GetNproximities(): see [System::proximities]. `None` when that search
    /// fails for too many pairs.
    pub proximities: Option<usize>,
}

/// A node that ChMatterPeri::RemoveNode took from its matter with its bonds
/// left behind; see [System::remove_node].
#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) struct Leak {
    pub(super) part: usize,
    pub(super) node: usize,
    /// ChNodePeri::F_peridyn (N) of the last step.
    pub(super) force: Vec3,
    /// The neighbor volumes in ChNodePeri::vol_accumulator (m³) after the
    /// last step.
    pub(super) volume: f64,
}

impl System {
    /// Counts of the current state.
    pub fn counts(&self) -> Counts {
        let bonds = self.bonds.iter().filter(|b| !b.broken);
        Counts {
            nodes: self.nodes.len(),
            coordinates: 3 * self.nodes.iter().filter(|n| !n.fixed).count(),
            constraints: bonds
                .clone()
                .filter(|b| self.matter_kind(b.material) == Some(MatterKind::Implicit))
                .count(),
            bonds: bonds.count(),
            proximities: self.proximities().ok().map(|pairs| pairs.len()),
        }
    }

    /// The pairs of nodes with a collision model in the last search whose
    /// boxes overlap, in increasing order. The box of a node has the half
    /// size max(collision radius, horizon/2), as
    /// ChMatterPeri::ComputeCollisionStateChanges sets it. The C++ counts
    /// the pairs of its broadphase, whose boxes are a few centimeters
    /// larger, and ReportAllProximities is empty. On Wasm more than
    /// 1,000,000 pairs within the sphere around the largest box are
    /// rejected.
    pub fn proximities(&self) -> Result<Vec<(usize, usize)>, Error> {
        let (first, liquid) = (self.first_parts(), self.liquid_nodes());
        let ids: Vec<usize> = (0..self.nodes.len())
            .filter(|&i| self.colliding[i])
            .collect();
        if ids.is_empty() {
            return Ok(Vec::new());
        }
        let half: Vec<f64> = ids
            .iter()
            .map(|&i| {
                let node = self.attributes_in(i, first[i], liquid[i]);
                node.collision_radius.max(0.5 * node.horizon)
            })
            .collect();
        let positions: Vec<Vec3> = ids.iter().map(|&i| self.nodes[i].position).collect();
        // The diagonal of the largest pair of boxes, with a margin for the
        // rounding of the product.
        let reach = 2. * half.iter().copied().fold(0., f64::max) * 1.7320508075688774;
        let mut grid = NeighborGrid::default();
        let pairs = grid
            .search(&positions, reach * (1. + 1e-12), true, PAIR_LIMIT)
            .ok_or(Error::NumericalFailure)?;
        Ok(pairs
            .iter()
            .filter(|&&(i, j)| {
                let d = positions[j] - positions[i];
                let sum = half[i] + half[j];
                [d.x, d.y, d.z].iter().all(|x| x.abs() <= sum)
            })
            .map(|&(i, j)| (ids[i], ids[j]))
            .collect())
    }

    /// Whether some bonds are constraints of an implicit step
    /// ([System::new_implicit], [Matter::Implicit]).
    pub fn is_implicit(&self) -> bool {
        self.implicit.is_some()
    }

    /// The contact surface of each part ([System::set_surfaces]), empty when
    /// every node has the material of [System::set_contact]
    /// (ChMatterPeri::GetContactMaterial).
    pub fn surfaces(&self) -> &[ContactMaterialNsc] {
        self.surfaces.as_ref().map_or(&[], |s| &s.materials)
    }

    /// ChMatterPeri::RemoveNode: take node `i` out of part `part` of a
    /// composite system. The node stays in the container with its state, its
    /// mass and its other parts; its bonds in this part vanish from
    /// [System::bonds], which renumbers the later ones, and from
    /// [System::damage]. A node of no part has no collision model.
    ///
    /// The compiled RemoveNode leaves the bonds of the node
    /// (ChMatterPeridynamics.h:225), and as the matter no longer resets the
    /// node, its force and its neighbor volume add up from step to step.
    /// `compiled_quirks` reproduces this for a node that no other part
    /// holds. It is rejected for a linear elastic or liquid part, where the
    /// second step after it dereferences a null pointer in C++. Before the
    /// first step it is rejected too: the C++ adds to a volume that the
    /// ChNodePeri constructor leaves uninitialized (ChNodePeri.cpp:27).
    ///
    /// Rejected, with the system unchanged, for an unknown part, a node that
    /// the part does not hold, or forces that are not finite without it.
    pub fn remove_node(
        &mut self,
        part: usize,
        i: usize,
        compiled_quirks: bool,
    ) -> Result<(), Error> {
        let kind = self.matter_kind(part);
        let held = self.parts().iter().filter(|p| p.nodes.contains(&i)).count();
        let place = self
            .parts()
            .get(part)
            .and_then(|p| p.nodes.iter().position(|&n| n == i))
            .ok_or(Error::InvalidInput)?;
        let crash = matches!(kind, Some(MatterKind::Linear | MatterKind::Liquid));
        if compiled_quirks && (crash || held > 1 || self.time == 0.) {
            return Err(Error::InvalidInput);
        }
        if compiled_quirks {
            let volume = self.neighbor_volume(part, i, &self.fresh_fractures);
            self.take_member(part, place);
            self.leaks.push(Leak {
                part,
                node: i,
                force: self.applied[i],
                volume,
            });
            return match forces::evaluate(self) {
                Ok(response) => {
                    self.response = response;
                    Ok(())
                }
                Err(error) => {
                    self.leaks.pop();
                    self.put_member(part, place, i);
                    Err(error)
                }
            };
        }
        // The bonds change in place: a copy of the largest network does not
        // fit in Wasm memory. `gone` holds what an error puts back.
        self.take_member(part, place);
        let mut gone = Vec::new();
        let mut k = 0;
        self.bonds.retain(|bond| {
            let keep = bond.material != part || (bond.a != i && bond.b != i);
            if !keep {
                gone.push((k, *bond));
            }
            k += 1;
            keep
        });
        let response = match forces::evaluate(self) {
            Ok(response) => response,
            Err(error) => {
                self.put_bonds(&gone);
                self.put_member(part, place, i);
                return Err(error);
            }
        };
        self.response = response;
        for (_, bond) in &gone {
            if bond.fractured {
                self.damage.fractured -= 1;
            } else {
                self.damage.intact -= 1;
            }
            self.damage.broken -= usize::from(bond.broken);
        }
        for fresh in [&mut self.fresh_breaks, &mut self.fresh_fractures] {
            fresh.retain_mut(|k| {
                let before = gone.partition_point(|(g, _)| g < k);
                let keep = gone.get(before).is_none_or(|(g, _)| g != k);
                *k -= before;
                keep
            });
        }
        let first = self.first_parts();
        self.colliding[i] &= first[i].is_some();
        if let Some(surfaces) = &mut self.surfaces {
            surfaces.first = first;
        }
        Ok(())
    }

    fn take_member(&mut self, part: usize, place: usize) {
        if let Law::Composite(parts, _) = &mut self.law {
            parts[part].nodes.remove(place);
        }
    }

    fn put_member(&mut self, part: usize, place: usize, node: usize) {
        if let Law::Composite(parts, _) = &mut self.law {
            parts[part].nodes.insert(place, node);
        }
    }

    /// Put bonds back at their former indices, which increase.
    fn put_bonds(&mut self, gone: &[(usize, Bond)]) {
        let mut from = self.bonds.len();
        self.bonds.extend(gone.iter().map(|(_, bond)| *bond));
        let mut to = self.bonds.len();
        for &(k, bond) in gone.iter().rev() {
            while to > k + 1 {
                to -= 1;
                from -= 1;
                self.bonds[to] = self.bonds[from];
            }
            to -= 1;
            self.bonds[to] = bond;
        }
    }

    /// The volumes of the neighbors of node `i` in `part` over the bonds
    /// that are intact or in `also`, a list in increasing order.
    fn neighbor_volume(&self, part: usize, i: usize, also: &[usize]) -> f64 {
        let ends = |(k, b): (usize, &Bond)| {
            let other = if b.a == i {
                b.b
            } else if b.b == i {
                b.a
            } else {
                return None;
            };
            let intact = !b.fractured || also.binary_search(&k).is_ok();
            (b.material == part && intact).then(|| self.nodes[other].volume)
        };
        self.bonds.iter().enumerate().filter_map(ends).sum()
    }

    /// The accumulators that nothing resets after the step that applies the
    /// current response.
    pub(super) fn grown_leaks(&self) -> Vec<Leak> {
        let grow = |leak: &Leak| Leak {
            force: self.response.forces[leak.node],
            volume: leak.volume + self.neighbor_volume(leak.part, leak.node, &[]),
            ..*leak
        };
        self.leaks.iter().map(grow).collect()
    }
}
