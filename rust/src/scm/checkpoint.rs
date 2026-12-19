//! SCM section of a rigid system checkpoint. Save persistent soil history
//! in grid order. The next contact evaluation rebuilds stress and hit data.

use super::{Cell, Grid, Material, Mesh, MAX_NODES};
use crate::{
    archive::{Reader, Writer},
    soil::{Node, Soil},
};

// Preserve signed zero in the persistent state, including the original level.
fn changed(cell: &Cell, initial: f64) -> bool {
    cell.level.to_bits() != initial.to_bits()
        || cell.history.plastic_sinkage.to_bits() != 0
        || cell.history.yield_pressure.to_bits() != 0
        || cell.history.shear_displacement.to_bits() != 0
}

// The archive checks each float for finiteness. The Bekker correction can
// give negative plastic sinkage, but yield pressure and slip stay nonnegative.
fn valid(cell: &Cell, initial: f64) -> bool {
    cell.level <= initial
        && cell.history.yield_pressure >= 0.
        && cell.history.shear_displacement >= 0.
}

fn read_mesh(r: &mut Reader<'_>) -> Option<Mesh> {
    let margin = r.f64()?;
    let count = r.count(3 * 8)?;
    if !(3..=MAX_NODES).contains(&count) {
        return None;
    }
    let mut vertices = Vec::new();
    vertices.try_reserve_exact(count).ok()?;
    for _ in 0..count {
        vertices.push(r.vec3()?);
    }
    let count = r.count(3 * 4)?;
    if !(1..=MAX_NODES).contains(&count) {
        return None;
    }
    let mut triangles = Vec::new();
    triangles.try_reserve_exact(count).ok()?;
    for _ in 0..count {
        triangles.push([r.usize()?, r.usize()?, r.usize()?]);
    }
    Mesh::new(vertices, triangles, margin)
}

impl Grid {
    fn write_parameters(&self, w: &mut Writer) -> Option<()> {
        w.vec3(self.origin)?;
        w.usize(self.columns)?;
        w.usize(self.rows)?;
        w.f64(self.spacing)?;
        w.f64(self.soil.k_phi)?;
        w.f64(self.soil.k_c)?;
        w.f64(self.soil.n)?;
        w.f64(self.soil.cohesion)?;
        w.f64(self.soil.friction_deg)?;
        w.f64(self.soil.janosi)?;
        w.f64(self.soil.elastic)?;
        w.f64(self.soil.damping)
    }

    pub(crate) fn write(&self, w: &mut Writer) -> Option<()> {
        if !(1..=MAX_NODES).contains(&self.colliders.len())
            || self.state.cells.len() != self.columns.checked_mul(self.rows)?
        {
            return None;
        }
        self.write_parameters(w)?;
        w.usize(self.colliders.len())?;
        for (&id, collider) in &self.colliders {
            w.usize(id)?;
            w.bool(collider.material.is_some())?;
            if let Some(m) = &collider.material {
                w.f64(m.cohesion)?;
                w.f64(m.friction_deg)?;
                w.f64(m.janosi)?;
                w.f64(m.area_ratio)?;
            }
            w.bool(collider.mesh.is_some())?;
            if let Some(mesh) = &collider.mesh {
                w.f64(mesh.margin())?;
                w.usize(mesh.vertices().len())?;
                for &vertex in mesh.vertices() {
                    w.vec3(vertex)?;
                }
                w.usize(mesh.triangles().len())?;
                for &[a, b, c] in mesh.triangles() {
                    w.usize(a)?;
                    w.usize(b)?;
                    w.usize(c)?;
                }
            }
        }
        let records = self
            .state
            .cells
            .iter()
            .enumerate()
            .filter(|(_, cell)| changed(cell, self.origin.z));
        w.usize(records.clone().count())?;
        for (index, cell) in records {
            if !valid(cell, self.origin.z) {
                return None;
            }
            w.usize(index)?;
            w.f64(cell.level)?;
            w.f64(cell.history.plastic_sinkage)?;
            w.f64(cell.history.yield_pressure)?;
            w.f64(cell.history.shear_displacement)?;
        }
        Some(())
    }

    pub(crate) fn read(r: &mut Reader<'_>) -> Option<Self> {
        let origin = r.vec3()?;
        let columns = r.usize()?;
        let rows = r.usize()?;
        let spacing = r.f64()?;
        let soil = Soil {
            k_phi: r.f64()?,
            k_c: r.f64()?,
            n: r.f64()?,
            cohesion: r.f64()?,
            friction_deg: r.f64()?,
            janosi: r.f64()?,
            elastic: r.f64()?,
            damping: r.f64()?,
        };
        // The smallest collider stores its body ID and two presence flags.
        let count = r.count(4 + 2)?;
        if !(1..=MAX_NODES).contains(&count) {
            return None;
        }
        let mut grid = Self::new(origin, columns, rows, spacing, soil)?;
        let mut previous = None;
        for _ in 0..count {
            let id = r.usize()?;
            if previous.is_some_and(|prev| id <= prev) {
                return None;
            }
            previous = Some(id);
            let material = if r.bool()? {
                Some(Material {
                    cohesion: r.f64()?,
                    friction_deg: r.f64()?,
                    janosi: r.f64()?,
                    area_ratio: r.f64()?,
                })
            } else {
                None
            };
            let mesh = if r.bool()? { Some(read_mesh(r)?) } else { None };
            grid.add_body(id, mesh, material)?;
        }
        let count = r.count(4 + 4 * 8)?;
        if count > grid.state.cells.len() {
            return None;
        }
        let mut previous = None;
        for _ in 0..count {
            let index = r.usize()?;
            if previous.is_some_and(|prev| index <= prev) {
                return None;
            }
            previous = Some(index);
            let cell = grid.state.cells.get_mut(index)?;
            cell.level = r.f64()?;
            cell.history = Node {
                plastic_sinkage: r.f64()?,
                yield_pressure: r.f64()?,
                shear_displacement: r.f64()?,
            };
            if !valid(cell, origin.z) || !changed(cell, origin.z) {
                return None;
            }
        }
        Some(grid)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{math::Vec3, soil::Stress};

    fn grid() -> Grid {
        Grid::new(Vec3::new(1., -2., 3.), 4, 3, 0.125, Soil::default()).unwrap()
    }

    fn save(grid: &Grid) -> Option<Vec<u8>> {
        let mut w = Writer::new(*b"GRID");
        grid.write(&mut w)?;
        Some(w.finish())
    }

    fn load(bytes: &[u8]) -> Option<Grid> {
        let mut r = Reader::new(bytes, *b"GRID")?;
        let grid = Grid::read(&mut r)?;
        r.done().then_some(grid)
    }

    #[test]
    fn sparse_round_trip_preserves_mesh_and_history_but_drops_diagnostics() {
        let mut g = grid();
        assert!(save(&g).is_none());
        let mesh = Mesh::new(vec![Vec3::ZERO, Vec3::X, Vec3::Y], vec![[2, 0, 1]], 0.01).unwrap();
        let material = Material {
            cohesion: 2.,
            friction_deg: 32.,
            janosi: 0.02,
            area_ratio: 0.75,
        };
        g.add_body(9, Some(mesh), Some(material)).unwrap();
        g.add_body(1, None, None).unwrap();
        let clean = save(&g).unwrap();
        g.state.cells[0].stress.pressure = 99.;
        g.state.cells[0].body = Some(9);
        assert_eq!(save(&g).unwrap(), clean);

        g.state.cells[2].level = 2.9;
        g.state.cells[2].history = Node {
            plastic_sinkage: -0.02,
            yield_pressure: 123.,
            shear_displacement: 0.12,
        };
        g.state.cells[11].history.plastic_sinkage = -0.;
        let bytes = save(&g).unwrap();
        assert_eq!(bytes.len(), clean.len() + 2 * (4 + 4 * 8));
        let restored = load(&bytes).unwrap();
        assert_eq!(restored.state.cells[0].stress, Stress::default());
        assert_eq!(restored.state.cells[0].body, None);
        assert_eq!(restored.state.cells[2].level, 2.9);
        assert_eq!(restored.state.cells[2].history, g.state.cells[2].history);
        assert_eq!(save(&restored).unwrap(), bytes);
    }

    // Build malformed records with valid envelopes so validation reaches the
    // grid reader instead of stopping at the archive checksum.
    fn fixture(ids: &[usize], records: &[(usize, [f64; 4])]) -> Option<Grid> {
        let mut w = Writer::new(*b"GRID");
        grid().write_parameters(&mut w)?;
        w.usize(ids.len())?;
        for &id in ids {
            w.usize(id)?;
            w.bool(false)?;
            w.bool(false)?;
        }
        w.usize(records.len())?;
        for &(index, fields) in records {
            w.usize(index)?;
            for value in fields {
                w.f64(value)?;
            }
        }
        load(&w.finish())
    }

    #[test]
    fn reject_unordered_out_of_bounds_and_invalid_records() {
        let values = [2.9, -1., 2., 3.];
        assert!(fixture(&[1, 2], &[(0, values), (11, values)]).is_some());
        for ids in [&[][..], &[2, 2], &[2, 1]] {
            assert!(fixture(ids, &[]).is_none());
        }
        for index in [0, 1, 12] {
            assert!(fixture(&[1], &[(1, values), (index, values)]).is_none());
        }
        for fields in [
            [3., 0., 0., 0.],
            [3.1, 0., 0., 0.],
            [2., 0., -1., 0.],
            [2., 0., 0., -1.],
        ] {
            assert!(fixture(&[1], &[(0, fields)]).is_none());
        }
    }
}
