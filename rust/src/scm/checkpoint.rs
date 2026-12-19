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
        // A flat grid always starts with a positive collider count. A zero
        // introduces a single dense map, followed by the usual count. Save
        // world levels directly to avoid rounding through origin-relative Z.
        if let Some(levels) = &self.initial {
            if levels.len() != self.state.cells.len() {
                return None;
            }
            w.usize(0)?;
            w.usize(levels.len())?;
            for &level in levels {
                w.f64(level)?;
            }
        }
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
            .filter(|(index, cell)| changed(cell, self.initial_level(*index)));
        w.usize(records.clone().count())?;
        for (index, cell) in records {
            if !valid(cell, self.initial_level(index)) {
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
        let mut count = r.count(4 + 2)?;
        let mut levels = None;
        if count == 0 {
            let n = r.count(8)?;
            if !(1..=MAX_NODES).contains(&n) || n != columns.checked_mul(rows)? {
                return None;
            }
            let mut map = Vec::new();
            map.try_reserve_exact(n).ok()?;
            for _ in 0..n {
                map.push(r.f64()?);
            }
            levels = Some(map);
            count = r.count(4 + 2)?;
        }
        if !(1..=MAX_NODES).contains(&count) {
            return None;
        }
        let mut grid = Self::new(origin, columns, rows, spacing, soil)?;
        if let Some(levels) = levels {
            grid = grid.with_initial_levels(levels)?;
        }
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
            if index >= grid.state.cells.len() || previous.is_some_and(|prev| index <= prev) {
                return None;
            }
            previous = Some(index);
            let initial = grid.initial_level(index);
            let cell = &mut grid.state.cells[index];
            cell.level = r.f64()?;
            cell.history = Node {
                plastic_sinkage: r.f64()?,
                yield_pressure: r.f64()?,
                shear_displacement: r.f64()?,
            };
            if !valid(cell, initial) || !changed(cell, initial) {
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
    fn flat_layout_is_unchanged_and_history_is_sparse_relative_to_each_level() {
        let mut flat = grid();
        flat.add_body(1, None, None).unwrap();
        let mut old = Writer::new(*b"GRID");
        flat.write_parameters(&mut old).unwrap();
        old.usize(1).unwrap();
        old.usize(1).unwrap();
        old.bool(false).unwrap();
        old.bool(false).unwrap();
        old.usize(0).unwrap();
        let bytes = old.finish();
        assert_eq!(save(&flat).unwrap(), bytes);
        assert_eq!(save(&load(&bytes).unwrap()).unwrap(), bytes);

        let mut levels = vec![2.; 12];
        levels[1] = 4.;
        levels[2] = 0.1;
        let mut mapped = grid().with_initial_levels(levels.clone()).unwrap();
        mapped.add_body(1, None, None).unwrap();
        let clean = save(&mapped).unwrap();
        assert_eq!(clean.len(), bytes.len() + 8 + 12 * 8);
        mapped.state.cells[1].level = 3.9;
        let saved = save(&mapped).unwrap();
        assert_eq!(saved.len(), clean.len() + 36);
        let copy = load(&saved).unwrap();
        assert_eq!(copy.initial.as_ref().unwrap(), &levels);
        assert_eq!(copy.state.cells[1].level, 3.9);
        assert_eq!(save(&copy).unwrap(), saved);
        mapped.state.cells[0].level = 2.1;
        assert!(save(&mapped).is_none());
    }

    #[test]
    fn malformed_maps_are_rejected_even_with_a_valid_checksum() {
        let fixture = |count: usize, levels: &[f64], colliders: usize, index: usize, z: f64| {
            let mut w = Writer::new(*b"GRID");
            grid().write_parameters(&mut w)?;
            w.usize(0)?;
            w.usize(count)?;
            for level in levels {
                for byte in level.to_le_bytes() {
                    w.u8(byte)?;
                }
            }
            w.usize(colliders)?;
            w.usize(0)?;
            w.bool(false)?;
            w.bool(false)?;
            w.usize(1)?;
            w.usize(index)?;
            for value in [z, 0., 0., 0.] {
                w.f64(value)?;
            }
            load(&w.finish())
        };
        let levels = [2.; 12];
        assert!(fixture(12, &levels, 1, 11, 1.).is_some());
        for count in [0, 11, 13, MAX_NODES + 1, u32::MAX as usize] {
            assert!(fixture(count, &levels, 1, 11, 1.).is_none());
        }
        assert!(fixture(12, &levels[..2], 1, 11, 1.).is_none());
        assert!(fixture(12, &levels, 0, 11, 1.).is_none());
        assert!(fixture(12, &levels, 1, 12, 1.).is_none());
        for z in [2., 2.1] {
            assert!(fixture(12, &levels, 1, 11, z).is_none());
        }
        for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            let mut corrupt = levels;
            corrupt[11] = bad;
            assert!(fixture(12, &corrupt, 1, 11, 1.).is_none());
        }
    }

    #[test]
    fn mapped_system_replays_after_a_failed_trial() {
        use crate::physics::{Body, System};
        let mut system = System::default();
        let shoe = Body::cuboid(2., Vec3::new(0.1, 0.1, 0.19), Vec3::new(0.4, 0.4, 0.4)).unwrap();
        let id = system.add_body(shoe);
        let mut grid = Grid::from_heights(
            Vec3::ZERO,
            3,
            3,
            0.1,
            Soil::default(),
            &[0., 0.002, 0.004, 0., 0.002, 0.004, 0., 0.002, 0.004],
        )
        .unwrap();
        grid.add_body(id, None, None).unwrap();
        assert!(system.set_scm(Some(grid)));
        system.step(1e-5).unwrap();
        assert!(system.scm().unwrap().stats().active > 0);
        let saved = system.checkpoint().unwrap();
        let mut replay = System::from_checkpoint(&saved).unwrap();
        assert_eq!(replay.checkpoint().unwrap(), saved);
        replay.body_mut(id).unwrap().apply_force(Vec3::Z * f64::MAX);
        let pending = replay.checkpoint().unwrap();
        assert!(replay.step(10.).is_err());
        assert_eq!(replay.checkpoint().unwrap(), pending);
        replay.body_mut(id).unwrap().clear_loads();
        for _ in 0..3 {
            system.step(1e-5).unwrap();
            replay.step(1e-5).unwrap();
            assert_eq!(system.scm_load(id), replay.scm_load(id));
            assert_eq!(system.checkpoint().unwrap(), replay.checkpoint().unwrap());
        }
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
