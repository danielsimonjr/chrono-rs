//! SCM section of a rigid system checkpoint. Save persistent soil history
//! in grid order. The next contact evaluation rebuilds stress and hit data.
//!
//! Three zero u32s (an invalid empty soil table in older archives) after
//! the grid parameters introduce a nonidentity reference frame, stored as
//! XYZ position and WXYZ rotation. Identity frames add no bytes.
//! An optional spatial soil map follows the frame. Two zero u32s
//! (an invalid empty height map in older archives) introduce a counted table
//! of eight-f64 soils and a counted array of u32 indices in grid order.
//! The original optional height map and collider records follow unchanged.

use super::{Cell, Grid, Material, Mesh, SoilMap, MAX_NODES};
use crate::{
    archive::{Reader, Writer},
    math::Frame,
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

fn write_soil(w: &mut Writer, soil: &Soil) -> Option<()> {
    w.f64(soil.k_phi)?;
    w.f64(soil.k_c)?;
    w.f64(soil.n)?;
    w.f64(soil.cohesion)?;
    w.f64(soil.friction_deg)?;
    w.f64(soil.janosi)?;
    w.f64(soil.elastic)?;
    w.f64(soil.damping)
}

fn read_soil(r: &mut Reader<'_>) -> Option<Soil> {
    Some(Soil {
        k_phi: r.f64()?,
        k_c: r.f64()?,
        n: r.f64()?,
        cohesion: r.f64()?,
        friction_deg: r.f64()?,
        janosi: r.f64()?,
        elastic: r.f64()?,
        damping: r.f64()?,
    })
}

fn read_soil_map(r: &mut Reader<'_>, nodes: usize, count: usize) -> Option<SoilMap> {
    if !(1..=MAX_NODES).contains(&count) {
        return None;
    }
    let mut soils = Vec::new();
    soils.try_reserve_exact(count).ok()?;
    for _ in 0..count {
        soils.push(read_soil(r)?);
    }
    if r.count(4)? != nodes {
        return None;
    }
    let mut indices = Vec::new();
    indices.try_reserve_exact(nodes).ok()?;
    for _ in 0..nodes {
        indices.push(r.usize()?);
    }
    SoilMap::new(soils, indices)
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
        write_soil(w, &self.soil)
    }

    pub(crate) fn write(&self, w: &mut Writer) -> Option<()> {
        if !(1..=MAX_NODES).contains(&self.colliders.len())
            || self.state.cells.len() != self.columns.checked_mul(self.rows)?
        {
            return None;
        }
        self.write_parameters(w)?;
        let frame = self.reference_frame();
        if frame != Frame::IDENTITY {
            w.usize(0)?;
            w.usize(0)?;
            w.usize(0)?;
            w.vec3(frame.position)?;
            w.quat(frame.rotation)?;
        }
        if let Some(map) = &self.soil_map {
            if map.indices.len() != self.state.cells.len() {
                return None;
            }
            w.usize(0)?;
            w.usize(0)?;
            w.usize(map.soils.len())?;
            for soil in &map.soils {
                write_soil(w, soil)?;
            }
            w.usize(map.indices.len())?;
            for &index in &map.indices {
                w.usize(index)?;
            }
        }
        // A flat grid always starts with a positive collider count. A zero
        // introduces a single dense map, followed by the usual count. Save
        // terrain levels directly to avoid rounding through origin-relative Z.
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
        let soil = read_soil(r)?;
        let nodes = columns.checked_mul(rows)?;
        if !(1..=MAX_NODES).contains(&nodes) {
            return None;
        }
        let mut reference = None;
        let mut soil_map = None;
        let mut levels = None;
        // Optional frame, soil and height sections must occur in that
        // order, at most once each. Colliders have an ID and two flags.
        let count = loop {
            let count = r.count(4 + 2)?;
            if count != 0 {
                break count;
            }
            if levels.is_some() {
                return None;
            }
            let n = r.count(8)?;
            if n == 0 {
                if soil_map.is_some() {
                    return None;
                }
                let soils = r.count(8 * 8)?;
                if soils == 0 {
                    // Keep all rotation bits for replay. The grid validates
                    // the raw frame instead of normalizing malformed input.
                    let frame = Frame {
                        position: r.vec3()?,
                        rotation: r.quat()?,
                    };
                    if reference.is_some() || frame == Frame::IDENTITY {
                        return None;
                    }
                    reference = Some(frame);
                } else {
                    soil_map = Some(read_soil_map(r, nodes, soils)?);
                }
                continue;
            }
            if n != nodes {
                return None;
            }
            let mut map = Vec::new();
            map.try_reserve_exact(n).ok()?;
            for _ in 0..n {
                map.push(r.f64()?);
            }
            levels = Some(map);
        };
        if count > MAX_NODES {
            return None;
        }
        let mut grid = Self::new(origin, columns, rows, spacing, soil)?;
        if let Some(levels) = levels {
            grid = grid.with_initial_levels(levels)?;
        }
        if !grid.set_soil_map(soil_map) {
            return None;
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
        // Validate world-space positions after restoring deformed levels.
        if let Some(frame) = reference {
            grid = grid.with_reference_frame(frame)?;
        }
        Some(grid)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        math::{Quat, Vec3},
        soil::Stress,
    };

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
    fn frame_is_lossless_with_soil_heights_and_sparse_history() {
        let frame = Frame {
            position: Vec3::new(10., -2., 0.25),
            rotation: Quat::new(0.8, -0., 0.6, 0.),
        };
        let mut levels = vec![2.; 12];
        levels[5] = 4.;
        let mut g = grid().with_initial_levels(levels).unwrap();
        let soils = SoilMap::new(vec![Soil::default()], vec![0; 12]).unwrap();
        assert!(g.set_soil_map(Some(soils)));
        g.add_body(4, None, None).unwrap();
        let original = save(&g).unwrap();
        assert_eq!(load(&original).unwrap().reference_frame(), Frame::IDENTITY);
        let identity = g.clone().with_reference_frame(Frame::IDENTITY).unwrap();
        assert_eq!(save(&identity).unwrap(), original);
        let mut g = g.with_reference_frame(frame).unwrap();
        assert_eq!(save(&g).unwrap().len(), original.len() + 3 * 4 + 7 * 8);
        g.state.cells[5].level = 3.8;
        g.state.cells[5].history.shear_displacement = 0.125;
        let encoded = save(&g).unwrap();
        let copy = load(&encoded).unwrap();
        assert_eq!(copy.reference_frame(), frame);
        assert!(copy.reference_frame().rotation.x.is_sign_negative());
        assert!(copy.soil_map.is_some());
        assert_eq!(copy.initial_level(5), 4.);
        assert_eq!(copy.state.cells[5].level, 3.8);
        assert_eq!(copy.state.cells[5].history, g.state.cells[5].history);
        assert_eq!(save(&copy).unwrap(), encoded);
    }

    #[test]
    fn reject_malformed_duplicate_and_out_of_order_frames_with_valid_checksum() {
        let valid = [1., 0., 0., 1., 0., 0., 0.];
        // Each section is identified by the number of zero count words.
        let decode = |sections: &[usize], fields: &[f64]| {
            let mut w = Writer::new(*b"GRID");
            grid().write_parameters(&mut w)?;
            for &section in sections {
                for _ in 0..section {
                    w.usize(0)?;
                }
                match section {
                    1 => {
                        w.usize(12)?;
                        for _ in 0..12 {
                            w.f64(3.)?;
                        }
                    }
                    2 => {
                        w.usize(1)?;
                        write_soil(&mut w, &Soil::default())?;
                        w.usize(12)?;
                        for _ in 0..12 {
                            w.usize(0)?;
                        }
                    }
                    3 => {
                        for f in fields {
                            for byte in f.to_le_bytes() {
                                w.u8(byte)?;
                            }
                        }
                    }
                    _ => unreachable!(),
                }
            }
            w.usize(1)?;
            w.usize(4)?;
            w.bool(false)?;
            w.bool(false)?;
            w.usize(0)?;
            load(&w.finish())
        };
        for order in [&[3][..], &[3, 1], &[3, 2], &[3, 2, 1]] {
            assert_eq!(
                decode(order, &valid).unwrap().reference_frame().position,
                Vec3::X
            );
        }
        for order in [[3, 3], [1, 3], [2, 3]] {
            assert!(decode(&order, &valid).is_none());
        }
        for (i, value) in [(0, 0.), (0, f64::NAN), (3, 0.), (3, 2.), (6, f64::INFINITY)] {
            let mut bad = valid;
            bad[i] = value;
            assert!(decode(&[3], &bad).is_none());
        }
        assert!(decode(&[3], &valid[..4]).is_none());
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
    fn soil_table_preserves_order_unused_entries_and_default_soil() {
        let mut g = grid();
        g.add_body(4, None, None).unwrap();
        let old = save(&g).unwrap();
        let soft = Soil {
            k_phi: 345.,
            k_c: 6.,
            n: 1.2,
            cohesion: 42.,
            friction_deg: 23.,
            janosi: 0.095,
            elastic: 7900.,
            damping: 9.,
        };
        let map = SoilMap::new(
            vec![soft, Soil::default(), soft],
            vec![1, 0, 0, 0, 1, 1, 1, 1, 0, 1, 0, 0],
        )
        .unwrap();
        assert!(g.set_soil_map(Some(map)));
        let bytes = save(&g).unwrap();
        assert_eq!(bytes.len(), old.len() + 4 * 4 + 3 * 64 + 12 * 4);
        let mut restored = load(&bytes).unwrap();
        assert_eq!(restored.soil_at(0, 1).unwrap().k_phi, Soil::default().k_phi);
        assert_eq!(restored.soil_at(1, 0).unwrap().k_phi, soft.k_phi);
        assert_eq!(restored.soil_at(1, 0).unwrap().damping, soft.damping);
        assert_eq!(save(&restored).unwrap(), bytes);
        assert!(restored.set_soil_map(None));
        assert_eq!(save(&restored).unwrap(), old);
    }

    #[test]
    fn reject_malformed_soil_tables_before_committing_history() {
        // Use the archive writer to retain valid checksums on malformed data.
        let fixture = |count: usize, n: usize, indices: &[usize], janosi: f64, copies: usize| {
            let mut w = Writer::new(*b"GRID");
            grid().write_parameters(&mut w)?;
            for _ in 0..copies {
                w.usize(0)?;
                w.usize(0)?;
                w.usize(count)?;
                for v in [345., 6., 1.2, 42., 23., janosi, 7900., 9.] {
                    for byte in v.to_le_bytes() {
                        w.u8(byte)?;
                    }
                }
                w.usize(n)?;
                for &i in indices {
                    w.usize(i)?;
                }
            }
            w.usize(1)?;
            w.usize(4)?;
            w.bool(false)?;
            w.bool(false)?;
            w.usize(0)?;
            load(&w.finish())
        };
        let good = [0; 12];
        assert!(fixture(1, 12, &good, 0.1, 1).is_some());
        assert!(fixture(1, 12, &good, 0.1, 2).is_none());
        for count in [0, 2, MAX_NODES + 1, u32::MAX as usize] {
            assert!(fixture(count, 12, &good, 0.1, 1).is_none());
        }
        for n in [0, 11, 13, u32::MAX as usize] {
            assert!(fixture(1, n, &good, 0.1, 1).is_none());
        }
        assert!(fixture(1, 12, &good[..3], 0.1, 1).is_none());
        let mut invalid = good;
        invalid[11] = 1;
        assert!(fixture(1, 12, &invalid, 0.1, 1).is_none());
        for janosi in [0., -1., f64::NAN, f64::INFINITY] {
            assert!(fixture(1, 12, &good, janosi, 1).is_none());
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
        let soft = Soil {
            k_phi: 1e5,
            ..Soil::default()
        };
        let map =
            SoilMap::new(vec![soft, Soil::default()], vec![0, 1, 0, 0, 1, 0, 1, 1, 1]).unwrap();
        assert!(grid.set_soil_map(Some(map)));
        grid.add_body(id, None, None).unwrap();
        assert!(system.set_scm(Some(grid)));
        system.step(1e-5).unwrap();
        assert!(system.scm().unwrap().stats().active > 0);
        let saved = system.checkpoint().unwrap();
        let mut replay = System::from_checkpoint(&saved).unwrap();
        assert_eq!(replay.checkpoint().unwrap(), saved);
        assert_eq!(
            replay.scm().unwrap().soil_at(0, 0).unwrap().k_phi,
            soft.k_phi
        );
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
