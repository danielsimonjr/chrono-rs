//! SCM section of a rigid system checkpoint. Save persistent soil history
//! in grid order. The next contact evaluation rebuilds stress and hit data.
//!
//! A zero before the column count (invalid in older archives) enables
//! bulldozing. Its angle and flow factor (f64), iterations and propagations
//! (u32) follow the base soil. Only this variant appends a reference level
//! and a remainder to each sparse cell. Erosion counts are transient.
//!
//! Three zero u32s (an invalid empty soil table in older archives) after
//! the grid parameters introduce a nonidentity reference frame, stored as
//! XYZ position and WXYZ rotation. Identity frames add no bytes.
//! An optional spatial soil map follows the frame. Two zero u32s
//! (an invalid empty height map in older archives) introduce a counted table
//! of eight-f64 soils and a counted array of u32 indices in grid order.
//! The original optional height map and collider records follow unchanged.
//! Active domains follow the soil map: a zero u32 and u32::MAX (an
//! unsatisfiable height map in older archives), a count and, for each
//! domain, the body ID, the box center and the box dimensions.
//! A zero u32 and u32::MAX - 1 there enable the compiled quirks.
//! A zero u32 and u32::MAX - 2 there introduce the SCMTerrain settings of
//! settings.rs and visual.rs: the test height, co-simulation flag, optional
//! boundary box, the recorded nodes, the sinkage references that
//! SetModifiedNodes set, and the optional visualization mesh (settings and
//! the nodes whose vertex differs from a new mesh). Grids with default
//! settings add no bytes. The friction functor is not saved.

use super::{
    ActiveDomain, Bulldozing, Cell, Grid, Material, Mesh, SoilMap, SoilMovement, MAX_DOMAINS,
    MAX_NODES,
};

const DOMAINS: usize = u32::MAX as usize;
const QUIRKS: usize = DOMAINS - 1;
const SETTINGS: usize = DOMAINS - 2;
use super::{PlotType, VisualSettings, DEFAULT_TEST_HEIGHT};
use crate::{
    archive::{Reader, Writer},
    color::{Color, Colormap},
    math::{Frame, Vec3},
    soil::{Node, Soil},
};

// A vertex that differs from a new mesh: index, colour, normal, sinkage, shear.
type VertexRecord = (usize, [f32; 3], Vec3, f64, f64);

// The settings section, applied in two parts around the node records.
#[derive(Default)]
struct Settings {
    test_height: f64,
    cosimulation: bool,
    boundary: Option<[Vec3; 2]>,
    recorded: Vec<usize>,
    references: Vec<(usize, f64)>,
    visual: Option<(VisualSettings, Vec<VertexRecord>)>,
}

fn read_ascending(r: &mut Reader<'_>, nodes: usize) -> Option<Vec<usize>> {
    let count = r.count(4)?;
    if count > nodes {
        return None;
    }
    let mut list: Vec<usize> = Vec::with_capacity(count);
    for _ in 0..count {
        let i = r.usize()?;
        if i >= nodes || list.last().is_some_and(|&p| i <= p) {
            return None;
        }
        list.push(i);
    }
    Some(list)
}

fn read_settings(r: &mut Reader<'_>, nodes: usize) -> Option<Settings> {
    let mut s = Settings {
        test_height: r.f64()?,
        cosimulation: r.bool()?,
        ..Settings::default()
    };
    if r.bool()? {
        s.boundary = Some([r.vec3()?, r.vec3()?]);
    }
    s.recorded = read_ascending(r, nodes)?;
    let count = r.count(12)?;
    if count > nodes {
        return None;
    }
    for _ in 0..count {
        let i = r.usize()?;
        if i >= nodes || s.references.last().is_some_and(|&(p, _)| i <= p) {
            return None;
        }
        s.references.push((i, r.f64()?));
    }
    if r.bool()? {
        let plot = PlotType::from_index(u32::from(r.u8()?))?;
        let (min, max) = (r.f64()?, r.f64()?);
        let colormap = *Colormap::ALL.get(usize::from(r.u8()?))?;
        let rgb = [r.f64()?, r.f64()?, r.f64()?].map(|c| c as f32);
        let texture = if r.bool()? {
            let name = String::from_utf8(r.bytes()?.to_vec()).ok()?;
            Some((name, r.f64()? as f32, r.f64()? as f32))
        } else {
            None
        };
        let settings = VisualSettings {
            plot,
            min,
            max,
            colormap,
            color: Color::new(rgb[0], rgb[1], rgb[2]),
            texture,
            wireframe: r.bool()?,
        };
        let count = r.count(4 + 9 * 8)?;
        if count > nodes {
            return None;
        }
        let mut vertices: Vec<VertexRecord> = Vec::with_capacity(count);
        for _ in 0..count {
            let i = r.usize()?;
            if i >= nodes || vertices.last().is_some_and(|v| i <= v.0) {
                return None;
            }
            let rgb = [r.f64()?, r.f64()?, r.f64()?].map(|c| c as f32);
            vertices.push((i, rgb, r.vec3()?, r.f64()?, r.f64()?));
        }
        s.visual = Some((settings, vertices));
    }
    Some(s)
}

// Preserve signed zero in the persistent state, including the original level.
fn changed(cell: &Cell, initial: f64, movement: Option<&SoilMovement>) -> bool {
    cell.level.to_bits() != initial.to_bits()
        || cell.history.plastic_sinkage.to_bits() != 0
        || cell.history.yield_pressure.to_bits() != 0
        || cell.history.shear_displacement.to_bits() != 0
        || movement.is_some_and(|m| {
            m.reference_level.to_bits() != initial.to_bits() || m.remainder.to_bits() != 0
        })
}

// The archive checks each float for finiteness. The Bekker correction can
// give negative plastic sinkage, but yield pressure and slip stay nonnegative.
fn valid(cell: &Cell, initial: f64, movement: Option<&SoilMovement>) -> bool {
    // Deposition may raise both the reference and actual level above
    // the immutable starting surface, without erasing plastic history.
    cell.level <= movement.map_or(initial, |m| m.reference_level)
        && movement.is_none_or(|m| m.remainder >= 0. && (cell.level + m.remainder).is_finite())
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
    let mut count = r.count(3 * 8)?;
    // A zero vertex count was invalid in older archives. It introduces
    // a regular mesh followed by one radius per triangle.
    let per_face = count == 0;
    if per_face {
        if margin < 0. {
            return None;
        }
        count = r.count(3 * 8)?;
    }
    if !(3..=MAX_NODES).contains(&count) {
        return None;
    }
    let mut vertices = Vec::new();
    vertices.try_reserve_exact(count).ok()?;
    for _ in 0..count {
        vertices.push(r.vec3()?);
    }
    let count = r.count(if per_face { 3 * 4 + 8 } else { 3 * 4 })?;
    if !(1..=MAX_NODES).contains(&count) {
        return None;
    }
    let mut triangles = Vec::new();
    triangles.try_reserve_exact(count).ok()?;
    for _ in 0..count {
        triangles.push([r.usize()?, r.usize()?, r.usize()?]);
    }
    if margin < 0. {
        let envelope = r.f64()?;
        return Mesh::new(vertices, triangles, -margin)?.with_envelope(envelope);
    }
    let mesh = Mesh::new(vertices, triangles, margin)?;
    if per_face {
        let mut radii = Vec::new();
        radii.try_reserve_exact(count).ok()?;
        for _ in 0..count {
            radii.push(r.f64()?);
        }
        return mesh.with_face_radii(radii);
    }
    Some(mesh)
}

impl Grid {
    fn write_parameters(&self, w: &mut Writer) -> Option<()> {
        w.vec3(self.origin)?;
        if self.bulldozing.is_some() {
            w.usize(0)?;
        }
        w.usize(self.columns)?;
        w.usize(self.rows)?;
        w.f64(self.spacing)?;
        write_soil(w, &self.soil)?;
        if let Some(config) = self.bulldozing {
            if !config.valid() || self.movement.len() != self.state.cells.len() {
                return None;
            }
            w.f64(config.erosion_angle_deg)?;
            w.f64(config.flow_factor)?;
            w.usize(config.iterations)?;
            w.usize(config.propagations)?;
        } else if !self.movement.is_empty() {
            return None;
        }
        Some(())
    }

    fn write_settings(&self, w: &mut Writer) -> Option<()> {
        let recorded: Vec<usize> = (0..self.recorded.len())
            .filter(|&i| self.recorded[i])
            .collect();
        if self.test_height == DEFAULT_TEST_HEIGHT
            && !self.cosimulation
            && self.boundary.is_none()
            && recorded.is_empty()
            && self.references.is_empty()
            && self.visual.is_none()
        {
            return Some(());
        }
        w.usize(0)?;
        w.usize(SETTINGS)?;
        w.f64(self.test_height)?;
        w.bool(self.cosimulation)?;
        w.bool(self.boundary.is_some())?;
        if let Some([min, max]) = self.boundary {
            w.vec3(min)?;
            w.vec3(max)?;
        }
        w.usize(recorded.len())?;
        for i in recorded {
            w.usize(i)?;
        }
        w.usize(self.references.len())?;
        for (&i, &level) in &self.references {
            w.usize(i)?;
            w.f64(level)?;
        }
        w.bool(self.visual.is_some())?;
        if let Some(visual) = &self.visual {
            let s = &visual.settings;
            w.u8(s.plot as u8)?;
            w.f64(s.min)?;
            w.f64(s.max)?;
            w.u8(s.colormap as u8)?;
            for c in [s.color.r, s.color.g, s.color.b] {
                w.f64(f64::from(c))?;
            }
            w.bool(s.texture.is_some())?;
            if let Some((name, sx, sy)) = &s.texture {
                w.bytes(name.as_bytes())?;
                w.f64(f64::from(*sx))?;
                w.f64(f64::from(*sy))?;
            }
            w.bool(s.wireframe)?;
            let mut fresh = self.clone();
            fresh.visual = None;
            fresh.enable_visualization_mesh(true);
            let new = fresh.visual?;
            let differs = |i: usize| {
                visual.colors[i] != new.colors[i]
                    || visual.normals[i] != new.normals[i]
                    || visual.sinkage[i].to_bits() != 0
                    || visual.tau[i].to_bits() != 0
            };
            let list: Vec<usize> = (0..visual.colors.len()).filter(|&i| differs(i)).collect();
            w.usize(list.len())?;
            for i in list {
                w.usize(i)?;
                for c in visual.colors[i] {
                    w.f64(f64::from(c))?;
                }
                w.vec3(visual.normals[i])?;
                w.f64(visual.sinkage[i])?;
                w.f64(visual.tau[i])?;
            }
        }
        Some(())
    }

    // None for a grid with deformable surfaces, whose state their owner has.
    pub(crate) fn write(&self, w: &mut Writer) -> Option<()> {
        if !self.surfaces.is_empty() {
            return None;
        }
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
        if self.compiled_quirks {
            w.usize(0)?;
            w.usize(QUIRKS)?;
        }
        self.write_settings(w)?;
        if !self.domains.is_empty() {
            w.usize(0)?;
            w.usize(DOMAINS)?;
            w.usize(self.domains.len())?;
            for d in &self.domains {
                w.usize(d.body)?;
                w.vec3(d.center)?;
                w.vec3(d.dimensions)?;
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
                // A negative margin is the radius of a rounded mesh, whose envelope follows the triangles.
                let sign = if mesh.is_rounded() { -1. } else { 1. };
                w.f64(sign * mesh.margin())?;
                if mesh.face_radii().is_some() {
                    w.usize(0)?;
                }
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
                if let Some(radii) = mesh.face_radii() {
                    for &radius in radii {
                        w.f64(radius)?;
                    }
                }
                if let Some(envelope) = mesh.envelope() {
                    w.f64(envelope)?;
                }
            }
        }
        let records = self.state.cells.iter().enumerate().filter(|(index, cell)| {
            changed(cell, self.initial_level(*index), self.movement.get(*index))
        });
        w.usize(records.clone().count())?;
        for (index, cell) in records {
            let movement = self.movement.get(index);
            if !valid(cell, self.reference_level(index), movement) {
                return None;
            }
            w.usize(index)?;
            w.f64(cell.level)?;
            w.f64(cell.history.plastic_sinkage)?;
            w.f64(cell.history.yield_pressure)?;
            w.f64(cell.history.shear_displacement)?;
            if let Some(m) = movement {
                w.f64(m.reference_level)?;
                w.f64(m.remainder)?;
            }
        }
        Some(())
    }

    pub(crate) fn read(r: &mut Reader<'_>) -> Option<Self> {
        let origin = r.vec3()?;
        let first = r.usize()?;
        let columns = if first == 0 { r.usize()? } else { first };
        let rows = r.usize()?;
        let spacing = r.f64()?;
        let soil = read_soil(r)?;
        let bulldozing = if first == 0 {
            let settings = Bulldozing {
                erosion_angle_deg: r.f64()?,
                flow_factor: r.f64()?,
                iterations: r.usize()?,
                propagations: r.usize()?,
            };
            if !settings.valid() {
                return None;
            }
            Some(settings)
        } else {
            None
        };
        let nodes = columns.checked_mul(rows)?;
        if !(1..=MAX_NODES).contains(&nodes) {
            return None;
        }
        let mut reference = None;
        let mut soil_map = None;
        let mut levels = None;
        let mut domains: Option<Vec<ActiveDomain>> = None;
        let mut quirks = false;
        let mut settings: Option<Settings> = None;
        // Optional frame, soil, domain and height sections occur at most
        // once each, heights last. Colliders have an ID and two flags.
        let count = loop {
            let count = r.count(4 + 2)?;
            if count != 0 {
                break count;
            }
            if levels.is_some() {
                return None;
            }
            let n = r.usize()?;
            if n == SETTINGS {
                if settings.is_some() {
                    return None;
                }
                settings = Some(read_settings(r, nodes)?);
                continue;
            }
            if n == QUIRKS {
                if quirks || domains.is_some() {
                    return None;
                }
                quirks = true;
                continue;
            }
            if n == DOMAINS {
                let count = r.count(4 + 6 * 8)?;
                if domains.is_some() || !(1..=MAX_DOMAINS).contains(&count) {
                    return None;
                }
                let mut list = Vec::with_capacity(count);
                for _ in 0..count {
                    list.push(ActiveDomain {
                        body: r.usize()?,
                        center: r.vec3()?,
                        dimensions: r.vec3()?,
                    });
                }
                domains = Some(list);
                continue;
            }
            // A height map has exactly one level per node (checked below
            // before any allocation), so it needs no byte-count bound here.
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
        if let Some(config) = bulldozing {
            grid = grid.with_bulldozing(config)?;
        }
        if !grid.set_soil_map(soil_map) {
            return None;
        }
        grid.set_compiled_quirks(quirks);
        let settings = settings.unwrap_or(Settings {
            test_height: DEFAULT_TEST_HEIGHT,
            ..Settings::default()
        });
        if !grid.set_test_height(settings.test_height) {
            return None;
        }
        grid.set_cosimulation_mode(settings.cosimulation);
        if let Some([min, max]) = settings.boundary {
            if !grid.set_boundary(min, max) {
                return None;
            }
        }
        for &(i, level) in &settings.references {
            if bulldozing.is_some()
                || !level.is_finite()
                || level.to_bits() == grid.initial_level(i).to_bits()
            {
                return None;
            }
            grid.references.insert(i, level);
        }
        for domain in domains.into_iter().flatten() {
            if !grid.add_active_domain(domain) {
                return None;
            }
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
        let fields = if bulldozing.is_some() { 6 } else { 4 };
        let count = r.count(4 + fields * 8)?;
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
            let reference = grid.reference_level(index);
            let cell = &mut grid.state.cells[index];
            cell.level = r.f64()?;
            cell.history = Node {
                plastic_sinkage: r.f64()?,
                yield_pressure: r.f64()?,
                shear_displacement: r.f64()?,
            };
            if bulldozing.is_some() {
                grid.movement[index] = SoilMovement {
                    reference_level: r.f64()?,
                    remainder: r.f64()?,
                };
            }
            let movement = grid.movement.get(index);
            if !valid(cell, reference, movement) || !changed(cell, initial, movement) {
                return None;
            }
        }
        for i in settings.recorded {
            grid.recorded[i] = true;
        }
        if let Some((visual_settings, vertices)) = settings.visual {
            grid.enable_visualization_mesh(true);
            if !grid.set_visual_settings(visual_settings) {
                return None;
            }
            let visual = grid.visual.as_mut()?;
            for (i, color, normal, sinkage, tau) in vertices {
                if !normal.is_finite()
                    || !sinkage.is_finite()
                    || !tau.is_finite()
                    || !color.iter().all(|c| c.is_finite())
                {
                    return None;
                }
                visual.colors[i] = color;
                visual.normals[i] = normal;
                visual.sinkage[i] = sinkage;
                visual.tau[i] = tau;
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

    // A plain grid with one collider and the given optional sections.
    fn with_sections(sections: impl Fn(&mut Writer) -> Option<()>) -> Option<Grid> {
        let mut w = Writer::new(*b"GRID");
        grid().write_parameters(&mut w)?;
        sections(&mut w)?;
        w.usize(1)?;
        w.usize(0)?;
        w.bool(false)?;
        w.bool(false)?;
        w.usize(0)?;
        load(&w.finish())
    }

    fn quirks(w: &mut Writer) -> Option<()> {
        w.usize(0)?;
        w.usize(QUIRKS)
    }

    fn domains(w: &mut Writer, count: usize, written: usize, size: Vec3) -> Option<()> {
        w.usize(0)?;
        w.usize(DOMAINS)?;
        w.usize(count)?;
        for body in 0..written {
            w.usize(body)?;
            w.vec3(Vec3::new(0.5, 0., -0.25))?;
            w.vec3(size)?;
        }
        Some(())
    }

    #[test]
    fn domain_and_quirk_sections_round_trip_and_reject_malformed_input() {
        let size = Vec3::new(0.25, 0.5, 1.);
        let g = with_sections(|w| {
            quirks(w)?;
            domains(w, 2, 2, size)
        })
        .unwrap();
        assert!(g.compiled_quirks());
        assert_eq!(g.active_domains().len(), 2);
        assert_eq!(g.active_domains()[1].body, 1);
        let bytes = save(&g).unwrap();
        assert_eq!(save(&load(&bytes).unwrap()).unwrap(), bytes);
        assert!(!with_sections(|w| domains(w, 1, 1, size))
            .unwrap()
            .compiled_quirks());
        let bad = Vec3::new(0.25, -0.5, 1.);
        for sections in [
            &(|w: &mut Writer| domains(w, 0, 0, size)) as &dyn Fn(&mut Writer) -> Option<()>,
            &|w| domains(w, 1025, 1025, size),
            &|w| domains(w, 1, 1, bad),
            &|w| domains(w, 2, 1, size),
            &|w| {
                domains(w, 1, 1, size)?;
                domains(w, 1, 1, size)
            },
            &|w| {
                quirks(w)?;
                quirks(w)
            },
            &|w| {
                domains(w, 1, 1, size)?;
                quirks(w)
            },
        ] {
            assert!(with_sections(sections).is_none());
        }
        let mut cut = bytes.clone();
        cut.truncate(bytes.len() / 2);
        assert!(load(&cut).is_none());
    }

    fn settings() -> Bulldozing {
        Bulldozing {
            erosion_angle_deg: 28.,
            flow_factor: 0.75,
            iterations: 2,
            propagations: 3,
        }
    }

    #[test]
    fn deposited_level_and_movement_only_records_round_trip_on_placed_terrain() {
        let frame = Frame::new(Vec3::X, Quat::from_axis_angle(Vec3::Y, 0.35));
        let mut g = grid()
            .with_initial_levels((0..12).map(|i| 3. + i as f64 / 8.).collect())
            .unwrap()
            .with_reference_frame(frame)
            .unwrap();
        let soils = SoilMap::new(vec![Soil::default()], vec![0; 12]).unwrap();
        assert!(g.set_soil_map(Some(soils)));
        g.add_body(4, None, None).unwrap();
        let legacy = save(&g).unwrap();
        let mut g = g.with_bulldozing(settings()).unwrap();
        let virgin = save(&g).unwrap();
        assert_eq!(virgin.len(), legacy.len() + 4 + 2 * 8 + 2 * 4);
        let loaded = load(&virgin).unwrap();
        assert_eq!(loaded.movement.len(), 12);
        for (i, movement) in loaded.movement.iter().enumerate() {
            assert_eq!(movement.reference_level, g.initial_level(i));
            assert_eq!(movement.remainder, 0.);
        }

        g.movement[0].reference_level += 0.5;
        g.state.cells[0].level += 0.25;
        g.state.cells[0].history.plastic_sinkage = 0.125;
        g.movement[2].reference_level += 0.0625;
        g.movement[4].remainder = 0.25;
        g.movement[11].remainder = -0.;
        let bytes = save(&g).unwrap();
        assert_eq!(bytes.len(), virgin.len() + 4 * (4 + 6 * 8));
        let restored = load(&bytes).unwrap();
        assert_eq!(restored.bulldozing, Some(settings()));
        assert_eq!(restored.reference_frame(), frame);
        assert_eq!(restored.initial, g.initial);
        assert!(restored.soil_map.is_some());
        assert_eq!(restored.movement, g.movement);
        assert_eq!(restored.state.cells[0].level, 3.25);
        assert_eq!(restored.state.cells[0].history, g.state.cells[0].history);
        assert_eq!(save(&restored).unwrap(), bytes);
        g.movement[0].reference_level = 3.;
        assert!(save(&g).is_none());
        g.movement[0].reference_level = 3.5;
        g.movement[4].remainder = -0.25;
        assert!(save(&g).is_none());
    }

    #[test]
    fn malformed_bulldozing_sections_fail_with_valid_archive_checksums() {
        // Write the extended header independently to exercise the reader
        // even for nonfinite floating-point values and incomplete records.
        let decode = |s: Bulldozing, indices: &[usize], values: &[f64]| {
            let mut w = Writer::new(*b"GRID");
            let g = grid();
            w.vec3(g.origin)?;
            w.usize(0)?;
            w.usize(g.columns)?;
            w.usize(g.rows)?;
            w.f64(g.spacing)?;
            write_soil(&mut w, &g.soil)?;
            let raw = |w: &mut Writer, v: f64| {
                for b in v.to_le_bytes() {
                    w.u8(b)?;
                }
                Some(())
            };
            raw(&mut w, s.erosion_angle_deg)?;
            raw(&mut w, s.flow_factor)?;
            w.usize(s.iterations)?;
            w.usize(s.propagations)?;
            w.usize(1)?;
            w.usize(4)?;
            w.bool(false)?;
            w.bool(false)?;
            w.usize(indices.len())?;
            for &i in indices {
                w.usize(i)?;
                for &v in values {
                    raw(&mut w, v)?;
                }
            }
            load(&w.finish())
        };
        let s = settings();
        let values = [3., 0., 0., 0., 3., 0.125];
        assert!(decode(s, &[0, 11], &values).is_some());
        for (iterations, propagations) in [(0, 0), (16, MAX_NODES)] {
            let ok = Bulldozing {
                iterations,
                propagations,
                ..s
            };
            assert_eq!(decode(ok, &[], &[]).unwrap().bulldozing, Some(ok));
        }
        for invalid in [
            Bulldozing {
                iterations: 17,
                ..s
            },
            Bulldozing {
                propagations: MAX_NODES + 1,
                ..s
            },
            Bulldozing {
                erosion_angle_deg: -0.1,
                ..s
            },
            Bulldozing {
                erosion_angle_deg: 90.,
                ..s
            },
            Bulldozing {
                flow_factor: -0.5,
                ..s
            },
            Bulldozing {
                flow_factor: f64::INFINITY,
                ..s
            },
            Bulldozing {
                erosion_angle_deg: f64::NAN,
                ..s
            },
        ] {
            assert!(decode(invalid, &[], &[]).is_none());
        }
        for ids in [[1, 1], [2, 1], [0, 12]] {
            assert!(decode(s, &ids, &values).is_none());
        }
        assert!(decode(s, &[1], &values[..5]).is_none());
        let overflow = [f64::MAX, 0., 0., 0., f64::MAX, f64::MAX];
        assert!(decode(s, &[1], &overflow).is_none());
        for (i, value) in [
            (0, 3.5),
            (4, 2.99),
            (4, f64::NAN),
            (5, -1.),
            (5, 0.),
            (5, f64::INFINITY),
        ] {
            let mut bad = values;
            bad[i] = value;
            assert!(decode(s, &[1], &bad).is_none());
        }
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
        replay_mapped_system(false);
        replay_mapped_system(true);
    }

    fn replay_mapped_system(bulldozing: bool) {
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
        if bulldozing {
            grid = grid.with_bulldozing(settings()).unwrap();
        }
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
        let corners = vec![Vec3::ZERO, Vec3::X, Vec3::Y];
        let rounded = Mesh::rounded(corners, vec![[0, 1, 2]], 0.015, 0.01).unwrap();
        g.add_body(3, Some(rounded), None).unwrap();
        let clean = save(&g).unwrap();
        for (id, envelope, margin) in [(9, None, 0.01), (3, Some(0.01), 0.025)] {
            let restored = load(&clean).unwrap();
            let mesh = restored.colliders[&id].mesh.as_ref().unwrap();
            assert_eq!((mesh.envelope(), mesh.margin()), (envelope, margin));
        }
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
