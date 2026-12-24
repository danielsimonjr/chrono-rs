//! Terrain section within a system archive. Retain patch order for height ties.
use super::{valid_friction, valid_size, Frame, Surface, Terrain, Vec3};
use crate::archive::{Reader, Writer};

impl Terrain {
    pub(crate) fn is_default(&self) -> bool {
        self.height.to_bits() == 0 && self.friction == 0.8 && self.patches.is_empty()
    }

    pub(crate) fn write(&self, w: &mut Writer) -> Option<()> {
        w.f64(self.height)?;
        w.f64(self.friction)?;
        w.usize(self.patches.len())?;
        for (index, patch) in self.patches.iter().enumerate() {
            w.f64(patch.friction)?;
            patch.write_record(w, index)?;
            match &patch.surface {
                Surface::Plane { point, normal } => {
                    w.u8(0)?;
                    w.vec3(*point)?;
                    w.vec3(*normal)?;
                }
                Surface::Rectangle {
                    frame,
                    half_length,
                    half_width,
                } => {
                    if !valid_size(*half_length, *half_width) {
                        return None;
                    }
                    w.u8(1)?;
                    w.vec3(frame.position)?;
                    w.quat(frame.rotation)?;
                    w.f64(*half_length)?;
                    w.f64(*half_width)?;
                }
                Surface::Obstacle(obs) => {
                    w.u8(3)?;
                    w.vec3(obs.origin)?;
                    w.f64(obs.approach_degrees)?;
                    w.f64(obs.length)?;
                    w.f64(obs.relief)?;
                }
                Surface::Mesh(mesh) => {
                    w.u8(4)?;
                    mesh.write(w)?;
                }
                Surface::Grid(grid) => {
                    w.u8(2)?;
                    w.vec3(grid.center)?;
                    w.f64(grid.length)?;
                    w.f64(grid.width)?;
                    w.usize(grid.cols)?;
                    w.usize(grid.heights.len())?;
                    for &height in grid.heights.iter() {
                        w.f64(height)?;
                    }
                }
            }
        }
        Some(())
    }

    pub(crate) fn read(r: &mut Reader<'_>) -> Option<Self> {
        let mut terrain = Self::flat(r.f64()?, r.f64()?)?;
        // The smallest patch is a plane: friction, tag and two vectors.
        for _ in 0..r.count(8 + 1 + 48)? {
            let friction = r.f64()?;
            if !valid_friction(friction) {
                return None;
            }
            let mut tag = r.u8()?;
            let record = if tag == super::patches::RECORD_TAG {
                let record = super::patches::Record::read(r)?;
                tag = r.u8()?;
                Some(record)
            } else {
                None
            };
            let position = r.vec3()?;
            // Stored normals and rotations are already normalized. Validate
            // without rounding their components a second time during replay.
            let surface = match tag {
                0 => {
                    let normal = r.vec3()?;
                    if (normal.norm() - 1.).abs() > 1e-12 || normal.z <= 0. {
                        return None;
                    }
                    Surface::Plane {
                        point: position,
                        normal,
                    }
                }
                1 => {
                    let rotation = r.quat()?;
                    let half_length = r.f64()?;
                    let half_width = r.f64()?;
                    if (rotation.norm() - 1.).abs() > 1e-12
                        || rotation.rotate(Vec3::Z).z <= f64::EPSILON
                        || !valid_size(half_length, half_width)
                    {
                        return None;
                    }
                    Surface::Rectangle {
                        frame: Frame { position, rotation },
                        half_length,
                        half_width,
                    }
                }
                2 => {
                    let length = r.f64()?;
                    let width = r.f64()?;
                    let cols = r.usize()?;
                    let count = r.count(8)?;
                    let mut heights = Vec::new();
                    heights.try_reserve_exact(count).ok()?;
                    for _ in 0..count {
                        heights.push(r.f64()?);
                    }
                    terrain.add_heightfield(position, length, width, cols, heights, friction)?;
                    terrain.restore_record(record)?;
                    continue;
                }
                3 => {
                    terrain.add_obstacle(position, r.f64()?, r.f64()?, r.f64()?, friction)?;
                    terrain.restore_record(record)?;
                    continue;
                }
                4 => {
                    super::MeshPatch::read(&mut terrain, r, position, friction)?;
                    terrain.restore_record(record)?;
                    continue;
                }
                _ => return None,
            };
            if !terrain.has_room(0) {
                return None;
            }
            let kind = super::patches::default_kind(&surface);
            terrain.push(surface, friction, kind);
            terrain.restore_record(record)?;
        }
        Some(terrain)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::Quat;

    fn save(terrain: &Terrain) -> Vec<u8> {
        let mut w = Writer::new(*b"TERR");
        terrain.write(&mut w).unwrap();
        w.finish()
    }

    fn load(bytes: &[u8]) -> Option<Terrain> {
        let mut r = Reader::new(bytes, *b"TERR")?;
        let terrain = Terrain::read(&mut r)?;
        r.done().then_some(terrain)
    }

    #[test]
    fn only_unchanged_fallback_can_be_omitted() {
        assert!(Terrain::default().is_default());
        for (height, friction) in [(-0., 0.8), (2., 0.8), (0., 0.6)] {
            let flat = Terrain::flat(height, friction).unwrap();
            assert!(!flat.is_default());
            let restored = load(&save(&flat)).unwrap();
            assert_eq!(restored.height.to_bits(), height.to_bits());
            assert_eq!(restored.friction, friction);
        }
    }

    #[test]
    fn mixed_patches_preserve_bits_and_order() {
        let mut terrain = Terrain::default();
        terrain
            .add_plane(Vec3::ZERO, Vec3::new(1., 0., 1.), 0.4)
            .unwrap();
        assert!(!terrain.is_default());
        terrain.add_plane(Vec3::ZERO, Vec3::Z, 0.7).unwrap();
        let frame = Frame {
            position: Vec3::new(4., 0., 2.),
            rotation: Quat::new(2., 1., 0., 1.),
        };
        terrain.add_patch(frame, 2., 2., 0.6).unwrap();
        terrain
            .add_heightfield(Vec3::Y * 5., 4., 2., 3, vec![0., 1., 2., 3., 4., 5.], 0.9)
            .unwrap();
        let bytes = save(&terrain);
        let restored = load(&bytes).unwrap();
        assert_eq!(bytes, save(&restored));
        assert_eq!(restored.sample(0., 0.).unwrap().friction, 0.4);
        for (x, y) in [(-2., 0.), (4., 0.), (0.1, 5.5)] {
            assert_eq!(restored.sample(x, y), terrain.sample(x, y));
        }
    }

    #[test]
    fn patch_records_survive_a_checkpoint() {
        use crate::color::Color;
        let mut terrain = Terrain::flat(0., 0.8).unwrap();
        let a = terrain
            .add_box_patch(
                Frame::new(Vec3::ZERO, Quat::IDENTITY),
                4.,
                3.,
                0.4,
                Some(1.1),
                0.5,
            )
            .unwrap();
        terrain
            .add_patch(Frame::new(Vec3::X * 9., Quat::IDENTITY), 2., 2., 0.7)
            .unwrap();
        let p = terrain.patch_mut(a).unwrap();
        p.set_color(Color::new(0.1, 0.2, 0.3));
        assert!(p.set_texture("grass.png", 2., 0.5));
        p.set_visualization(false);
        let bytes = save(&terrain);
        let restored = load(&bytes).unwrap();
        assert_eq!(save(&restored), bytes);
        let (p, q) = (restored.patch(a).unwrap(), terrain.patch(a).unwrap());
        assert_eq!(
            (p.color(), p.texture(), p.visualize()),
            (q.color(), q.texture(), q.visualize())
        );
        assert_eq!(
            (p.tiles(), p.thickness(), p.name()),
            (q.tiles(), q.thickness(), q.name())
        );
        assert_eq!(
            restored.patch(1).unwrap().kind(),
            Some(super::super::PatchType::Box)
        );
        // A plane keeps no record.
        let mut plane = Terrain::flat(0., 0.8).unwrap();
        plane.add_plane(Vec3::ZERO, Vec3::Z, 0.5).unwrap();
        let mut w = Writer::new(*b"TERR");
        plane.write(&mut w).unwrap();
        let good = w.finish();
        assert!(load(&good).is_some());
    }

    #[test]
    fn malformed_sections_with_valid_checksums_are_rejected() {
        let header = |count| {
            let mut w = Writer::new(*b"TERR");
            w.f64(0.).unwrap();
            w.f64(0.8).unwrap();
            w.usize(count).unwrap();
            w
        };
        assert!(load(&header(u32::MAX as usize).finish()).is_none());
        let patch = |tag, friction| {
            let mut w = header(1);
            w.f64(friction).unwrap();
            w.u8(tag).unwrap();
            w.vec3(Vec3::ZERO).unwrap();
            w
        };
        for (tag, mu, normal) in [
            (9, 0., Vec3::Z),
            (0, -1., Vec3::Z),
            (0, 0., -Vec3::Z),
            (0, 0., 2. * Vec3::Z),
        ] {
            let mut w = patch(tag, mu);
            w.vec3(normal).unwrap();
            assert!(load(&w.finish()).is_none());
        }
        for (rotation, width) in [
            (Quat::new(2., 0., 0., 0.), 1.),
            (Quat::new(0., 1., 0., 0.), 1.),
            (Quat::IDENTITY, 0.),
        ] {
            let mut w = patch(1, 0.8);
            w.quat(rotation).unwrap();
            w.f64(1.).unwrap();
            w.f64(width).unwrap();
            assert!(load(&w.finish()).is_none());
        }
        for (cols, count) in [(0, 4), (3, 4), (2, u32::MAX as usize)] {
            let mut w = patch(2, 0.8);
            w.f64(1.).unwrap();
            w.f64(1.).unwrap();
            w.usize(cols).unwrap();
            w.usize(count).unwrap();
            for _ in 0..4 {
                w.f64(0.).unwrap();
            }
            assert!(load(&w.finish()).is_none());
        }
    }
}
