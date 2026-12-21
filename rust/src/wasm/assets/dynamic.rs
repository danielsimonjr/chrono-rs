//! Mesh count, stable IDs, then one snapshot per ID per frame.
//! Each snapshot starts with nv, nf, RGB flag and UV flag, followed by
//! triangle data, optional RGBs and an optional mapped-export UV record.
use super::{super::geometry::index, read_colors, read_surface, scene::flag, uv_maps, VisualModel};
use crate::{
    assets::{BlenderMesh, BlenderUv},
    color::Color,
    surface::TriangleMesh,
};

#[no_mangle]
pub extern "C" fn visual_blender_dynamic(
    owners: usize,
    bodies: usize,
    y_up: bool,
    frames: usize,
    contacts: usize,
    meshes: usize,
) -> usize {
    if meshes == 0 || bodies == 0 {
        return 0;
    }
    super::export_blender(
        owners,
        bodies,
        y_up,
        Some(frames),
        true,
        [contacts, meshes, 0, 0],
    )
}

pub(super) struct Frames<'a> {
    pub ids: Vec<usize>,
    data: &'a [f64],
}

pub(super) struct Snapshot {
    mesh: usize,
    geometry: TriangleMesh,
    colors: Vec<Color>,
    uv: Option<BlenderUv>,
}

impl Snapshot {
    pub fn view(&self) -> BlenderMesh<'_> {
        BlenderMesh {
            mesh: self.mesh,
            geometry: &self.geometry,
            colors: &self.colors,
            uv: self.uv.as_ref(),
        }
    }
}

impl<'a> Frames<'a> {
    pub fn read(mut data: &'a [f64], frames: usize) -> Option<Self> {
        if data.is_empty() {
            return Some(Self { ids: vec![], data });
        }
        let count = index(*data.split_off_first()?)?;
        if count == 0
            || count.checked_mul(frames)? > VisualModel::MAX_ITEMS
            || data.len() > 18_000_000
        {
            return None;
        }
        let ids = data
            .split_off(..count)?
            .iter()
            .copied()
            .map(index)
            .collect::<Option<_>>()?;
        Some(Self { ids, data })
    }
    pub fn next(&mut self) -> Option<Vec<Snapshot>> {
        let mut result = Vec::new();
        let (mut vertices, mut faces) = (0usize, 0usize);
        for &mesh in &self.ids {
            let [n, m, c, u] = *self.data.split_off(..4)?.first_chunk::<4>()?;
            let (n, m) = (index(n)?, index(m)?);
            vertices = vertices.checked_add(n)?;
            faces = faces.checked_add(m)?;
            if vertices > VisualModel::MAX_VERTICES || faces > VisualModel::MAX_FACES {
                return None;
            }
            let geometry = read_surface(&mut self.data, n, m, VisualModel::MAX_VERTICES)?;
            let colors = if flag(c)? {
                read_colors(self.data.split_off(..3 * n)?)?
            } else {
                Vec::new()
            };
            let uv = uv_maps(&mut self.data, usize::from(flag(u)?))?.pop();
            result.push(Snapshot {
                mesh,
                geometry,
                colors,
                uv,
            });
        }
        Some(result)
    }
    pub fn finished(&self) -> bool {
        self.data.is_empty()
    }
}
