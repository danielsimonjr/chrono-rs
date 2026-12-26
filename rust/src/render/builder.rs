//! The mesh and symbol buffers of `ShapeBuilder` (ChShapeBuilderVSG.h) that depend on a triangle mesh or on
//! colors. Each [Painted] mesh goes to [super::scene::Scene::add_geometry].
use super::shapes::Geometry;
use crate::{color::Color, math::Vec3, surface::ConnectedAsset};

/// Largest number of faces and a third of the largest number of vertices of a mesh of this module.
pub const MAX_FACES: usize = 1 << 16;
/// Largest number of materials of [material_meshes].
pub const MAX_MATERIALS: usize = 256;

/// A triangle mesh with one sRGB color with opacity for each vertex.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Painted {
    pub geometry: Geometry,
    pub colors: Vec<[f32; 4]>,
}

impl Painted {
    fn vertex(&mut self, p: Vec3, n: Vec3, uv: [f64; 2], color: [f32; 3]) {
        let xyz = |v: Vec3| [v.x as f32, v.y as f32, v.z as f32];
        let g = &mut self.geometry;
        g.positions.push(xyz(p));
        g.normals.push(xyz(n));
        g.uv.push(uv.map(|x| x as f32));
        let [r, gr, b] = color;
        self.colors.push([r, gr, b, 1.]);
    }

    fn finished(self) -> Option<Self> {
        self.geometry.valid().then_some(self)
    }
}

fn usable(asset: &ConnectedAsset) -> bool {
    asset.mesh.faces().len() <= MAX_FACES
        && asset.mesh.vertices().len() <= 3 * MAX_FACES
        && asset.is_valid()
}

/// The corners of face `i`: its position, its normal by index or else the normal of the face.
fn corners(asset: &ConnectedAsset, i: usize) -> Option<[(Vec3, Vec3); 3]> {
    let face = asset.mesh.faces()[i];
    let p = face.map(|k| asset.mesh.vertices()[k]);
    let flat = (p[1] - p[0]).cross(p[2] - p[0]).normalized();
    let normal = |j: usize| match asset.normal_indices.get(i) {
        Some(row) => Some(asset.normals[row[j]?]),
        None => Some(flat),
    };
    Some([(p[0], normal(0)?), (p[1], normal(1)?), (p[2], normal(2)?)])
}

/// `CreateTrimeshColShape`: three vertices for each face, with the texture coordinates and the colors by
/// index, else of the vertices, else zero and `color`.
pub fn color_soup(asset: &ConnectedAsset, color: Color) -> Option<Painted> {
    if !usable(asset) {
        return None;
    }
    let n = asset.mesh.vertices().len();
    let mut out = Painted::default();
    for (i, face) in asset.mesh.faces().iter().enumerate() {
        for (j, (p, normal)) in corners(asset, i)?.into_iter().enumerate() {
            let uv = match asset.uv_indices.get(i) {
                Some(row) => asset.uv[row[j]?],
                None if asset.uv.len() == n => asset.uv[face[j]],
                None => [0.; 2],
            };
            let paint = match asset.color_indices.get(i) {
                Some(row) => asset.colors[row[j]?],
                None if asset.colors.len() == n => asset.colors[face[j]],
                None => [color.r, color.g, color.b],
            };
            out.geometry
                .indices
                .push(out.geometry.positions.len() as u32);
            out.vertex(p, normal, uv, paint);
        }
    }
    out.finished()
}

/// `CreateTrimeshColAvgShape`: the vertices of the mesh once, with its normals, texture coordinates and colors
/// where there is one for each vertex, else with averaged face normals, zero and `color`.
pub fn color_smooth(asset: &ConnectedAsset, color: Color) -> Option<Painted> {
    if !usable(asset) {
        return None;
    }
    let vertices = asset.mesh.vertices();
    let average = if asset.normals.len() == vertices.len() {
        None
    } else {
        Some(asset.mesh.vertex_normals())
    };
    let normals = average.as_ref().unwrap_or(&asset.normals);
    let mut out = Painted::default();
    for (i, &p) in vertices.iter().enumerate() {
        let uv = if asset.uv.len() == vertices.len() {
            asset.uv[i]
        } else {
            [0.; 2]
        };
        let paint = if asset.colors.len() == vertices.len() {
            asset.colors[i]
        } else {
            [color.r, color.g, color.b]
        };
        out.vertex(p, normals[i], uv, paint);
    }
    let indices = asset.mesh.faces().iter().flatten().map(|&k| k as u32);
    out.geometry.indices.extend(indices);
    out.finished()
}

/// `CreateTrimeshPbrMatShape`: one white mesh for each material, with three vertices for each of its faces.
/// The texture coordinates by index, else zero, are `(u, 1 - v)` times the scale of the texture. Without
/// material indices there is one material; a face of an unknown material is left out, as in the C++.
pub fn material_meshes(
    asset: &ConnectedAsset,
    texture_scales: &[[f64; 2]],
) -> Option<Vec<Painted>> {
    let count = texture_scales.len();
    if !usable(asset)
        || !(1..=MAX_MATERIALS).contains(&count)
        || (count > 1 && asset.material_indices.is_empty())
        || !texture_scales
            .iter()
            .flatten()
            .all(|s| (*s as f32).is_finite())
    {
        return None;
    }
    let mut out = vec![Painted::default(); count];
    for i in 0..asset.mesh.faces().len() {
        let id = asset.material_indices.get(i).copied().unwrap_or(0);
        let Some(mesh) = usize::try_from(id).ok().and_then(|k| out.get_mut(k)) else {
            continue;
        };
        let [su, sv] = texture_scales[id as usize];
        for (j, (p, normal)) in corners(asset, i)?.into_iter().enumerate() {
            let [u, v] = match asset.uv_indices.get(i) {
                Some(row) => asset.uv[row[j]?],
                None => [0.; 2],
            };
            let k = mesh.geometry.positions.len() as u32;
            mesh.geometry.indices.push(k);
            mesh.vertex(p, normal, [u * su, (1. - v) * sv], [1.; 3]);
        }
    }
    out.into_iter().map(Painted::finished).collect()
}

/// The colors of the X, Y and Z axis of `createFrameSymbol`, whose lines are [super::shapes::unit_axes]:
/// `darkness` times the value of each color in HSV (1 keeps the colors).
pub fn axis_colors(darkness: f32, colors: [Color; 3]) -> Option<[[Color; 2]; 3]> {
    let good = |c: &Color| [c.r, c.g, c.b].iter().all(|x| (0.0..=1.0).contains(x));
    if !(0.0..=1.0).contains(&darkness) || !colors.iter().all(good) {
        return None;
    }
    Some(colors.map(|c| {
        let [hue, saturation, value] = c.to_hsv();
        [Color::from_hsv([hue, saturation, value * darkness]); 2]
    }))
}
