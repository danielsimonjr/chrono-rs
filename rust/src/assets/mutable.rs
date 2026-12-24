//! Shared mutable visual meshes. Only geometry and color data change.
//! Topology, material IDs and instance transforms are stable across frames.
use super::{transformed, VisualModel};
use crate::{color::Color, geometry::Aabb, math::Vec3};

/// Expanded face corners in triangle order, as used by the CPU transfer
/// in ChVisualSystemVSG. Each face has a single unit normal repeated thrice.
#[derive(Debug, Default, PartialEq)]
pub struct MeshBuffers {
    pub positions: Vec<[f32; 3]>,
    pub normals: Vec<[f32; 3]>,
    pub colors: Vec<[f32; 4]>,
}

fn valid(c: Color) -> bool {
    [c.r, c.g, c.b]
        .into_iter()
        .all(|v| (0.0..=1.0).contains(&v))
}

pub(super) fn valid_colors(colors: &[Color], n: usize) -> bool {
    colors.is_empty() || (colors.len() == n && colors.iter().copied().all(valid))
}

impl VisualModel {
    /// Indexed RGB values, empty for a mesh using just its shared material.
    pub fn mesh_colors(&self, id: usize) -> Option<&[Color]> {
        Some(&self.shapes.get(id)?.colors)
    }

    /// Atomically update local Z coordinates, vertex colors, or both. Supply
    /// one f32-representable height per vertex. Empty colors restore material color fallback.
    pub fn update_mesh(
        &mut self,
        id: usize,
        heights: Option<&[f64]>,
        colors: Option<&[Color]>,
    ) -> bool {
        let Some(shape) = self.shapes.get_mut(id) else {
            return false;
        };
        let n = shape.mesh.vertices().len();
        if heights.is_none() && colors.is_none() || colors.is_some_and(|c| !valid_colors(c, n)) {
            return false;
        }
        if let Some(z) = heights {
            if z.len() != n || !z.iter().all(|&x| (x as f32).is_finite()) {
                return false;
            }
            let mut vertices = shape.mesh.vertices().to_vec();
            let mut bounds = Aabb::default();
            for (v, &height) in vertices.iter_mut().zip(z) {
                v.z = height;
                bounds.include(*v);
            }
            if self
                .instances
                .iter()
                .any(|item| item.mesh == id && transformed(bounds, item.frame).is_none())
            {
                return false;
            }
            let Ok(old) = shape.mesh.replace_vertices(vertices) else {
                return false;
            };
            shape.original_geometry.get_or_insert((old, shape.bounds));
            shape.bounds = bounds;
        }
        if let Some(c) = colors {
            shape
                .original_colors
                .get_or_insert_with(|| std::mem::take(&mut shape.colors));
            shape.colors.clear();
            shape.colors.extend_from_slice(c);
        }
        true
    }

    /// Scale the *original* heights and derive a clamped two-color ramp
    /// from the resulting heights. This is independent of update order.
    pub fn modulate_heights(
        &mut self,
        id: usize,
        factor: f64,
        range: [f64; 2],
        ramp: [Color; 2],
    ) -> bool {
        let Some(shape) = self.shapes.get(id) else {
            return false;
        };
        let span = range[1] - range[0];
        if !factor.is_finite() || !span.is_finite() || span <= 0. || !ramp.into_iter().all(valid) {
            return false;
        }
        let initial = shape
            .original_geometry
            .as_ref()
            .map_or(shape.mesh.vertices(), |(v, _)| v.as_slice());
        let mut heights = Vec::with_capacity(initial.len());
        let mut colors = Vec::with_capacity(initial.len());
        let [a, b] = ramp;
        for p in initial {
            let z = p.z * factor;
            let t = ((z - range[0]) / span).clamp(0., 1.);
            // ChColor::Interp accepts a double fraction before casting to float.
            let blend = |a: f32, b: f32| ((1. - t) * f64::from(a) + t * f64::from(b)) as f32;
            heights.push(z);
            colors.push(Color::new(
                blend(a.r, b.r),
                blend(a.g, b.g),
                blend(a.b, b.b),
            ));
        }
        self.update_mesh(id, Some(&heights), Some(&colors))
    }

    /// Restore the vertices and RGB data as supplied at insertion. Visibility,
    /// instance poses and material edits remain independent.
    pub fn reset_mesh(&mut self, id: usize) -> bool {
        let Some(shape) = self.shapes.get_mut(id) else {
            return false;
        };
        if let Some((_, bounds)) = &shape.original_geometry {
            if self
                .instances
                .iter()
                .any(|item| item.mesh == id && transformed(*bounds, item.frame).is_none())
            {
                return false;
            }
        }
        if let Some((vertices, bounds)) = shape.original_geometry.take() {
            shape
                .mesh
                .replace_vertices(vertices)
                .expect("validated original topology");
            shape.bounds = bounds;
        }
        if let Some(colors) = shape.original_colors.take() {
            shape.colors = colors;
        }
        true
    }

    /// Take a local, nonindexed snapshot. Vertex colors have alpha 1 like
    /// ChColor. Meshes without vertex colors use material diffuse and opacity.
    pub fn mesh_buffers(&self, id: usize) -> Option<MeshBuffers> {
        let mut out = MeshBuffers::default();
        self.write_mesh_buffers(id, &mut out).then_some(out)
    }

    /// Refresh an existing set of buffers without reallocating for successive
    /// frames of the same mesh. Fails if a position cannot be stored as f32.
    pub fn write_mesh_buffers(&self, id: usize, out: &mut MeshBuffers) -> bool {
        let Some(shape) = self.shapes.get(id) else {
            return false;
        };
        let mat = self.materials[shape.material];
        let xyz = |v: Vec3| [v.x as f32, v.y as f32, v.z as f32];
        let vertices = shape.mesh.vertices();
        if vertices
            .iter()
            .any(|&v| !xyz(v).into_iter().all(f32::is_finite))
        {
            return false;
        }
        let n = shape.mesh.faces().len() * 3;
        out.positions.clear();
        out.normals.clear();
        out.colors.clear();
        out.positions.reserve_exact(n);
        out.normals.reserve_exact(n);
        out.colors.reserve_exact(n);
        for &[a, b, c] in shape.mesh.faces() {
            let normal = xyz((vertices[b] - vertices[a])
                .cross(vertices[c] - vertices[a])
                .normalized());
            for i in [a, b, c] {
                let (color, alpha) = match shape.colors.get(i) {
                    Some(&rgb) => (rgb, 1.),
                    None => (mat.diffuse, mat.opacity),
                };
                out.positions.push(xyz(vertices[i]));
                out.normals.push(normal);
                out.colors.push([color.r, color.g, color.b, alpha]);
            }
        }
        true
    }
}
