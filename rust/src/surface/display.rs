// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! Local CPU buffers from ChIrrNodeShape's three triangle mesh update paths.
use super::{ConnectedAsset, Vec3};
use crate::color::Color;
use std::collections::BTreeMap;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct IrrlichtVertex {
    pub position: [f32; 3],
    pub normal: [f32; 3],
    pub uv: [f32; 2],
    pub argb: u32,
}

/// A single Irrlicht mesh buffer. Material groups get their own buffer.
/// Fixed connectivity retains the original winding, UVs and setup bounds.
#[derive(Clone, Debug, PartialEq)]
pub struct IrrlichtMesh {
    vertices: Vec<IrrlichtVertex>,
    indices: Vec<u32>,
    bounds: [[f32; 3]; 2],
    fixed: bool,
    pub wireframe: bool,
    pub backface_culling: bool,
}

fn xyz(p: Vec3) -> Option<[f32; 3]> {
    let a = [p.x as f32, p.y as f32, p.z as f32];
    a.iter().all(|x| x.is_finite()).then_some(a)
}

fn rgb([r, g, b]: [f32; 3]) -> Option<u32> {
    Color::new(r, g, b).irrlicht_argb()
}

impl IrrlichtVertex {
    fn key(&self) -> [u32; 8] {
        let [x, y, z] = self.position;
        let [a, b, c] = self.normal;
        let [u, v] = self.uv;
        // Colors are uniform within each material. Merge signed zero as
        // Irrlicht does in its ordered map of finite S3DVertex records.
        [x, y, z, a, b, c, u, v].map(|n| if n == 0. { 0 } else { n.to_bits() })
    }
}

impl IrrlichtMesh {
    fn new(fixed: bool, wireframe: bool, backface_culling: bool) -> Self {
        Self {
            vertices: vec![],
            indices: vec![],
            bounds: [[0.; 3]; 2],
            fixed,
            wireframe,
            backface_culling,
        }
    }
    pub fn vertices(&self) -> &[IrrlichtVertex] {
        &self.vertices
    }
    pub fn indices(&self) -> &[u32] {
        &self.indices
    }
    pub fn fixed_connectivity(&self) -> bool {
        self.fixed
    }
    /// Stored bounds from the original Irrlicht buffer.
    pub fn bounds(&self) -> [[f32; 3]; 2] {
        self.bounds
    }
    /// Bounds including all modified vertices. Empty material slots have zero bounds.
    pub fn current_bounds(&self) -> [[f32; 3]; 2] {
        let Some(first) = self.vertices.first() else {
            return [[0.; 3]; 2];
        };
        let mut bounds = [first.position; 2];
        for v in &self.vertices {
            for (i, x) in v.position.into_iter().enumerate() {
                bounds[0][i] = bounds[0][i].min(x);
                bounds[1][i] = bounds[1][i].max(x);
            }
        }
        bounds
    }

    /// Atomically replace positions, normals and available colors for
    /// selected vertices only. Leave UVs, flags, indices and stored bounds
    /// unchanged. Only available on fixed connectivity buffers.
    pub fn update(&mut self, asset: &ConnectedAsset, modified: &[usize]) -> bool {
        if !self.fixed
            || modified.len() > 65536
            || !asset.fixed_channels()
            || self.vertices.len() != asset.mesh.vertices.len()
            || !self.indices.iter().map(|&x| x as usize).eq(asset
                .mesh
                .faces
                .iter()
                .flatten()
                .copied())
        {
            return false;
        }
        let edits = modified
            .iter()
            .map(|&i| {
                let old = *self.vertices.get(i)?;
                Some((i, asset.display_vertex(i, old.uv, old.argb)?))
            })
            .collect::<Option<Vec<_>>>();
        let Some(edits) = edits else {
            return false;
        };
        for (i, v) in edits {
            self.vertices[i] = v;
        }
        true
    }
}

impl ConnectedAsset {
    fn fixed_channels(&self) -> bool {
        let n = self.mesh.vertices.len();
        self.is_valid()
            && self.normals.len() == n
            && (self.colors.is_empty() || self.colors.len() == n)
            && (self.uv.is_empty() || self.uv.len() == n)
    }

    fn display_vertex(&self, i: usize, uv: [f32; 2], fallback: u32) -> Option<IrrlichtVertex> {
        let argb = match self.colors.get(i) {
            Some(&c) => rgb(c)?,
            None => fallback,
        };
        Some(IrrlichtVertex {
            position: xyz(self.mesh.vertices[i])?,
            normal: xyz(self.normals[i])?,
            uv,
            argb,
        })
    }

    /// With fixed connectivity the arrays are indexed directly by vertex.
    /// Otherwise emit three vertices per face and prefer explicit corner
    /// attributes. As in Chrono, absent normal indices select flat normals.
    pub fn irrlicht_mesh(
        &self,
        fixed: bool,
        wireframe: bool,
        backface_culling: bool,
    ) -> Option<IrrlichtMesh> {
        if !fixed {
            let mut out = IrrlichtMesh::new(false, wireframe, backface_culling);
            self.display_faces(None, |_, corners| {
                let base = out.vertices.len() as u32;
                out.vertices.extend(corners);
                out.indices.extend([base + 2, base + 1, base]);
            })?;
            out.bounds = out.current_bounds();
            return Some(out);
        }
        if self.mesh.vertices.len() > 65536
            || self.mesh.faces.len() > 65536
            || !self.fixed_channels()
        {
            return None;
        }
        let mut out = IrrlichtMesh::new(true, wireframe, backface_culling);
        for i in 0..self.mesh.vertices.len() {
            let uv = self
                .uv
                .get(i)
                .copied()
                .unwrap_or_default()
                .map(|x| x as f32);
            if !uv.iter().all(|x| x.is_finite()) {
                return None;
            }
            out.vertices.push(self.display_vertex(i, uv, u32::MAX)?);
        }
        out.indices
            .extend(self.mesh.faces.iter().flatten().map(|&i| i as u32));
        out.bounds = out.current_bounds();
        Some(out)
    }

    /// UpdateTriangleMesh_mat with diffuse RGBA, in material ID order.
    /// Each slot welds equal display vertices including quantized UV and
    /// normal values. Explicit -1 UV corners map to (0,1) after flipping V.
    pub fn irrlicht_materials(&self, materials: &[[f32; 4]]) -> Option<Vec<IrrlichtMesh>> {
        if !(1..=256).contains(&materials.len())
            || (materials.len() > 1 && self.material_indices.is_empty())
        {
            return None;
        }
        let colors = materials
            .iter()
            .map(|&[r, g, b, a]| {
                if !(0.0..=1.0).contains(&a) {
                    return None;
                }
                Some((rgb([r, g, b])? & 0xffffff) | (((a * 255.) as u32) << 24))
            })
            .collect::<Option<Vec<_>>>()?;
        let mut out = vec![IrrlichtMesh::new(false, false, true); colors.len()];
        let mut seen = BTreeMap::new();
        self.display_faces(Some(&colors), |id, corners| {
            let buffer = &mut out[id];
            let indices = corners.map(|v| {
                *seen.entry((id, v.key())).or_insert_with(|| {
                    let index = buffer.vertices.len() as u32;
                    buffer.vertices.push(v);
                    index
                })
            });
            buffer.indices.extend(indices.into_iter().rev());
        })?;
        for b in &mut out {
            b.bounds = b.current_bounds();
        }
        Some(out)
    }

    fn display_faces(
        &self,
        materials: Option<&[u32]>,
        mut emit: impl FnMut(usize, [IrrlichtVertex; 3]),
    ) -> Option<()> {
        if self.mesh.faces.len() > 65536 || !self.is_valid() {
            return None;
        }
        for (i, &face) in self.mesh.faces.iter().enumerate() {
            let id = if materials.is_some() {
                self.material_indices.get(i).copied().unwrap_or(0) as usize
            } else {
                0
            };
            let flat = self.mesh.cross(face).normalized();
            let corner = |j: usize| {
                let index = face[j];
                let n = match self.normal_indices.get(i) {
                    Some(row) => self.normals[row[j]?],
                    None => flat,
                };
                let [u, v] = match self.uv_indices.get(i) {
                    Some(row) => match row[j] {
                        Some(k) => self.uv[k],
                        None if materials.is_some() => [0.; 2],
                        None => return None,
                    },
                    None if materials.is_none() => self.uv.get(index).copied().unwrap_or_default(),
                    None => [0.; 2],
                };
                let uv = [u as f32, 1. - v as f32];
                if !uv.iter().all(|x| x.is_finite()) {
                    return None;
                }
                let argb = if let Some(colors) = materials {
                    *colors.get(id)?
                } else if let Some(row) = self.color_indices.get(i) {
                    rgb(self.colors[row[j]?])?
                } else if let Some(&c) = self.colors.get(index) {
                    rgb(c)?
                } else {
                    u32::MAX
                };
                Some(IrrlichtVertex {
                    position: xyz(self.mesh.vertices[index])?,
                    normal: xyz(n)?,
                    uv,
                    argb,
                })
            };
            emit(id, [corner(0)?, corner(1)?, corner(2)?]);
        }
        Some(())
    }
}
