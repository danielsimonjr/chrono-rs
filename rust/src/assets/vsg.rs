//! Portable snapshots of Chrono VSG vertex and index buffers. The optional
//! CPU preview uses the unlit orthographic pass in vsg-offscreen.cpp.
use super::{Frame, MeshBuffers, VisualModel};
use crate::math::Vec3;
use std::collections::BTreeMap;

mod camera;
pub use camera::{Perspective, RenderedFrame};
mod preview;

/// One local buffer set per (mesh, dynamic) combination.
#[derive(Debug)]
pub struct Buffers {
    pub mesh: usize,
    pub dynamic: bool,
    pub attributes: MeshBuffers,
    pub uv: Vec<[f32; 2]>,
    pub indices: Vec<u32>,
}

/// A transform in column-major order and an instance mask, in model insertion order.
#[derive(Clone, Debug)]
pub struct Draw {
    pub buffer: usize,
    pub tag: i32,
    pub matrix: [f32; 16],
    frame: Frame,
    pub visible: bool,
    enabled: bool,
    shape_visible: bool,
}

#[derive(Debug)]
pub struct Scene {
    buffers: Vec<Buffers>,
    draws: Vec<Draw>,
}

fn matrix64(frame: Frame) -> [f64; 16] {
    let mut m = [0.; 16];
    for (i, p) in [Vec3::X, Vec3::Y, Vec3::Z]
        .into_iter()
        .map(|a| frame.rotation.rotate(a))
        .chain([frame.position])
        .enumerate()
    {
        m[i * 4..i * 4 + 3].copy_from_slice(&[p.x, p.y, p.z]);
    }
    m[15] = 1.;
    m
}

fn matrix(frame: Frame) -> Option<[f32; 16]> {
    let m = matrix64(frame).map(|x| x as f32);
    m.iter().all(|v| v.is_finite()).then_some(m)
}

fn dynamic(model: &VisualModel, id: usize) -> Option<MeshBuffers> {
    let mut data = model.mesh_buffers(id)?;
    // GetFaceColors defaults to uniform grey for missing vertex colors.
    if model.shapes[id].colors.is_empty() {
        data.colors.fill([0.4, 0.4, 0.4, 1.]);
    }
    data.normals
        .iter()
        .flatten()
        .all(|x| x.is_finite())
        .then_some(data)
}

impl Draw {
    /// The world pose of the instance.
    pub fn frame(&self) -> Frame {
        self.frame
    }
}

impl Buffers {
    fn bind(model: &VisualModel, id: usize, mutable: bool) -> Option<Self> {
        let shape = &model.shapes[id];
        let channels = &shape.channels;
        let vertices = shape.mesh.vertices();
        let faces = shape.mesh.faces();
        let mut uv = vec![];
        let (attributes, indices) = if mutable {
            // VertexIndexDraw uses consecutive indices for a triangle soup.
            // UVs stay fixed across dynamic position/normal/RGB updates.
            for (i, face) in faces.iter().enumerate() {
                for &j in channels.uv_indices.get(i).unwrap_or(face) {
                    uv.push(
                        channels
                            .uv
                            .get(j)
                            .copied()
                            .unwrap_or_default()
                            .map(|x| x as f32),
                    );
                }
            }
            (dynamic(model, id)?, (0..uv.len() as u32).collect())
        } else {
            // CreateTrimeshColAvgShape uses a single index buffer shared by
            // all streams. Per-corner seams require the expanded layout.
            if !channels.uv_indices.is_empty() || !channels.normal_indices.is_empty() {
                return None;
            }
            uv.extend(channels.uv.iter().map(|v| v.map(|x| x as f32)));
            uv.resize(vertices.len(), [0., 0.]);
            let mut data = MeshBuffers::default();
            let avg;
            let normals = if channels.normals.is_empty() {
                avg = shape.mesh.vertex_normals();
                &avg
            } else {
                &channels.normals
            };
            for (&p, &n) in vertices.iter().zip(normals) {
                data.positions.push([p.x as f32, p.y as f32, p.z as f32]);
                data.normals.push([n.x as f32, n.y as f32, n.z as f32]);
            }
            if !data
                .positions
                .iter()
                .chain(&data.normals)
                .flatten()
                .all(|x| x.is_finite())
            {
                return None;
            }
            for c in &shape.colors {
                data.colors.push([c.r, c.g, c.b, 1.]);
            }
            let c = model.materials[shape.material].diffuse;
            data.colors.resize(vertices.len(), [c.r, c.g, c.b, 1.]);
            (data, faces.iter().flatten().map(|&i| i as u32).collect())
        };
        if !uv.iter().flatten().all(|x| x.is_finite()) {
            return None;
        }
        Some(Self {
            mesh: id,
            dynamic: mutable,
            attributes,
            uv,
            indices,
        })
    }
}

impl Scene {
    /// One (body tag, mutable) entry per model instance. Static draws use
    /// indexed averaged normals. Mutable draws share expanded face buffers.
    /// Wireframes are unsupported. Textures, opacity and lighting are ignored.
    pub fn bind(model: &VisualModel, bindings: &[(i32, bool)]) -> Option<Self> {
        if bindings.len() != model.instances.len() {
            return None;
        }
        let mut seen = BTreeMap::new();
        let mut buffers = vec![];
        let mut draws = vec![];
        for (item, &(tag, mutable)) in model.instances.iter().zip(bindings) {
            if item.wireframe {
                return None;
            }
            let key = (item.mesh, mutable);
            let buffer = if let Some(&id) = seen.get(&key) {
                id
            } else {
                let id = buffers.len();
                buffers.push(Buffers::bind(model, item.mesh, mutable)?);
                seen.insert(key, id);
                id
            };
            let visible = model.shapes[item.mesh].visible;
            draws.push(Draw {
                buffer,
                tag,
                matrix: matrix(item.frame)?,
                frame: item.frame,
                visible,
                enabled: true,
                shape_visible: visible,
            });
        }
        Some(Self { buffers, draws })
    }

    /// Apply a switch mask to all matching instances, or all tags for -1.
    pub fn set_visible(&mut self, tag: i32, enabled: bool) {
        for draw in &mut self.draws {
            if tag == -1 || tag == draw.tag {
                draw.enabled = enabled;
                draw.visible = enabled && draw.shape_visible;
            }
        }
    }

    /// Stage a new frame atomically, including hidden mutable shapes. Use
    /// the same model and rebind after adding instances or changing UVs.
    pub fn update(&mut self, model: &VisualModel, parent: Frame) -> bool {
        let Some(snapshot) = model.snapshot(parent) else {
            return false;
        };
        if snapshot.instances.len() != self.draws.len() {
            return false;
        }
        let mut poses = Vec::with_capacity(self.draws.len());
        for (draw, item) in self.draws.iter().zip(&snapshot.instances) {
            if item.wireframe || item.mesh != self.buffers[draw.buffer].mesh {
                return false;
            }
            let Some(m) = matrix(item.frame) else {
                return false;
            };
            poses.push(m);
        }
        let mut changes = vec![];
        for (id, b) in self.buffers.iter().enumerate().filter(|(_, b)| b.dynamic) {
            let Some(data) = dynamic(model, b.mesh) else {
                return false;
            };
            if data.positions.len() != b.uv.len() {
                return false;
            }
            changes.push((id, data));
        }
        for (id, data) in changes {
            self.buffers[id].attributes = data;
        }
        for ((draw, pose), item) in self.draws.iter_mut().zip(poses).zip(snapshot.instances) {
            draw.matrix = pose;
            draw.frame = item.frame;
            draw.shape_visible = item.visible;
            draw.visible = draw.enabled && item.visible;
        }
        true
    }

    pub fn buffers(&self) -> &[Buffers] {
        &self.buffers
    }
    pub fn draws(&self) -> &[Draw] {
        &self.draws
    }
}
