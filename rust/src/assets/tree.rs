//! Parent-relative visual nodes and independently indexed mesh attributes.
use super::{checked_frame, transformed, Frame, Instance, VisualModel};
use crate::math::Vec3;

/// A shared diffuse texture reference. No filesystem access or image decoding.
#[derive(Clone, Debug, PartialEq)]
pub struct Texture {
    pub filename: String,
    pub scale: [f32; 2],
}

impl Default for Texture {
    /// `ChTexture()`: no file, repeated once.
    fn default() -> Self {
        Self {
            filename: String::new(),
            scale: [1.; 2],
        }
    }
}

/// One stream per mesh. An empty index array selects vertex indexing;
/// otherwise supply one index triple per triangle to preserve seams.
/// Empty streams select geometric face normals or no UV coordinates.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct VisualChannels {
    pub uv: Vec<[f64; 2]>,
    pub uv_indices: Vec<[usize; 3]>,
    pub normals: Vec<Vec3>,
    pub normal_indices: Vec<[usize; 3]>,
}

/// World-space triangle corners in face order. Texture scale has already
/// been applied to UVs. There are either zero or three UVs per face.
#[derive(Clone, Debug, PartialEq)]
pub struct InstanceCorners {
    pub positions: Vec<Vec3>,
    pub normals: Vec<Vec3>,
    pub uv: Vec<[f64; 2]>,
}

#[derive(Clone, Debug)]
pub(super) struct Node {
    parent: Option<usize>,
    local: Frame,
    model: Frame,
}

fn compose(nodes: &[Node], parent: Option<usize>, local: Frame) -> Option<Frame> {
    let result = match parent {
        None => local,
        Some(id) => nodes.get(id)?.model * local,
    };
    result.position.is_finite().then_some(result)
}

impl VisualModel {
    pub fn material_count(&self) -> usize {
        self.materials.len()
    }

    /// Append a node relative to the model origin or an earlier node. Parent
    /// IDs must precede children, so traversal is iterative and cycle-free.
    pub fn add_node(&mut self, parent: Option<usize>, frame: Frame) -> Option<usize> {
        let id = self.nodes.len();
        if id >= Self::MAX_ITEMS {
            return None;
        }
        let local = checked_frame(frame)?;
        let model = compose(&self.nodes, parent, local)?;
        self.nodes.push(Node {
            parent,
            local,
            model,
        });
        Some(id)
    }

    /// Composed pose relative to the model, before any external parent pose.
    pub fn node_frame(&self, id: usize) -> Option<Frame> {
        Some(self.nodes.get(id)?.model)
    }

    /// Update one animation sample atomically. Each node can be updated
    /// once. Unspecified nodes retain their parent-relative poses.
    pub fn set_node_frames(&mut self, edits: &[(usize, Frame)]) -> bool {
        if edits.len() > self.nodes.len() {
            return false;
        }
        if edits.is_empty() {
            return true;
        }
        let mut nodes = self.nodes.clone();
        let mut seen = vec![false; nodes.len()];
        for &(id, frame) in edits {
            let Some(node) = nodes.get_mut(id) else {
                return false;
            };
            let Some(frame) = checked_frame(frame) else {
                return false;
            };
            if seen[id] {
                return false;
            }
            seen[id] = true;
            node.local = frame;
        }
        for i in 0..nodes.len() {
            let Some(model) = compose(&nodes, nodes[i].parent, nodes[i].local) else {
                return false;
            };
            nodes[i].model = model;
        }
        let mut poses = Vec::with_capacity(self.instances.len());
        for item in &self.instances {
            let Some(frame) = compose(&nodes, item.node, item.local) else {
                return false;
            };
            if transformed(self.shapes[item.mesh].bounds, frame).is_none() {
                return false;
            }
            poses.push(frame);
        }
        self.nodes = nodes;
        for (item, pose) in self.instances.iter_mut().zip(poses) {
            item.frame = pose;
        }
        true
    }

    /// Attach a shared mesh to a node, or directly to the model if None.
    pub fn add_instance_on(
        &mut self,
        mesh: usize,
        node: Option<usize>,
        frame: Frame,
        wireframe: bool,
    ) -> Option<usize> {
        let id = self.instances.len();
        if id >= Self::MAX_ITEMS {
            return None;
        }
        let local = checked_frame(frame)?;
        let frame = compose(&self.nodes, node, local)?;
        transformed(self.shapes.get(mesh)?.bounds, frame)?;
        self.instances.push(Instance {
            mesh,
            node,
            local,
            frame,
            wireframe,
        });
        Some(id)
    }

    /// Set the pose of a single mesh relative to its existing parent.
    pub fn set_frame(&mut self, instance: usize, frame: Frame) -> bool {
        let Some(item) = self.instances.get_mut(instance) else {
            return false;
        };
        let Some(local) = checked_frame(frame) else {
            return false;
        };
        let Some(model) = compose(&self.nodes, item.node, local) else {
            return false;
        };
        if transformed(self.shapes[item.mesh].bounds, model).is_none() {
            return false;
        }
        item.local = local;
        item.frame = model;
        true
    }

    /// Set or clear a shared material's diffuse texture. Paths are UTF-8
    /// references up to 4096 bytes each, 4 MiB across the model.
    pub fn set_texture(&mut self, material: usize, texture: Option<Texture>) -> bool {
        let Some(slot) = self.textures.get_mut(material) else {
            return false;
        };
        let mut total = self.texture_bytes - slot.as_ref().map_or(0, |t| t.filename.len());
        if let Some(t) = &texture {
            if !(1..=4096).contains(&t.filename.len())
                || t.filename.contains('\0')
                || !t.scale.iter().all(|v| v.is_finite())
            {
                return false;
            }
            total += t.filename.len();
            if total > 4 * 1024 * 1024 {
                return false;
            }
        }
        *slot = texture;
        self.texture_bytes = total;
        true
    }

    pub fn texture(&self, material: usize) -> Option<&Texture> {
        self.textures.get(material)?.as_ref()
    }

    /// Replace both streams atomically. Authored normals are normalized.
    pub fn set_channels(&mut self, mesh: usize, mut channels: VisualChannels) -> bool {
        let Some(s) = self.shapes.get_mut(mesh) else {
            return false;
        };
        let valid = |n: usize, indices: &[[usize; 3]]| {
            if indices.is_empty() {
                n == 0 || n == s.mesh.vertices().len()
            } else {
                indices.len() == s.mesh.faces().len()
                    && n <= 3 * indices.len()
                    && indices.as_flattened().iter().all(|&i| i < n)
            }
        };
        if !valid(channels.uv.len(), &channels.uv_indices)
            || !valid(channels.normals.len(), &channels.normal_indices)
            || !channels.uv.as_flattened().iter().all(|x| x.is_finite())
        {
            return false;
        }
        for n in &mut channels.normals {
            if !n.norm().is_normal() {
                return false;
            }
            *n = n.normalized();
        }
        s.channels = channels;
        true
    }

    pub fn channels(&self, mesh: usize) -> Option<&VisualChannels> {
        Some(&self.shapes.get(mesh)?.channels)
    }

    /// Resolve one instance using the same outer frame as snapshot().
    /// Hidden instances remain queryable. Mesh edits retain authored normals.
    pub fn instance_corners(&self, id: usize, parent: Frame) -> Option<InstanceCorners> {
        let item = self.instances.get(id)?;
        let frame = checked_frame(parent)? * item.frame;
        let shape = &self.shapes[item.mesh];
        let channels = &shape.channels;
        let scale = self
            .texture(shape.material)
            .map_or([1.; 2], |t| t.scale.map(f64::from));
        let count = shape.mesh.faces().len() * 3;
        let mut out = InstanceCorners {
            positions: Vec::with_capacity(count),
            normals: Vec::with_capacity(count),
            uv: Vec::with_capacity(if channels.uv.is_empty() { 0 } else { count }),
        };
        let vertices = shape.mesh.vertices();
        for (face, indices) in shape.mesh.faces().iter().enumerate() {
            let [a, b, c] = indices.map(|i| vertices[i]);
            let flat = (b - a).cross(c - a).normalized();
            let ni = channels.normal_indices.get(face).unwrap_or(indices);
            let ti = channels.uv_indices.get(face).unwrap_or(indices);
            for k in 0..3 {
                let p = frame.transform_point(vertices[indices[k]]);
                let normal = channels.normals.get(ni[k]).copied().unwrap_or(flat);
                let n = frame.rotation.rotate(normal);
                if !p.is_finite() || !n.is_finite() {
                    return None;
                }
                out.positions.push(p);
                out.normals.push(n);
                if let Some([u, v]) = channels.uv.get(ti[k]) {
                    let uv = [u * scale[0], v * scale[1]];
                    if !uv.iter().all(|v| v.is_finite()) {
                        return None;
                    }
                    out.uv.push(uv);
                }
            }
        }
        Some(out)
    }
}
