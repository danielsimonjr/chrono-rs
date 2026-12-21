//! ChBlender shared triangle assets and numbered poses for chrono_import.py.
//! Only numeric values and generated identifiers enter these Python files.
use super::{checked_frame, VisualModel};
use crate::math::{Frame, Quat, Vec3};
use std::f64::consts::FRAC_1_SQRT_2 as S;
use std::fmt::Write;

/// Immutable snapshot of meshes, materials and body-relative attachments.
/// Save `assets()` as exported.assets.py alongside an output/ directory.
#[derive(Debug)]
pub struct BlenderExport {
    assets: String,
    children: Vec<String>,
    y_up: bool,
}

fn pose(s: &mut String, frame: Frame) -> Option<()> {
    let Vec3 { x, y, z } = frame.position;
    let Quat {
        w,
        x: i,
        y: j,
        z: k,
    } = frame.rotation;
    write!(s, "({x:?},{y:?},{z:?}),({w:?},{i:?},{j:?},{k:?})").ok()
}

impl BlenderExport {
    pub const ASSETS_PATH: &'static str = "exported.assets.py";
    pub const MAX_BYTES: usize = 32 * 1024 * 1024;

    /// Assign each instance, in insertion order, to a dense zero-based
    /// body ID. An empty owner list places all instances on body zero.
    /// All attached shapes are exported, including hidden ones.
    pub fn new(model: &VisualModel, owners: &[usize], y_up: bool) -> Option<Self> {
        let n = model.instances.len();
        if n == 0 || (!owners.is_empty() && owners.len() != n) || owners.iter().any(|&i| i >= n) {
            return None;
        }
        let mut children = vec![String::new(); owners.iter().copied().max().unwrap_or(0) + 1];
        let mut assets = String::from("chrono_view_asset_csys = False\nchrono_view_item_csys = False\nchrono_view_link_csys = False\n");
        let mut meshes = vec![[false; 2]; model.shapes.len()];
        let mut materials = vec![false; model.materials.len()];
        for (i, instance) in model.instances.iter().enumerate() {
            let mesh_id = instance.mesh;
            let shape = &model.shapes[mesh_id];
            let id = shape.material;
            let body = &mut children[owners.get(i).copied().unwrap_or(0)];
            let wire = if instance.wireframe { "_wire" } else { "" };
            write!(body, " ['shape_{mesh_id}{wire}',").ok()?;
            pose(body, instance.frame)?;
            writeln!(body, ",['material_{id}']],").ok()?;
            meshes[mesh_id][usize::from(instance.wireframe)] = true;
        }
        if children.iter().any(String::is_empty) {
            return None;
        }
        for (mesh_id, variants) in meshes.into_iter().enumerate() {
            if variants == [false, false] {
                continue;
            }
            let shape = &model.shapes[mesh_id];
            let id = shape.material;
            if !materials[id] {
                materials[id] = true;
                let mat = model.materials[id];
                let c = mat.diffuse;
                writeln!(
                    assets,
                    "new_mat = make_bsdf_material('material_{id}',({:?},{:?},{:?},1),\
                     metallic=0,transmission={:?},roughness=0,emissionRGB=(0,0,0,1))\n\
                     chrono_materials.append(new_mat)",
                    c.r,
                    c.g,
                    c.b,
                    1.0 - mat.opacity
                )
                .ok()?;
            }
            assets.push_str("verts = [\n");
            for Vec3 { x, y, z } in shape.mesh.vertices() {
                writeln!(assets, "({x:?},{y:?},{z:?}),").ok()?;
                if assets.len() > Self::MAX_BYTES {
                    return None;
                }
            }
            assets.push_str("]\nfaces = [\n");
            for [a, b, c] in shape.mesh.faces() {
                writeln!(assets, "({a},{b},{c}),").ok()?;
                if assets.len() > Self::MAX_BYTES {
                    return None;
                }
            }
            writeln!(
                assets,
                "]
new_mesh = bpy.data.meshes.new('mesh_{mesh_id}')
new_mesh.from_pydata(verts, [], faces)
new_mesh.update()
new_mesh.polygons.foreach_set('use_smooth', [True] * len(faces))
new_mesh.materials.append(None)"
            )
            .ok()?;
            // Blender stores modifiers on objects. Both display styles can
            // therefore share the same geometry and material slot.
            for (used, suffix) in variants.into_iter().zip(["", "_wire"]) {
                if !used {
                    continue;
                }
                writeln!(
                    assets,
                    "new_object = bpy.data.objects.new('shape_{mesh_id}{suffix}', new_mesh)\n\
                    new_object.modifiers.new(name='edgesplit', type='EDGE_SPLIT')"
                )
                .ok()?;
                if !suffix.is_empty() {
                    assets.push_str("new_object.modifiers.new(name='wireframe', type='WIREFRAME').thickness = 0.001\n");
                }
                assets.push_str("chrono_assets.objects.link(new_object)\n");
            }
            if assets.len() > Self::MAX_BYTES {
                return None;
            }
        }
        Some(Self {
            assets,
            children,
            y_up,
        })
    }

    pub fn assets(&self) -> &str {
        &self.assets
    }

    pub fn frame_path(index: u32) -> String {
        format!("output/state{index:05}.py")
    }

    /// One world pose per body. With Y up, apply Chrono's +90° X conversion
    /// to each parent once. Attachments remain in body coordinates.
    pub fn frame(&self, poses: &[Frame]) -> Option<String> {
        if poses.len() != self.children.len() {
            return None;
        }
        let mut text = String::new();
        for (id, (&frame, children)) in poses.iter().zip(&self.children).enumerate() {
            let mut f = checked_frame(frame)?;
            if self.y_up {
                let p = f.position;
                f.position = Vec3::new(p.x, -p.z, p.y);
                f.rotation = Quat::new(S, S, 0., 0.) * f.rotation;
            }
            write!(text, "make_chrono_object_assetlist('body_{id}',").ok()?;
            pose(&mut text, f)?;
            writeln!(text, ",[\n{children}])").ok()?;
            if text.len() > Self::MAX_BYTES {
                return None;
            }
        }
        Some(text)
    }
}
