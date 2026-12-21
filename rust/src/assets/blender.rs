//! ChBlender shared triangle assets and numbered poses for chrono_import.py.
//! Only data, generated identifiers and quoted image paths enter the output.
use super::{checked_frame, VisualModel};
use crate::math::{Frame, Quat, Vec3};
use std::f64::consts::FRAC_1_SQRT_2 as S;
use std::fmt::Write;
mod contacts;
pub use contacts::{BlenderContact, BlenderContacts, ContactGlyph, GlyphScale};
mod scene;
pub use scene::{BlenderCamera, BlenderLight, BlenderScene};

/// Texture coordinates per vertex when indices is empty, otherwise independent
/// triangle indices, permitting seams without duplicating geometry.
#[derive(Clone, Debug)]
pub struct BlenderUv {
    pub mesh: usize,
    pub coords: Vec<[f64; 2]>,
    pub indices: Vec<[usize; 3]>,
}

impl BlenderUv {
    fn write(&self, out: &mut String, mesh: &crate::surface::TriangleMesh) -> Option<()> {
        let faces = if self.indices.is_empty() {
            if self.coords.len() != mesh.vertices().len() {
                return None;
            }
            mesh.faces()
        } else {
            if self.indices.len() != mesh.faces().len() {
                return None;
            }
            &self.indices
        };
        if self.coords.len() > 3 * VisualModel::MAX_FACES
            || self
                .coords
                .iter()
                .flatten()
                .any(|&v| !(v as f32).is_finite())
        {
            return None;
        }
        out.push_str("uvs = [\n");
        for &i in faces.iter().flatten() {
            let [u, v] = self.coords.get(i)?;
            writeln!(out, "{u:?},{v:?},").ok()?;
            if out.len() > BlenderExport::MAX_BYTES {
                return None;
            }
        }
        out.push_str("]\nuv_layer = new_mesh.uv_layers.new(name='UVMap')\nuv_layer.data.foreach_set('uv', uvs)\n");
        Some(())
    }
}

/// One frame's material. Set textures to paths accessible to Blender.
/// A supplied texture overrides its corresponding numeric input.
/// The exporter does not read, copy or resolve any files.
#[derive(Clone, Copy, Debug)]
pub struct BlenderMaterial<'a> {
    pub base: super::Material,
    pub metallic: f32,
    pub roughness: f32,
    pub emissive: crate::color::Color,
    pub diffuse_texture: Option<&'a str>,
    pub metallic_texture: Option<&'a str>,
    pub roughness_texture: Option<&'a str>,
    pub bump_map: Option<&'a str>,
}

impl BlenderMaterial<'_> {
    fn write(&self, out: &mut String, id: usize) -> Option<()> {
        let emit = self.emissive;
        if !self.base.valid()
            || ![self.metallic, self.roughness, emit.r, emit.g, emit.b]
                .iter()
                .all(|v| (0.0..=1.0).contains(v))
        {
            return None;
        }
        // Keep paths inside a Python string literal, including quotes and
        // Windows separators. Reject control characters and truncated names.
        let input = |path: Option<&str>, value: String| -> Option<String> {
            let Some(path) = path else { return Some(value) };
            if path.is_empty() || path.len() > 4096 || path.chars().any(char::is_control) {
                return None;
            }
            let escaped = path.replace('\\', "/").replace('\'', "\\'");
            Some(format!("'{escaped}'"))
        };
        let c = self.base.diffuse;
        let color = input(
            self.diffuse_texture,
            format!("({:?},{:?},{:?},1)", c.r, c.g, c.b),
        )?;
        let metallic = input(self.metallic_texture, format!("{:?}", self.metallic))?;
        let roughness = input(self.roughness_texture, format!("{:?}", self.roughness))?;
        let bump = input(self.bump_map, "0".into())?;
        writeln!(
            out,
            "new_mat = make_bsdf_material('frame_material_{id}',{color},metallic={metallic},\
             transmission={:?},roughness={roughness},bump_map={bump},emissionRGB=({:?},{:?},{:?},1))\n\
             chrono_frame_materials.append(new_mat)",
            1. - self.base.opacity, emit.r, emit.g, emit.b
        ).ok()
    }
}

/// Immutable snapshot of meshes, materials and body-relative attachments.
/// Save `assets()` as exported.assets.py alongside an output/ directory.
#[derive(Debug)]
pub struct BlenderExport {
    assets: String,
    children: Vec<String>,
    mounts: Vec<Vec<scene::Mount>>,
    base: Option<Frame>,
    y_up: bool,
    wireframe_thickness: f64,
    material_count: usize,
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
        Self::with_uvs(model, owners, y_up, &[])
    }

    /// As in new, with at most one UVMap per attached mesh.
    pub fn with_uvs(
        model: &VisualModel,
        owners: &[usize],
        y_up: bool,
        uv_maps: &[BlenderUv],
    ) -> Option<Self> {
        Self::with_scene(model, owners, y_up, uv_maps, &BlenderScene::default())
    }

    /// Create a complete snapshot with fixed optics and optional body-local mounts.
    /// With a world camera, an empty model permits contact-only animations
    /// with no body poses. Owners and UV layers must then be empty.
    pub fn with_scene(
        model: &VisualModel,
        owners: &[usize],
        y_up: bool,
        uv_maps: &[BlenderUv],
        options: &BlenderScene,
    ) -> Option<Self> {
        let mut mapped = vec![None; model.shapes.len()];
        for map in uv_maps {
            if mapped.get_mut(map.mesh)?.replace(map).is_some() {
                return None;
            }
        }
        let n = model.instances.len();
        if (n == 0 && options.cameras.is_empty())
            || (!owners.is_empty() && owners.len() != n)
            || owners.iter().any(|&i| i >= n)
        {
            return None;
        }
        let body_count = owners
            .iter()
            .copied()
            .max()
            .map_or(usize::from(n > 0), |i| i + 1);
        let mut children = vec![String::new(); body_count];
        // The importer executes assets inside a function. Set the module
        // flags used by make_chrono_object_assetlist and reset on re-import.
        let mut assets = String::from(
            "global chrono_view_item_csys, chrono_view_item_csys_size, \
             chrono_view_asset_csys, chrono_view_asset_csys_size\n\
             chrono_view_asset_csys = False\nchrono_view_item_csys = False\nchrono_view_link_csys = False\n",
        );
        let base = match options.frame {
            Some(frame) => checked_frame(frame)?,
            None if y_up => Frame {
                position: Vec3::ZERO,
                rotation: Quat::new(S, S, 0., 0.),
            },
            None => Frame::IDENTITY,
        };
        let mut mounts: Vec<_> = (0..children.len()).map(|_| Vec::new()).collect();
        options.write(&mut assets, base, &mut mounts)?;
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
                if mapped[mesh_id].is_some() {
                    return None;
                }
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
            if let Some(layer) = mapped[mesh_id] {
                layer.write(&mut assets, &shape.mesh)?;
            }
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
                    writeln!(
                        assets,
                        "new_object.modifiers.new(name='wireframe', type='WIREFRAME').thickness = {:?}",
                        options.wireframe_thickness
                    ).ok()?;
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
            mounts,
            base: options.frame.map(|_| base),
            y_up,
            wireframe_thickness: options.wireframe_thickness,
            material_count: model.materials.len(),
        })
    }

    pub fn wireframe_thickness(&self) -> f64 {
        self.wireframe_thickness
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
        self.frame_with_materials(poses, &[])
    }

    /// Use all material slots in model order. Empty keeps the static asset
    /// materials. A frame-specific set is removed by the importer between frames.
    pub fn frame_with_materials(
        &self,
        poses: &[Frame],
        materials: &[BlenderMaterial<'_>],
    ) -> Option<String> {
        if poses.len() != self.children.len()
            || (!materials.is_empty() && materials.len() != self.material_count)
        {
            return None;
        }
        let mut text = String::new();
        for (id, mat) in materials.iter().enumerate() {
            mat.write(&mut text, id)?;
            if text.len() > Self::MAX_BYTES {
                return None;
            }
        }
        for (id, (&frame, children)) in poses.iter().zip(&self.children).enumerate() {
            let mut f = checked_frame(frame)?;
            if let Some(base) = self.base {
                f = base * f;
                if !scene::point_ok(f.position) {
                    return None;
                }
            } else if self.y_up {
                let p = f.position;
                f.position = Vec3::new(p.x, -p.z, p.y);
                f.rotation = Quat::new(S, S, 0., 0.) * f.rotation;
            }
            write!(text, "make_chrono_object_assetlist('body_{id}',").ok()?;
            pose(&mut text, f)?;
            text.push_str(",[\n");
            if materials.is_empty() {
                text.push_str(children);
            } else {
                text.push_str(&children.replace("['material_", "['frame_material_"));
            }
            text.push_str("])\n");
            for mount in &self.mounts[id] {
                mount.update(&mut text, f)?;
            }
            if text.len() > Self::MAX_BYTES {
                return None;
            }
        }
        Some(text)
    }
}
