//! ChBlender shared triangle assets and numbered poses for chrono_import.py.
//! Only data, generated identifiers and quoted image paths enter the output,
//! apart from the custom commands that a caller sets explicitly.
use super::{checked_frame, VisualModel};
use crate::math::{Frame, Quat, Vec3};
use std::f64::consts::FRAC_1_SQRT_2 as S;
use std::fmt::Write;
mod links;
pub use links::BlenderLink;
mod items;
pub use items::BlenderItems;
mod dynamic;
pub use dynamic::BlenderMesh;
mod contacts;
pub use contacts::{BlenderContact, BlenderContacts, ContactGlyph, GlyphScale};
mod commands;
pub use commands::MAX_COMMAND_BYTES;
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
    fn faces<'a>(&'a self, mesh: &'a crate::surface::TriangleMesh) -> Option<&'a [[usize; 3]]> {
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
        Some(faces)
    }

    fn write(&self, out: &mut String, mesh: &crate::surface::TriangleMesh) -> Option<()> {
        let faces = self.faces(mesh)?;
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
    fn write(&self, out: &mut String, id: usize, namespace: &str) -> Option<()> {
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
            "new_mat = make_bsdf_material('frame_material_{namespace}{id}',{color},metallic={metallic},\
             transmission={:?},roughness={roughness},bump_map={bump},emissionRGB=({:?},{:?},{:?},1))\n\
             chrono_frame_materials.append(new_mat)",
            1. - self.base.opacity, emit.r, emit.g, emit.b
        ).ok()
    }
}

#[derive(Debug)]
struct Attachment {
    prefix: String,
    material: usize,
    dynamic: Option<usize>,
}

/// Immutable snapshot of meshes, materials and body-relative attachments.
/// Save `assets()` as exported.assets.py alongside an output/ directory.
#[derive(Debug)]
pub struct BlenderExport {
    assets: String,
    children: Vec<Vec<Attachment>>,
    links: Vec<BlenderLink>,
    link_size: f64,
    active: Vec<bool>,
    names: Vec<String>,
    namespace: String,
    dynamic: Vec<(usize, [bool; 2])>,
    mounts: Vec<Vec<scene::Mount>>,
    base: Option<Frame>,
    y_up: bool,
    wireframe_thickness: f64,
    material_count: usize,
    commands: Vec<Option<String>>,
    custom_data: String,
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
        Self::with_dynamic_meshes(model, owners, y_up, uv_maps, options, &[])
    }

    /// Reserve attached mesh IDs for complete, per-frame geometry updates.
    /// Static UV maps cannot reference these IDs. Supply updates in the same
    /// order on every frame, including the first, to support random seeking.
    pub fn with_dynamic_meshes(
        model: &VisualModel,
        owners: &[usize],
        y_up: bool,
        uv_maps: &[BlenderUv],
        options: &BlenderScene,
        mesh_ids: &[usize],
    ) -> Option<Self> {
        Self::with_items(
            model,
            owners,
            y_up,
            uv_maps,
            options,
            mesh_ids,
            BlenderItems::default(),
        )
    }

    /// Choose identifiers and visibility filtering. All owners are initially
    /// selected. Membership can change without regenerating the shared assets.
    pub fn with_items(
        model: &VisualModel,
        owners: &[usize],
        y_up: bool,
        uv_maps: &[BlenderUv],
        options: &BlenderScene,
        mesh_ids: &[usize],
        items: BlenderItems<'_>,
    ) -> Option<Self> {
        if mesh_ids.len() > model.shapes.len() || items.rank.is_some_and(|r| r > i32::MAX as u32) {
            return None;
        }
        let mut slots = vec![None; model.shapes.len()];
        let mut dynamic = Vec::new();
        for (slot, &mesh) in mesh_ids.iter().enumerate() {
            if slots.get_mut(mesh)?.replace(slot).is_some() {
                return None;
            }
            dynamic.push((mesh, [false; 2]));
        }
        let mut mapped = vec![None; model.shapes.len()];
        for map in uv_maps {
            if slots.get(map.mesh)?.is_some() || mapped.get_mut(map.mesh)?.replace(map).is_some() {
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
        let namespace = items
            .rank
            .map_or_else(String::new, |rank| format!("{rank}_"));
        let names = if items.tags.is_empty() {
            (0..body_count).map(|id| format!("body_{id}")).collect()
        } else {
            if items.tags.len() != body_count
                || items
                    .tags
                    .iter()
                    .collect::<std::collections::BTreeSet<_>>()
                    .len()
                    != body_count
            {
                return None;
            }
            items.tags.iter().map(i32::to_string).collect()
        };
        let mut children: Vec<Vec<Attachment>> = (0..body_count).map(|_| Vec::new()).collect();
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
        options.write(&mut assets, base, &mut mounts, &namespace)?;
        let mut present = vec![false; body_count];
        let mut meshes = vec![[false; 2]; model.shapes.len()];
        let mut materials = vec![false; model.materials.len()];
        for (i, instance) in model.instances.iter().enumerate() {
            let mesh_id = instance.mesh;
            let shape = &model.shapes[mesh_id];
            let id = shape.material;
            let owner = owners.get(i).copied().unwrap_or(0);
            present[owner] = true;
            meshes[mesh_id][usize::from(instance.wireframe)] = true;
            if items.visible_only && !shape.visible {
                continue;
            }
            let body = &mut children[owner];
            let wire = if instance.wireframe { "_wire" } else { "" };
            let mut prefix = format!(" ['shape_{namespace}{mesh_id}{wire}',");
            pose(&mut prefix, instance.frame)?;
            body.push(Attachment {
                prefix,
                material: id,
                dynamic: slots[mesh_id],
            });
        }
        if present.contains(&false) {
            return None;
        }
        for (mesh_id, variants) in meshes.into_iter().enumerate() {
            if variants == [false, false] {
                if slots[mesh_id].is_some() || mapped[mesh_id].is_some() {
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
                    "new_mat = make_bsdf_material('material_{namespace}{id}',({:?},{:?},{:?},1),\
                     metallic=0,transmission={:?},roughness=0,emissionRGB=(0,0,0,1))\n\
                     chrono_materials.append(new_mat)",
                    c.r,
                    c.g,
                    c.b,
                    1.0 - mat.opacity
                )
                .ok()?;
            }
            if let Some(slot) = slots[mesh_id] {
                dynamic[slot].1 = variants;
            } else {
                BlenderMesh {
                    mesh: mesh_id,
                    geometry: &shape.mesh,
                    colors: &[],
                    uv: mapped[mesh_id],
                }
                .write(
                    &mut assets,
                    variants,
                    options.wireframe_thickness,
                    false,
                    &namespace,
                )?;
            }
        }
        Some(Self {
            assets,
            children,
            links: vec![],
            link_size: 0.04,
            active: vec![true; body_count],
            names,
            namespace,
            dynamic,
            mounts,
            base: options.frame.map(|_| base),
            y_up,
            wireframe_thickness: options.wireframe_thickness,
            material_count: model.materials.len(),
            commands: vec![None; body_count],
            custom_data: String::new(),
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
        self.frame_with_meshes(poses, materials, &[])
    }

    /// Each updated mesh is emitted once, independently of its instance
    /// count. The previous frame and source VisualModel are never mutated.
    pub fn frame_with_meshes(
        &self,
        poses: &[Frame],
        materials: &[BlenderMaterial<'_>],
        meshes: &[BlenderMesh<'_>],
    ) -> Option<String> {
        if meshes.len() != self.dynamic.len()
            || poses.len() != self.children.len()
            || (!materials.is_empty() && materials.len() != self.material_count)
        {
            return None;
        }
        let mut text = String::new();
        for (id, mat) in materials.iter().enumerate() {
            mat.write(&mut text, id, &self.namespace)?;
            if text.len() > Self::MAX_BYTES {
                return None;
            }
        }
        let mut needed = vec![false; self.dynamic.len()];
        if !needed.is_empty() {
            for (body, &active) in self.children.iter().zip(&self.active) {
                if active {
                    for child in body {
                        if let Some(slot) = child.dynamic {
                            needed[slot] = true;
                        }
                    }
                }
            }
        }
        let (mut nv, mut nf) = (0usize, 0usize);
        for ((&(mesh_id, variants), mesh), emit) in self.dynamic.iter().zip(meshes).zip(needed) {
            nv = nv.checked_add(mesh.geometry.vertices().len())?;
            nf = nf.checked_add(mesh.geometry.faces().len())?;
            if mesh_id != mesh.mesh || nv > VisualModel::MAX_VERTICES || nf > VisualModel::MAX_FACES
            {
                return None;
            }
            if emit {
                mesh.write(
                    &mut text,
                    variants,
                    self.wireframe_thickness,
                    true,
                    &self.namespace,
                )?;
            } else {
                mesh.check_dynamic()?;
            }
        }
        commands::custom_block(&mut text, &self.custom_data);
        for (id, (&frame, children)) in poses.iter().zip(&self.children).enumerate() {
            let f = self.body_pose(frame)?;
            if !self.active[id] {
                continue;
            }
            if !children.is_empty() {
                write!(text, "make_chrono_object_assetlist('{}',", self.names[id]).ok()?;
                pose(&mut text, f)?;
                text.push_str(",[\n");
                for child in children {
                    text.push_str(&child.prefix);
                    if child.dynamic.is_some_and(|i| !meshes[i].colors.is_empty()) {
                        text.push_str(",[]],\n");
                    } else {
                        let prefix = if materials.is_empty() { "" } else { "frame_" };
                        writeln!(
                            text,
                            ",['{prefix}material_{}{}']],",
                            self.namespace, child.material
                        )
                        .ok()?;
                    }
                    if text.len() > Self::MAX_BYTES {
                        return None;
                    }
                }
                text.push_str("])\n");
            }
            for mount in &self.mounts[id] {
                mount.update(&mut text, f)?;
            }
            if let Some(commands) = &self.commands[id] {
                text.push_str(commands);
                text.push('\n');
            }
            if text.len() > Self::MAX_BYTES {
                return None;
            }
        }
        self.write_links(&mut text, poses)?;
        Some(text)
    }
    fn body_pose(&self, frame: Frame) -> Option<Frame> {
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
        Some(f)
    }
}
