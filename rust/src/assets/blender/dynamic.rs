//! ChVisualShapeTriangleMesh data shared by static and mutable assets.
use super::{BlenderExport, BlenderUv};
use crate::{assets::mutable::valid_colors, color::Color, math::Vec3, surface::TriangleMesh};
use std::fmt::Write;

/// A full local mesh snapshot. Positions and face indices may both change.
/// Optional RGB values per vertex select the importer's chrono_color material
/// in place of the base material. An empty slice restores the base material.
#[derive(Clone, Copy, Debug)]
pub struct BlenderMesh<'a> {
    pub mesh: usize,
    pub geometry: &'a TriangleMesh,
    pub colors: &'a [Color],
    pub uv: Option<&'a BlenderUv>,
}

impl BlenderMesh<'_> {
    // Hidden snapshots must still be valid even when we skip script generation.
    pub(super) fn check_dynamic(&self) -> Option<()> {
        if !valid_colors(self.colors, self.geometry.vertices().len())
            || self
                .geometry
                .vertices()
                .iter()
                .any(|&p| !super::scene::point_ok(p))
        {
            return None;
        }
        if let Some(layer) = self.uv {
            if layer.mesh != self.mesh
                || layer
                    .faces(self.geometry)?
                    .iter()
                    .flatten()
                    .any(|&i| i >= layer.coords.len())
            {
                return None;
            }
        }
        Some(())
    }

    pub(super) fn write(
        &self,
        assets: &mut String,
        variants: [bool; 2],
        wireframe_thickness: f64,
        dynamic: bool,
        namespace: &str,
    ) -> Option<()> {
        let Self {
            mesh: mesh_id,
            geometry,
            colors,
            uv,
        } = *self;
        if uv.is_some_and(|m| m.mesh != mesh_id) || !valid_colors(colors, geometry.vertices().len())
        {
            return None;
        }
        let collection = if dynamic {
            "chrono_frame_assets"
        } else {
            "chrono_assets"
        };
        assets.push_str("verts = [\n");
        for &point in geometry.vertices() {
            if dynamic && !super::scene::point_ok(point) {
                return None;
            }
            let Vec3 { x, y, z } = point;
            writeln!(assets, "({x:?},{y:?},{z:?}),").ok()?;
            if assets.len() > BlenderExport::MAX_BYTES {
                return None;
            }
        }
        assets.push_str("]\nfaces = [\n");
        for [a, b, c] in geometry.faces() {
            writeln!(assets, "({a},{b},{c}),").ok()?;
            if assets.len() > BlenderExport::MAX_BYTES {
                return None;
            }
        }
        writeln!(
            assets,
            "]
new_mesh = bpy.data.meshes.new('mesh_{namespace}{mesh_id}')
new_mesh.from_pydata(verts, [], faces)
new_mesh.update()
new_mesh.polygons.foreach_set('use_smooth', [True] * len(faces))
new_mesh.materials.append(None)"
        )
        .ok()?;
        if let Some(layer) = uv {
            layer.write(assets, geometry)?;
        }
        // Blender stores modifiers on objects. Both display styles can
        // therefore share the same geometry and material slot.
        for (used, suffix) in variants.into_iter().zip(["", "_wire"]) {
            if !used {
                continue;
            }
            writeln!(
                assets,
                "new_object = bpy.data.objects.new('shape_{namespace}{mesh_id}{suffix}', new_mesh)\n\
                    new_object.modifiers.new(name='edgesplit', type='EDGE_SPLIT')"
            )
            .ok()?;
            if !suffix.is_empty() {
                writeln!(
                    assets,
                    "new_object.modifiers.new(name='wireframe', type='WIREFRAME').thickness = {:?}",
                    wireframe_thickness
                )
                .ok()?;
            }
            writeln!(assets, "{collection}.objects.link(new_object)").ok()?;
            if !colors.is_empty() && (suffix.is_empty() || !variants[0]) {
                assets.push_str("meshsetting = setup_meshsetting(new_object)\ncolors = [\n");
                for Color { r, g, b } in colors {
                    writeln!(assets, "({r:?},{g:?},{b:?}),").ok()?;
                    if assets.len() > BlenderExport::MAX_BYTES {
                        return None;
                    }
                }
                writeln!(assets, "]\n\
                        add_mesh_data_vectors(new_object, colors, 'chrono_color', mdomain='POINT')\n\
                        setup_property_color(meshsetting, 'chrono_color', matname='mat_{namespace}{mesh_id}{suffix}_col')\n\
                        update_meshsetting_color_material(new_object, meshsetting, 'chrono_color')").ok()?;
            }
        }
        if assets.len() > BlenderExport::MAX_BYTES {
            return None;
        }

        Some(())
    }
}
