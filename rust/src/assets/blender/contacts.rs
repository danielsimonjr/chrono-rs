//! Force glyphs for the Chrono Blender importer.
use super::{
    pose, scene::point_ok, BlenderExport, BlenderMaterial, BlenderMesh, Frame, Quat, Vec3, S,
};
use crate::{basis::Basis3, color::Color};
use std::fmt::Write;

/// World-space witness on A, normal from A to B, and reaction on B in N.
/// Blender draws at the first witness even when the two witnesses differ.
#[derive(Clone, Copy, Debug)]
pub struct BlenderContact {
    pub point_a: Vec3,
    pub normal: Vec3,
    pub force: Vec3,
}

impl From<&crate::physics::ContactReport> for BlenderContact {
    fn from(report: &crate::physics::ContactReport) -> Self {
        Self {
            point_a: report.hit.contact.point_a,
            normal: report.hit.contact.normal,
            force: report.force,
        }
    }
}

/// Absolute size in metres or factor in metres per newton.
#[derive(Clone, Copy, Debug)]
pub enum GlyphScale {
    Constant(f64),
    Force(f64),
}

impl GlyphScale {
    fn write(self, text: &mut String, name: &str) -> Option<()> {
        let (kind, value) = match self {
            Self::Constant(v) => ("CONST", v),
            Self::Force(v) => ("PROPERTY", v),
        };
        if value <= 0. || !(value as f32).is_normal() {
            return None;
        }
        write!(text, "{name}_type='{kind}', {name}_scale={value:?}, ").ok()?;
        if kind == "PROPERTY" {
            write!(text, "property_index_{name}=0, ").ok()?;
        }
        Some(())
    }
    fn size(self, norm: f64) -> f64 {
        match self {
            Self::Constant(x) => x,
            Self::Force(x) => norm * x,
        }
    }
}

/// The importer persists the first nonempty frame's settings until re-import.
#[derive(Clone, Copy, Debug)]
pub enum ContactGlyph {
    Vector {
        length: GlyphScale,
        width: GlyphScale,
        tip: bool,
    },
    Sphere {
        size: GlyphScale,
    },
}

/// None for color selects the importer's cool-to-warm scale for force magnitude.
#[derive(Clone, Copy, Debug)]
pub struct BlenderContacts {
    pub glyph: ContactGlyph,
    pub color: Option<Color>,
    pub range: [f64; 2],
}

impl Default for BlenderContacts {
    fn default() -> Self {
        Self {
            glyph: ContactGlyph::Vector {
                length: GlyphScale::Force(0.1),
                width: GlyphScale::Constant(0.001),
                tip: true,
            },
            color: Some(Color::new(1., 0., 0.)),
            range: [0., 10.],
        }
    }
}

impl BlenderContacts {
    fn settings(self) -> Option<String> {
        let (kind, length, width, tip) = match self.glyph {
            ContactGlyph::Vector { length, width, tip } => {
                ("VECTOR LOCAL", Some(length), width, tip)
            }
            // ChBlender currently emits VECTOR LOCAL even after SetShowContactsSpheres.
            // Use the importer's POINT glyph to honor the sphere setting.
            ContactGlyph::Sphere { size } => ("POINT", None, size, false),
        };
        let mut text =
            format!("    glyphsetting = setup_glyph_setting('contacts', glyph_type='{kind}', ");
        if let Some(scale) = length {
            text.push_str("dir_type='PROPERTY', property_index_dir=0, property_index_basis=1, ");
            scale.write(&mut text, "length")?;
        }
        width.write(&mut text, "width")?;
        if let Some(Color { r, g, b }) = self.color {
            if ![r, g, b].iter().all(|x| (0.0..=1.).contains(x)) {
                return None;
            }
            write!(
                text,
                "color_type='CONST', const_color=({r:?},{g:?},{b:?}), "
            )
            .ok()?;
        } else {
            text.push_str("color_type='PROPERTY', property_index_color=0, ");
        }
        let [lo, hi] = self.range;
        if !(lo as f32).is_finite() || !(hi as f32).is_finite() || lo as f32 >= hi as f32 {
            return None;
        }
        let tip = if tip { "True" } else { "False" };
        writeln!(text,"do_tip={tip})\n    setup_property_vector(glyphsetting, 'F', matname='contacts_color_F', \
            mcolormap='colormap_cooltowarm', min={lo:?}, max={hi:?}, per_instance=True)\n    \
            setup_property_quaternion(glyphsetting, 'loc_rot', matname='contacts_color_rot', per_instance=True)").ok()?;
        Some(text)
    }
}

impl BlenderExport {
    /// Append force symbols to the state script. Enable contact display in
    /// the importer and use the same style for all frames in one animation.
    /// Use frame_with_materials without contacts to disable the overlay.
    pub fn frame_with_contacts(
        &self,
        poses: &[Frame],
        materials: &[BlenderMaterial<'_>],
        contacts: &[BlenderContact],
        style: BlenderContacts,
    ) -> Option<String> {
        self.frame_with_mesh_contacts(poses, materials, &[], contacts, style)
    }

    /// Combine the full mesh snapshots and world contact symbols.
    pub fn frame_with_mesh_contacts(
        &self,
        poses: &[Frame],
        materials: &[BlenderMaterial<'_>],
        meshes: &[BlenderMesh<'_>],
        contacts: &[BlenderContact],
        style: BlenderContacts,
    ) -> Option<String> {
        if contacts.len() > 100_000 {
            return None;
        }
        let settings = style.settings()?;
        let mut text = self.frame_with_meshes(poses, materials, meshes)?;
        let mut wrote = false;
        for &BlenderContact {
            point_a,
            normal,
            force,
        } in contacts
        {
            let n = normal.norm();
            if !point_ok(point_a) || !point_ok(force) || !n.is_normal() {
                return None;
            }
            let basis = Basis3::from_axis_x(normal / n, None)?;
            let local = basis.inverse_transform(force)?;
            if [local.x, local.y, local.z].iter().all(|v| v.abs() <= 1e-8) {
                continue;
            }
            let norm = local.norm();
            let (length, width) = match style.glyph {
                ContactGlyph::Vector { length, width, .. } => (length.size(norm), width.size(norm)),
                ContactGlyph::Sphere { size } => (size.size(norm), 0.),
            };
            if norm > f64::from(f32::MAX).sqrt() || !point_ok(Vec3::new(length, width, 2. * width))
            {
                return None;
            }
            if !wrote {
                text.push_str("if chrono_view_contacts:\n    contacts = np.array([\n");
                wrote = true;
            }
            let q = basis.quaternion();
            writeln!(
                text,
                "        [{:?},{:?},{:?},{:?},{:?},{:?},{:?},{:?},{:?},{:?}],",
                point_a.x, point_a.y, point_a.z, q.w, q.x, q.y, q.z, local.x, local.y, local.z
            )
            .ok()?;
            if text.len() > Self::MAX_BYTES {
                return None;
            }
        }
        if wrote {
            text.push_str("    ])\n");
            text.push_str(&settings);
            text.push_str("    update_make_glyphs(glyphsetting, 'contacts',");
            let base = self.base.unwrap_or(if self.y_up {
                Frame {
                    position: Vec3::ZERO,
                    rotation: Quat::new(S, S, 0., 0.),
                }
            } else {
                Frame::IDENTITY
            });
            pose(&mut text, base)?;
            text.push_str(
                ", list(map(tuple,contacts[:,0:3])), list_attributes=[\
                ['F', list(map(tuple,contacts[:,7:10]))], \
                ['loc_rot', list(map(tuple,contacts[:,3:7]))]])\n",
            );
        }
        (text.len() <= Self::MAX_BYTES).then_some(text)
    }
}
