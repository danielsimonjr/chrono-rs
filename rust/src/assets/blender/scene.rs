//! Typed scene metadata for the Chrono Blender add-on.
use super::{pose, Frame, Quat, Vec3};
use crate::color::Color;
use std::fmt::Write;

/// Position, aim and up are body-local. Without an owner this is the
/// active, stationary world camera (use Vec3::Y for ChBlender::SetCamera).
#[derive(Clone, Copy, Debug)]
pub struct BlenderCamera {
    pub body: Option<usize>,
    pub position: Vec3,
    pub aim: Vec3,
    pub up: Vec3,
    pub angle_deg: f64,
    pub orthographic: bool,
}

/// A typed alternative to adding a point light via ChBlender's script hooks.
/// Unowned lights have a fixed world position. Energy is in watts.
#[derive(Clone, Copy, Debug)]
pub struct BlenderLight {
    pub body: Option<usize>,
    pub position: Vec3,
    pub color: Color,
    pub energy: f64,
    pub cast_shadow: bool,
}

/// Optional scene setup. An explicit frame overrides the Y/Z-up selection.
#[derive(Clone, Debug)]
pub struct BlenderScene {
    pub frame: Option<Frame>,
    pub resolution: Option<[u32; 2]>,
    pub wireframe_thickness: f64,
    pub item_axes: Option<f64>,
    pub asset_axes: Option<f64>,
    pub cameras: Vec<BlenderCamera>,
    pub lights: Vec<BlenderLight>,
    /// ChBlender::SetBackground, RGB in [0, 1], white by default. Written to
    /// the assets script as ChBlender.h:140 documents.
    pub background: Color,
    /// ChBlender::SetCustomBlenderCommandsScript: Python written verbatim to
    /// the assets script before the symbol settings, at most
    /// MAX_COMMAND_BYTES. Empty writes nothing.
    pub custom_script: String,
    /// The compiled ChBlender stores the background (ChBlender.cpp:47) but
    /// never writes it: with this flag no background is written.
    pub compiled_quirks: bool,
    /// ChBlender render output path, `<dir>/<base>anim/<picture>_######`
    /// (`OutputNames::render_path` of `SetBasePath` and `SetPictureFilebase`).
    /// Written to the assets script before the resolution, as the C++ class
    /// writes it; `None` writes nothing. A quote, a backslash or a control
    /// character is rejected: the C++ class writes the path raw into a quoted
    /// Python string.
    pub render_path: Option<String>,
    /// ChBlender::SetShowCOGs: show flag and symbol size, (false, 0.04) by
    /// default; see [BlenderScene::set_show_cogs]. Stored only: the compiled
    /// class never writes it and the Chrono importer has no COG symbol.
    pub cogs: (bool, f64),
}

impl Default for BlenderScene {
    fn default() -> Self {
        Self {
            frame: None,
            resolution: None,
            wireframe_thickness: 0.001,
            item_axes: None,
            asset_axes: None,
            cameras: Vec::new(),
            lights: Vec::new(),
            background: Color::new(1., 1., 1.),
            custom_script: String::new(),
            compiled_quirks: false,
            render_path: None,
            cogs: (false, 0.04),
        }
    }
}

impl BlenderScene {
    /// ChBlender::SetShowCOGs: the size changes only when `show` is true, as
    /// in ChBlender.cpp. Rejects a size that is not finite and positive with
    /// the setting unchanged.
    pub fn set_show_cogs(&mut self, show: bool, size: f64) -> Option<()> {
        if show && !positive(size) {
            return None;
        }
        self.cogs.0 = show;
        if show {
            self.cogs.1 = size;
        }
        Some(())
    }
}

pub(super) fn point_ok(v: Vec3) -> bool {
    [v.x, v.y, v.z].iter().all(|&x| (x as f32).is_finite())
}

#[derive(Debug)]
pub(super) enum Mount {
    Camera(String, Frame),
    Light(String, Vec3),
}

impl Mount {
    pub(super) fn update(&self, text: &mut String, frame: Frame) -> Option<()> {
        match self {
            Self::Camera(name, local) => {
                let world = frame * *local;
                if !point_ok(world.position) {
                    return None;
                }
                write!(text, "update_camera_coordinates('{name}',").ok()?;
                pose(text, world)?;
                text.push_str(")\n");
            }
            Self::Light(name, p) => {
                let world = frame.transform_point(*p);
                if !point_ok(world) {
                    return None;
                }
                let Vec3 { x, y, z } = world;
                writeln!(
                    text,
                    "chrono_cameras.objects['{name}'].location = ({x:?},{y:?},{z:?})"
                )
                .ok()?;
            }
        }
        Some(())
    }
}

fn positive(x: f64) -> bool {
    x > 0. && (x as f32).is_normal()
}

impl BlenderScene {
    pub(super) fn write(
        &self,
        text: &mut String,
        base: Frame,
        mounts: &mut [Vec<Mount>],
        namespace: &str,
    ) -> Option<()> {
        if self.cameras.len() > 1024
            || self.lights.len() > 1024
            || !positive(self.wireframe_thickness)
            || !point_ok(base.position)
            || self.custom_script.len() > super::commands::MAX_COMMAND_BYTES
        {
            return None;
        }
        super::commands::custom_block(text, &self.custom_script);
        let mut background = String::new();
        super::commands::background(&mut background, self.background)?;
        if !self.compiled_quirks {
            text.push_str(&background);
        }
        if let Some(path) = &self.render_path {
            if path
                .chars()
                .any(|c| c.is_control() || c == '\'' || c == '\\')
            {
                return None;
            }
            writeln!(text, "bpy.context.scene.render.filepath = '{path}'").ok()?;
        }
        if let Some([width, height]) = self.resolution {
            if !(4..=65536).contains(&width) || !(4..=65536).contains(&height) {
                return None;
            }
            writeln!(text, "bpy.context.scene.render.resolution_x = {width}").ok()?;
            writeln!(text, "bpy.context.scene.render.resolution_y = {height}").ok()?;
        }
        for (kind, size) in [("item", self.item_axes), ("asset", self.asset_axes)] {
            if let Some(x) = size {
                if !positive(x) {
                    return None;
                }
                writeln!(
                    text,
                    "chrono_view_{kind}_csys = True\nchrono_view_{kind}_csys_size = {x:?}"
                )
                .ok()?;
            }
        }
        let mut active = false;
        for (id, camera) in self.cameras.iter().enumerate() {
            let BlenderCamera {
                position,
                aim,
                up,
                angle_deg,
                orthographic,
                body,
            } = *camera;
            let d = position - aim;
            let length = d.norm();
            if !point_ok(position)
                || !point_ok(aim)
                || !point_ok(up)
                || !positive(length)
                || !positive(up.norm())
                || !(0.0..180.0).contains(&angle_deg)
            {
                return None;
            }
            let z = d / length;
            let x = (up / up.norm()).cross(z);
            if x.norm() < 1e-12 {
                return None;
            }
            let x = x.normalized();
            let rotation = Quat::from_axes(x, z.cross(x), z);
            let name = if body.is_none() {
                if active {
                    return None;
                }
                active = true;
                String::from("default_camera")
            } else {
                format!("camera_{namespace}{id}")
            };
            writeln!(
                text,
                "bpy.ops.object.camera_add(enter_editmode=False, location=(0, 0, 0), scale=(1, 1, 1))\n\
                 new_object = bpy.context.object\n\
                 new_object.name = '{name}'\n\
                 new_object.data.lens_unit='FOV'"
            ).ok()?;
            let angle = angle_deg.to_radians();
            if orthographic {
                // ChBlender uses half the frustum width as the scale.
                let scale = length * (0.5 * angle).tan();
                if !positive(scale) {
                    return None;
                }
                writeln!(
                    text,
                    "new_object.data.type='ORTHO'\nnew_object.data.ortho_scale={scale:?}"
                )
                .ok()?;
            } else {
                // Blender's Camera.angle RNA hard limits, in radians.
                if !(0.006405358202755451..=3.016749143600464).contains(&angle) {
                    return None;
                }
                writeln!(
                    text,
                    "new_object.data.type='PERSP'\nnew_object.data.angle={angle:?}"
                )
                .ok()?;
            }
            text.push_str("chrono_cameras.objects.link(new_object)\nbpy.context.scene.collection.objects.unlink(new_object)\n");
            let mount = Mount::Camera(name, Frame::new(position, rotation));
            if let Some(index) = body {
                mounts.get_mut(index)?.push(mount)
            } else {
                mount.update(text, base)?;
                text.push_str("bpy.context.scene.camera = new_object\n");
            }
        }
        for (id, light) in self.lights.iter().enumerate() {
            let BlenderLight {
                body,
                position,
                color,
                energy,
                cast_shadow,
            } = *light;
            let Color { r, g, b } = color;
            if !point_ok(position)
                || ![r, g, b].iter().all(|v| (0.0..=1.0).contains(v))
                || energy < 0.
                || !(energy as f32).is_finite()
            {
                return None;
            }
            let name = format!("light_{namespace}{id}");
            let shadow = if cast_shadow { "True" } else { "False" };
            writeln!(
                text,
                "lamp = bpy.data.lights.new('{name}', 'POINT')\n\
                 lamp.color = ({r:?},{g:?},{b:?})\n\
                 lamp.energy = {energy:?}\n\
                 lamp.use_shadow = {shadow}\n\
                 chrono_cameras.objects.link(bpy.data.objects.new('{name}',lamp))"
            )
            .ok()?;
            let mount = Mount::Light(name, position);
            if let Some(index) = body {
                mounts.get_mut(index)?.push(mount)
            } else {
                mount.update(text, base)?;
            }
        }
        Some(())
    }
}
