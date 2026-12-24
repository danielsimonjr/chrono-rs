//! Optional header before the visual_blender_mapped packet.
use super::super::geometry::index;
use crate::{
    assets::{BlenderCamera, BlenderLight, BlenderScene},
    color::Color,
    math::{Frame, Quat, Vec3},
};

#[no_mangle]
pub extern "C" fn visual_blender_scene(
    owners: usize,
    bodies: usize,
    y_up: bool,
    frames: usize,
) -> usize {
    super::export_blender(owners, bodies, y_up, Some(frames), true, [0; 4])
}

pub(super) fn flag(x: f64) -> Option<bool> {
    match x {
        0. => Some(false),
        1. => Some(true),
        _ => None,
    }
}

fn owner(x: f64) -> Option<Option<usize>> {
    if x == -1. {
        Some(None)
    } else {
        Some(Some(index(x)?))
    }
}

pub(super) fn read(data: &mut &[f64]) -> Option<BlenderScene> {
    let [width, height, wire, item, asset, has_frame, n, m, cog_show, cog_size] =
        *data.split_off(..10)?.first_chunk::<10>()?;
    let (n, m) = (index(n)?, index(m)?);
    if n > 1024 || m > 1024 {
        return None;
    }
    let frame = if flag(has_frame)? {
        let [x, y, z, w, i, j, k] = *data.split_off(..7)?.first_chunk::<7>()?;
        Some(Frame {
            position: Vec3::new(x, y, z),
            rotation: Quat::new(w, i, j, k),
        })
    } else {
        None
    };
    let mut scene = BlenderScene {
        frame,
        resolution: if width == 0. && height == 0. {
            None
        } else {
            Some([index(width)? as u32, index(height)? as u32])
        },
        wireframe_thickness: wire,
        item_axes: (item != 0.).then_some(item),
        asset_axes: (asset != 0.).then_some(asset),
        ..Default::default()
    };
    scene.set_show_cogs(flag(cog_show)?, cog_size)?;
    for &[body, x, y, z, ax, ay, az, ux, uy, uz, angle_deg, ortho] in
        data.split_off(..12 * n)?.as_chunks::<12>().0
    {
        scene.cameras.push(BlenderCamera {
            body: owner(body)?,
            position: Vec3::new(x, y, z),
            aim: Vec3::new(ax, ay, az),
            up: Vec3::new(ux, uy, uz),
            angle_deg,
            orthographic: flag(ortho)?,
        });
    }
    for &[body, x, y, z, r, g, b, energy, shadow] in data.split_off(..9 * m)?.as_chunks::<9>().0 {
        if ![r, g, b].iter().all(|x| (0.0..=1.0).contains(x)) {
            return None;
        }
        scene.lights.push(BlenderLight {
            body: owner(body)?,
            position: Vec3::new(x, y, z),
            color: Color::new(r as f32, g as f32, b as f32),
            energy,
            cast_shadow: flag(shadow)?,
        });
    }
    Some(scene)
}
