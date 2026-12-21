//! Extra packet before the Blender scene header. Eleven style values,
//! then each frame's count and contiguous world-space [point A, normal, force].
use super::{super::geometry::index, scene::flag};
use crate::{
    assets::{BlenderContact, BlenderContacts, ContactGlyph, GlyphScale},
    color::Color,
    math::Vec3,
};

#[no_mangle]
pub extern "C" fn visual_blender_contacts(
    owners: usize,
    bodies: usize,
    y_up: bool,
    frames: usize,
    values: usize,
) -> usize {
    if values < 11 {
        return 0;
    }
    super::export_blender(owners, bodies, y_up, Some(frames), true, [values, 0, 0, 0])
}

pub(super) struct Frames<'a> {
    pub(super) style: BlenderContacts,
    data: &'a [f64],
}

fn scale(kind: f64, value: f64) -> Option<GlyphScale> {
    Some(if flag(kind)? {
        GlyphScale::Force(value)
    } else {
        GlyphScale::Constant(value)
    })
}

impl<'a> Frames<'a> {
    pub(super) fn read(mut data: &'a [f64], frames: usize) -> Option<Self> {
        let [kind, lmode, l, wmode, w, constant, r, g, b, lo, hi] =
            *data.split_off(..11)?.first_chunk::<11>()?;
        if frames > 1_000_000
            || data.len() < frames
            || data.len() > frames + 900_000
            || ![r, g, b].iter().all(|v| (0.0..=1.0).contains(v))
        {
            return None;
        }
        let width = scale(wmode, w)?;
        let glyph = match kind {
            0. | 1. => ContactGlyph::Vector {
                length: scale(lmode, l)?,
                width,
                tip: flag(kind)?,
            },
            2. if lmode == 0. && l == 0. => ContactGlyph::Sphere { size: width },
            _ => return None,
        };
        let color = flag(constant)?.then(|| Color::new(r as f32, g as f32, b as f32));
        Some(Self {
            style: BlenderContacts {
                glyph,
                color,
                range: [lo, hi],
            },
            data,
        })
    }
    pub(super) fn next(&mut self) -> Option<Vec<BlenderContact>> {
        let n = index(*self.data.split_off_first()?)?;
        if n > 100_000 {
            return None;
        }
        Some(
            self.data
                .split_off(..9 * n)?
                .as_chunks::<9>()
                .0
                .iter()
                .map(|&[x, y, z, i, j, k, u, v, w]| BlenderContact {
                    point_a: Vec3::new(x, y, z),
                    normal: Vec3::new(i, j, k),
                    force: Vec3::new(u, v, w),
                })
                .collect(),
        )
    }
    pub(super) fn finished(self) -> bool {
        self.data.is_empty()
    }
}
