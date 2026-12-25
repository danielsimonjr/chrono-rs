//! Packed input records and independent vertex channels for Irrlicht glyphs.
use super::geometry::DATA;
use crate::{
    color::Color,
    glyphs::{GlyphBuffer, Glyphs},
    math::{Frame, Quat, Vec3},
};

fn xyz(v: &[f64]) -> Vec3 {
    Vec3::new(v[0], v[1], v[2])
}
fn frame(v: &[f64]) -> Frame {
    Frame {
        position: xyz(v),
        rotation: Quat::new(v[3], v[4], v[5], v[6]),
    }
}
fn rgb(v: &[f64]) -> Option<Color> {
    v.iter()
        .all(|c| (0.0..=1.0).contains(c))
        .then(|| Color::new(v[0] as f32, v[1] as f32, v[2] as f32))
}

fn read(mode: usize, data: &[f64]) -> Option<Glyphs> {
    let (width, vertices) = *[(6, 24), (9, 3), (7, 9), (10, 9)].get(mode)?;
    let rows = data.chunks_exact(width);
    if !rows.remainder().is_empty() || rows.len() > 65536 / vertices {
        return None;
    }
    Some(match mode {
        0 => Glyphs::Points(
            rows.map(|v| Some((xyz(v), rgb(&v[3..])?)))
                .collect::<Option<_>>()?,
        ),
        1 => Glyphs::Vectors(
            rows.map(|v| Some((xyz(v), xyz(&v[3..]), rgb(&v[6..])?)))
                .collect::<Option<_>>()?,
        ),
        2 => Glyphs::Frames(rows.map(frame).collect()),
        _ => Glyphs::Tensors(rows.map(|v| (frame(v), xyz(&v[7..]))).collect()),
    })
}

/// Writes the buffer to the number buffer and returns the count.
pub(super) fn emit(view: GlyphBuffer) -> usize {
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend([
            view.positions.len() as f64,
            f64::from(view.wireframe),
            f64::from(view.zbuffer_hide),
        ]);
        data.extend(view.bounds.into_iter().flatten().map(f64::from));
        data.extend(view.positions.into_iter().flatten().map(f64::from));
        data.extend(view.normals.into_iter().flatten().map(f64::from));
        data.extend(view.uv.into_iter().flatten().map(f64::from));
        data.extend(view.argb.into_iter().map(f64::from));
        data.extend(view.indices.into_iter().map(f64::from));
        data.len()
    })
}

#[no_mangle]
pub extern "C" fn glyphs_irrlicht(mode: usize, size: f64, vector_scale: f64, depth: bool) -> usize {
    let glyphs = DATA.with_borrow(|data| read(mode, data));
    let view = glyphs.and_then(|g| g.irrlicht(size, vector_scale, depth));
    view.map_or(0, emit)
}
