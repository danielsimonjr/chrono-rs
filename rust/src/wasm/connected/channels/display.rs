//! An instance keeps the last fixed-connectivity display buffer for partial edits.
use super::{index, read, DATA};
use crate::{
    color::Color,
    render::{builder, shapes},
    surface::IrrlichtMesh,
};
use std::cell::RefCell;

thread_local! {
    static FIXED:RefCell<Option<IrrlichtMesh>>=const{RefCell::new(None)};
}

fn pack(data: &mut Vec<f64>, buffers: &[IrrlichtMesh]) -> usize {
    data.clear();
    data.push(buffers.len() as f64);
    for b in buffers {
        data.extend([
            b.vertices().len() as f64,
            b.indices().len() as f64,
            f64::from(b.fixed_connectivity()),
            f64::from(b.wireframe),
            f64::from(b.backface_culling),
        ]);
        for bounds in [b.bounds(), b.current_bounds()] {
            data.extend(bounds.into_iter().flatten().map(f64::from));
        }
        data.extend(b.vertices().iter().flat_map(|v| v.position).map(f64::from));
        data.extend(b.vertices().iter().flat_map(|v| v.normal).map(f64::from));
        data.extend(b.vertices().iter().flat_map(|v| v.uv).map(f64::from));
        data.extend(b.vertices().iter().map(|v| f64::from(v.argb)));
        data.extend(b.indices().iter().copied().map(f64::from));
    }
    data.len()
}

fn render(
    data: &mut Vec<f64>,
    fixed: bool,
    wireframe: bool,
    cull: bool,
    edit: bool,
) -> Option<usize> {
    let mut src = data.as_slice();
    let asset = read(&mut src)?;
    if edit {
        if src.len() > 65536 {
            return None;
        }
        let ids = src.iter().map(|&x| index(x)).collect::<Option<Vec<_>>>()?;
        return FIXED.with_borrow_mut(|state| {
            let mesh = state.as_mut()?;
            mesh.update(&asset, &ids)
                .then(|| pack(data, std::slice::from_ref(mesh)))
        });
    }
    let mut buffers = if src.is_empty() {
        vec![asset.irrlicht_mesh(fixed, wireframe, cull)?]
    } else {
        let (rgba, left) = src.as_chunks::<4>();
        if fixed
            || !left.is_empty()
            || rgba.len() > 256
            || !src.iter().all(|x| (0.0..=1.0).contains(x))
        {
            return None;
        }
        let colors: Vec<_> = rgba.iter().map(|v| v.map(|c| c as f32)).collect();
        asset.irrlicht_materials(&colors)?
    };
    let len = pack(data, &buffers);
    FIXED.with_borrow_mut(|s| *s = if fixed { buffers.pop() } else { None });
    Some(len)
}

#[no_mangle]
pub extern "C" fn surface_irrlicht(fixed: bool, wireframe: bool, cull: bool, edit: bool) -> usize {
    DATA.with_borrow_mut(|data| render(data, fixed, wireframe, cull, edit).unwrap_or(0))
}

/// `CreateTrimeshColShape` (`kind` 0), `CreateTrimeshColAvgShape` (1) and `CreateTrimeshPbrMatShape` (2) of
/// `ShapeBuilder`. The input holds the mesh, then the RGB default color or the U and V texture scale of each
/// material. The output holds the number of meshes, then for each its vertex and index count, positions,
/// normals, texture coordinates, RGBA and indices. Returns the length, 0 when refused.
#[no_mangle]
pub extern "C" fn surface_vsg(kind: u32) -> usize {
    DATA.with_borrow_mut(|data| {
        let mut src = data.as_slice();
        let Some(asset) = read(&mut src) else {
            return 0;
        };
        let meshes = match (kind, src) {
            (0 | 1, &[r, g, b]) if [r, g, b].iter().all(|c| (0.0..=1.0).contains(c)) => {
                let color = Color::new(r as f32, g as f32, b as f32);
                let build = [builder::color_soup, builder::color_smooth][kind as usize];
                build(&asset, color).map(|m| vec![m])
            }
            (2, scales) => {
                let (pairs, rest) = scales.as_chunks::<2>();
                (rest.is_empty())
                    .then(|| builder::material_meshes(&asset, pairs))
                    .flatten()
            }
            _ => None,
        };
        let Some(meshes) = meshes else { return 0 };
        data.clear();
        data.push(meshes.len() as f64);
        for m in &meshes {
            let g = &m.geometry;
            data.extend([g.positions.len() as f64, g.indices.len() as f64]);
            data.extend(g.positions.iter().flatten().copied().map(f64::from));
            data.extend(g.normals.iter().flatten().copied().map(f64::from));
            data.extend(g.uv.iter().flatten().copied().map(f64::from));
            data.extend(m.colors.iter().flatten().copied().map(f64::from));
            data.extend(g.indices.iter().copied().map(f64::from));
        }
        data.len()
    })
}

/// `createFrameSymbol`: the input holds the darkness and the RGB of the X, Y and Z axis. The output holds the
/// two points and the two colors of each axis, 36 values; 0 when refused.
#[no_mangle]
pub extern "C" fn vsg_frame_symbol() -> usize {
    DATA.with_borrow_mut(|data| {
        let Some((&darkness, rgb)) = data.split_first().filter(|(_, c)| c.len() == 9) else {
            return 0;
        };
        let color = |i: usize| {
            let [r, g, b] = [0, 1, 2].map(|j| rgb[3 * i + j] as f32);
            Color::new(r, g, b)
        };
        let Some(colors) = builder::axis_colors(darkness as f32, [0, 1, 2].map(color)) else {
            return 0;
        };
        data.clear();
        for (points, ends) in shapes::unit_axes().into_iter().zip(colors) {
            data.extend(points.iter().flat_map(|p| [p.x, p.y, p.z]));
            data.extend(ends.iter().flat_map(|c| [c.r, c.g, c.b]).map(f64::from));
        }
        data.len()
    })
}
