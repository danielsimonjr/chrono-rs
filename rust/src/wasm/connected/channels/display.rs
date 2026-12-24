//! An instance keeps the last fixed-connectivity display buffer for partial edits.
use super::{index, read, DATA};
use crate::surface::IrrlichtMesh;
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
