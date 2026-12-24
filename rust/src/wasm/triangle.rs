//! Each Wasm instance owns its surface tree and accepts in-place refits.
use super::geometry::{read_surface, DATA};
use crate::{
    math::Vec3,
    surface::{ClosestPoint, SurfaceIndex, Triangle},
};
use std::cell::RefCell;

thread_local! {
    static TREE: RefCell<Option<SurfaceIndex>>=const {RefCell::new(None)};
}

fn xyz(p: Vec3) -> [f64; 3] {
    [p.x, p.y, p.z]
}

fn write(out: &mut Vec<f64>, point: ClosestPoint) -> usize {
    out.extend(xyz(point.point));
    out.push(point.distance);
    out.extend(point.weights);
    out.len()
}

#[no_mangle]
pub extern "C" fn triangle_query(x: f64, y: f64, z: f64) -> usize {
    DATA.with_borrow_mut(|out| {
        let (rows, []) = out.as_chunks::<3>() else {
            return 0;
        };
        let Ok(vertices) = <&[[f64; 3]; 3]>::try_from(rows) else {
            return 0;
        };
        let Some(hit) =
            Triangle(vertices.map(|[x, y, z]| Vec3::new(x, y, z))).query(Vec3::new(x, y, z))
        else {
            return 0;
        };
        out.clear();
        for v in [hit.bounds.min, hit.bounds.max, hit.barycenter] {
            out.extend(xyz(v));
        }
        out.extend([
            hit.area,
            hit.degenerate as u8 as f64,
            hit.normal.is_some() as u8 as f64,
        ]);
        out.extend(xyz(hit.normal.unwrap_or_default()));
        if let Some(proj) = hit.plane {
            out.extend([
                proj.height,
                proj.uv[0],
                proj.uv[1],
                proj.inside as u8 as f64,
            ]);
            out.extend(xyz(proj.point));
        } else {
            out.extend([0.; 7]);
        }
        write(out, hit.closest)
    })
}

#[no_mangle]
pub extern "C" fn surface_index(nv: usize, nt: usize) -> bool {
    let mesh = DATA.with_borrow(|input| {
        let mut data = &input[..];
        let mesh = read_surface(&mut data, nv, nt, 1 << 16)?;
        data.is_empty().then_some(mesh)
    });
    let Some(mesh) = mesh else { return false };
    TREE.set(Some(SurfaceIndex::new(mesh)));
    true
}

#[no_mangle]
pub extern "C" fn surface_refit() -> bool {
    TREE.with_borrow_mut(|tree| {
        let Some(index) = tree else {
            return false;
        };
        DATA.with_borrow(|input| {
            let (rows, []) = input.as_chunks::<3>() else {
                return false;
            };
            if rows.len() != index.mesh().vertices().len() {
                return false;
            }
            index
                .refit(rows.iter().map(|&[x, y, z]| Vec3::new(x, y, z)).collect())
                .is_ok()
        })
    })
}

#[no_mangle]
pub extern "C" fn surface_nearest(x: f64, y: f64, z: f64) -> usize {
    let Some(hit) = TREE.with_borrow(|t| t.as_ref()?.closest(Vec3::new(x, y, z))) else {
        return 0;
    };
    DATA.with_borrow_mut(|out| {
        out.clear();
        out.push(hit.face as f64);
        write(out, hit.closest)
    })
}
