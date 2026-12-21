//! XY point cloud to raw indices or a connected surface with normal indices.
use super::geometry::{surface_data_with_normals, DATA};
use crate::{
    math::Vec3,
    surface::{bowyer_watson, ConnectedAsset, MAX_DELAUNAY_POINTS},
};

fn points() -> Option<Vec<Vec3>> {
    DATA.with_borrow(|data| {
        let (rows, rest) = data.as_chunks::<3>();
        if !rest.is_empty() || rows.len() > MAX_DELAUNAY_POINTS {
            return None;
        }
        Some(rows.iter().map(|&[x, y, z]| Vec3::new(x, y, z)).collect())
    })
}

#[no_mangle]
pub extern "C" fn surface_bowyer_watson() -> usize {
    let Some(triangles) = points().and_then(|p| bowyer_watson(&p).ok()) else {
        return 0;
    };
    DATA.with_borrow_mut(|out| {
        out.clear();
        // A successful empty triangulation still returns its count.
        out.push(triangles.len() as f64);
        for t in triangles {
            out.extend(t.map(|id| id as f64));
        }
        out.len()
    })
}

#[no_mangle]
pub extern "C" fn surface_delaunay(complete_hull: bool) -> usize {
    let build = if complete_hull {
        ConnectedAsset::delaunay_hull
    } else {
        ConnectedAsset::delaunay_2d
    };
    let Some(asset) = points().and_then(|p| build(&p).ok()) else {
        return 0;
    };
    surface_data_with_normals(&asset.mesh, &asset.normals);
    DATA.with_borrow_mut(|out| {
        for t in asset.normal_indices {
            out.extend(t.map(|id| id.map_or(-1., |i| i as f64)));
        }
        out.len()
    })
}
