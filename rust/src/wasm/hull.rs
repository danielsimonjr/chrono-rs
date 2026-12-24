use super::geometry::{surface_data, DATA, INPUT};
use crate::{
    math::Vec3,
    surface::{ConvexHull, HullPoints},
};
use std::cell::RefCell;

thread_local! {
    static HULL:RefCell<Option<ConvexHull>>=const{RefCell::new(None)};
}

fn xyz(p: Vec3) -> [f64; 3] {
    [p.x, p.y, p.z]
}

fn bounds(out: &mut Vec<f64>, cloud: &HullPoints) {
    let b = cloud.bounds();
    out.extend(xyz(b.min));
    out.extend(xyz(b.max));
}

#[no_mangle]
pub extern "C" fn surface_read_hulls() -> usize {
    let Some(clouds) =
        INPUT.with_borrow(|bytes| HullPoints::read(std::str::from_utf8(bytes).ok()?))
    else {
        return 0;
    };
    DATA.with_borrow_mut(|out| {
        out.clear();
        out.push(clouds.len() as f64);
        for cloud in &clouds {
            out.push(cloud.points().len() as f64);
            bounds(out, cloud);
            out.extend(cloud.points().iter().copied().flat_map(xyz));
        }
        out.len()
    })
}

fn input_cloud() -> Option<HullPoints> {
    DATA.with_borrow(|data| {
        let (rows, []) = data.as_chunks::<3>() else {
            return None;
        };
        if rows.len() > 4096 {
            return None;
        }
        HullPoints::new(rows.iter().map(|&[x, y, z]| Vec3::new(x, y, z)).collect())
    })
}

#[no_mangle]
pub extern "C" fn surface_bullet_hull(density: f64) -> usize {
    let Some((mesh, props)) = input_cloud().and_then(|cloud| cloud.bullet_solid(density)) else {
        return 0;
    };
    surface_data(&mesh);
    DATA.with_borrow_mut(|out| {
        out.push(props.mass);
        out.extend(xyz(props.center));
        out.extend(props.inertia.into_iter().flatten());
        out.len()
    })
}

#[no_mangle]
pub extern "C" fn surface_hull(density: f64) -> usize {
    let Some(cloud) = input_cloud() else {
        return 0;
    };
    let Some(hull) = cloud.triangulate() else {
        return 0;
    };
    let Some(props) = hull.mass_properties(density) else {
        return 0;
    };
    surface_data(hull.mesh());
    let count = DATA.with_borrow_mut(|out| {
        bounds(out, hull.cloud());
        out.push(props.mass);
        out.extend(xyz(props.center));
        out.extend(props.inertia.into_iter().flatten());
        out.extend(hull.source_ids().iter().map(|&i| i as f64));
        out.len()
    });
    HULL.with(|cell| cell.replace(Some(hull)));
    count
}

#[no_mangle]
pub extern "C" fn surface_hull_support(x: f64, y: f64, z: f64) -> i32 {
    HULL.with_borrow(|h| h.as_ref()?.cloud().support(Vec3::new(x, y, z)))
        .map_or(-1, |i| i as i32)
}

#[no_mangle]
pub extern "C" fn surface_hull_contains(x: f64, y: f64, z: f64, tolerance: f64) -> i32 {
    HULL.with_borrow(|h| h.as_ref()?.contains(Vec3::new(x, y, z), tolerance))
        .map_or(-1, i32::from)
}
