//! Optional connected mesh data precedes a fixed-width property record.
use super::geometry::{surface_data, DATA, INPUT};
use crate::{
    geometry::{Cone, Ellipsoid, QuadricProperties},
    math::Vec3,
    surface::TriangleMesh,
};

enum Shape {
    Cone(Cone),
    Ellipsoid(Ellipsoid),
}

fn read(kind: u32) -> Option<Shape> {
    match kind {
        0 | 1 => DATA.with_borrow(|data| match (kind, data.as_slice()) {
            (0, &[r, h]) => Cone::new(r, h).map(Shape::Cone),
            (1, &[x, y, z]) => Ellipsoid::new(Vec3::new(x, y, z)).map(Shape::Ellipsoid),
            _ => None,
        }),
        2 => INPUT.with_borrow(|bytes| {
            let json = std::str::from_utf8(bytes).ok()?;
            Cone::from_archive(json)
                .map(Shape::Cone)
                .or_else(|| Ellipsoid::from_archive(json).map(Shape::Ellipsoid))
        }),
        _ => None,
    }
}

struct Output {
    cone: bool,
    dims: Vec3,
    properties: QuadricProperties,
    archive: String,
    mesh: Option<TriangleMesh>,
}

fn sample(kind: u32, n: usize, bands: usize) -> Option<Output> {
    match read(kind)? {
        Shape::Cone(c) if bands == 0 => Some(Output {
            cone: true,
            dims: Vec3::new(c.radius(), c.height(), 0.),
            properties: c.properties(),
            archive: c.to_archive(),
            mesh: if n == 0 { None } else { Some(c.mesh(n)?) },
        }),
        Shape::Ellipsoid(e) => Some(Output {
            cone: false,
            dims: e.axes(),
            properties: e.properties(),
            archive: e.to_archive(),
            mesh: if n == 0 && bands == 0 {
                None
            } else {
                Some(e.mesh(n, bands)?)
            },
        }),
        _ => None,
    }
}

#[no_mangle]
pub extern "C" fn quadric_properties(kind: u32, n: usize, bands: usize) -> usize {
    let Some(out) = sample(kind, n, bands) else {
        return 0;
    };
    let len = out.archive.len();
    INPUT.set(out.archive.into_bytes());
    let count = out.mesh.as_ref().map_or(0, surface_data);
    DATA.with_borrow_mut(|data| {
        data.truncate(count);
        let p = out.properties;
        data.push(if out.cone { 0. } else { 1. });
        for v in [
            out.dims,
            p.gyration,
            p.chrono_gyration,
            p.center,
            p.chrono_barycenter,
            p.bounds.min,
            p.bounds.max,
        ] {
            data.extend([v.x, v.y, v.z]);
        }
        data.extend([p.volume, p.bounding_radius, len as f64]);
        data.len()
    })
}
