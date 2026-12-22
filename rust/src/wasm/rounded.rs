use super::geometry::{DATA, INPUT};
use crate::{
    geometry::{RoundedBox, RoundedCylinder},
    math::Vec3,
};

enum Shape {
    Box(RoundedBox),
    Cylinder(RoundedCylinder),
}

fn read(kind: u32) -> Option<Shape> {
    match kind {
        0 | 1 => DATA.with_borrow(|data| match (kind, data.as_slice()) {
            (0, &[x, y, z, s]) => RoundedBox::new(Vec3::new(x, y, z), s).map(Shape::Box),
            (1, &[r, h, s]) => RoundedCylinder::new(r, h, s).map(Shape::Cylinder),
            _ => None,
        }),
        2 => INPUT.with_borrow(|bytes| {
            let json = std::str::from_utf8(bytes).ok()?;
            RoundedBox::from_archive(json)
                .map(Shape::Box)
                .or_else(|| RoundedCylinder::from_archive(json).map(Shape::Cylinder))
        }),
        _ => None,
    }
}

#[no_mangle]
pub extern "C" fn rounded_properties(kind: u32, u: f64, v: f64, w: f64) -> usize {
    let (id, dims, sweep, properties, point, archive) = match read(kind) {
        Some(Shape::Box(b)) => {
            let Some(p) = b.evaluate(Vec3::new(u, v, w)) else {
                return 0;
            };
            (
                0.,
                b.lengths(),
                b.sphere_radius(),
                b.properties(),
                p,
                b.to_archive(),
            )
        }
        Some(Shape::Cylinder(c)) => (
            1.,
            Vec3::new(c.radius(), c.height(), 0.),
            c.sphere_radius(),
            c.properties(),
            Vec3::ZERO,
            c.to_archive(),
        ),
        None => return 0,
    };
    let n = archive.len();
    INPUT.set(archive.into_bytes());
    DATA.with_borrow_mut(|out| {
        out.clear();
        out.extend([
            id,
            dims.x,
            dims.y,
            dims.z,
            sweep,
            properties.effective_radius,
            properties.volume,
            properties.bounding_radius,
        ]);
        for p in [
            properties.gyration,
            properties.bounds.min,
            properties.bounds.max,
            properties.center,
            point,
        ] {
            out.extend([p.x, p.y, p.z]);
        }
        out.push(n as f64);
        out.len()
    })
}
