//! STEP text in INPUT. DATA contains instance count, then records of parent
//! index (-1 at a root), XYZ, WXYZ, volume, world center, path length and
//! ASCII path bytes. Zero indicates malformed or unsupported input.
use super::geometry::{DATA, INPUT};

#[no_mangle]
pub extern "C" fn parse_step() -> usize {
    read(None)
}

// Preserve the original records and append 34 values to each only when
// requested: mass, world tensor, moments, world axes, local COM and tensor.
#[no_mangle]
pub extern "C" fn parse_step_density(density: f64) -> usize {
    if !density.is_finite() || density <= 0. {
        return 0;
    }
    read(Some(density))
}

fn read(density: Option<f64>) -> usize {
    let shapes = INPUT.with_borrow(|bytes| crate::step::parse(std::str::from_utf8(bytes).ok()?));
    let Some(shapes) = shapes else {
        return 0;
    };
    DATA.with_borrow_mut(|out| {
        out.clear();
        let fixed = if density.is_some() { 47 } else { 13 };
        let count = 1 + shapes.iter().map(|s| fixed + s.path.len()).sum::<usize>();
        if out.try_reserve_exact(count).is_err() {
            return 0;
        }
        out.push(shapes.len() as f64);
        for s in shapes {
            let p = s.frame.position;
            let q = s.frame.rotation;
            let c = s.center;
            out.extend([
                s.parent.map_or(-1., |i| i as f64),
                p.x,
                p.y,
                p.z,
                q.w,
                q.x,
                q.y,
                q.z,
                s.volume,
                c.x,
                c.y,
                c.z,
                s.path.len() as f64,
            ]);
            out.extend(s.path.bytes().map(f64::from));
            if let Some(density) = density {
                let Some(props) = s.mass_properties(density) else {
                    return 0;
                };
                let Some(local) = s.local_mass_properties(density) else {
                    return 0;
                };
                let Some((m, axes)) = props.principal() else {
                    return 0;
                };
                out.push(props.mass);
                out.extend_from_slice(props.inertia.as_flattened());
                out.extend([m.x, m.y, m.z]);
                out.extend_from_slice(axes.as_flattened());
                out.extend([local.com.x, local.com.y, local.com.z]);
                out.extend_from_slice(local.inertia.as_flattened());
            }
        }
        out.len()
    })
}

#[no_mangle]
pub extern "C" fn tessellate_step(index: usize, segments: usize) -> usize {
    let mesh = INPUT.with_borrow(|bytes| {
        crate::step::tessellate(std::str::from_utf8(bytes).ok()?, index, segments)
    });
    mesh.as_ref().map_or(0, super::geometry::surface_data)
}
