//! STEP text in INPUT. DATA contains instance count, then records of parent
//! index (-1 at a root), XYZ, WXYZ, volume, world center, path length and
//! ASCII path bytes. Zero indicates malformed or unsupported input.
use super::geometry::{DATA, INPUT};

#[no_mangle]
pub extern "C" fn parse_step() -> usize {
    read(None)
}

// Product tree only (step::parse_tree): volume and center are NaN.
#[no_mangle]
pub extern "C" fn parse_step_tree() -> usize {
    let shapes =
        INPUT.with_borrow(|bytes| crate::step::parse_tree(std::str::from_utf8(bytes).ok()?));
    shapes.map_or(0, |s| write(&s, None))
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
    write(&shapes, density)
}

fn write(shapes: &[crate::step::Shape], density: Option<f64>) -> usize {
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

// INPUT holds a pattern of `pattern_len` bytes, then the STEP text. DATA is
// the match count, then index, XYZ and WXYZ per match (ChCascadeDoc's
// GetNamedShape). Zero indicates malformed input or an invalid pattern.
#[no_mangle]
pub extern "C" fn find_step_shapes(
    pattern_len: usize,
    to_root: bool,
    compiled_quirks: bool,
) -> usize {
    let found = INPUT.with_borrow(|bytes| {
        let pattern = std::str::from_utf8(bytes.get(..pattern_len)?).ok()?;
        let shapes = crate::step::parse_tree(std::str::from_utf8(&bytes[pattern_len..]).ok()?)?;
        crate::step::find_named(&shapes, pattern, to_root, compiled_quirks)
    });
    let Some(found) = found else {
        return 0;
    };
    DATA.with_borrow_mut(|out| {
        out.clear();
        out.push(found.len() as f64);
        for (i, f) in found {
            let (p, q) = (f.position, f.rotation);
            out.extend([i as f64, p.x, p.y, p.z, q.w, q.x, q.y, q.z]);
        }
        out.len()
    })
}

// ChCascadeDoc::Dump text as character codes.
#[no_mangle]
pub extern "C" fn dump_step() -> usize {
    let text = INPUT.with_borrow(|bytes| {
        crate::step::dump(&crate::step::parse_tree(std::str::from_utf8(bytes).ok()?)?)
    });
    let Some(text) = text else {
        return 0;
    };
    DATA.with_borrow_mut(|out| {
        out.clear();
        out.extend(text.bytes().map(f64::from));
        out.len()
    })
}

// ChCascadeTriangulate settings: deflection (metres, or a fraction of the
// shape size when relative), relative flag and angular deflection.
#[no_mangle]
pub extern "C" fn tessellate_step(
    index: usize,
    deflection: f64,
    relative: bool,
    angular: f64,
) -> usize {
    let Some(settings) = crate::step::Triangulate::new(deflection, relative, angular) else {
        return 0;
    };
    let mesh = INPUT.with_borrow(|bytes| {
        crate::step::tessellate(std::str::from_utf8(bytes).ok()?, index, &settings)
    });
    mesh.as_ref().map_or(0, super::geometry::surface_data)
}
