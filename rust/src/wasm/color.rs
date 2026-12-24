//! ChColor conversions and ChColormap for JavaScript.
use super::geometry::{DATA, INPUT};
use crate::color::{Color, Colormap};

/// Applies operation `op` and writes three values; returns 3, or 0 for an
/// unknown operation or colormap. 0 RGB2HSV(a, b, c); 1 HSV2RGB(a, b, c);
/// 2 Interp(rgb a..c, rgb d..f, fraction g) clamped as documented, 3 as
/// compiled; 4 Mix(rgb a..c, rgb d..f); 5 colormap a Get(b, c, d) with the
/// full tables, 6 as compiled (Get(b) is c = 0, d = 1).
#[no_mangle]
pub extern "C" fn color_op(
    op: u32,
    a: f64,
    b: f64,
    c: f64,
    d: f64,
    e: f64,
    f: f64,
    g: f64,
) -> usize {
    let rgb = |x: f64, y: f64, z: f64| Color::new(x as f32, y as f32, z as f32);
    let map = || {
        Colormap::ALL
            .get(a as usize)
            .filter(|_| a >= 0.0 && a.fract() == 0.0)
            .copied()
    };
    let out = match op {
        0 => Some(rgb(a, b, c).to_hsv().map(f64::from)),
        1 => {
            let c = Color::from_hsv([a as f32, b as f32, c as f32]);
            Some([c.r, c.g, c.b].map(f64::from))
        }
        2..=6 => {
            let c = match op {
                2 => Some(rgb(a, b, c).interp(rgb(d, e, f), g)),
                3 => Some(rgb(a, b, c).interp_compiled(rgb(d, e, f), g)),
                4 => Some(rgb(a, b, c).mix(rgb(d, e, f))),
                5 => map().map(|m| m.sample_range(b, c, d)),
                _ => map().map(|m| m.sample_range_compiled(b, c, d)),
            };
            c.map(|c| [c.r, c.g, c.b].map(f64::from))
        }
        _ => None,
    };
    let Some(out) = out else { return 0 };
    DATA.with(|data| data.replace(out.to_vec()));
    3
}

/// Copies GetTypeAsString (`which` 0), GetDataFilename (1) or
/// GetImageFilename (2) of colormap `map` to the input buffer and returns
/// its length; 0 for an unknown map or string.
#[no_mangle]
pub extern "C" fn colormap_text(map: u32, which: u32) -> usize {
    let Some(&m) = Colormap::ALL.get(map as usize) else {
        return 0;
    };
    let text = match which {
        0 => m.type_name(),
        1 => m.data_filename(),
        2 => m.image_filename(),
        _ => return 0,
    };
    INPUT.with(|p| p.replace(text.as_bytes().to_vec()));
    text.len()
}
