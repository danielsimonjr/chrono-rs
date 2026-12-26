//! `WaveView` for `createTdpfWaveView` of chrono.mjs.
use super::geometry::DATA;
use crate::{
    color::Colormap,
    tdpf::{
        view::{ColorMode, WaveMeshParams, WaveView},
        waves::{WaveComponent, WaveField, MAX_COMPONENTS},
    },
};
use std::cell::RefCell;

thread_local! {
    static VIEW: RefCell<Option<(WaveView, WaveField)>> = const { RefCell::new(None) };
}

// Largest number of vertices times wave components, a few seconds for each update.
const MAX_WORK: usize = 1 << 27;

fn create(data: &[f64]) -> Option<(WaveView, WaveField)> {
    let (v, rest) = data.split_at_checked(14)?;
    let (rows, []) = rest.as_chunks::<5>() else {
        return None;
    };
    let resolution = v[5] as usize;
    let finite = data.iter().all(|x| x.is_finite());
    if !finite || rows.len() > MAX_COMPONENTS || v[0] < 0. {
        return None;
    }
    let mut view = WaveView::new(WaveMeshParams {
        center: [v[1], v[2]],
        size: [v[3], v[4]],
        resolution,
        wireframe: v[6] != 0.,
        mode: *ColorMode::ALL.get(v[7] as usize)?,
        range: [v[8], v[9]],
        colormap: *Colormap::ALL.get(v[10] as usize)?,
        opacity: v[11] as f32,
    })?;
    (resolution * resolution)
        .checked_mul(rows.len())
        .filter(|&work| work <= MAX_WORK)?;
    if v[12] != 0. {
        view.set_compiled_quirks();
    }
    // Zero keeps the default.
    (v[13] == 0. || view.set_update_frequency(v[13])).then_some(())?;
    let components = (rows.iter())
        .map(|&[omega, k, direction, amplitude, phase]| WaveComponent {
            omega,
            k,
            direction,
            amplitude,
            phase,
        })
        .collect();
    let depth = v[0];
    Some((view, WaveField { components, depth }))
}

/// Create the view. Input: depth (0 for deep water), center, size and resolution of the grid, wireframe flag, color
/// mode with its range, colormap, opacity, compiled-quirks flag and update frequency (0 for the default); then the
/// angular frequency, wave number, direction, amplitude and phase of each wave component. Returns the number of
/// triangles, or -1 (the previous view kept) for invalid input.
#[no_mangle]
pub extern "C" fn tdpf_wave_view_create() -> i32 {
    let input = DATA.with_borrow_mut(std::mem::take);
    match create(&input) {
        Some(new) => {
            let triangles = new.0.mesh().faces().len() as i32;
            VIEW.set(Some(new));
            triangles
        }
        None => -1,
    }
}

/// Follow the waves at `time` (s). Returns 1 after an update, 0 without one and -1 without a view or for a time that is
/// not finite.
#[no_mangle]
pub extern "C" fn tdpf_wave_view_update(time: f64) -> i32 {
    VIEW.with_borrow_mut(|slot| match slot {
        Some((view, waves)) if time.is_finite() => i32::from(view.update(waves, time)),
        _ => -1,
    })
}

/// Hide (0) or show (1) the surface; other values keep it. Returns whether it is visible, or -1 without a view.
#[no_mangle]
pub extern "C" fn tdpf_wave_view_visible(visible: i32) -> i32 {
    VIEW.with_borrow_mut(|slot| {
        let Some((view, _)) = slot else { return -1 };
        if matches!(visible, 0 | 1) {
            view.set_visible(visible == 1);
        }
        i32::from(view.is_visible())
    })
}

/// Publish the corners of the triangles: part 0 positions (3 values each), 1 normals (3), 2 texture coordinates (2),
/// 3 colors with alpha (4); or part 4, the edges of the triangles: two points and two colors (12). Returns the count, or 0 without a view or for another part.
#[no_mangle]
pub extern "C" fn tdpf_wave_view_mesh(part: u32) -> usize {
    let flat = |v: &[f32]| v.iter().map(|&x| f64::from(x)).collect::<Vec<_>>();
    let out = VIEW.with_borrow(|slot| {
        let (view, _) = slot.as_ref()?;
        Some(match part {
            0 => flat(view.geometry().positions.as_flattened()),
            1 => flat(view.geometry().normals.as_flattened()),
            2 => flat(view.geometry().uv.as_flattened()),
            3 => flat(view.corner_colors().as_flattened()),
            4 => {
                let (segments, colors) = view.lines();
                let ends = segments.iter().zip(&colors).flat_map(|([a, b], [c, d])| {
                    let [r, g, b2, u, v, w] = [c.r, c.g, c.b, d.r, d.g, d.b].map(f64::from);
                    [a.x, a.y, a.z, b.x, b.y, b.z, r, g, b2, u, v, w]
                });
                ends.collect()
            }
            _ => return None,
        })
    });
    let out = out.unwrap_or_default();
    let count = out.len();
    if count > 0 {
        DATA.set(out);
    }
    count
}
