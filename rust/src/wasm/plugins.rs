//! Views of `render/plugins.rs` for the display scene in `wasm/render.rs`.
use super::{
    display::{section, Reader},
    render::{frame, id, rgb, with, xyz, NONE},
};
use crate::{
    color::{Color, Colormap},
    math::Quat,
    render::plugins::{
        increment_pose, BeamData, Bond, Colors, FlexibleBody, FlexibleData, ForceNetwork,
        ModalView, NetworkSettings, Quantity, Shape,
    },
};

/// Plugins of a scene.
#[derive(Default)]
pub(super) struct Plugins {
    networks: Vec<ForceNetwork>,
    modes: Option<ModalView>,
    bodies: Vec<FlexibleBody>,
}

/// Add a force network to the scene.
#[no_mangle]
pub extern "C" fn render_network(capacity: usize, divisions: usize) -> usize {
    with(|state, _| {
        let Some(network) = ForceNetwork::new(&mut state.scene, capacity, divisions) else {
            return NONE;
        };
        state.plugins.networks.push(network);
        state.plugins.networks.len() - 1
    })
}

/// Replace the segments of a network. Input: range, radius at both ends, two colors for a ramp,
/// then 11 numbers for each segment: two points, value, color and radius, negative for none.
#[no_mangle]
pub extern "C" fn render_network_set(network: usize, lines: bool, colormap: usize) -> bool {
    with(|state, data| {
        let Some((head, rows)) = data.split_at_checked(10) else {
            return false;
        };
        let (rows, rest) = rows.as_chunks::<11>();
        let colors = match Colormap::ALL.get(colormap) {
            Some(&map) => Colors::Map(map),
            None => Colors::Ramp(rgb(&head[4..]), rgb(&head[7..])),
        };
        let Some(network) = state.plugins.networks.get_mut(network) else {
            return false;
        };
        if !rest.is_empty() || head.iter().any(|v| !v.is_finite()) {
            return false;
        }
        network.settings = NetworkSettings {
            lines,
            colors,
            range: [head[0], head[1]],
            radius: [head[2], head[3]],
        };
        let point = |v: &[f64]| [v[0] as f32, v[1] as f32, v[2] as f32];
        let bonds: Vec<_> = rows
            .iter()
            .map(|r| Bond {
                points: [point(r), point(&r[3..])],
                value: r[6] as f32,
                color: (r[7] >= 0.).then(|| rgb(&r[7..])),
                radius: (r[10] >= 0.).then_some(r[10] as f32),
            })
            .collect();
        network.set(&mut state.scene, &bonds)
    })
}

#[no_mangle]
pub extern "C" fn render_network_visible(network: usize, visible: bool) -> bool {
    with(|state, _| {
        let network = state.plugins.networks.get(network);
        network.is_some_and(|n| n.set_visible(&mut state.scene, visible))
    })
}

/// Output: segments in the image, segments over the capacity in the last call and in all calls.
#[no_mangle]
pub extern "C" fn render_network_counts(network: usize) -> bool {
    with(|state, data| {
        let counts = state.plugins.networks.get(network).map(|n| n.counts());
        *data = counts.map_or(vec![], |(a, b, c)| vec![a as f64, b as f64, c as f64]);
        counts.is_some()
    })
}

/// Input for each mode: frequency, damping ratio (used with `damped`), real and imaginary parts of the shape.
#[no_mangle]
pub extern "C" fn render_modes(size: usize, damped: bool) -> bool {
    with(|state, data| {
        let row = size.saturating_mul(2).saturating_add(2);
        let rows = data.chunks_exact(row);
        let whole = rows.remainder().is_empty() && size > 0 && size.is_multiple_of(6);
        let shapes = rows.map(|r| Shape {
            frequency: r[0],
            damping: damped.then_some(r[1]),
            real: r[2..size + 2].to_vec(),
            imaginary: r[size + 2..].to_vec(),
        });
        state.plugins.modes = whole.then(|| ModalView::new(shapes.collect())).flatten();
        state.plugins.modes.is_some()
    })
}

/// Set the display of a mode; a number outside the range from 1 selects the nearest. The result is the number of the mode.
#[no_mangle]
pub extern "C" fn render_mode(mode: i32, amplitude: f64, speed: f64, fixed: bool) -> usize {
    with(|state, _| {
        let Some(view) = &mut state.plugins.modes else {
            return 0;
        };
        if !amplitude.is_finite() || !speed.is_finite() {
            return 0;
        }
        view.select(mode.max(1) as usize);
        view.set_amplitude(amplitude);
        view.set_speed(speed);
        view.fixed_frequency = fixed;
        view.mode()
    })
}

/// Write the three texts of the panel into the byte buffer, with a NUL between them, as [ModalView::panel]. Zero without modes.
#[no_mangle]
pub extern "C" fn render_mode_panel(compiled_quirks: bool) -> usize {
    with(|state, _| {
        let modes = state.plugins.modes.as_ref();
        let panel = modes.map(|m| m.panel(compiled_quirks));
        panel.map_or(0, |texts| super::display::text(state, &texts.join("\0")))
    })
}

/// Move start poses to their place in the mode at a time.
#[no_mangle]
pub extern "C" fn render_mode_poses(time: f64) -> bool {
    with(|state, data| {
        let Some(view) = state.plugins.modes.as_ref().filter(|_| time.is_finite()) else {
            return false;
        };
        let dx = view.increment(time);
        let (dx, _) = dx.as_chunks::<6>();
        let (rows, rest) = data.as_chunks::<7>();
        if rows.len() != dx.len() || !rest.is_empty() {
            return false;
        }
        let poses = rows.iter().zip(dx).map(|(r, d)| {
            let f = increment_pose(frame(r)?, d)?;
            let (p, q) = (f.position, f.rotation);
            Some([p.x, p.y, p.z, q.w, q.x, q.y, q.z])
        });
        let poses: Option<Vec<_>> = poses.collect();
        let valid = poses.is_some();
        *data = poses.unwrap_or_default().concat();
        valid
    })
}

/// Add a reduced flexible body. The input has the numbers of nodes, coordinates, triangles,
/// solids and beams and their data, as rust/web/render.mjs writes them.
#[no_mangle]
pub extern "C" fn render_flexible(sections: usize) -> usize {
    with(|state, data| {
        let body = flexible(data).and_then(|data| FlexibleBody::new(data, sections));
        let Some(body) = body else { return NONE };
        state.plugins.bodies.push(body);
        state.plugins.bodies.len() - 1
    })
}

fn flexible(data: &[f64]) -> Option<FlexibleData> {
    let mut r = Reader(data);
    let [nodes, coordinates, triangles, solids, beams] = r.ids()?;
    let mut data = FlexibleData {
        coordinates,
        ..FlexibleData::default()
    };
    let mut rows = 0;
    for v in r.take(nodes.checked_mul(4)?)?.as_chunks::<4>().0 {
        data.positions.push(xyz(v));
        data.offsets.push(rows);
        rows += v[3] as usize;
    }
    data.offsets.push(rows);
    data.psi = r.take(rows.checked_mul(coordinates)?)?.to_vec();
    for _ in 0..triangles {
        data.surface.push(r.ids()?);
    }
    for _ in 0..solids {
        data.solids.push((r.ids()?, r.take(72)?.to_vec()));
    }
    for _ in 0..beams {
        let nodes = r.ids()?;
        let q = r.take(4)?;
        data.beams.push(BeamData {
            nodes,
            rotation: Quat::new(q[0], q[1], q[2], q[3]),
            stiffness: r.take(144)?.to_vec(),
            section: section(&mut r)?,
        });
    }
    r.0.is_empty().then_some(data)
}

/// Build or update the mesh of a flexible body. Input: body frame, elastic coordinates, then the
/// value range, or two NaN for the automatic range, and the plain color. The output has the range.
#[no_mangle]
pub extern "C" fn render_flexible_show(
    body: usize,
    mesh: usize,
    quantity: usize,
    scale: f64,
    colormap: usize,
) -> usize {
    with(|state, data| {
        let shown = state.plugins.bodies.get(body).and_then(|body| {
            let (rest, color) = data.get(7..)?.split_last_chunk::<3>()?;
            let (q, range) = rest.split_last_chunk::<2>()?;
            let [r, g, b] = color.map(|x| x as f32);
            let plain = Color::new(r, g, b);
            if ![r, g, b].iter().all(|x| (0.0..=1.).contains(x)) {
                return None;
            }
            let quantity = *Quantity::ALL.get(quantity)?;
            let shown = body.show(frame(data)?, q, quantity, scale)?;
            let range = Some(*range).filter(|r| r[0] < r[1]);
            let map = *Colormap::ALL.get(colormap)?;
            Some(body.surface(shown, range, map, plain))
        });
        let Some((surface, range)) = shown else {
            return NONE;
        };
        *data = range.to_vec();
        let (geometry, colors) = surface.geometry();
        if mesh == NONE {
            return id(state.scene.add_geometry(&geometry, &colors));
        }
        let (p, n) = (&geometry.positions, &geometry.normals);
        id(state
            .scene
            .update_geometry(mesh, p, n, &colors)
            .then_some(mesh))
    })
}
